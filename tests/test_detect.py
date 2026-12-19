"""detect の工程: 合成した depth で、箱の認識から torso 座標での採用までを確認する。"""
import numpy as np
import pytest

from controller.box_frame import Acceptance, box_in_torso, upright
from controller.g1_kinematics import TorsoFrames, inverse
from perception.box_detector import BoxDetector
from runtime import config

K = np.array([[615., 0, 320], [0, 615., 240], [0, 0, 1]])
FRAMES = TorsoFrames()


def render(T_opt_world, desk_z, box_center, yaw, side=.125):
    """world（= pelvis、z 上）に机の面と箱を置き、head_optical の depth[mm] と gray を作る。"""
    v, u = np.mgrid[0:480, 0:640].astype(float)
    rays = np.stack(((u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)), -1)
    T_world_opt = inverse(T_opt_world)
    o, d = T_world_opt[:3, 3], rays @ T_world_opt[:3, :3].T  # world 座標の光線（z_opt=1 あたり）
    depth = np.full(u.shape, np.inf)
    shade = np.zeros(u.shape)
    s = (desk_z - o[2]) / d[..., 2]
    depth = np.where(s > 0, s, np.inf)
    shade[:] = 90
    c, sn = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])
    ob, db = (o - box_center) @ R, d @ R  # 箱座標
    h = side / 2
    with np.errstate(divide="ignore", invalid="ignore"):
        t1, t2 = (-h - ob) / db, (h - ob) / db
    tmin, tmax = np.nanmax(np.minimum(t1, t2), -1), np.nanmin(np.maximum(t1, t2), -1)
    hit = (tmax >= tmin) & (tmin > 0) & (tmin < depth)
    axis = np.argmax(np.minimum(t1, t2), -1)
    depth = np.where(hit, tmin, depth)
    shade = np.where(hit, 150 + 40 * axis, shade)
    depth_mm = np.where(np.isfinite(depth), depth * 1000, 0).astype(np.uint16)  # z_opt = s（光線の z が 1）
    return depth_mm, shade.astype(np.uint8)


def test_upright_puts_up_axis_on_z():
    R = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)  # 箱の y 軸が上
    Rz, size = upright(R, np.array([.1, .2, .3]), np.array([0, 0, 1.]))
    assert np.allclose(Rz[:, 2], [0, 0, 1]) and size[2] == pytest.approx(.2)
    assert np.linalg.det(Rz) == pytest.approx(1)


@pytest.mark.parametrize("pitch_deg,x", [(5, .30), (10, .30), (7, .45)])
def test_detect_box_in_torso(pitch_deg, x):
    waist = [0, 0, np.radians(pitch_deg)]
    T_torso_pelvis = FRAMES.torso_from_pelvis(waist)
    T_torso_opt = FRAMES.torso_from_optical()
    T_opt_pelvis = inverse(T_torso_opt) @ T_torso_pelvis
    desk_z, center = -.16, np.array([x, .04, -.16 + .0625])
    depth, gray = render(T_opt_pelvis, desk_z, center, np.radians(20))
    cfg = config.load()
    detector = BoxDetector()
    detector.tracker.cfg.desk_surface = "depth"  # 合成画像に AprilTag はない
    acc = Acceptance(cfg["perception"], [.125] * 3)
    accepted = None
    for i in range(20):
        view = detector.update(depth, gray, K, (i + 1) * 33_000_000)
        box = box_in_torso(view, T_torso_opt, T_torso_pelvis, height=.125) if view.found else None
        accepted, why = acc.update(box)
        if accepted is not None:
            break
    assert accepted is not None, why
    expected = T_torso_pelvis @ np.r_[center, 1]
    assert np.linalg.norm(accepted.T[:3, 3] - expected[:3]) < .01
    up = T_torso_pelvis[:3, 2]
    assert accepted.T[:3, 2] @ up > np.cos(np.radians(3))
    assert accepted.desk_gap < cfg["perception"]["desk_tol_m"]
