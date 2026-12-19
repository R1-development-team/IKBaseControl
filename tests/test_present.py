"""present: 吸着位置がずれても、4面とも見え、往復とスピンドルの回転で箱が胴体に入らない提示の経路が見つかる。"""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from controller.body import path_intrusion, sweep_intrusion
from controller.g1_kinematics import TorsoFrames
from controller.pick import TorsoFK, line, make_ik, plan_approach
from controller.present import align_turn_deg, plan_present_route, signed_angle
from runtime import config, run_g1

K = np.array([[615., 0, 320], [0, 615., 240], [0, 0, 1]])
SIZE = np.array([.125] * 3)


def lifted(pitch_deg, offset):
    """骨盤 (0.30, 0.04, −0.0975) の箱に近づいて 5 cm 持ち上げ、箱座標で offset ずれた観測から T_tcp_box を作る。

    腰の yaw と roll は立ち姿勢（g1_home.json）の値、pitch だけを pitch_deg にする（イシューの再現条件）。
    """
    cfg, frames = config.load(), TorsoFrames()
    waist, _ = run_g1.home_state()
    T_tp = frames.torso_from_pelvis([waist[0], waist[1], np.radians(pitch_deg)])
    T_pb = np.eye(4)
    T_pb[:3, 3] = .30, .04, -.0975
    _, arm = run_g1.home_state()
    ap = plan_approach(T_tp @ T_pb, SIZE, T_tp, arm, cfg["pick"], cfg["ik"], frames)
    assert ap.ok, ap.reason
    ik = make_ik(ap.down, ap.side, cfg["ik"])
    lift_q = line(ik, ap.contact_q, ap.contact_point, ap.contact_point - ap.down * .05)[-1]
    T_tcp_box = np.linalg.inv(TorsoFK(frames).torso_from_tcp(ap.contact_q)) @ (T_tp @ T_pb)
    T_tcp_box[:3, 3] += T_tcp_box[:3, :3] @ np.array([offset[0], offset[1], 0])
    return cfg, frames, ap, lift_q, T_tcp_box


@pytest.mark.parametrize("pitch", [5, 7])
@pytest.mark.parametrize("offset", [(0, 0), (-.01, .01)])
def test_present_round_trip_clears_torso(pitch, offset):
    cfg, frames, ap, lift_q, T_tcp_box = lifted(pitch, offset)
    plan = plan_present_route(frames.torso_from_optical(), T_tcp_box, SIZE, lift_q, ap.down, ap.side, K, (640, 480),
                              cfg["present"], cfg["ik"])
    assert plan.ok, plan.reason
    assert all(v.ok for v in plan.views) and len({v.face for v in plan.views}) == 4
    fk = TorsoFK(frames)
    clearance = cfg["present"]["body_clearance_m"]
    # 返却: 提示の経路を逆にたどって持上げ位置へ、そこから置く高さへ下ろす（put_back と同じ直線）
    ik = make_ik(ap.down, ap.side, cfg["ik"])
    place = ap.contact_point - ap.down * (cfg["pick"]["press_m"] + cfg["place"]["clearance_m"])
    back = plan.route[::-1] + line(ik, lift_q, ik.transform(lift_q)[0], place)
    for path in (plan.route, back):  # スピンドル 0°（4面撮って 360° に戻した向き）
        assert path_intrusion(fk, T_tcp_box, SIZE, path, 0., clearance)[0] <= 0
    assert sweep_intrusion(fk, T_tcp_box, SIZE, plan.q, clearance) <= 0  # 提示位置でスピンドルを1回転


def test_present_stops_before_moving_when_box_hits_torso():
    """どの経路でも箱が胴体に当たるなら、経路を返さずに理由を返す（動く前に止める）。"""
    cfg, frames, ap, lift_q, T_tcp_box = lifted(7, (-.01, .01))
    present = dict(cfg["present"], body_clearance_m=.30)  # 30 cm 空けるのは無理 = どの候補も当たる
    plan = plan_present_route(frames.torso_from_optical(), T_tcp_box, SIZE, lift_q, ap.down, ap.side, K, (640, 480),
                              present, cfg["ik"])
    assert not plan.ok and not plan.route and "胴体" in plan.reason


def test_align_turn():
    """回したあと、どれかの側面（90° おき）が光学 -z を向く。"""
    axis = np.array([0., 1., 0.])  # 光学座標でスピンドル軸が画像の下向き
    assert align_turn_deg(np.array([0., 0., -1.]), axis, 2.) == 0.
    for tilt in (10., -10., 50.):
        n = np.array([np.sin(np.radians(tilt)), 0., -np.cos(np.radians(tilt))])
        turn = align_turn_deg(n, axis, 2.)
        assert 0. < turn < 90.
        rest = np.degrees(signed_angle(Rotation.from_rotvec(axis * np.radians(turn)).apply(n), [0, 0, -1], axis)) % 90
        assert min(rest, 90 - rest) < 1e-6
