"""自己干渉: 左腕・吸着ハンドと体（脚・腰・胴体・頭・右腕）の距離と、approach の経路での回避。"""
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from controller.clearance import ArmShape, Obstacles, path_clearance
from controller.g1_kinematics import TorsoFrames, inverse
from controller.pick import densify, plan_approach
from controller.self_body import GRID_HI, GRID_LO, SelfBody, body_joints, path_margin, robot_model
from runtime import config, run_g1


def bent_body():
    cfg = config.load()
    waist = [0, 0, cfg.waist_pitch_rad]
    return cfg, waist, SelfBody(body_joints(waist))


def test_body_has_points_on_every_body_part_but_not_the_left_arm():
    links = set(robot_model().local)
    for name in ("pelvis_contour_link", "torso_link", "head_link", "left_hip_pitch_link", "right_elbow_link"):
        assert name in links
    assert not any(n.startswith(("left_elbow", "left_wrist_", "left_suction_", "left_shoulder_")) for n in links)


def test_touching_the_head_is_a_collision_and_hanging_arm_is_near_the_thigh():
    _, _, body = bent_body()
    shape = ArmShape()
    top = body.points[np.argmax(body.points[:, 2])]  # 頭のてっぺん（体は表面の点なので、表面に触れたら干渉）
    assert body.margins(top[None], np.zeros(1)).min() < 0
    _, arm = run_g1.home_state()
    start = body.margins(*shape.spheres(arm)).min()
    assert -.03 < start < .03  # 下ろした腕の吸着ハンドは太ももの横
    assert body.relax_to(*shape.spheres(arm)) == max(0., -start)
    assert abs(body.margins(*shape.spheres(arm)).min()) < 1e-9


def test_coarse_grid_is_never_thinner_than_the_fine_body():
    _, _, body = bent_body()
    rng = np.random.default_rng(1)
    pts = body.points[rng.choice(len(body.points), 500)] + rng.normal(0, .03, (500, 3))
    fine = body.margins(pts, np.zeros(len(pts)))
    coarse = body.margins(pts, np.zeros(len(pts)), coarse=True)
    inside = np.all((pts > GRID_LO) & (pts < GRID_HI), axis=1)  # 格子は左腕が届く範囲だけ
    near = np.isfinite(fine) & inside
    assert near.sum() > 100
    assert np.all(coarse[near] <= fine[near] + 1e-9)


def test_obstacles_include_the_body():
    _, _, body = bent_body()
    T = np.eye(4)
    T[:3, 3] = .3, .04, -.1
    obs = Obstacles(T, [.125] * 3, .01, body=body)
    top = body.points[np.argmax(body.points[:, 2])]
    m = obs.margins(top[None], np.zeros(1))
    assert len(m) == 3 and m[2][0] < 0 < m[0][0]
    assert len(Obstacles(T, [.125] * 3, .01).margins(top[None], np.zeros(1))) == 2


def test_approach_keeps_the_arm_off_the_body():
    """箱が体寄り（y = -0.05）だと、体を見ない計画は太ももに開始姿勢より近づく。体を見ると近づかない。"""
    cfg, waist, body = bent_body()
    frames = TorsoFrames()
    T_tp = frames.torso_from_pelvis(waist)
    T_pb = np.eye(4)
    T_pb[:3, 3] = .25, -.05, -.0975
    _, arm = run_g1.home_state()
    arm = np.asarray(arm)
    size = np.array([.125] * 3)
    shape = ArmShape()
    start = body.margins(*shape.spheres(arm)).min()
    with ProcessPoolExecutor(4, mp.get_context("spawn")) as pool:
        plan = plan_approach(T_tp @ T_pb, size, T_tp, arm, cfg["pick"], cfg["ik"], frames,
                             map_fn=pool.map, body_joints=body_joints(waist))
    assert plan.ok, plan.reason
    path = densify([arm] + plan.via_path + plan.pre_path)[1:] + plan.contact_path
    assert path_margin(body, path, shape) >= start - 1e-6
    T_ik_box = inverse(frames.torso_from_pelvis(np.zeros(3))) @ T_tp @ T_pb
    assert path_clearance(shape, Obstacles(T_ik_box, size, 0.), plan.via_path + plan.pre_path) >= 0
