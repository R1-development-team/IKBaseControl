"""approach の干渉回避: 上面の法線から近づき、開始姿勢からの経路で腕・吸着ハンドが箱・机に当たらない。"""
import numpy as np

from controller.clearance import ArmShape, Obstacles, joint_path, path_clearance
from controller.g1_kinematics import G1Kinematics, TorsoFrames, inverse
from controller.pick import densify, plan_approach
from runtime import config, run_g1


def setup(tilt_deg=0.):
    cfg, frames = config.load(), TorsoFrames()
    waist = [0, 0, cfg.waist_pitch_rad]
    T_tp = frames.torso_from_pelvis(waist)
    a = np.radians(tilt_deg)  # 箱が机ごと y 軸まわりに傾いている
    T_pb = np.eye(4)
    T_pb[:3, :3] = [[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]]
    T_pb[:3, 3] = .30, .04, -.16 + .0625
    _, arm = run_g1.home_state()
    return cfg, frames, waist, T_tp, T_pb, np.asarray(arm)


def test_approach_follows_top_normal_and_avoids_box():
    cfg, frames, waist, T_tp, T_pb, arm = setup(tilt_deg=8.)
    size = np.array([.125] * 3)
    plan = plan_approach(T_tp @ T_pb, size, T_tp, arm, cfg["pick"], cfg["ik"], frames)
    assert plan.ok, plan.reason
    kin = G1Kinematics()
    normal = T_pb[:3, 2]
    pre = kin.pelvis_from_tcp(waist, plan.pre_path[-1])[:3, 3]
    contact = kin.pelvis_from_tcp(waist, plan.contact_q)[:3, 3]
    d = (pre - contact) / np.linalg.norm(pre - contact)
    assert d @ normal > np.cos(np.radians(1))  # 予備位置 → 接触は法線に沿う
    assert kin.pelvis_from_tcp(waist, plan.contact_q)[:3, 0] @ -normal > np.cos(np.radians(1))
    assert plan.clearance_mm >= 0
    # 実行する経路（開始 → via → 予備位置）を、計画とは別に確かめる
    T_ik_box = inverse(frames.torso_from_pelvis(np.zeros(3))) @ T_tp @ T_pb
    obstacles = Obstacles(T_ik_box, size, 0., cfg["pick"]["desk_extent_m"])
    assert path_clearance(ArmShape(), obstacles, plan.via_path + plan.pre_path) >= 0


def test_direct_joint_move_would_hit_the_box():
    """開始姿勢から via へ関節空間でまっすぐ動くと箱に当たる（経由点が要る理由）。"""
    cfg, frames, waist, T_tp, T_pb, arm = setup()
    size = np.array([.125] * 3)
    plan = plan_approach(T_tp @ T_pb, size, T_tp, arm, cfg["pick"], cfg["ik"], frames)
    T_ik_box = inverse(frames.torso_from_pelvis(np.zeros(3))) @ T_tp @ T_pb
    obstacles = Obstacles(T_ik_box, size, 0., cfg["pick"]["desk_extent_m"])
    direct = joint_path(arm, plan.via_path[-1])
    assert path_clearance(ArmShape(), obstacles, direct) < 0
    assert plan.method != "直線"
    assert path_clearance(ArmShape(), obstacles, densify([arm] + plan.via_path)) >= 0


def test_table_from_tags_blocks_space_under_the_table():
    """AprilTag から決めた机の範囲の下は干渉、机の外（体の横）は干渉しない。"""
    T = np.eye(4)
    T[:3, 3] = .30, .04, -.0975
    size = np.array([.125] * 3)
    tags = [np.array([.20, .25, -.16]), np.array([.45, -.15, -.16])]
    obs = Obstacles(T, size, 0., tags=tags, table_margin_m=.05)
    under = np.array([[.17, .28, -.20]])  # タグの外接長方形 + 0.05 m の内側、机の面より下
    beside = np.array([[.05, .25, -.25]])  # 体の横に下ろした手
    above = np.array([[.40, .20, -.10]])  # 机の上
    assert obs.margins(under, np.zeros(1))[1][0] < 0
    assert obs.margins(beside, np.zeros(1))[1][0] > 0
    assert obs.margins(above, np.zeros(1))[1][0] > 0
