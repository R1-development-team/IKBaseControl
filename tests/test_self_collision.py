"""自己干渉（controller/self_collision.py）と、荷札の計画での体・台の扱い（controller/label.py、runtime/plans.py）。"""
import copy

import numpy as np

from controller import self_collision as S
from controller.label import Scene, arm_points, body_accept
from runtime import plans, world as W
from runtime.label_config import load


def _home():
    import json
    from controller.g1_kinematics import ARM_NAMES, WAIST_NAMES
    from runtime import results
    j = json.loads(results.HOME.read_text())["joint_positions_rad"]
    return [j[n] for n in WAIST_NAMES], [j[n] for n in ARM_NAMES], list(W.home_right())


def test_standing_pose_is_clear():
    waist, left, right = _home()
    m, who = S.self_margin(S.joint_dict(waist, left, right), .01)
    assert m > .01, who


def test_forearm_into_the_torso_is_caught():
    """右肘を曲げて前腕を胸の前に入れると、右腕の前腕と胴体の組で負になる。"""
    waist, left, _ = _home()
    right = [-0.6, 0.8, 0.5, 1.8, 0., 0., 0.]  # 右肩を前へ内へ、肘を深く曲げる（形だけ調べる。可動範囲は見ない）
    m, who = S.self_margin(S.joint_dict(waist, left, right), .01)
    assert m < 0 and "右腕" in who


def test_fore_local_follows_the_chain():
    """鎖の FK だけで作った前腕〜手の点は、全身の FK で置いた点と一致する。"""
    cfg = load()
    ik = plans.ik(cfg.raw)
    q = np.array([-.5, -.3, .2, .8, .3, -.2, .1])
    from controller.label import MESH_STEP
    from controller.right_ik import SEGMENT_LINKS, NAMES
    idx, local = S.fore_local("right", SEGMENT_LINKS, MESH_STEP[False])
    _, _, lp, lR = ik.arm.batch([q], SEGMENT_LINKS)
    pts = lp[0, idx] + np.einsum("pij,pj->pi", lR[0, idx], local)
    f = S.body().frames(dict(zip(NAMES, q)))
    T_torso = np.linalg.inv(f["torso_link"])
    full = S.voxel(S.group_points(f, S.FORE["right"], T_torso), MESH_STEP[False])
    from scipy.spatial import cKDTree
    assert np.max(cKDTree(full).query(pts)[0]) < MESH_STEP[False] * 1.8


def test_ik_rejects_the_crossed_elbow():
    """自分の体を通す条件をつけると、山 A の待機位置の解が体から離れる。"""
    cfg = load()
    raw = cfg.raw
    world = W.offline_world(cfg, [0, 0, np.radians(5)])
    ik = plans.ik(raw)
    scene = plans.scene_of(raw, world)
    accept = body_accept(ik, scene, True)
    from controller.label import solve_chain, take_targets
    t = take_targets(plans.stack_of("A", world["stacks"]["A"]), raw)
    sols, bad = solve_chain(ik, ["pre", "bottom", "lift", "wait"], t, accept=accept, prefer=W.home_right())
    assert bad is None
    for s in sols.values():
        assert accept(s.q) >= 0


def test_body_is_compared_with_mesh_points_only():
    """体とは前腕のメッシュの点で比べ、机・箱・山とは線分の点で比べる。"""
    cfg = load()
    ik = plans.ik(cfg.raw)
    pts, r, env, bod = arm_points(ik, W.home_right())
    assert env.any() and bod.any() and not np.any(env & bod)  # 荷札を持たなければ重ならない
    pts, r, env, bod = arm_points(ik, W.home_right(), label=True)
    assert np.any(env & bod)  # 持った荷札はどちらとも比べる
    scene = Scene(.0, [("自分の体", plans.body_of(cfg.raw, W.offline_world(cfg, [0, 0, np.radians(5)])))])
    (name, m), = scene.margins(pts, r, env, bod)
    assert name == "自分の体" and np.isfinite(m)


def test_platform_covers_all_stacks_and_box_is_clear():
    cfg = load()
    raw = cfg.raw
    world = W.offline_world(cfg, [0, 0, np.radians(5)])
    P = plans.platform_obb(raw, world)
    assert P is not None
    for d in world["stacks"].values():
        below = np.asarray(d["center"]) - np.asarray(d["up"]) * (d["height_m"] + .01)
        assert P.distance(below[None])[0] < 0  # 山の下は台の中
    assert plans.box_overlap(raw, world) is None
    moved = copy.deepcopy(world)
    moved["box"]["T"] = np.array(world["box"]["T"])
    moved["box"]["T"][:3, 3] = P.T[:3, 3]
    overlap = plans.box_overlap(raw, moved)
    assert overlap is not None and overlap[1] == "台"
    plan = plans.plan_attach_one(raw, moved, 0, 0., W.home_right())
    assert not plan.ok and "台" in plan.reason


def test_no_platform_when_stacks_are_on_the_desk():
    cfg = load()
    raw = copy.deepcopy(cfg.raw)
    world = W.offline_world(cfg, [0, 0, np.radians(5)])
    for d in world["stacks"].values():
        d["center"] = np.asarray(d["center"]) - np.asarray(d["up"]) * raw["labels"]["offline_platform_m"]
    assert plans.platform_obb(raw, world) is None
