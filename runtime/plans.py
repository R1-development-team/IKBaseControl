"""荷札を取る・貼る経路の計画。別プロセス（runtime/offload.py）でも呼べるよう、引数は dict と numpy だけにする。

座標は torso。world は次のキーを持つ dict:
  T_torso_pelvis: 4x4
  desk_z_pelvis: 机の面の pelvis z、desk_edge_x: 机の手前の縁の pelvis x
  stacks: {名前: dict(center, up, long, height_m)}。山は台に載っていてよい。台は形が分からないので、
          すべての山の外形を labels.platform_margin_m 広げた板（上面は山の下面、下は机）とみなす（platform_obb）
  box: dict(T, size) または None（置いた箱）
"""
import numpy as np

from controller.label import (Plan, Scene, Stack, attach_candidates, attach_targets, corrected, desk_obb, press_depth,
                              plan_vertical, stack_obb, take_targets)
from controller.clearance import OBB
from controller.right_ik import Limits, RightIK
from .label_config import from_raw

_IK = {}


def ik(raw):
    """プロセスごとに1つ（一様サンプルの表を作り直さないため）。"""
    cfg = from_raw(raw)
    key = (tuple(np.round(cfg.T_tcp_H, 9).ravel()), tuple(sorted(raw["ik"].items())))
    if key not in _IK:
        _IK[key] = RightIK(cfg.T_tcp_H, Limits.from_cfg(raw["ik"]))
    return _IK[key]


def stack_of(name, d):
    return Stack(name, np.asarray(d["center"], float), np.asarray(d["up"], float), np.asarray(d["long"], float),
                 float(d.get("height_m", 0.)))


def scene_of(raw, world, with_box=True):
    L = raw["labels"]
    objs = [("机", desk_obb(world["T_torso_pelvis"], world["desk_z_pelvis"], world["desk_edge_x"]))]
    Tp = world["T_torso_pelvis"]
    desk_point = Tp[:3, :3] @ [0., 0., world["desk_z_pelvis"]] + Tp[:3, 3]
    objs += [("山 %s" % n, stack_obb(stack_of(n, d), L["size_m"], desk_point, L["support_margin_m"]))
             for n, d in world["stacks"].items()]
    platform = platform_obb(raw, world)
    if platform is not None:
        objs.append(("台", platform))
    if with_box and world.get("box") is not None:
        objs.append(("箱", OBB(world["box"]["T"], world["box"]["size"])))
    body = body_of(raw, world)
    if body is not None:
        objs.append(("自分の体", body))
    return Scene(raw["labeling"]["clearance_m"], objs)


def platform_obb(raw, world):
    """山を載せた台。すべての山の外形（荷札の大きさ）を labels.platform_margin_m 広げた、山の向きの板。

    上面は山の下面（上面から厚さ height_m だけ下）のいちばん低いところ、下面は机の面。山が机に直接
    置かれている（台がない）ときは None。
    """
    L = raw["labels"]
    stacks = [stack_of(n, d) for n, d in world["stacks"].items()]
    if not stacks:
        return None
    T0 = stacks[0].frame()
    inv = np.linalg.inv(T0)
    w, l = L["size_m"]
    pts, tops = [], []
    for s in stacks:
        T = s.frame()
        for sx in (-1, 1):
            for sy in (-1, 1):
                pts.append((inv @ np.r_[T[:3, :3] @ [sx * w / 2, sy * l / 2, 0.] + T[:3, 3], 1.])[:3])
        tops.append((inv @ np.r_[s.center - s.up * s.height_m, 1.])[2])
    Tp = np.asarray(world["T_torso_pelvis"], float)
    desk = (inv @ np.r_[Tp[:3, :3] @ [0., 0., world["desk_z_pelvis"]] + Tp[:3, 3], 1.])[2]
    top = min(tops)
    if top - desk < .005:
        return None
    pts = np.array(pts)
    m = float(L.get("platform_margin_m", 0.))
    lo, hi = pts[:, :2].min(0) - m, pts[:, :2].max(0) + m
    T = T0.copy()
    T[:3, 3] = (T0 @ np.r_[(lo + hi) / 2, (top + desk) / 2, 1.])[:3]
    return OBB(T, [hi[0] - lo[0], hi[1] - lo[1], top - desk])


def box_overlap(raw, world, step=.01):
    """置いた箱が、台か山に重なっていれば (重なりの深さ [m], 相手の名前)。重ならなければ None。"""
    from controller.clearance import box_surface
    box = world.get("box")
    if box is None:
        return None
    T, size = np.asarray(box["T"], float), np.asarray(box["size"], float)
    pts = box_surface(size, step) @ T[:3, :3].T + T[:3, 3]
    pts = np.vstack([pts, T[:3, 3]])
    worst = None
    for name, obb in scene_of(raw, world, with_box=False).boxes:
        if name == "台" or name.startswith("山 "):
            d = float(np.min(obb.distance(pts)))
            if d < 0 and (worst is None or d < worst[0]):
                worst = (-d, name)
    return worst


_BODY = {}


def body_of(raw, world):
    """右腕から見た自分の体（胴体・頭・骨盤・脚・左腕。controller/self_collision.py）。torso 座標。

    腰と左腕は world の waist と left_arm（なければ立ち姿勢の記録）。距離は Scene の clearance に
    self_collision.clearance_m を足りない分だけ足す（Scene の余裕は labeling.clearance_m で引く）。
    """
    s = raw.get("self_collision", {})
    if not s.get("enabled", False):
        return None
    from controller.self_collision import BodyObstacle, joint_dict
    from controller.g1_kinematics import ARM_NAMES, WAIST_NAMES
    import json
    from . import results
    home = json.loads(results.HOME.read_text())["joint_positions_rad"]
    waist = world.get("waist") or [home[n] for n in WAIST_NAMES]
    left = world.get("left_arm") or [home[n] for n in ARM_NAMES]
    Tp = np.asarray(world["T_torso_pelvis"], float)
    extra = max(0., float(s.get("clearance_m", .01)) - float(raw["labeling"]["clearance_m"]))
    key = (tuple(np.round(waist, 4)), tuple(np.round(left, 4)), tuple(np.round(Tp, 5).ravel()), extra)
    if key not in _BODY:
        _BODY.clear()
        _BODY[key] = BodyObstacle("right", joint_dict(waist, left, None), Tp, extra)
    return _BODY[key]


def _apply(E, targets):
    return targets if E is None else {k: corrected(E, T) for k, T in targets.items()}


WAIT_HEIGHTS = (.10, .15, .05)  # 待機位置の高さ（予備位置から）の候補。IKBaseControl の approach の via の高さと同じ考え方


def plan_take(raw, world, name, q_start, E=None):
    """山 name から1枚取る。E はマーカーで測ったずれ（なければ補正しない）。

    待機位置の高さを take.wait_height_m、WAIT_HEIGHTS の順に試し、最初に干渉しない経路が見つかったものを使う。
    """
    cfg = from_raw(raw)
    solver = ik(raw)
    stack = stack_of(name, world["stacks"][name])
    heights = [raw["take"]["wait_height_m"]] + [h for h in WAIT_HEIGHTS if h != raw["take"]["wait_height_m"]]
    plan = None
    for h in heights:
        targets = _apply(E, take_targets(stack, dict(raw, take=dict(raw["take"], wait_height_m=h))))
        # 押し付けの区間は、山の上面と台の上面だけを下げて比べる（山が薄いと、台の上面にも clearance より近づく）
        plan = plan_vertical(solver, Plan(targets), scene_of(raw, world), q_start, 0., False,
                             lowered=(("山 %s" % name, "台"), press_depth(raw["take"])))
        plan.targets["wait_height_m"] = h
        if plan.ok:
            break
    return plan


def plan_attach_one(raw, world, index, raise_m, q_start, E=None):
    """貼る向きの候補 index（0〜3）、待機位置を raise_m 上げた計画。"""
    cfg = from_raw(raw)
    solver = ik(raw)
    box = world["box"]
    up = np.asarray(world["up"], float)
    top = attach_candidates(np.asarray(box["T"], float), np.asarray(box["size"], float), up)[index]
    targets = attach_targets(top, up, raw)
    targets["wait"] = targets["wait"].copy()
    targets["wait"][:3, 3] += up * raise_m
    plan = Plan(_apply(E, targets))
    overlap = box_overlap(raw, world)
    if overlap is not None:
        plan.targets["index"], plan.targets["raise_m"] = index, raise_m
        return plan.fail("箱が%sに %.0f mm 重なっている（箱の置き場所を台から離す）" % (overlap[1], 1000 * overlap[0]))
    # 押し当ての区間は、ゲル面が箱の上面より stroke − standoff だけ下に入ってよい
    plan_vertical(solver, plan, scene_of(raw, world), q_start, 0., True,
                  lowered=(("箱",), press_depth(raw["attach"])))
    plan.targets["index"], plan.targets["raise_m"] = index, raise_m
    return plan


def attach_jobs(raw):
    a = raw["attach"]
    raises = np.arange(0., a["raise_max_m"] + 1e-9, a["raise_step_m"])
    return [(i, float(r)) for r in raises for i in range(4)]


def best_attach(plans):
    """解けた計画のうち、関節の可動範囲までの余裕がもっとも大きいもの（同じなら待機位置が低いもの）。"""
    ok = [p for p in plans if p.ok]
    if not ok:
        return None
    return max(ok, key=lambda p: (-p.targets["raise_m"], min(s.margin_rad for s in p.solutions.values())))


def project(T_torso_optical, K, pts):
    """torso の点を画像の画素へ。カメラの後ろの点は nan。"""
    T = np.linalg.inv(T_torso_optical)
    P = np.asarray(pts, float) @ T[:3, :3].T + T[:3, 3]
    with np.errstate(divide="ignore", invalid="ignore"):
        uv = (P[:, :2] / P[:, 2:3]) * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]
    uv[P[:, 2] <= 0] = np.nan
    return uv
