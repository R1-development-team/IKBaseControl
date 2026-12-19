"""荷札を取る・貼る経路の計画。別プロセス（runtime/offload.py）でも呼べるよう、引数は dict と numpy だけにする。

座標は torso。world は次のキーを持つ dict:
  T_torso_pelvis: 4x4
  desk_z_pelvis: 机の面の pelvis z、desk_edge_x: 机の手前の縁の pelvis x
  stacks: {名前: dict(center, up, long, height_m)}。山は台に載っていてよく、台は山の外形の柱として扱う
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
    if with_box and world.get("box") is not None:
        objs.append(("箱", OBB(world["box"]["T"], world["box"]["size"])))
    return Scene(raw["labeling"]["clearance_m"], objs)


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
        plan = plan_vertical(solver, Plan(targets), scene_of(raw, world), q_start, 0., False,
                             lowered=(("山 %s" % name,), press_depth(raw["take"])))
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
