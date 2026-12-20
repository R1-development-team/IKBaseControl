"""工程の間で受け渡す作業場の状態（plans.py の world）。オフラインでは設定から作る。"""
import json

import numpy as np

from controller.g1_kinematics import TorsoFrames
from controller.right_ik import NAMES
from . import results


def level_dir(Tp, up, yaw_deg):
    """pelvis の x から yaw_deg 回した水平の向き（torso 座標）。"""
    a = np.radians(yaw_deg)
    d = Tp[:3, :3] @ [np.cos(a), np.sin(a), 0.]
    d = d - (d @ up) * up
    return d / np.linalg.norm(d)


def offline_world(cfg, waist):
    """設定の山の置き場所（labels.workspace）と箱の置き場所（attach.box_region）で作る。"""
    L, A = cfg["labels"], cfg["attach"]
    Tp = TorsoFrames().torso_from_pelvis(waist)
    R, t = Tp[:3, :3], Tp[:3, 3]
    up = R @ [0., 0., 1.]
    z = L["desk_z_pelvis_m"]
    stacks = {}
    for name, (x, y) in zip(L["stack_order"], L["workspace"]):
        h = L["offline_stack_m"]
        top = z + L["offline_platform_m"] + h  # 台（高さ offline_platform_m）に載せた山
        stacks[name] = dict(center=R @ [x, y, top] + t, up=up, long=level_dir(Tp, up, L["preferred_yaw_deg"]),
                            height_m=h)
    size = np.asarray(cfg["perception"]["box_size_m"], float)
    T = np.eye(4)
    a = np.radians(A["box_yaw_deg"])
    T[:3, :3] = R @ [[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]
    T[:3, 3] = R @ [A["box_region"][0], A["box_region"][1], z + size[2] / 2] + t
    return dict(T_torso_pelvis=Tp, desk_z_pelvis=z, desk_edge_x=L["desk_edge_x_m"], up=up, stacks=stacks,
                box=dict(T=T, size=size), waist=[float(x) for x in waist])  # 左腕は立ち姿勢の記録


def home_waist():
    from controller.g1_kinematics import WAIST_NAMES
    joints = json.loads(results.HOME.read_text())["joint_positions_rad"]
    return np.array([joints[n] for n in WAIST_NAMES])


def home_right():
    joints = json.loads(results.HOME.read_text())["joint_positions_rad"]
    return np.array([joints[n] for n in NAMES])


def to_pelvis(world, p):
    T = np.linalg.inv(world["T_torso_pelvis"])
    return T[:3, :3] @ np.asarray(p, float) + T[:3, 3]


def _move(T, p):
    return T[:3, :3] @ np.asarray(p, float) + T[:3, 3]


def stacks_to(T, stacks):
    """山の dict を変換 T（4x4）で別の座標へ。"""
    return {n: dict(center=_move(T, d["center"]), up=T[:3, :3] @ d["up"], long=T[:3, :3] @ d["long"],
                    height_m=d["height_m"]) for n, d in stacks.items()}


def save_stacks(world, **extra):
    Tp = world["T_torso_pelvis"]
    return results.save("label_detect", dict(stacks_torso=world["stacks"],
                                             stacks_pelvis=stacks_to(np.linalg.inv(Tp), world["stacks"]),
                                             desk_z_pelvis=world["desk_z_pelvis"], T_torso_pelvis=Tp, **extra))


def load_stacks(T_torso_pelvis):
    """label_detect の結果を、いまの torso ← pelvis で torso 座標に直す。"""
    d = results.load("label_detect")
    stacks = {n: {k: np.asarray(v, float) if k != "height_m" else float(v) for k, v in s.items()}
              for n, s in d["stacks_pelvis"].items()}
    return stacks_to(T_torso_pelvis, stacks), float(d["desk_z_pelvis"])


def save_box(world, **extra):
    Tp, box = world["T_torso_pelvis"], world["box"]
    return results.save("box_detect", dict(T_torso_box=box["T"], T_pelvis_box=np.linalg.inv(Tp) @ box["T"],
                                           size_m=box["size"], T_torso_pelvis=Tp, **extra))


def load_box(T_torso_pelvis):
    d = results.load("box_detect")
    return dict(T=T_torso_pelvis @ np.asarray(d["T_pelvis_box"], float), size=np.asarray(d["size_m"], float))


def desk_z(ctx):
    """机の面の pelvis z。この実行または runs/latest の box_detect の机の AprilTag、なければ設定の値。"""
    tags = []
    try:
        tags = results.load("box_detect").get("desk_tags_pelvis") or []
    except RuntimeError:
        pass
    if tags:
        return float(np.median([p[2] for p in tags]))
    return float(ctx.cfg["labels"]["desk_z_pelvis_m"])


def live_world(cfg, T_torso_pelvis, stacks=None, desk_z=None, box=None):
    """実機の world。山・机・箱は、この実行で測ったもの、なければ runs/latest から読む。"""
    up = T_torso_pelvis[:3, :3] @ [0., 0., 1.]
    if stacks is None:
        stacks, desk_z_saved = load_stacks(T_torso_pelvis)
        desk_z = desk_z_saved if desk_z is None else desk_z
    if stacks:  # 水平の基準は、カメラで測った机の法線（山の up）にそろえる
        up = np.mean([s["up"] for s in stacks.values()], axis=0)
        up /= np.linalg.norm(up)
    return dict(T_torso_pelvis=T_torso_pelvis, desk_z_pelvis=desk_z, desk_edge_x=cfg["labels"]["desk_edge_x_m"],
                up=up, stacks=stacks, box=box)
