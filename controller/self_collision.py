"""自己干渉: 腕（と手、持った箱）が、胴体・頭・骨盤・脚・もう一方の腕に近づきすぎないかを調べる。

形は assets/g1/body_points.npz（URDF の visual のメッシュの表面を約 1 cm 間隔で点にしたもの。
scripts/build_body_points.py で作る）。全身の FK は URDF の木をそのままたどる（根は pelvis）。

調べる組（隣り合って常に触れている、肩とその付け根は数えない）:
- 前腕〜手（肘より先、手、持った箱）  ↔ 胴体・頭、骨盤・脚、もう一方の腕すべて
- 上腕（肩 yaw のリンク）              ↔ 骨盤・脚
余裕 = 点どうしの距離 − clearance。点の間隔があるので、clearance は 1 cm 以上にする。

脚は rt/arm_sdk で動かさない（純正のコントローラーが立たせる）ので、`leg_q`（既定は立った姿勢の目安）で固定する。

経路の計画には `BodyObstacle` を使う。動かす腕以外（胴体、脚、もう一方の腕）をいまの関節角で固めた点の集まりを
計画の座標（torso、または pelvis0）に置き、clearance.Obstacles と同じ margins(点, 半径) で余裕を返す。
"""
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree

from .clearance import _origin, joint_path
from .g1_kinematics import URDF

POINTS = Path(__file__).resolve().parents[1] / "assets/g1/body_points.npz"
# 立った姿勢の脚の目安（純正のコントローラーの立ち姿勢に近い値。実測で直す）
LEG_Q = {"hip_pitch": -.1, "hip_roll": 0., "hip_yaw": 0., "knee": .3, "ankle_pitch": -.2, "ankle_roll": 0.}

TORSO = ("waist_yaw_link", "waist_roll_link", "torso_link", "logo_link", "head_link")
LEGS = ("pelvis", "pelvis_contour_link") + tuple("%s_%s_link" % (s, n) for s in ("left", "right") for n in
                                                  ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch",
                                                   "ankle_roll"))
UPPER = {s: ("%s_shoulder_yaw_link" % s,) for s in ("left", "right")}
FORE = {"left": ("left_elbow_link", "left_wrist_roll_link", "left_wrist_pitch_link", "left_wrist_yaw_link",
                 "left_suction_stator_link", "left_suction_rotor_link", "left_suction_pinion_link"),
        "right": ("right_elbow_link", "right_wrist_roll_link", "right_wrist_pitch_link", "right_wrist_yaw_link",
                  "right_ejector_base_link", "right_ejector_cam_link", "right_ejector_plate_link")}
SHOULDER = {s: ("%s_shoulder_pitch_link" % s, "%s_shoulder_roll_link" % s) for s in ("left", "right")}
NAMES = {"torso": "胴体・頭", "legs": "骨盤・脚", "left": "左腕", "right": "右腕"}


ARM_NAMES_LEFT = ("left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
                  "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint")


def other(side):
    return "right" if side == "left" else "left"


@lru_cache(maxsize=1)
def link_points():
    with np.load(POINTS) as d:
        return {k: d[k].astype(float) for k in d.files}


class Body:
    """URDF の木の FK（根は pelvis）。関節角は名前の dict、なければ 0（脚は LEG_Q）。"""

    def __init__(self, urdf=URDF):
        self.joints = []  # 親から順
        children = {}
        for j in ET.parse(urdf).getroot().findall("joint"):
            children.setdefault(j.find("parent").attrib["link"], []).append(j)
        stack = ["pelvis"]
        while stack:
            parent = stack.pop()
            for j in children.get(parent, []):
                axis = j.find("axis")
                self.joints.append((j.attrib["name"], j.attrib["type"], parent, j.find("child").attrib["link"],
                                    _origin(j), None if axis is None else np.fromstring(axis.attrib["xyz"], sep=" ")))
                stack.append(j.find("child").attrib["link"])

    @staticmethod
    def default(name):
        for s in ("left_", "right_"):
            if name.startswith(s) and name[len(s):-len("_joint")] in LEG_Q:
                return LEG_Q[name[len(s):-len("_joint")]]
        return 0.

    def frames(self, q):
        """pelvis ← 各リンク（4x4）。"""
        out = {"pelvis": np.eye(4)}
        for name, kind, parent, child, origin, axis in self.joints:
            T = out[parent] @ origin
            a = q.get(name, self.default(name))
            if kind in ("revolute", "continuous") and a:
                x, y, z = axis / np.linalg.norm(axis)
                K = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
                R = np.eye(4)
                R[:3, :3] = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * (K @ K)
                T = T @ R
            elif kind == "prismatic" and a:
                T = T.copy()
                T[:3, 3] += T[:3, :3] @ (axis * a)
            out[child] = T
        return out


@lru_cache(maxsize=1)
def body():
    return Body()


def joint_dict(waist=None, left=None, right=None):
    from .g1_kinematics import ARM_NAMES, WAIST_NAMES
    from .right_ik import NAMES as RIGHT_NAMES
    q = {}
    for names, values in ((WAIST_NAMES, waist), (ARM_NAMES, left), (RIGHT_NAMES, right)):
        if values is not None:
            q.update(zip(names, (float(v) for v in values)))
    return q


def group_points(frames, links, T=np.eye(4)):
    pts = link_points()
    out = [(T @ frames[l])[:3, :3] @ pts[l].T for l in links if l in pts]
    off = [(T @ frames[l])[:3, 3] for l in links if l in pts]
    return np.vstack([(p.T + o) for p, o in zip(out, off)]) if out else np.zeros((0, 3))


def box_points(T_pelvis_box, size, step=.01):
    from .clearance import box_surface
    local = box_surface(size, step)
    return local @ T_pelvis_box[:3, :3].T + T_pelvis_box[:3, 3]


@lru_cache(maxsize=1)
def link_trees():
    """リンクごとの (KD 木（リンク座標）, 外接球の中心, 半径)。"""
    out = {}
    for name, P in link_points().items():
        c = P.mean(axis=0)
        out[name] = (cKDTree(P), c, float(np.linalg.norm(P - c, axis=1).max()))
    return out


def nearest(moving, links, frames, limit=np.inf):
    """moving（pelvis 座標の点）と links のリンクの点の距離の最小。limit より遠いリンクは外接球で飛ばす。"""
    if not len(moving):
        return np.inf
    trees = link_trees()
    mc = moving.mean(axis=0)
    mr = float(np.linalg.norm(moving - mc, axis=1).max())
    best = limit
    for name in links:
        if name not in trees:
            continue
        tree, c, r = trees[name]
        T = frames[name]
        if np.linalg.norm(T[:3, :3] @ c + T[:3, 3] - mc) - r - mr > best:
            continue
        local = (moving - T[:3, 3]) @ T[:3, :3]
        d = tree.query(local, distance_upper_bound=best)[0].min()
        best = min(best, float(d))
    return best


def self_margin(q, clearance=.01, held=None, limit=.2):
    """全身の関節角 q（名前の dict）での、自己干渉の余裕の最小と、その組。limit より遠いものは limit とみなす。

    held は持った箱 (side, T_tcp_box, size, tcp_link)。前腕〜手と一緒に動くものとして数える。
    """
    f = body().frames(q)
    worst = (limit - clearance, "")
    for side in ("left", "right"):
        fore = group_points(f, FORE[side])
        if held is not None and held[0] == side:
            _, T_tcp_box, size, tcp = held
            fore = np.vstack([fore, box_points(f[tcp] @ T_tcp_box, size)])
        groups = {"torso": TORSO, "legs": LEGS, other(side): SHOULDER[other(side)] + UPPER[other(side)] + FORE[other(side)]}
        for name, links in groups.items():
            d = nearest(fore, links, f, limit)
            worst = min(worst, (d - clearance, "%sの前腕・手と%s" % (NAMES[side], NAMES[name])))
        d = nearest(group_points(f, UPPER[side]), LEGS, f, limit)
        worst = min(worst, (d - clearance, "%sの上腕と骨盤・脚" % NAMES[side]))
    return worst


def path_self_margin(states, clearance=.01, held=None, step=.02, limit=.06):
    """関節角の dict の列（間を step rad で埋める）の、自己干渉の余裕の最小と組。limit より遠いものは limit とみなす
    （干渉するかどうかを見るだけなので、近いところだけ探す）。"""
    worst = (np.inf, "")
    states = [dict(s) for s in states]
    names = sorted(set().union(*[s.keys() for s in states])) if states else []
    prev = None
    for s in states:
        v = np.array([s.get(n, body().default(n)) for n in names])
        seq = [v] if prev is None else joint_path(prev, v, step)
        for x in seq:
            worst = min(worst, self_margin(dict(zip(names, x)), clearance, held, limit))
        prev = v
    return worst


def voxel(points, step):
    """点を step の格子で間引く（格子ごとに1点）。"""
    if not len(points) or step <= 0:
        return points
    _, i = np.unique(np.floor(points / step).astype(int), axis=0, return_index=True)
    return points[np.sort(i)]


@lru_cache(maxsize=4)
def fore_local(side, anchors, step=.015):
    """side の前腕〜手のメッシュの点を、anchors（腕の鎖のリンク）のどれかの座標で表したもの。

    (anchor の番号 (P,), 点 (P, 3))。鎖の外のリンク（ハンドの部品）は、鎖の最後のリンクに固定とみなす
    （カムなどは 0 の姿勢）。計画の最適化で、腕の鎖の FK だけで前腕〜手の形を作るのに使う。
    """
    pts = link_points()
    f = body().frames({})
    idx, out = [], []
    for link in FORE[side]:
        if link not in pts:
            continue
        a = anchors.index(link) if link in anchors else len(anchors) - 1
        T = np.linalg.inv(f[anchors[a]]) @ f[link]
        local = voxel(pts[link] @ T[:3, :3].T + T[:3, 3], step)
        idx.append(np.full(len(local), a))
        out.append(local)
    return np.concatenate(idx), np.vstack(out)


class BodyObstacle:
    """動かす腕から見た、自分の体（ほかの部分は固定）の点の集まり。座標は計画の座標（T_plan_pelvis で置く）。

    margins(点, 半径) は clearance.Obstacles と同じ形で (余裕, 余裕) を返す。
    """

    def __init__(self, side, q, T_plan_pelvis, clearance):
        f = body().frames(q)
        parts = [group_points(f, TORSO, T_plan_pelvis), group_points(f, LEGS, T_plan_pelvis),
                 group_points(f, SHOULDER[other(side)] + UPPER[other(side)] + FORE[other(side)], T_plan_pelvis)]
        self.points = voxel(np.vstack([p for p in parts if len(p)]), .015)  # 探索を速くするため 1.5 cm に間引く
        self.tree = cKDTree(self.points)
        self.lo, self.hi = self.points.min(0), self.points.max(0)
        self.clearance = clearance

    def distance(self, pts, upper=.04):
        """点ごとの体までの距離から clearance を引いたもの（Scene の OBB の distance と同じ使い方）。

        upper より遠い点は upper とみなす（KD 木の探索を早く打ち切る）。
        """
        pts = np.asarray(pts, float).reshape(-1, 3)
        d = np.full(len(pts), upper)
        near = np.all((pts > self.lo - upper) & (pts < self.hi + upper), axis=1)  # 体の外接箱から遠い点は探さない
        if near.any():
            d[near] = self.tree.query(pts[near], distance_upper_bound=upper)[0]
        return np.minimum(d, upper) - self.clearance

    def margins(self, pts, radii):
        """点ごとの余裕。半径が clearance.BODY_ONLY 以下の点があれば、それだけを半径 BODY_ONLY − 半径 で比べ、
        ほかは無限大（左腕の形は、線分の点が箱・机用、メッシュの点が体用）。"""
        from .clearance import BODY_ONLY
        radii = np.broadcast_to(np.asarray(radii, float), (len(pts),))
        only = radii <= BODY_ONLY
        if not only.any():
            m = self.distance(pts) - radii
            return m, m
        m = np.full(len(pts), np.inf)
        m[only] = self.distance(np.asarray(pts)[only]) - (BODY_ONLY - radii[only])
        return m, m


class WithBody:
    """clearance.Obstacles（箱と机）に自分の体を足す。margins は (箱, 机と体の小さい方)。"""

    def __init__(self, obstacles, body_obstacle):
        self.obstacles, self.body = obstacles, body_obstacle
        self.box, self.table, self.normal = obstacles.box, obstacles.table, obstacles.normal
        self.clearance = obstacles.clearance

    def lowered_top(self, depth):
        return WithBody(self.obstacles.lowered_top(depth), self.body)

    def margins(self, pts, radii):
        b, t = self.obstacles.margins(pts, radii)
        s, _ = self.body.margins(pts, radii)
        return b, np.minimum(t, s)

    def worst(self, pts, radii):
        b, t = self.margins(pts, radii)
        return float(b.min()), float(t.min())
