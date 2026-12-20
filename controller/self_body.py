"""自己干渉: 動かす左腕（肘から先と吸着ハンド）と、ロボットのほかの部分（体）との距離。

体は、URDF の collision のうち、左腕の肘から先・吸着ハンド・左肩（胴体につながっていて、肘から先とは
関節の可動範囲の中で当たらない）を除いたすべてのリンク:
pelvis、脚、腰、torso、頭、ロゴ、右腕（右手の Ejector を含む）。
各リンクの collision（メッシュは assets/g1/meshes、box_picking_R1 06533d9 からコピー）の表面を
約 1 cm 間隔の点にし、腰の角度・右腕・脚の関節角で FK して、IK 座標（pelvis0 = 腰 0° の pelvis）に置く。
左腕の点（clearance.ArmShape）から体の点までの距離を KD 木で求める。

下ろした腕（開始姿勢）は、吸着ハンドが太もも（left_hip_pitch_link）の横 1 cm ほどにあり、クリアランスを
入れると余裕が負になる。そのため、開始姿勢の余裕が負なら、その分だけクリアランスを緩める（relax_to）。
経路は開始姿勢より体に近づかない、という条件になる。

腰を曲げると pelvis と脚は torso に対して動くので、実際の腰の角度で FK し、torso を基準に IK 座標へ直す
（IK 座標では torso は腰の角度によらず固定）。
"""
from functools import lru_cache
import xml.etree.ElementTree as ET

import numpy as np
from scipy.ndimage import map_coordinates
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .clearance import _origin, box_surface, cylinder_surface
from .g1_kinematics import URDF

STEP = .01  # 体の点の間隔 [m]
PAD = STEP / np.sqrt(2)  # 点の間の隙間の分、体を太く見る
FAR = .12  # これより遠い点は余裕を無限とする（KD 木の探索を打ち切って速くする）。
# 最適化で見る余裕（safe 15 mm）+ 粗い腕の半径（約 7 cm）+ PAD + クリアランスより大きくとる
# 経路の最適化（粗い形状）では、体までの距離を格子の値の三線形補間で求める（KD 木より一桁速い）。
# 距離は 1-リプシッツなので、補間の誤差は格子の対角の半分以下。その分だけ体を太く見る。
NEAR = .08  # 細かい形状の確認では、干渉の判定（腕の半径 4 cm + PAD + クリアランス）に足りる距離まで探す
GRID = .015
GRID_LO, GRID_HI = np.array([-.65, -.5, -.35]), np.array([.65, .8, .95])  # 左腕が届く範囲（IK 座標）
COARSE_PAD = PAD + GRID * np.sqrt(3) / 2
# 体に含めないリンク（動かす左腕と、それにつながる左肩）
EXCLUDE_PREFIX = ("left_shoulder_", "left_elbow", "left_wrist_", "left_suction_")


def stl_triangles(path):
    data = path.read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:400]:  # ASCII STL
        v = [list(map(float, l.split()[1:4])) for l in data.decode(errors="ignore").splitlines()
             if l.strip().startswith("vertex")]
        return np.asarray(v, float).reshape(-1, 3, 3)
    n = int(np.frombuffer(data, "<u4", 1, 80)[0])
    tri = np.frombuffer(data, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), n, 84)
    return tri["v"].astype(float)


def sample_surface(tri, step=STEP, seed=0):
    """三角形の表面を、面積に比例した数の点で埋め、step の格子で間引く。"""
    rng = np.random.default_rng(seed)
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    area = .5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = np.ceil(area / (step * step) * 2).astype(int) + 1
    idx = np.repeat(np.arange(len(tri)), n)
    u, v = rng.random(len(idx)), rng.random(len(idx))
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    pts = a[idx] + u[:, None] * (b - a)[idx] + v[:, None] * (c - a)[idx]
    pts = np.vstack([pts, tri.reshape(-1, 3)])
    key = np.floor(pts / step).astype(np.int64)
    _, keep = np.unique(key, axis=0, return_index=True)
    return pts[np.sort(keep)]


class RobotModel:
    """URDF の木全体の FK と、体の点（リンク座標）。"""

    def __init__(self, urdf=URDF, step=STEP):
        tree = ET.parse(urdf)
        self.joints = {}
        for j in tree.findall("joint"):
            axis = j.find("axis")
            self.joints[j.find("child").attrib["link"]] = dict(
                name=j.attrib["name"], parent=j.find("parent").attrib["link"], T=_origin(j),
                axis=np.fromstring(axis.attrib["xyz"], sep=" ") if axis is not None else None,
                moving=j.attrib["type"] in ("revolute", "continuous"))
        self.root = next(l.attrib["name"] for l in tree.findall("link") if l.attrib["name"] not in self.joints)
        self.local = {}
        base = urdf.parent
        for link in tree.findall("link"):
            name = link.attrib["name"]
            if name.startswith(EXCLUDE_PREFIX):
                continue
            pts = []
            for c in link.findall("collision"):
                g, T = c.find("geometry")[0], _origin(c)
                if g.tag == "mesh":
                    scale = np.fromstring(g.attrib.get("scale", "1 1 1"), sep=" ")
                    local = sample_surface(stl_triangles(base / g.attrib["filename"]) * scale, step)
                elif g.tag == "box":
                    local = box_surface(np.fromstring(g.attrib["size"], sep=" "), step)
                elif g.tag == "cylinder":
                    local = cylinder_surface(float(g.attrib["radius"]), float(g.attrib["length"]), step)
                elif g.tag == "sphere":
                    r = float(g.attrib["radius"])
                    d = np.random.default_rng(0).normal(size=(max(20, int(4 * np.pi * r * r / step ** 2) * 2), 3))
                    local = r * d / np.linalg.norm(d, axis=1, keepdims=True)
                else:
                    continue
                pts.append(local @ T[:3, :3].T + T[:3, 3])
            if pts:
                self.local[name] = np.vstack(pts)

    def link_pose(self, link, q, cache):
        if link in cache:
            return cache[link]
        if link == self.root:
            T = np.eye(4)
        else:
            j = self.joints[link]
            T = self.link_pose(j["parent"], q, cache) @ j["T"]
            if j["moving"] and j["axis"] is not None:
                R = np.eye(4)
                R[:3, :3] = Rotation.from_rotvec(j["axis"] * q.get(j["name"], 0.)).as_matrix()
                T = T @ R
        cache[link] = T
        return T


@lru_cache(maxsize=1)
def robot_model():
    return RobotModel()


class SelfBody:
    """体の点（IK 座標）。joints は関節名 → 角度（腰3軸、右腕、脚。左腕は使わない）。"""

    def __init__(self, joints, clearance_m=.01, model=None):
        model = model or robot_model()
        q = dict(joints)
        cache = {}
        T_pelvis_torso = model.link_pose("torso_link", q, cache)
        zero = {k: v for k, v in q.items() if not k.startswith("waist_")}
        T_pelvis0_torso = model.link_pose("torso_link", zero, {})
        to_ik = T_pelvis0_torso @ np.linalg.inv(T_pelvis_torso)  # pelvis（いまの腰）→ IK 座標
        pts = []
        for name, local in model.local.items():
            T = to_ik @ model.link_pose(name, q, cache)
            pts.append(local @ T[:3, :3].T + T[:3, 3])
        self.points = np.vstack(pts)
        self.tree = cKDTree(self.points)
        self._grid = None
        self.clearance = clearance_m
        self.slack = {False: 0., True: 0.}  # 細かい体 / 粗い体のクリアランスを緩める量

    def margins(self, pts, radii, coarse=False):
        """各点の、体までの余裕 [m]（負なら干渉）。coarse なら粗い体（速いが太い）で見る。"""
        if coarse:
            return self.grid_distance(pts) - radii - COARSE_PAD - self.clearance + self.slack[True]
        d, _ = self.tree.query(pts, k=1, distance_upper_bound=NEAR)
        return d - radii - PAD - self.clearance + self.slack[False]  # 遠い点は d = inf

    def grid_distance(self, pts):
        """体の点までの距離の、格子からの三線形補間（FAR で頭打ち。格子の外は inf）。"""
        if self._grid is None:
            axes = [np.arange(lo, hi + GRID, GRID) for lo, hi in zip(GRID_LO, GRID_HI)]
            X = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1)
            d, _ = self.tree.query(X.reshape(-1, 3), k=1, distance_upper_bound=FAR)
            self._grid = np.minimum(d, FAR).reshape(X.shape[:3])
        g = self._grid
        u = (pts - GRID_LO) / GRID
        inside = np.all((u >= 0) & (u <= np.array(g.shape) - 1), axis=1)
        d = map_coordinates(g, u.T, order=1, mode="nearest")
        return np.where(inside, d, np.inf)

    def relax_to(self, pts, radii, coarse=False):
        """開始姿勢の腕の点 pts の余裕が負なら、それが 0 になるだけ緩める。返すのは緩めた量 [m]。"""
        self.slack[coarse] = 0.
        self.slack[coarse] = max(0., -float(self.margins(pts, radii, coarse).min()))
        return self.slack[coarse]


def body_joints(waist, right_arm=None, legs=None):
    """SelfBody に渡す関節角の dict。right_arm / legs を省くと g1_home.json の立ち姿勢。"""
    import json
    from .g1_kinematics import WAIST_NAMES
    home = json.loads((URDF.parent / "g1_home.json").read_text())["joint_positions_rad"]
    q = {k: v for k, v in home.items() if not k.startswith("left_")}
    q.update(dict(zip(WAIST_NAMES, waist)))
    if right_arm is not None:
        q.update(dict(zip(RIGHT_ARM_NAMES, right_arm)))
    if legs is not None:
        q.update(legs)
    return q


RIGHT_ARM_NAMES = ("right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
                   "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint")


def path_margin(body, path, shape=None, step=.05):
    """経路（左腕7軸の関節角の列）を step の刻みで埋めて通る間の、体までの余裕の最小 [m]（負なら干渉）。"""
    from .clearance import ArmShape
    from .path_opt import densify
    shape = shape or ArmShape()
    path = densify([np.asarray(q, float) for q in path], step)
    P, r = shape.batch(path)
    return float(body.margins(P.reshape(-1, 3), np.tile(r, len(P))).min())
