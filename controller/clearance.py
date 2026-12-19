"""approach の経路で、左腕と吸着ハンドが箱・机に干渉しないかを調べる。

形状は URDF の collision を点の集まりで近似する（IK 座標 = pelvis0）。
- 吸着ハンド（stator の箱 3 つ、stator / rotor の円柱）: 表面を約 1 cm 間隔で点にし、半径 0。
- 前腕〜手首（collision がメッシュのリンク）: 関節原点を結ぶ線分を、半径 WRIST_RADIUS の太さとみなす。
各点について、箱（直方体）からの距離が clearance + 半径 未満、または机の面からの高さが
clearance + 半径 未満なら干渉とする。机の広さは分からないので、箱の底面から面内で desk_extent 以内の
点だけを机と比べる（体の横に下ろした手を「机の下」と数えないため）。
"""
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from .g1_kinematics import URDF

TIP = "left_suction_tcp"
# collision がメッシュのリンクは、関節原点の線分で近似する
SEGMENT_LINKS = ("left_elbow_link", "left_wrist_roll_link", "left_wrist_pitch_link", "left_wrist_yaw_link",
                 "left_suction_stator_link")
WRIST_RADIUS = .04  # 前腕・手首の太さ（半径）
STEP = .01


def _grid(lo, hi, step=STEP):
    n = max(2, int(np.ceil((hi - lo) / step)) + 1)
    return np.linspace(lo, hi, n)


def box_surface(size):
    h = np.asarray(size, float) / 2
    pts = []
    for axis in range(3):
        a, b = [i for i in range(3) if i != axis]
        A, B = np.meshgrid(_grid(-h[a], h[a]), _grid(-h[b], h[b]))
        for s in (-1, 1):
            p = np.zeros((A.size, 3))
            p[:, a], p[:, b], p[:, axis] = A.ravel(), B.ravel(), s * h[axis]
            pts.append(p)
    return np.vstack(pts)


def cylinder_surface(radius, length):
    """軸が z の円柱の表面（側面と両端の円板）。"""
    n = max(8, int(np.ceil(2 * np.pi * radius / STEP)))
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    pts = [np.c_[radius * np.cos(t), radius * np.sin(t), np.full(n, z)] for z in _grid(-length / 2, length / 2)]
    for r in _grid(0, radius)[:-1]:
        for z in (-length / 2, length / 2):
            pts.append(np.c_[r * np.cos(t), r * np.sin(t), np.full(n, z)])
    return np.vstack(pts)


def _origin(el):
    o = el.find("origin")
    attr = {} if o is None else o.attrib
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("xyz", np.fromstring(attr.get("rpy", "0 0 0"), sep=" ")).as_matrix()
    T[:3, 3] = np.fromstring(attr.get("xyz", "0 0 0"), sep=" ")
    return T


class ArmShape:
    """左腕7軸の関節角から、IK 座標（pelvis0、腰 0°）での形状の点を返す。"""

    def __init__(self, urdf=URDF):
        tree = ET.parse(urdf)
        joints = {j.find("child").attrib["link"]: j for j in tree.findall("joint")}
        links = {l.attrib["name"]: l for l in tree.findall("link")}
        chain, link = [], TIP
        while link in joints:
            j = joints[link]
            moving = j.attrib["name"].startswith("left_") and j.attrib["type"] == "revolute"
            axis = np.fromstring(j.find("axis").attrib["xyz"], sep=" ") if moving else None
            chain.append((link, _origin(j), axis))
            link = j.find("parent").attrib["link"]
        self.chain = list(reversed(chain))
        # 点で近似する形状（リンク座標）
        self.points = {}
        for name in ("left_suction_stator_link", "left_suction_rotor_link"):
            pts = []
            for c in links[name].findall("collision"):
                g, T = c.find("geometry")[0], _origin(c)
                if g.tag == "box":
                    local = box_surface(np.fromstring(g.attrib["size"], sep=" "))
                elif g.tag == "cylinder":
                    local = cylinder_surface(float(g.attrib["radius"]), float(g.attrib["length"]))
                else:
                    continue
                pts.append(local @ T[:3, :3].T + T[:3, 3])
            self.points[name] = np.vstack(pts)

    def frames(self, q):
        T, out, angles = np.eye(4), {}, iter(q)
        for link, origin, axis in self.chain:
            T = T @ origin
            if axis is not None:
                R = np.eye(4)
                R[:3, :3] = Rotation.from_rotvec(axis * next(angles)).as_matrix()
                T = T @ R
            out[link] = T
        return out

    def spheres(self, q):
        """(点の列, 半径の列)。"""
        f = self.frames(q)
        pts, radii = [], []
        for name, local in self.points.items():
            T = f[name]
            pts.append(local @ T[:3, :3].T + T[:3, 3])
            radii.append(np.zeros(len(local)))
        ends = [f[name][:3, 3] for name in SEGMENT_LINKS]
        for a, b in zip(ends[:-1], ends[1:]):
            n = max(2, int(np.ceil(np.linalg.norm(b - a) / STEP)) + 1)
            pts.append(a + np.linspace(0, 1, n)[:, None] * (b - a))
            radii.append(np.full(n, WRIST_RADIUS))
        return np.vstack(pts), np.concatenate(radii)


class Obstacles:
    """箱（直方体）と、箱の底面を通る机の平面。すべて IK 座標。"""

    def __init__(self, box_T, box_size, clearance_m, desk_extent_m=.15):
        self.T = np.asarray(box_T, float)
        self.half = np.asarray(box_size, float) / 2
        self.clearance, self.desk_extent = clearance_m, desk_extent_m
        self.normal = self.T[:3, 2]
        self.desk_point = self.T[:3, 3] - self.normal * self.half[2]

    def lowered_top(self, depth):
        """上面を depth だけ下げた箱（接触する区間で、パッドが上面に触れるのを干渉と数えないため）。"""
        T = self.T.copy()
        T[:3, 3] -= self.normal * depth / 2
        o = Obstacles(T, 2 * self.half - [0, 0, depth], self.clearance, self.desk_extent)
        o.desk_point = self.desk_point
        return o

    def worst(self, pts, radii):
        """(箱までの余裕の最小, 机までの余裕の最小)。負なら干渉。"""
        local = (pts - self.T[:3, 3]) @ self.T[:3, :3]
        d = np.abs(local) - self.half
        outside = np.linalg.norm(np.maximum(d, 0), axis=1)
        inside = np.minimum(np.max(d, axis=1), 0)
        box = outside + inside - radii - self.clearance
        near = np.linalg.norm(np.maximum(np.abs(local[:, :2]) - self.half[:2], 0), axis=1) <= self.desk_extent
        desk = (pts[near] - self.desk_point) @ self.normal - radii[near] - self.clearance
        return float(box.min()), float(desk.min()) if len(desk) else np.inf


def joint_path(q0, q1, max_step=.05):
    """関節空間の直線を、どの関節も max_step 以下の刻みに分ける（q0 は含まない）。"""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    n = max(1, int(np.ceil(np.max(np.abs(q1 - q0)) / max_step)))
    return [q0 + (q1 - q0) * i / n for i in range(1, n + 1)]


def path_clearance(shape, obstacles, path):
    """経路の各姿勢で、箱と机までの余裕の最小 [m]（負なら干渉）。"""
    worst = np.inf
    for q in path:
        worst = min(worst, *obstacles.worst(*shape.spheres(q)))
    return worst
