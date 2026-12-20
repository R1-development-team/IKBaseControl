"""approach の経路で、左腕と吸着ハンドが箱・机に干渉しないかを調べる。

形状は URDF の collision を点の集まりで近似する（IK 座標 = pelvis0）。
- 吸着ハンド（stator の箱 3 つ、stator / rotor の円柱）: 表面を step 間隔で点にし、半径 0。
- 前腕〜手首（collision がメッシュのリンク）: 関節原点を結ぶ線分を、半径 WRIST_RADIUS の太さとみなす。
- 自分の体と比べる点: 前腕〜手の visual のメッシュの表面の点（controller/self_collision.py の fore_local）。
  半径を BODY_ONLY（負）にして並べ、箱・机とは比べない（線分の太さは、胸や脚の近くで大きすぎるため）。

障害物は直方体（OBB）の集まりで表す。符号付き距離が連続なので、経路の最適化（path_opt.py）にそのまま使える。
- 箱: 検出した直方体。
- 机: 机の面を上面とする厚い板。面内の広さは、机の AprilTag の中心と箱の底面の外接長方形を
  table_margin だけ広げたもの。タグがなければ、箱の底面から desk_extent だけ広げた範囲
  （体の横に下ろした手を「机の下」と数えないため、机の広さは見えている範囲に限る）。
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
BODY_ONLY = -1.  # 半径がこれ以下の点は自分の体とだけ比べる（メッシュの点。体との半径は BODY_ONLY − 半径）
STEP = .01
TABLE_DEPTH = .60  # 机の板の厚み（机の面から下へ）。下の空間には手を入れない


def _grid(lo, hi, step):
    n = max(2, int(np.ceil((hi - lo) / step)) + 1)
    return np.linspace(lo, hi, n)


def box_surface(size, step=STEP):
    h = np.asarray(size, float) / 2
    pts = []
    for axis in range(3):
        a, b = [i for i in range(3) if i != axis]
        A, B = np.meshgrid(_grid(-h[a], h[a], step), _grid(-h[b], h[b], step))
        for s in (-1, 1):
            p = np.zeros((A.size, 3))
            p[:, a], p[:, b], p[:, axis] = A.ravel(), B.ravel(), s * h[axis]
            pts.append(p)
    return np.unique(np.vstack(pts).round(6), axis=0)


def cylinder_surface(radius, length, step=STEP):
    """軸が z の円柱の表面（側面と両端の円板）。"""
    n = max(8, int(np.ceil(2 * np.pi * radius / step)))
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    pts = [np.c_[radius * np.cos(t), radius * np.sin(t), np.full(n, z)] for z in _grid(-length / 2, length / 2, step)]
    for r in _grid(0, radius, step)[:-1]:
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
    """左腕7軸の関節角から、IK 座標（pelvis0、腰 0°）での形状の点を返す。

    step を粗くする（例 0.03）と点が減り、経路の最適化で速く評価できる。そのときは点の間の隙間を
    半径 step/√2 で埋める（粗い形状は細かい形状より必ず太い）。
    """

    def __init__(self, urdf=URDF, step=STEP):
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
        self.step = step
        self.pad = 0. if step <= STEP else step / np.sqrt(2)
        self.points = {}
        for name in ("left_suction_stator_link", "left_suction_rotor_link"):
            pts = []
            for c in links[name].findall("collision"):
                g, T = c.find("geometry")[0], _origin(c)
                if g.tag == "box":
                    local = box_surface(np.fromstring(g.attrib["size"], sep=" "), step)
                elif g.tag == "cylinder":
                    local = cylinder_surface(float(g.attrib["radius"]), float(g.attrib["length"]), step)
                else:
                    continue
                pts.append(local @ T[:3, :3].T + T[:3, 3])
            self.points[name] = np.vstack(pts)

    def frames(self, q):
        """各リンクの IK 座標の姿勢（4x4）。回転はロドリゲスの式で直接作る（scipy の Rotation より速い）。"""
        T, out, angles = np.eye(4), {}, iter(q)
        for link, origin, axis in self.chain:
            T = T @ origin
            if axis is not None:
                a = next(angles)
                x, y, z = axis
                K = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
                R = np.eye(4)
                R[:3, :3] = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * (K @ K)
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
            radii.append(np.full(len(local), self.pad))
        ends = [f[name][:3, 3] for name in SEGMENT_LINKS]
        for a, b in zip(ends[:-1], ends[1:]):
            n = max(2, int(np.ceil(np.linalg.norm(b - a) / self.step)) + 1)
            pts.append(a + np.linspace(0, 1, n)[:, None] * (b - a))
            radii.append(np.full(n, WRIST_RADIUS + (self.pad if n > 2 else 0.)))
        idx, local = self.mesh()
        for k, name in enumerate(SEGMENT_LINKS):
            T, sel = f[name], idx == k
            pts.append(local[sel] @ T[:3, :3].T + T[:3, 3])
        radii.append(np.full(len(local), BODY_ONLY - self.mesh_pad))
        return np.vstack(pts), np.concatenate(radii)

    def mesh(self):
        """前腕〜手のメッシュの点（SEGMENT_LINKS のどれの座標か, 点）。細かい形状は 2 cm、粗い形状は 5 cm 間隔で、
        粗い形状は点の間の隙間を半径 mesh_pad で埋める（細かい形状より必ず太く）。"""
        if not hasattr(self, "_mesh"):
            from .self_collision import fore_local
            step = .02 if self.step <= STEP else .05
            self.mesh_pad = 0. if self.step <= STEP else step / np.sqrt(2)
            idx, local = fore_local("left", SEGMENT_LINKS, step)
            order = np.argsort(idx, kind="stable")
            self._mesh = (idx[order], local[order])
        return self._mesh


    def batch(self, Q):
        """多数の姿勢 Q (N, 7) をまとめて評価する。(点 (N, P, 3), 半径 (P,))。点の並びは spheres と同じ。"""
        Q = np.atleast_2d(np.asarray(Q, float))
        N = len(Q)
        T = np.tile(np.eye(4), (N, 1, 1))
        frames, j = {}, 0
        for link, origin, axis in self.chain:
            T = T @ origin
            if axis is not None:
                a = Q[:, j]
                j += 1
                x, y, z = axis
                K = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
                R = np.tile(np.eye(4), (N, 1, 1))
                R[:, :3, :3] = (np.eye(3) + np.sin(a)[:, None, None] * K
                                + (1 - np.cos(a))[:, None, None] * (K @ K))
                T = T @ R
            frames[link] = T
        pts, radii = [], []
        for name, local in self.points.items():
            F = frames[name]
            pts.append(np.matmul(local, F[:, :3, :3].transpose(0, 2, 1)) + F[:, None, :3, 3])
            radii.append(np.full(len(local), self.pad))
        if not hasattr(self, "_seg_n"):
            f0 = self.frames(np.zeros(len(Q[0])))
            ends = [f0[name][:3, 3] for name in SEGMENT_LINKS]
            self._seg_n = [max(2, int(np.ceil(np.linalg.norm(b - a) / self.step)) + 1)
                           for a, b in zip(ends[:-1], ends[1:])]
        ends = [frames[name][:, :3, 3] for name in SEGMENT_LINKS]
        for a, b, n in zip(ends[:-1], ends[1:], self._seg_n):
            u = np.linspace(0, 1, n)
            pts.append(a[:, None, :] + u[None, :, None] * (b - a)[:, None, :])
            radii.append(np.full(n, WRIST_RADIUS + (self.pad if n > 2 else 0.)))
        idx, local = self.mesh()
        for k, name in enumerate(SEGMENT_LINKS):
            F, sel = frames[name], idx == k
            pts.append(np.matmul(local[sel], F[:, :3, :3].transpose(0, 2, 1)) + F[:, None, :3, 3])
        radii.append(np.full(len(local), BODY_ONLY - self.mesh_pad))
        return np.concatenate(pts, axis=1), np.concatenate(radii)


class OBB:
    def __init__(self, T, size):
        self.T, self.half = np.asarray(T, float), np.asarray(size, float) / 2

    def distance(self, pts):
        """符号付き距離（中なら負）。"""
        local = (pts - self.T[:3, 3]) @ self.T[:3, :3]
        d = np.abs(local) - self.half
        return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(np.max(d, axis=1), 0)


def table_obb(box_T, box_size, tags=(), table_margin_m=.05, desk_extent_m=.08):
    """机を、机の面（箱の底面）を上面とする厚さ TABLE_DEPTH の板にする。軸は箱の軸にそろえる。"""
    T = np.asarray(box_T, float)
    R, n = T[:3, :3], T[:3, 2]
    bottom = T[:3, 3] - n * box_size[2] / 2
    hx, hy = box_size[0] / 2, box_size[1] / 2
    uv = [np.array([sx * hx, sy * hy]) for sx in (-1, 1) for sy in (-1, 1)]
    if len(tags):
        uv += [((np.asarray(p) - bottom) @ R)[:2] for p in tags]
        margin = table_margin_m
    else:
        margin = desk_extent_m
    uv = np.array(uv)
    lo, hi = uv.min(axis=0) - margin, uv.max(axis=0) + margin
    center = np.r_[(lo + hi) / 2, -TABLE_DEPTH / 2]
    Tt = np.eye(4)
    Tt[:3, :3], Tt[:3, 3] = R, bottom + R @ center
    return OBB(Tt, np.r_[hi - lo, TABLE_DEPTH])


class Obstacles:
    """箱と机（どちらも OBB、IK 座標）。clearance はこれより近づくと干渉とする距離。"""

    def __init__(self, box_T, box_size, clearance_m, desk_extent_m=.08, tags=(), table_margin_m=.05, table=None):
        self.box = OBB(box_T, box_size)
        self.table = table or table_obb(box_T, box_size, tags, table_margin_m, desk_extent_m)
        self.clearance = clearance_m
        self.normal = self.box.T[:3, 2]

    def lowered_top(self, depth):
        """上面を depth だけ下げた箱（接触する区間で、パッドが上面に触れるのを干渉と数えないため）。"""
        T = self.box.T.copy()
        T[:3, 3] -= self.normal * depth / 2
        size = 2 * self.box.half - [0, 0, depth]
        return Obstacles(T, size, self.clearance, table=self.table)

    def margins(self, pts, radii):
        """各点の (箱までの余裕, 机までの余裕)。負なら干渉。自分の体とだけ比べる点（BODY_ONLY）は無限大。"""
        radii = np.asarray(radii, float)
        use = radii > BODY_ONLY
        if use.all():
            return (self.box.distance(pts) - radii - self.clearance,
                    self.table.distance(pts) - radii - self.clearance)
        b, t = np.full(len(pts), np.inf), np.full(len(pts), np.inf)
        p, r = pts[use], radii[use]
        b[use] = self.box.distance(p) - r - self.clearance
        t[use] = self.table.distance(p) - r - self.clearance
        return b, t

    def worst(self, pts, radii):
        """(箱までの余裕の最小, 机までの余裕の最小)。"""
        b, t = self.margins(pts, radii)
        return float(b.min()), float(t.min())


def joint_path(q0, q1, max_step=.05):
    """関節空間の直線を、どの関節も max_step 以下の刻みに分ける（q0 は含まない）。"""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    n = max(1, int(np.ceil(np.max(np.abs(q1 - q0)) / max_step)))
    return [q0 + (q1 - q0) * i / n for i in range(1, n + 1)]


def path_clearance(shape, obstacles, path, chunk=64):
    """経路の各姿勢で、箱と机までの余裕の最小 [m]（負なら干渉）。"""
    path = list(path)
    if not path:
        return np.inf
    worst = np.inf
    for i in range(0, len(path), chunk):
        P, r = shape.batch(path[i:i + chunk])
        b, t = obstacles.margins(P.reshape(-1, 3), np.tile(r, len(P)))
        worst = min(worst, float(b.min()), float(t.min()))
    return worst


def penalties(shape, obstacles, Q, safe):
    """姿勢ごとの sqrt(Σ_点 max(0, safe - 余裕)²)。経路の最適化の障害物の項。"""
    P, r = shape.batch(Q)
    n, m = P.shape[:2]
    b, t = obstacles.margins(P.reshape(-1, 3), np.tile(r, n))
    h = np.maximum(0., safe - np.minimum(b, t)).reshape(n, m)
    return np.sqrt(np.sum(h * h, axis=1))
