"""右腕の IK。torso_link → right_ejector_tcp の鎖で、荷札ハンドの作業点 H の位置・傾き・長辺の向きを解く。

IKBaseControl 623ac07 controller/top_ik.py の最小二乗の IK を、右腕の鎖に一般化した。
- H = TCP · T_tcp_H（保持した荷札の裏面中央。+x 幅 60 mm、+y 長さ 90 mm、+z 印刷面側、押し付けは −z）
- 残差: H の位置、H の z 軸と目標の z 軸（水平なら UP）、H の y 軸と目標の y 軸（長辺の向き）
- 荷札ハンドのカムと押し板は 0（HOME の位置）で固定とみなす
- 初期値: 前の点の解。なければ、可動範囲を一様に引いた姿勢のうち、H が目標に近く水平に近いものから試す
"""
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

URDF = Path(__file__).resolve().parents[1] / "assets/g1/G1_EDU_29DOF_NIDEC_V2_Ejector_B.urdf"
BASE, TIP = "torso_link", "right_ejector_tcp"
NAMES = ("right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
         "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint")
# 前腕〜手首を線分で近似するときの関節原点（clearance に使う）
SEGMENT_LINKS = ("right_elbow_link", "right_wrist_roll_link", "right_wrist_pitch_link", "right_wrist_yaw_link")


def pose(R, p):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


def T_tcp_H_default(thickness_m, plate_gap_m=.000745):
    """CAD で決めるまでの仮の T_tcp_H（tasks 2.2）。

    TCP の +x は前腕の方向で、荷札の長辺（H の +y）がそろう。爪は TCP の ±y にあり、荷札の幅（H の +x）の方向。
    H の +y は TCP の +x（前腕の方向）、H の +z は TCP の +z（印刷面が上、押し付けは −z）なので、H の +x は TCP の −y。
    z まわり −90° の回転と、z の −(すき間 + 厚さ)。
    """
    R = np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]])  # 列が H の x, y, z を TCP で表したもの
    return pose(R, [0., 0., -(plate_gap_m + thickness_m)])


class RightChain:
    """torso_link から見た右腕の FK。"""

    def __init__(self, urdf=URDF, base=BASE, tip=TIP):
        tree = ElementTree.parse(str(urdf))
        joints = {j.find("child").get("link"): j for j in tree.findall("joint")}
        chain, link = [], tip
        while link != base:
            if link not in joints:
                raise ValueError("%s が %s につながらない" % (tip, base))
            j = joints[link]
            o = j.find("origin")
            attr = {} if o is None else o.attrib
            xyz = np.fromstring(attr.get("xyz", "0 0 0"), sep=" ")
            rot = Rotation.from_euler("xyz", np.fromstring(attr.get("rpy", "0 0 0"), sep=" ")).as_matrix()
            name = j.get("name")
            axis = np.fromstring(j.find("axis").get("xyz"), sep=" ") if name in NAMES else None
            limit = j.find("limit")
            bounds = (float(limit.get("lower")), float(limit.get("upper"))) if axis is not None else None
            chain.append((xyz, rot, axis, name, bounds, j.find("child").get("link")))
            link = j.find("parent").get("link")
        self.chain = chain[::-1]
        names = tuple(c[3] for c in self.chain if c[2] is not None)
        if names != NAMES:
            raise ValueError("想定と違う右腕の鎖: %s" % (names,))
        self.bounds = np.array([c[4] for c in self.chain if c[2] is not None]).T

    def transform(self, q, links=()):
        """TCP の (p, R)。links を渡すと、その子リンクの原点の位置も返す。"""
        p, R = np.zeros(3), np.eye(3)
        angles, origins = iter(q), {}
        for xyz, rot, axis, _, _, child in self.chain:
            p = p + R @ xyz
            R = R @ rot
            if axis is not None:
                R = R @ Rotation.from_rotvec(axis * next(angles)).as_matrix()
            if child in links:
                origins[child] = p
        if links:
            return p, R, [origins[l] for l in links]
        return p, R

    def batch(self, Q, links=()):
        """Q (n, 7) の TCP の位置 (n, 3) と回転 (n, 3, 3)。links を渡すと、そのリンクの位置 (n, L, 3) と
        回転 (n, L, 3, 3) も返す。"""
        Q = np.asarray(Q, float)
        n = len(Q)
        p, R = np.zeros((n, 3)), np.tile(np.eye(3), (n, 1, 1))
        k, frames = 0, {}
        for xyz, rot, axis, _, _, child in self.chain:
            p = p + R @ xyz
            R = R @ rot
            if axis is not None:
                R = R @ Rotation.from_rotvec(axis[None] * Q[:, k:k + 1]).as_matrix()
                k += 1
            if child in links:
                frames[child] = (p, R)
        if links:
            return p, R, np.stack([frames[l][0] for l in links], 1), np.stack([frames[l][1] for l in links], 1)
        return p, R


@dataclass(frozen=True)
class Limits:
    max_residual_m: float = .005
    max_tilt_deg: float = 5.  # 押し当ての許容角度（config/labeling.yaml の ik.max_tilt_deg）
    max_yaw_deg: float = 5.

    @classmethod
    def from_cfg(cls, ik):
        return cls(float(ik["max_residual_m"]), float(ik["max_tilt_deg"]), float(ik["max_yaw_deg"]))


@dataclass(frozen=True)
class Solution:
    q: np.ndarray
    residual_m: float
    tilt_deg: float
    yaw_deg: float
    margin_rad: float  # 関節の可動範囲までの余裕の最小
    ok: bool
    reason: str


class RightIK:
    SEEDS = 40000

    def __init__(self, T_tcp_H, limits=Limits(), urdf=URDF):
        self.arm = RightChain(urdf)
        self.T_tcp_H = np.asarray(T_tcp_H, float)
        self.limits = limits
        self._seeds = None

    @property
    def bounds(self):
        return self.arm.bounds

    def H(self, q):
        p, R = self.arm.transform(q)
        return pose(R, p) @ self.T_tcp_H

    def _seed_table(self):
        if self._seeds is None:
            rng = np.random.default_rng(0)
            lo, hi = self.arm.bounds
            Q = rng.uniform(lo, hi, (self.SEEDS, 7))
            p, R = self.arm.batch(Q)
            RH = R @ self.T_tcp_H[:3, :3]
            self._seeds = (Q, p + R @ self.T_tcp_H[:3, 3], RH)
        return self._seeds

    def seeds(self, T_target, count=6, prefer=None):
        """H が目標に近く、向きも近い一様サンプルを count 個。prefer（関節角）を渡すと、それに近いことも
        加えた順のものを count 個足す。"""
        Q, P, RH = self._seed_table()
        T = np.asarray(T_target, float)
        cost = (np.linalg.norm(P - T[:3, 3], axis=1)
                + .1 * np.linalg.norm(RH[:, :, 2] - T[:3, 2], axis=1)
                + .05 * np.linalg.norm(RH[:, :, 1] - T[:3, 1], axis=1))
        out = Q[np.argsort(cost)[:count]]
        if prefer is not None:
            near = cost + .03 * np.linalg.norm(Q - np.asarray(prefer, float), axis=1)
            out = np.vstack([Q[np.argsort(near)[:count]], out])
        return out

    def evaluate(self, q, T_target):
        H = self.H(q)
        T = np.asarray(T_target, float)
        residual = float(np.linalg.norm(H[:3, 3] - T[:3, 3]))
        tilt = float(np.degrees(np.arccos(np.clip(H[:3, 2] @ T[:3, 2], -1., 1.))))
        y = H[:3, 1] - (H[:3, 1] @ T[:3, 2]) * T[:3, 2]  # 目標の z に垂直な面へ射影した長辺
        yaw = float(np.degrees(np.arctan2(np.cross(T[:3, 1], y) @ T[:3, 2], T[:3, 1] @ y)))
        lo, hi = self.arm.bounds
        margin = float(np.min(np.minimum(q - lo, hi - q)))
        L = self.limits
        reasons = []
        if residual > L.max_residual_m:
            reasons.append("位置 %.1f mm" % (1000 * residual))
        if tilt > L.max_tilt_deg:
            reasons.append("傾き %.1f°" % tilt)
        if abs(yaw) > L.max_yaw_deg:
            reasons.append("長辺の向き %.1f°" % yaw)
        return Solution(np.asarray(q, float), residual, tilt, yaw, margin, not reasons,
                        "ok" if not reasons else "、".join(reasons))

    def _fit(self, T, initial):
        goal, z, y = T[:3, 3], T[:3, 2], T[:3, 1]

        def residual(q):
            H = self.H(q)
            return np.r_[H[:3, 3] - goal, .2 * (H[:3, 2] - z), .05 * (H[:3, 1] - y), .002 * (q - initial)]
        lo, hi = self.arm.bounds
        x0 = np.clip(initial, lo + 1e-6, hi - 1e-6)
        return least_squares(residual, x0, bounds=(lo, hi), gtol=1e-10, max_nfev=200).x

    def solve(self, T_target, initial=None, accept=None, prefer=None):
        """解けた中でもっとも残差の小さいもの。initial があればそれだけから解く（解の枝をつなぐ）。

        accept(q) は姿勢の余裕 [m]（自分の体など）。負なら、その解は通さない（初期値を増やして探す）。
        prefer（関節角）を渡すと、通った解のうち prefer にもっとも近いものを選ぶ（いまの姿勢から大きく
        組み替えずに済む解。組み替えると、途中で腕が机や山を通りやすい）。
        """
        T = np.asarray(T_target, float)
        count = 6 if accept is None and prefer is None else 24
        starts = [np.asarray(initial, float)] if initial is not None else list(self.seeds(T, count, prefer))
        best = None
        for q0 in starts:
            sol = self.evaluate(self._fit(T, q0), T)
            if sol.ok and accept is not None:
                m = float(accept(sol.q))
                if m < 0:
                    sol = Solution(sol.q, sol.residual_m, sol.tilt_deg, sol.yaw_deg, sol.margin_rad, False,
                                   "自分の体と干渉（余裕 %.1f mm）" % (1000 * m))
            if sol.ok and prefer is not None:
                key = (False, float(np.linalg.norm(sol.q - np.asarray(prefer, float))))
            else:
                key = (not sol.ok, sol.residual_m + .001 * sol.tilt_deg)
            if best is None or key < best[0]:
                best = (key, sol)
            if sol.ok and initial is None and prefer is None and sol.margin_rad > .05:
                break
        return best[1]

    def line(self, q0, T_from, T_to, step_m=.002, accept=None):
        """T_from から T_to へ、H を直線で step_m ごとに解いた関節の列（q0 は T_from の解）。

        1点でも判定に通らなければ、その Solution を2つめに返す。
        """
        a, b = np.asarray(T_from, float), np.asarray(T_to, float)
        n = max(1, int(np.ceil(np.linalg.norm(b[:3, 3] - a[:3, 3]) / step_m)))
        path, q = [], np.asarray(q0, float)
        for i in range(1, n + 1):
            T = a.copy()
            T[:3, 3] = a[:3, 3] + (b[:3, 3] - a[:3, 3]) * i / n
            sol = self.solve(T, q, accept)
            if not sol.ok:
                return path, sol
            q = sol.q
            path.append(q)
        return path, None


def level_target(center, up, long_dir):
    """原点 center、+z を up、+y を long_dir（up に垂直な面へ射影）にした目標。"""
    z = np.asarray(up, float) / np.linalg.norm(up)
    y = np.asarray(long_dir, float) - (np.asarray(long_dir, float) @ z) * z
    y /= np.linalg.norm(y)
    return pose(np.column_stack((np.cross(y, z), y, z)), center)
