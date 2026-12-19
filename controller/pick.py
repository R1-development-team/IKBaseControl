"""approach: 箱の上面へ、吸着パッドを下に向けて IK で近づける。

IK は torso 座標で考える。box_picking_R1 の TopIK は腰 0° の pelvis（pelvis0）が基準なので、
torso 座標の目標に固定の変換 pelvis0 ← torso を掛けて渡す。腰の角度は IK に入らない。
"""
from dataclasses import dataclass, field
from typing import List

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .g1_kinematics import URDF, TorsoFrames, inverse
from .top_ik import G1_AZIMUTH, TopIK

# box_picking_R1 は箱が pelvis の軸にそろっている前提で G1_AZIMUTH（-80.43°）を使っていた。
# 箱の辺からの角度（-80.43° を 90° で割った余り）だけを引き継ぎ、箱の向きに合わせる。
EDGE_OFFSET = np.radians(np.degrees(G1_AZIMUTH) % 90.)


def rotate(v, axis, angle):
    return Rotation.from_rotvec(axis / np.linalg.norm(axis) * angle).apply(v)


class TorsoTopIK(TopIK):
    """TopIK の残差の式（下向き、パッドの方位、初期値への正則化）を、任意の下向きと方位で解く。"""

    def __init__(self, down, side, max_residual_m, max_tilt_deg, urdf=URDF):
        super().__init__(urdf)
        self.down, self.side = np.asarray(down, float), np.asarray(side, float)
        self.max_residual, self.max_tilt = max_residual_m, np.radians(max_tilt_deg)

    def solve(self, point, initial_q):
        goal, initial = np.asarray(point, float), np.asarray(initial_q, float)

        def residual(q, w):
            p, r = self.transform(q)
            return np.r_[p - goal, w * (r[:, 0] - self.down), .09 * (r[:, 1] - self.side), .001 * (q - initial)]

        error = None
        for w in (.18, .05, .02):
            fit = least_squares(residual, initial, bounds=self.bounds, gtol=1e-10, max_nfev=100, args=(w,))
            try:
                self._check(fit.x, goal)
                return fit.x
            except ValueError as exc:
                error = exc
        raise error

    def residual(self, q, goal):
        p, r = self.transform(q)
        tilt = np.arccos(np.clip(r[:, 0] @ self.down, -1., 1.))
        return float(np.linalg.norm(p - goal)), float(tilt)

    def _check(self, q, goal):
        dist, tilt = self.residual(q, goal)
        if dist > self.max_residual or tilt > self.max_tilt:
            raise ValueError("IK が解けない: 位置の残差 %.1f mm、傾き %.1f°" % (1000 * dist, np.degrees(tilt)))

    def margin(self, q):
        return float(np.min(np.minimum(q - self.bounds[0], self.bounds[1] - q)))


@dataclass
class ApproachPlan:
    ok: bool
    reason: str
    top_torso: np.ndarray = None  # 上面の中心（torso）
    via_q: np.ndarray = None  # 上方の待機姿勢（ここまでは関節空間で動く）
    pre_path: List[np.ndarray] = field(default_factory=list)  # via → 予備位置（直線）
    contact_path: List[np.ndarray] = field(default_factory=list)  # 予備位置 → 接触位置（直線）
    worst_residual_mm: float = 0.
    worst_tilt_deg: float = 0.
    min_margin_rad: float = 0.
    down: np.ndarray = None  # IK 座標（pelvis0）の下向き
    side: np.ndarray = None  # IK 座標のパッドの方位
    pre_point: np.ndarray = None  # IK 座標
    contact_point: np.ndarray = None  # IK 座標

    @property
    def contact_q(self):
        return self.contact_path[-1]


def pad_sides(box_R, up):
    """パッドの方位の4候補（箱の辺から EDGE_OFFSET）。TopIK の既定（G1_AZIMUTH）に近い順。"""
    nominal = rotate(np.array([1., 0, 0]), up, G1_AZIMUTH)  # 箱が軸にそろっているときの方位
    candidates = [rotate(box_R[:, 0], up, EDGE_OFFSET + np.pi / 2 * k - np.pi / 2) for k in range(4)]
    return sorted(candidates, key=lambda s: -(s @ nominal))


def line(ik, q0, a, b, step=.005):
    n = max(2, int(np.ceil(np.linalg.norm(b - a) / step)))
    path, q = [], q0
    for u in np.linspace(0, 1, n + 1)[1:]:
        q = ik.solve(a + u * (b - a), q)
        path.append(q)
    return path


def plan_approach(box_T_torso, box_size, T_torso_pelvis, arm_q, pick_cfg, ik_cfg, frames=None):
    """box_T_torso は torso ← box（+z が上面の法線）。返す関節角は左腕7軸。

    パッドの方位の4候補をすべて解き、関節の可動範囲までの余裕がもっとも大きいものを選ぶ。
    """
    frames = frames or TorsoFrames()
    T_ik_torso = inverse(frames.torso_from_pelvis(np.zeros(3)))  # pelvis0 ← torso
    R_ik = T_ik_torso[:3, :3]
    up = R_ik @ T_torso_pelvis[:3, 2]
    box_R = R_ik @ box_T_torso[:3, :3]
    top_torso = box_T_torso[:3, 3] + box_T_torso[:3, 2] * box_size[2] / 2
    top = (T_ik_torso @ np.r_[top_torso, 1])[:3]
    pre = top + up * pick_cfg["pre_height_m"]
    via = pre + up * .10
    contact = top - up * pick_cfg["press_m"]
    best, reasons = None, []
    for side in pad_sides(box_R, up):
        ik = TorsoTopIK(-up, side, ik_cfg["max_residual_m"], ik_cfg["max_tilt_deg"])
        plan = ApproachPlan(False, "", top_torso=top_torso)
        try:
            plan.via_q = ik.solve(via, ik.home(via))
            plan.pre_path = line(ik, plan.via_q, via, pre)
            plan.contact_path = line(ik, plan.pre_path[-1], pre, contact, step=.002)
        except ValueError as exc:
            reasons.append(str(exc))
            continue
        res = [ik.residual(q, g) for q, g in ((plan.via_q, via), (plan.pre_path[-1], pre),
                                               (plan.contact_path[-1], contact))]
        plan.worst_residual_mm = 1000 * max(r[0] for r in res)
        plan.worst_tilt_deg = float(np.degrees(max(r[1] for r in res)))
        plan.min_margin_rad = min(ik.margin(q) for q in [plan.via_q] + plan.pre_path + plan.contact_path)
        plan.ok, plan.reason = True, "ok"
        plan.down, plan.side, plan.pre_point, plan.contact_point = -up, side, pre, contact
        if best is None or plan.min_margin_rad > best.min_margin_rad:
            best = plan
    return best or ApproachPlan(False, " / ".join(sorted(set(reasons))))


def make_ik(down, side, ik_cfg):
    return TorsoTopIK(down, side, ik_cfg["max_residual_m"], ik_cfg["max_tilt_deg"])


class TorsoFK:
    """左腕の関節角から torso ← TCP を求める（腰の角度によらない）。"""

    def __init__(self, frames=None):
        frames = frames or TorsoFrames()
        self.T_torso_ik = frames.torso_from_pelvis(np.zeros(3))  # torso ← pelvis0
        self.ik = TopIK(URDF)

    def torso_from_tcp(self, q, spindle_deg=0.):
        p, r = self.ik.transform(q)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = r, p
        if spindle_deg:
            T[:3, :3] = T[:3, :3] @ Rotation.from_rotvec([np.radians(spindle_deg), 0, 0]).as_matrix()
        return self.T_torso_ik @ T


def judge_lift(T_tcp0, T_tcp1, box0, box1, fail_ratio):
    """手先から見た箱の中心の変化で、箱が手と一緒に動いたかを判定する（torso 座標）。

    箱が手についていれば変化はほぼ 0。箱が残れば、手の移動量と同じだけ変わる。
    """
    p0 = np.linalg.inv(T_tcp0) @ np.r_[box0, 1]
    p1 = np.linalg.inv(T_tcp1) @ np.r_[box1, 1]
    delta = float(np.linalg.norm(p1[:3] - p0[:3]))
    hand = float(np.linalg.norm(T_tcp1[:3, 3] - T_tcp0[:3, 3]))
    return delta < fail_ratio * hand, delta, hand
