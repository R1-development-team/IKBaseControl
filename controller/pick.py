"""approach: 箱の上面へ、上面の法線の方向から IK で近づける（パッドは法線の逆向き）。

経路（開始姿勢 → 上方の待機姿勢 → 予備位置 → 接触位置）は、腕と吸着ハンドが箱・机に
干渉しないことを確かめてから採用する（clearance.py）。

IK は torso 座標で考える。box_picking_R1 の TopIK は腰 0° の pelvis（pelvis0）が基準なので、
torso 座標の目標に固定の変換 pelvis0 ← torso を掛けて渡す。腰の角度は IK に入らない。
"""
from dataclasses import dataclass, field
from typing import List

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .clearance import ArmShape, Obstacles, joint_path, path_clearance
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
    via_path: List[np.ndarray] = field(default_factory=list)  # 開始姿勢 → via（関節空間の直線を刻んだもの）
    pre_path: List[np.ndarray] = field(default_factory=list)  # via → 予備位置（直線）
    contact_path: List[np.ndarray] = field(default_factory=list)  # 予備位置 → 接触位置（直線）
    worst_residual_mm: float = 0.
    worst_tilt_deg: float = 0.
    min_margin_rad: float = 0.
    clearance_mm: float = 0.  # 箱・机までの余裕の最小（clearance_m を引いた残り）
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


CUP_HEIGHT = .02  # TCP から吸着カップ（rotor の円柱）の上端まで
VIA_HEIGHTS = (.10, .15, .20)  # 予備位置からさらに法線方向へ上げた待機位置の候補
_SHAPE = None


def arm_shape():
    global _SHAPE
    if _SHAPE is None:
        _SHAPE = ArmShape()
    return _SHAPE


BRANCH_JUMP = .2  # IK の直線で、隣り合う点の関節の差がこれを超えたら解の枝が切り替わったとみなす [rad]


def smooth(path, keep_head=1, keep_tail=1, passes=20):
    """関節の経路の角を丸める（先頭 keep_head 点と末尾 keep_tail 点は動かさない）。"""
    q = np.array(path, float)
    lo, hi = max(keep_head, 1), len(q) - max(keep_tail, 1)
    for _ in range(passes):
        if hi <= lo:
            break
        q[lo:hi] = .25 * q[lo - 1:hi - 1] + .5 * q[lo:hi] + .25 * q[lo + 1:hi + 1]
    return list(q)


def densify(path, step=.05):
    """隣り合う点の間を関節空間の直線で埋める（runtime.trajectory.follow が実際に通る点）。"""
    out = [np.asarray(path[0], float)]
    for b in path[1:]:
        out += joint_path(out[-1], b, step)
    return out


def max_jump(q0, path):
    pts = [np.asarray(q0, float)] + [np.asarray(q, float) for q in path]
    return float(max(np.max(np.abs(b - a)) for a, b in zip(pts[:-1], pts[1:]))) if path else 0.


RAISE_HEIGHTS = (.10, .15, .05)  # 手を体の横で上げる高さの候補（上面から法線方向）


def raise_line(ik, q0, a, b, step=.01):
    """手先の位置だけを a → b の直線で動かす IK の経路（向きは決めず、関節の変化が最小になるように解く）。

    腕を下ろした開始姿勢から、手を体の横でまっすぐ上げるのに使う（パッドを下向きにそろえようとすると、
    関節が大きく動いて手が前に振り出される）。
    """
    n = max(2, int(np.ceil(np.linalg.norm(b - a) / step)))
    path, q = [], np.asarray(q0, float)
    for u in np.linspace(0, 1, n + 1)[1:]:
        goal, prev = a + u * (b - a), q

        def residual(x):
            return np.r_[ik.transform(x)[0] - goal, .005 * (x - prev)]
        q = least_squares(residual, prev, bounds=ik.bounds, max_nfev=200).x
        if np.linalg.norm(ik.transform(q)[0] - goal) > ik.max_residual:
            raise ValueError("手を上げる経路の IK が解けない")
        path.append(q)
    return path


def via_paths(ik, arm_q, via_q, via, normal, top):
    """開始姿勢 → via の経路の候補。

    1. 関節空間の直線。腕を下ろした開始姿勢からは、手が机の高さで前に振り出されて箱を通ることが多い。
    2. 手を体の横で法線の方向にまっすぐ（上面から RAISE_HEIGHTS の高さまで）上げ、そこから via へ関節空間の直線。
    """
    yield joint_path(arm_q, via_q)
    start = ik.transform(arm_q)[0]
    for h in RAISE_HEIGHTS:
        raised = start + normal * ((top + normal * h - start) @ normal)
        try:
            up = raise_line(ik, arm_q, start, raised)
        except ValueError:
            continue
        yield up + joint_path(up[-1], via_q)


def plan_approach(box_T_torso, box_size, T_torso_pelvis, arm_q, pick_cfg, ik_cfg, frames=None):
    """box_T_torso は torso ← box（+z が上面の法線）。返す関節角は左腕7軸。

    近づく方向は上面の法線。パッドの方位の4候補と待機位置の高さの候補を解き、
    箱・机に干渉しないものの中から、関節の可動範囲までの余裕がもっとも大きいものを選ぶ。
    経路は開始姿勢 → via → 予備位置 → 接触位置を、前の終点を次の初期値にして順に解く（解の枝がつながる）。
    干渉は、関節空間で 0.05 rad ごとに埋めた点（follow が実際に通る点）で確かめる。
    T_torso_pelvis は使わない（箱の法線で決める）が、呼び出し側との互換のため残す。
    """
    frames = frames or TorsoFrames()
    T_ik_torso = inverse(frames.torso_from_pelvis(np.zeros(3)))  # pelvis0 ← torso
    T_ik_box = T_ik_torso @ box_T_torso
    box_R = T_ik_box[:3, :3]
    normal = box_R[:, 2]  # 上面の法線（IK 座標）
    top_torso = box_T_torso[:3, 3] + box_T_torso[:3, 2] * box_size[2] / 2
    top = T_ik_box[:3, 3] + normal * box_size[2] / 2
    pre = top + normal * pick_cfg["pre_height_m"]
    contact = top - normal * pick_cfg["press_m"]
    clear = pick_cfg.get("clearance_m", .01)
    obstacles = Obstacles(T_ik_box, box_size, clear, pick_cfg.get("desk_extent_m", .15))
    touching = obstacles.lowered_top(pick_cfg["press_m"] + clear + CUP_HEIGHT)  # 接触の区間は吸着カップが上面に触れてよい
    shape = arm_shape()
    arm_q = np.asarray(arm_q, float)
    best, reasons = None, []
    for side in pad_sides(box_R, normal):
        ik = TorsoTopIK(-normal, side, ik_cfg["max_residual_m"], ik_cfg["max_tilt_deg"])
        for height in VIA_HEIGHTS:
            via = pre + normal * height
            try:
                via_q = ik.solve(via, ik.home(via))
            except ValueError as exc:
                reasons.append(str(exc))
                continue
            plan = None
            for via_path in via_paths(ik, arm_q, via_q, via, normal, top):
                try:
                    pre_path = line(ik, via_path[-1], via, pre)
                    contact_path = line(ik, pre_path[-1], pre, contact, step=.002)
                except ValueError as exc:
                    reasons.append(str(exc))
                    continue
                if max_jump(via_path[-1], pre_path + contact_path) > BRANCH_JUMP:
                    reasons.append("下降の途中で IK の解の枝が切り替わる")
                    continue
                c_contact = path_clearance(shape, touching, densify([pre_path[-1]] + contact_path))
                if c_contact < 0:
                    reasons.append("接触の区間で箱・机に干渉（%.0f mm）" % (1000 * c_contact))
                    continue
                # 待機位置の角（上げる・水平の区間 → 法線に沿った下降）を丸める。下降の後半は直線のまま残す
                n_via, keep = len(via_path), len(pre_path) // 2 + 1
                for cand in (smooth([arm_q] + via_path + pre_path, keep_head=1, keep_tail=keep)[1:],
                             via_path + pre_path):
                    c = path_clearance(shape, obstacles, densify([arm_q] + cand))
                    if c >= 0:
                        plan = ApproachPlan(True, "ok", top_torso=top_torso, via_q=cand[n_via - 1],
                                            via_path=cand[:n_via], pre_path=cand[n_via:], contact_path=contact_path)
                        plan.clearance_mm = 1000 * min(c, c_contact)
                        break
                if plan is not None:
                    break
                reasons.append("待機位置 %.0f mm への経路で箱・机に干渉" % (1000 * height))
            if plan is None:
                continue
            # via は角を丸めると通らないので、残差は予備位置と接触位置（動かさない点）で見る
            res = [ik.residual(q, g) for q, g in ((plan.pre_path[-1], pre), (plan.contact_path[-1], contact))]
            plan.worst_residual_mm = 1000 * max(r[0] for r in res)
            plan.worst_tilt_deg = float(np.degrees(max(r[1] for r in res)))
            plan.min_margin_rad = min(ik.margin(q) for q in [plan.via_q] + plan.pre_path + plan.contact_path)
            plan.down, plan.side, plan.pre_point, plan.contact_point = -normal, side, pre, contact
            if best is None or plan.min_margin_rad > best.min_margin_rad:
                best = plan
            break  # 低い待機位置で干渉しなければ、それを使う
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
