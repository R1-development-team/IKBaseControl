"""approach: 箱の上面へ、上面の法線の方向から IK で近づける（パッドは法線の逆向き）。

経路（開始姿勢 → 上方の待機姿勢 → 予備位置 → 接触位置）は、腕と吸着ハンドが箱・机・体（自己干渉、
self_body.py）に干渉しないことを確かめてから採用する（clearance.py）。開始姿勢 → 待機姿勢は、最短の関節空間の直線から始め、
干渉すれば障害物を避けるように最適化して曲げる（path_opt.py）。

候補（パッドの方位 4 × 待機位置の高さ 3）は互いに独立なので、plan_candidate を map_fn で並列に解く
（runtime では別プロセスのプール）。干渉しない候補のうち、関節空間の経路がもっとも短いものを選ぶ。

IK は torso 座標で考える。box_picking_R1 の TopIK は腰 0° の pelvis（pelvis0）が基準なので、
torso 座標の目標に固定の変換 pelvis0 ← torso を掛けて渡す。腰の角度は IK に入らない。
"""
import time
from dataclasses import dataclass, field
from typing import List

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .clearance import ArmShape, Obstacles, joint_path, path_clearance
from .path_opt import optimize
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
    path_length_rad: float = 0.  # 開始姿勢 → 予備位置の関節空間の長さ
    method: str = ""  # 開始姿勢 → 待機位置の経路の作り方
    via_height_m: float = 0.
    candidates: int = 0  # 干渉しなかった候補の数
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
MIN_MARGIN = .05  # 関節の可動範囲までの余裕がこれ未満の候補は、短くても後回しにする [rad]
_SHAPES = {}


def arm_shape(step=None):
    """干渉の確認に使う形状（プロセスごとに1回作る）。step を渡すと最適化用の粗い形状。"""
    key = step or 0
    if key not in _SHAPES:
        _SHAPES[key] = ArmShape(step=step) if step else ArmShape()
    return _SHAPES[key]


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


def raise_seed(ik, arm_q, via_q, normal, top):
    """最適化の別の初期値: 手を体の横で法線の方向にまっすぐ上げ、そこから via へ関節空間の直線。"""
    start = ik.transform(arm_q)[0]
    for h in RAISE_HEIGHTS:
        raised = start + normal * ((top + normal * h - start) @ normal)
        try:
            up = raise_line(ik, arm_q, start, raised)
        except ValueError:
            continue
        return up + joint_path(up[-1], via_q, .1)[:-1]
    return None


def path_length(q0, path):
    pts = np.asarray([q0] + list(path), float)
    return float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))


def via_path_to(ik, arm_q, via_q, normal, top, obstacles, budget_s=None):
    """開始姿勢 → via の、干渉しない経路（via_q を含む点の列）と、そのとき使った方法。なければ (None, 理由)。

    1. 最短の関節空間の直線。2. 直線を初期値に、障害物を避けるように最適化。3. 手を体の横で上げる経路を初期値に最適化。
    budget_s 秒を過ぎたら、残りの方法を試さずにあきらめる（候補はほかにもあるので、遅い候補に計画全体を待たせない）。
    """
    deadline = None if budget_s is None else time.monotonic() + budget_s
    fine, coarse = arm_shape(), arm_shape(.04)
    straight = joint_path(arm_q, via_q)
    if path_clearance(fine, obstacles, straight) >= 0:
        return straight, "直線"
    path = optimize(coarse, fine, obstacles, arm_q, via_q, ik.bounds, deadline=deadline)
    if path is not None:
        return path, "直線から最適化"
    if deadline is not None and time.monotonic() > deadline:
        return None, "待機位置への経路が %.0f 秒で見つからない" % budget_s
    seed = raise_seed(ik, arm_q, via_q, normal, top)
    if seed is not None:
        path = optimize(coarse, fine, obstacles, arm_q, via_q, ik.bounds, init=seed, deadline=deadline)
        if path is not None:
            return path, "手を上げる経路から最適化"
    return None, "待機位置への経路がすべて箱・机・体に干渉"


_BODY = {}


def self_body(joints, clearance_m):
    """体の点群（SelfBody）。joints（関節名 → 角度）が None なら体を見ない。
    同じプロセスで同じ姿勢なら作り直さない（候補はプールの同じプロセスで続けて解かれる）。"""
    if joints is None:
        return None
    from .self_body import SelfBody
    key = (tuple(sorted((k, round(float(v), 4)) for k, v in joints.items())), clearance_m)
    if key not in _BODY:
        _BODY.clear()
        _BODY[key] = SelfBody(joints, clearance_m)
    return _BODY[key]


def plan_candidate(task):
    """1つの候補（パッドの方位 side、待機位置の高さ height）を解く。並列に呼ばれるので引数は1つの dict。

    返すのは ApproachPlan（ok=False なら reason に理由）。
    """
    side, height, c = task["side"], task["height"], task["common"]
    T_ik_box, box_size, arm_q = c["T_ik_box"], c["box_size"], np.asarray(c["arm_q"], float)
    pick_cfg, ik_cfg = c["pick_cfg"], c["ik_cfg"]
    normal = T_ik_box[:3, 2]
    top = T_ik_box[:3, 3] + normal * box_size[2] / 2
    pre = top + normal * pick_cfg["pre_height_m"]
    contact = top - normal * pick_cfg["press_m"]
    via = pre + normal * height
    clear = pick_cfg.get("clearance_m", .01)
    body = self_body(c.get("body"), pick_cfg.get("self_clearance_m", .01))
    obstacles = Obstacles(T_ik_box, box_size, clear, pick_cfg.get("desk_extent_m", .08), c["tags"],
                          pick_cfg.get("table_margin_m", .05), body=body)
    touching = obstacles.lowered_top(pick_cfg["press_m"] + clear + CUP_HEIGHT)  # 接触の区間は吸着カップが上面に触れてよい
    fail = ApproachPlan(False, "", top_torso=c["top_torso"])
    ik = TorsoTopIK(-normal, side, ik_cfg["max_residual_m"], ik_cfg["max_tilt_deg"])
    P0, r0 = arm_shape().spheres(arm_q)
    start = obstacles.worst(P0, r0)
    if min(start[:2]) < 0:
        fail.reason = "開始姿勢がすでに箱・机に近い（%.0f mm）。机の広さ（table_margin_m）を見直す" % (1000 * min(start[:2]))
        return fail
    if body is not None:  # 下ろした腕はもともと体に近い。経路は開始姿勢より体に近づかない
        body.relax_to(P0, r0)
        body.relax_to(*arm_shape(.04).spheres(arm_q), coarse=True)
    try:
        via_q = ik.solve(via, ik.home(via))
        pre_path = line(ik, via_q, via, pre)
        contact_path = line(ik, pre_path[-1], pre, contact, step=.002)
    except ValueError as exc:
        fail.reason = str(exc)
        return fail
    if max_jump(via_q, pre_path + contact_path) > BRANCH_JUMP:
        fail.reason = "下降の途中で IK の解の枝が切り替わる"
        return fail
    c_down = min(path_clearance(arm_shape(), obstacles, densify([via_q] + pre_path)),
                 path_clearance(arm_shape(), touching, densify([pre_path[-1]] + contact_path)))
    if c_down < 0:
        fail.reason = "待機位置 %.0f mm からの下降で箱・机・体に干渉（%.0f mm）" % (1000 * height, 1000 * c_down)
        return fail
    via_path, how = via_path_to(ik, arm_q, via_q, normal, top, obstacles, pick_cfg.get("plan_budget_s"))
    if via_path is None:
        fail.reason = how
        return fail
    # 待機位置の角（開始姿勢からの区間 → 法線に沿った下降）を丸める。下降の後半は直線のまま残す
    n_via, keep = len(via_path), len(pre_path) // 2 + 1
    chosen, c_path = via_path + pre_path, None
    rounded = smooth([arm_q] + chosen, keep_head=1, keep_tail=keep)[1:]
    c_round = path_clearance(arm_shape(), obstacles, densify([arm_q] + rounded)[1:])
    if c_round >= 0:
        chosen, c_path = rounded, c_round
    else:
        c_path = path_clearance(arm_shape(), obstacles, densify([arm_q] + chosen)[1:])
    plan = ApproachPlan(True, "ok", top_torso=c["top_torso"], via_q=chosen[n_via - 1], via_path=chosen[:n_via],
                        pre_path=chosen[n_via:], contact_path=contact_path)
    plan.clearance_mm = 1000 * min(c_path, c_down)
    # via は角を丸めると通らないので、残差は予備位置と接触位置（動かさない点）で見る
    res = [ik.residual(q, g) for q, g in ((plan.pre_path[-1], pre), (plan.contact_path[-1], contact))]
    plan.worst_residual_mm = 1000 * max(r[0] for r in res)
    plan.worst_tilt_deg = float(np.degrees(max(r[1] for r in res)))
    plan.min_margin_rad = min(ik.margin(q) for q in [plan.via_q] + plan.pre_path + plan.contact_path)
    plan.down, plan.side, plan.pre_point, plan.contact_point = -normal, side, pre, contact
    plan.path_length_rad = path_length(arm_q, plan.via_path + plan.pre_path)
    plan.method = how
    plan.via_height_m = height
    return plan


def plan_approach(box_T_torso, box_size, T_torso_pelvis, arm_q, pick_cfg, ik_cfg, frames=None, tags_torso=(),
                  map_fn=map, body_joints=None):
    """box_T_torso は torso ← box（+z が上面の法線）。返す関節角は左腕7軸。

    tags_torso は机の AprilTag の中心（torso 座標）。机の広さに使う。
    map_fn で候補を並列に解く（既定は順に解く）。body_joints（self_body.body_joints、腰・右腕・脚の関節角）を
    渡すと、体との干渉（自己干渉）も避ける。T_torso_pelvis は使わないが、呼び出し側との互換のため残す。
    """
    frames = frames or TorsoFrames()
    T_ik_torso = inverse(frames.torso_from_pelvis(np.zeros(3)))  # pelvis0 ← torso
    T_ik_box = T_ik_torso @ box_T_torso
    tags = [T_ik_torso[:3, :3] @ np.asarray(p) + T_ik_torso[:3, 3] for p in tags_torso]
    common = dict(T_ik_box=T_ik_box, box_size=np.asarray(box_size, float), arm_q=np.asarray(arm_q, float),
                  pick_cfg=dict(pick_cfg), ik_cfg=dict(ik_cfg), tags=tags, body=body_joints,
                  top_torso=box_T_torso[:3, 3] + box_T_torso[:3, 2] * box_size[2] / 2)
    tasks = [dict(side=side, height=h, common=common)
             for side in pad_sides(T_ik_box[:3, :3], T_ik_box[:3, 2]) for h in VIA_HEIGHTS]
    plans = list(map_fn(plan_candidate, tasks))
    ok = [p for p in plans if p.ok]
    if not ok:
        return ApproachPlan(False, " / ".join(sorted(set(p.reason for p in plans))))
    roomy = [p for p in ok if p.min_margin_rad >= MIN_MARGIN] or ok
    best = min(roomy, key=lambda p: p.path_length_rad)  # 最短の経路
    best.candidates = len(ok)
    return best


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
