"""荷札を取る・貼るときの右手の目標（待機位置・予備位置・押し付けの下端・持上げ）と経路、マーカーの補正。

座標はすべて torso。H は保持した荷札の裏面中央（controller/right_ik.py）。
"""
from dataclasses import dataclass, field

import numpy as np

from .clearance import OBB, joint_path
from .right_ik import SEGMENT_LINKS, level_target, pose

# 前腕〜手首の線分の半径（URDF のメッシュを線分の軸まわりに測った最大: 肘 4.7、手首 roll 3.0、pitch 3.4、yaw 3.0 cm）
SEGMENT_RADII = (.045, .034, .032)  # 肘→手首 roll、roll→pitch、pitch→yaw
HAND_HALF = np.array([.075, .035, .02])  # 荷札ハンドを囲む箱の半分の寸法（TCP 座標、CAD で見直す）
HAND_CENTER = np.array([-.05, 0., .02])  # その中心（TCP 座標）


@dataclass(frozen=True)
class Stack:
    """荷札の山。center は上面中央、up は鉛直上、long は長辺の向き（torso 座標）。"""
    name: str
    center: np.ndarray
    up: np.ndarray
    long: np.ndarray
    height_m: float = 0.

    def frame(self):
        return level_target(self.center, self.up, self.long)


@dataclass
class Plan:
    """工程の関節の経路。approach は開始姿勢から予備位置まで、press は予備位置から下端、lift は下端から上。"""
    targets: dict
    approach: list = field(default_factory=list)
    press: list = field(default_factory=list)
    lift: list = field(default_factory=list)
    back: list = field(default_factory=list)  # 持上げ後から待機位置へ（戻りは逆順にたどる）
    solutions: dict = field(default_factory=dict)
    clearance_m: float = np.inf
    method: str = ""  # 開始姿勢から待機位置への経路の求め方
    ok: bool = True
    reason: str = "ok"

    def fail(self, reason):
        self.ok, self.reason = False, reason
        return self


def shifted(T, up, dz):
    T = np.array(T, float)
    T[:3, 3] = T[:3, 3] + np.asarray(up) * dz
    return T


def press_targets(surface, up, c, wait_height_m):
    """面 surface（H をそろえる水平の姿勢）に押し当てる H の目標。

    pre はゲル面が面の standoff_m 上、bottom はそこから stroke_m 垂直に下ろしたところ
    （stroke_m − standoff_m だけ面より下を狙い、押し当てる）。厚さは数えない。
    """
    pre = shifted(surface, up, c["standoff_m"])
    bottom = shifted(pre, up, -c["stroke_m"])
    return dict(wait=shifted(pre, up, wait_height_m), pre=pre, bottom=bottom,
                lift=shifted(bottom, up, c["lift_m"]))


def press_depth(c):
    """押し当ての下端で、ゲル面が面より下に入る量。"""
    return max(c["stroke_m"] - c["standoff_m"], 0.)


def take_targets(stack, cfg):
    """山から1枚取るときの H の目標。面は検出した山の上面。"""
    return press_targets(stack.frame(), stack.up, cfg["take"], cfg["take"]["wait_height_m"])


def attach_candidates(box_T, box_size, up):
    """荷札の長辺を箱の上面の x 辺・y 辺にそろえた4つの向きの、上面中央の目標。"""
    top = box_T[:3, 3] + box_T[:3, 2] * box_size[2] / 2
    return [level_target(top, up, s * box_T[:3, axis]) for axis in (0, 1) for s in (1, -1)]


def attach_targets(top_frame, up, cfg):
    """箱の上面に貼るときの H の目標。面は認識した箱の上面。"""
    return press_targets(top_frame, up, cfg["attach"], cfg["take"]["wait_height_m"])


# -- 干渉 --

TABLE_DEPTH = .60


def desk_obb(T_torso_pelvis, desk_z, edge_x, size=(.60, 1.20)):
    """机を、机の面を上面とする厚さ TABLE_DEPTH の板にする（pelvis の軸にそろえる）。

    edge_x は手前の縁の pelvis x。体の横に下ろした開始姿勢の手を「机の下」と数えないため、縁より手前は机にしない。
    """
    T = np.eye(4)
    T[:3, 3] = [edge_x + size[0] / 2, 0., desk_z - TABLE_DEPTH / 2]
    return OBB(T_torso_pelvis @ T, [size[0], size[1], TABLE_DEPTH])


class Scene:
    """机・箱・山の OBB（torso 座標）。"""

    def __init__(self, clearance_m, boxes=()):
        self.clearance = clearance_m
        self.boxes = list(boxes)  # (名前, OBB)

    def margins(self, pts, radii, env=None, body=None):
        """(名前, 余裕の最小) の列。env と body は、机・箱・山と比べる点、自分の体と比べる点（arm_batch）。"""
        return [(name, float(np.min(m)) if len(m) else np.inf)
                for name, m in self.point_margins(pts, radii, env, body)]

    def point_margins(self, pts, radii, env=None, body=None):
        """(名前, 比べる点ごとの余裕) の列。"""
        from .self_collision import BodyObstacle
        pts, radii = np.asarray(pts, float), np.asarray(radii, float)
        env = np.ones(len(pts), bool) if env is None else env
        body = env if body is None else body
        out = []
        for name, obb in self.boxes:
            k = body if isinstance(obb, BodyObstacle) else env
            out.append((name, obb.distance(pts[k]) - radii[k] - self.clearance))
        return out

    def lowered(self, names, depth):
        """names の上面を depth だけ下げた Scene（押し付けの区間で、上面に触れるのを干渉と数えない）。"""
        boxes = []
        for n, obb in self.boxes:
            if n in names:
                T, size = obb.T.copy(), 2 * obb.half
                T[:3, 3] -= T[:3, 2] * depth / 2
                obb = OBB(T, size - [0, 0, depth])
            boxes.append((n, obb))
        return Scene(self.clearance, boxes)


def stack_obb(stack, size_m, desk_point=None, margin_m=0.):
    """山を、上面から下へ伸びる直方体にする。

    desk_point（机の面上の点、torso）を渡すと、机の面まで伸ばす。山を載せた台は形が分からないので、
    山の外形を margin_m 広げた柱として扱う。渡さなければ山の厚みだけ。
    """
    h = stack.height_m if desk_point is None else float((stack.center - np.asarray(desk_point)) @ stack.up)
    h = max(h, .002)
    T = stack.frame()
    T[:3, 3] = T[:3, 3] - stack.up * h / 2
    return OBB(T, [size_m[0] + 2 * margin_m, size_m[1] + 2 * margin_m, h])


def _hand_template():
    g = [np.linspace(-h, h, 4) for h in HAND_HALF]
    local = np.array(np.meshgrid(*g)).reshape(3, -1).T + HAND_CENTER
    return local[np.any(np.isclose(np.abs(local - HAND_CENTER), HAND_HALF), axis=1)]


HAND_POINTS = _hand_template()
MESH_STEP = {False: .015, True: .03}  # 体と比べる前腕〜手のメッシュの点の間隔（細かい形状、粗い形状）


def _label_rect(size):
    xs, ys = np.meshgrid(np.linspace(-size[0] / 2, size[0] / 2, 4), np.linspace(-size[1] / 2, size[1] / 2, 5))
    return np.c_[xs.ravel(), ys.ravel(), np.zeros(xs.size)]


def arm_batch(ik, Q, label=False, coarse=False, label_size=(.06, .09)):
    """多数の姿勢 Q (N, 7) の右腕の形（torso 座標）。(点 (N, P, 3), 半径 (P,), 机・箱・山と比べる点 (P,),
    自分の体と比べる点 (P,))。

    机・箱・山とは、前腕〜手首の線分（半径つき）、荷札ハンドを囲む箱、保持した荷札の点で比べる。
    自分の体（controller/self_collision.py の BodyObstacle）とは、胴体に近いところで線分の半径が大きすぎるので、
    前腕〜手のメッシュの点と、保持した荷札の点で比べる。coarse は点を間引く（最適化用）。
    """
    from .self_collision import fore_local
    Q = np.atleast_2d(np.asarray(Q, float))
    N = len(Q)
    p, R, lp, lR = ik.arm.batch(Q, SEGMENT_LINKS)
    u = np.linspace(0, 1, 5)
    seg = [lp[:, i, None] + (lp[:, i + 1] - lp[:, i])[:, None] * u[None, :, None] for i in range(len(SEGMENT_RADII))]
    seg_r = [np.full(len(u), r) for r in SEGMENT_RADII]
    hand = p[:, None] + np.matmul(HAND_POINTS, R.transpose(0, 2, 1))
    env_pts, env_r = seg + [hand], seg_r + [np.zeros(len(HAND_POINTS))]
    if coarse:
        env_pts = [np.concatenate(env_pts, 1)[:, ::3]]
        env_r = [np.concatenate(env_r)[::3]]
    parts, radii, env, bod = [], [], [], []
    for P_, r_ in zip(env_pts, env_r):
        parts.append(P_), radii.append(r_), env.append(np.ones(len(r_), bool)), bod.append(np.zeros(len(r_), bool))
    if label:
        T = ik.T_tcp_H
        Hp = p + R @ T[:3, 3]
        HR = R @ T[:3, :3]
        rect = _label_rect(label_size)
        parts.append(Hp[:, None] + np.matmul(rect, HR.transpose(0, 2, 1)))
        radii.append(np.zeros(len(rect))), env.append(np.ones(len(rect), bool)), bod.append(np.ones(len(rect), bool))
    idx, local = fore_local("right", SEGMENT_LINKS, MESH_STEP[bool(coarse)])
    parts.append(lp[:, idx] + np.matmul(lR[:, idx], local[..., None])[..., 0])
    radii.append(np.zeros(len(local))), env.append(np.zeros(len(local), bool)), bod.append(np.ones(len(local), bool))
    return np.concatenate(parts, 1), np.concatenate(radii), np.concatenate(env), np.concatenate(bod)


def arm_points(ik, q, thickness_m=0., label=False, label_size=(.06, .09)):
    """1つの姿勢の右腕の形。(点, 半径, 机・箱・山と比べる点, 自分の体と比べる点)（arm_batch）。"""
    P, r, env, bod = arm_batch(ik, [q], label, label_size=label_size)
    return P[0], r, env, bod


def path_margin(ik, scene, path, thickness_m, label=False):
    """経路の各姿勢の余裕の最小 (余裕, 相手の名前)。"""
    worst = (np.inf, "")
    path = list(path)
    for i in range(0, len(path), 64):
        P, r, env, bod = arm_batch(ik, path[i:i + 64], label)
        n = len(P)
        for name, m in scene.margins(P.reshape(-1, 3), np.tile(r, n), np.tile(env, n), np.tile(bod, n)):
            if m < worst[0]:
                worst = (m, name)
    return worst


# -- 計画 --

def body_accept(ik, scene, label=False):
    """IK の解を通す条件（自分の体までの余裕 [m]）。scene に自分の体がなければ None。"""
    from .self_collision import BodyObstacle
    bodies = [(n, o) for n, o in scene.boxes if isinstance(o, BodyObstacle)]
    if not bodies:
        return None
    only = Scene(scene.clearance, bodies)

    def accept(q):
        P, r, env, bod = arm_batch(ik, [q], label)
        return min(m for _, m in only.margins(P[0], r, env, bod))
    return accept


def solve_chain(ik, names, targets, q0=None, accept=None, prefer=None):
    """targets の順に解く。前の解を次の初期値にする（解の枝をつなぐ）。accept と prefer は RightIK.solve と同じ
    （prefer は一様サンプルから解くときだけ使う）。"""
    sols, q = {}, q0
    for name in names:
        sol = ik.solve(targets[name], q, accept, None if q is not None else prefer)
        if not sol.ok and q is not None:  # 前の解からつながらなければ、一様サンプルからも試す
            alt = ik.solve(targets[name], accept=accept, prefer=prefer)
            sol = alt if alt.ok else sol
        sols[name] = sol
        if not sol.ok:
            return sols, name
        q = sol.q
    return sols, None


def plan_vertical(ik, plan, scene, q_start, thickness_m, label_before, lowered=None):
    """開始姿勢 → wait（干渉しない関節の経路）→ pre（H の鉛直の直線）→ bottom → lift（H の直線）。

    開始姿勢 → wait は IKBaseControl の approach と同じく、直線、障害物を避ける最適化、手を上げる経路からの最適化の順に試す
    （controller/right_path.py）。
    """
    from .right_path import path_to
    t = plan.targets
    # 押し付けの下端は予備位置の解から続けて解く。どの解も自分の体に近づきすぎないものだけを通す
    # （右手を左寄りに伸ばすと、肘が胸の前に入る解がある）
    accept = body_accept(ik, scene, True)  # 持上げより後は荷札を持っているので、どの解も荷札を含めて比べる
    sols, bad = solve_chain(ik, ["pre", "bottom", "lift", "wait"], t, accept=accept, prefer=q_start)
    plan.solutions = sols
    if bad:
        return plan.fail("%s の IK が解けない（%s）" % (bad, sols[bad].reason))
    q_wait, q_pre = sols["wait"].q, sols["pre"].q
    down, err = ik.line(q_wait, t["wait"], t["pre"], step_m=.01, accept=accept)  # 待機位置から予備位置へは鉛直に下ろす
    if err:
        return plan.fail("待機位置から予備位置への直線の IK が解けない（%s）" % err.reason)
    to_wait, how = path_to(ik, scene, q_start, q_wait, t["wait"][:3, 2], t["wait"][:3, 3], thickness_m, label_before)
    if to_wait is None:
        return plan.fail(how)
    plan.method = how
    approach = list(to_wait) + down
    press, err = ik.line(q_pre, t["pre"], t["bottom"], accept=accept)
    if err:
        return plan.fail("押し付けの直線の IK が解けない（%s）" % err.reason)
    lift, err = ik.line(press[-1], t["bottom"], t["lift"], accept=accept)
    if err:
        return plan.fail("持上げの直線の IK が解けない（%s）" % err.reason)
    plan.approach, plan.press, plan.lift = approach, press, lift
    plan.back = joint_path(lift[-1], q_wait)
    # 待機位置から下ろして押し当て、持ち上げる鉛直の区間は、押す相手の上面だけを下げて比べる
    # （予備位置はゲル面が面の standoff 上なので、clearance より近づく）。ほかの障害物はそのまま
    low = scene if lowered is None else scene.lowered(lowered[0], lowered[1] + scene.clearance)
    margins = [path_margin(ik, scene, list(to_wait), thickness_m, label_before) + ("開始姿勢 → 待機位置",),
               path_margin(ik, low, down, thickness_m, label_before) + ("待機位置 → 予備位置",),
               path_margin(ik, low, press, thickness_m, label_before) + ("押し付け",),
               path_margin(ik, low, lift, thickness_m, True) + ("持上げ",),
               path_margin(ik, scene, plan.back, thickness_m, True) + ("持上げ → 待機位置",)]
    m, who, where = min(margins)
    plan.clearance_m = m
    if m < 0:
        return plan.fail("%sで%sと干渉する（余裕 %.1f mm）" % (where, who, 1000 * m))
    return plan


# -- マーカーの補正 --

def correction(T_meas_list, T_fk_list):
    """E = T_meas · T_fk⁻¹ の中央値（並進は成分ごと、回転は回転ベクトルの成分ごと）。"""
    from scipy.spatial.transform import Rotation
    Es = [m @ np.linalg.inv(f) for m, f in zip(T_meas_list, T_fk_list)]
    rv = np.median([Rotation.from_matrix(E[:3, :3]).as_rotvec() for E in Es], axis=0)
    t = np.median([E[:3, 3] for E in Es], axis=0)
    return pose(Rotation.from_rotvec(rv).as_matrix(), t)


def corrected(E, T_target):
    """補正した目標 E⁻¹ · T（FK がこれに一致すれば、実際の H が T に来る）。"""
    return np.linalg.inv(E) @ T_target


def converged(E_prev, E, deg, m):
    from scipy.spatial.transform import Rotation
    D = E @ np.linalg.inv(E_prev)
    return (np.degrees(Rotation.from_matrix(D[:3, :3]).magnitude()) <= deg
            and np.linalg.norm(E[:3, 3] - E_prev[:3, 3]) <= m)
