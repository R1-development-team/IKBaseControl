"""present: 持ち上げた箱を傾けて側面を頭部カメラに正対させる姿勢を、IK で求める。

box_picking_R1 の G1InspectionIK.present と同じ形にする。
- スピンドル軸（TCP の +X）を光軸と直交させる。向きは「画像の下向き」を光軸まわりに -88° 回したもの
- スピンドル軸を光軸上に置き、カメラ側の面までの距離を d にする
- どの側面をカメラに向けるか（4通り）と d（範囲内）を試し、IK が解けて4面とも見える条件を満たすものを選ぶ
座標はすべて torso。カメラは torso に固定なので、腰の角度によらない。

持っている箱と胴体（torso_link のメッシュ）の干渉も調べる（body.py）。
- 提示位置でスピンドルを1回転させる間に箱が胴体に入るなら、光軸方向に rotation_push_m（3 cm）遠ざけて解き直す
- 持上げ位置 → さらに上げる → 提示位置の経路（関節空間、実際にたどる点）で箱が胴体に入らないものを選ぶ。
  上げる量は RAISE_CANDIDATES を順に試す。どれもだめなら、動く前に理由を返す
"""
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .body import path_intrusion, sweep_intrusion
from .g1_kinematics import URDF, TorsoFrames, inverse, pose
from .top_ik import TopIK

ROLL = np.radians(-88.)  # box_picking_R1 と同じ。手先を視野の外に出す
RAISE_CANDIDATES = (.10, .15, .20)  # 提示の前に、持上げ位置からさらに上げる量の候補


def rx(deg):
    return Rotation.from_euler("x", deg, degrees=True).as_matrix()


@dataclass
class FaceView:
    spindle_deg: int
    face: str  # 箱座標の ±x/±y
    incidence_deg: float
    min_margin_px: float
    short_side_px: float
    grip_angle_deg: float
    ok: bool


@dataclass
class PresentPlan:
    ok: bool
    reason: str
    q: Optional[np.ndarray] = None
    face_distance_m: float = 0.
    T_torso_tcp: Optional[np.ndarray] = None
    views: List[FaceView] = field(default_factory=list)
    margin_rad: float = 0.
    route: List[np.ndarray] = field(default_factory=list)  # 持上げ位置 → 上げる → 提示位置（返却は逆）
    raise_m: float = 0.
    pushed: bool = False  # 回転時の干渉を避けるため光軸方向に遠ざけた
    body_mm: float = 0.  # 経路と回転で箱が胴体（+clearance）に入る深さの最大（負なら余裕）


def facing_face(T_opt_box, size):
    """法線がもっともカメラ向き（-z）の側面の (名前, 光学座標の法線, 4隅)。"""
    R, c = T_opt_box[:3, :3], T_opt_box[:3, 3]
    faces = [("+x", 0, 1.), ("-x", 0, -1.), ("+y", 1, 1.), ("-y", 1, -1.)]
    name, axis, sign = min(faces, key=lambda f: f[2] * R[2, f[1]])
    n = sign * R[:, axis]
    center = c + n * size[axis] / 2
    other = 1 - axis
    u, v = R[:, other] * size[other] / 2, R[:, 2] * size[2] / 2
    corners = np.array([center + a * u + b * v for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    return name, n, corners


def signed_angle(a, b, axis):
    """axis まわりに a を b へ回す角度 [rad]（axis に垂直な成分どうしで測る）。"""
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    a = np.asarray(a, float) - axis * (axis @ a)
    b = np.asarray(b, float) - axis * (axis @ b)
    return float(np.arctan2(axis @ np.cross(a, b), a @ b))


def align_turn_deg(n_meas, spindle_axis, tol_deg):
    """測った面の法線をカメラ（光学 -z）に向けるために、スピンドルを正方向に回す角度 [deg]。

    側面は 90° おきなので、正方向に φ mod 90 回せばどれかの面が正対する。残りが tol 以内なら 0。
    """
    phi = np.degrees(signed_angle(n_meas, [0., 0., -1.], spindle_axis))
    delta = phi % 90.
    return 0. if min(delta, 90. - delta) <= tol_deg else float(delta)


def face_views(T_opt_tcp, T_tcp_box, size, K, image_wh, cfg):
    """スピンドル 0/90/180/270° のそれぞれで、カメラに向く側面の見え方を調べる。"""
    w, h = image_wh
    out = []
    for s in (0, 90, 180, 270):
        T = T_opt_tcp @ pose(rx(s), np.zeros(3)) @ T_tcp_box  # optical ← box
        R, c = T[:3, :3], T[:3, 3]
        faces = [("+x", 0, 1.), ("-x", 0, -1.), ("+y", 1, 1.), ("-y", 1, -1.)]
        name, axis, sign = min(faces, key=lambda f: f[2] * R[2, f[1]])  # 法線がもっとも -z（カメラ向き）
        n = sign * R[:, axis]
        incidence = np.degrees(np.arccos(np.clip(-n[2], -1, 1)))
        center = c + n * size[axis] / 2
        other = 1 - axis
        u, v = R[:, other] * size[other] / 2, R[:, 2] * size[2] / 2
        corners = np.array([center + a * u + b * v for a in (-1, 1) for b in (-1, 1)])
        if np.any(corners[:, 2] <= 0):
            out.append(FaceView(s, name, incidence, -1e9, 0., 0., False))
            continue
        px = (K @ corners.T).T
        px = px[:, :2] / px[:, 2:]
        margin = float(min(px[:, 0].min(), w - px[:, 0].max(), px[:, 1].min(), h - px[:, 1].max()))
        sides = [np.linalg.norm(px[i] - px[j]) for i, j in ((0, 1), (2, 3), (0, 2), (1, 3))]
        grip = np.degrees(np.arccos(np.clip(abs(R[2, 2]), -1, 1)))  # 吸着面（+z）の法線と光軸の角度
        ok = (incidence <= cfg["max_incidence_deg"] and margin >= cfg["margin_px"]
              and min(sides) >= cfg["min_face_px"] and 70. <= grip <= 110.)
        out.append(FaceView(s, name, float(incidence), margin, float(min(sides)), float(grip), ok))
    return out


class PresentIK:
    def __init__(self, frames=None, urdf=URDF):
        frames = frames or TorsoFrames()
        self.arm = TopIK(urdf)
        self.T_torso_ik = frames.torso_from_pelvis(np.zeros(3))  # torso ← pelvis0
        self.T_ik_torso = inverse(self.T_torso_ik)

    def torso_from_tcp(self, q):
        p, r = self.arm.transform(q)
        return self.T_torso_ik @ pose(r, p)

    def solve(self, T_torso_goal, seed, cfg):
        goal = self.T_ik_torso @ T_torso_goal
        gp, gr = goal[:3, 3], goal[:3, :3]

        def residual(q):
            p, r = self.arm.transform(q)
            return np.r_[p - gp, .1 * (r - gr).ravel(), .001 * (q - seed)]

        fit = least_squares(residual, seed, bounds=self.arm.bounds, gtol=1e-10, max_nfev=200)
        p, r = self.arm.transform(fit.x)
        dist = np.linalg.norm(p - gp)
        angle = np.degrees(Rotation.from_matrix(r @ gr.T).magnitude())
        ok = dist <= cfg["max_residual_m"] and angle <= cfg["max_tilt_deg"]
        return fit.x, ok, dist, angle


def tcp_goal(T_torso_opt, R_tcp_box_face_normal, t_tcp_box, d, half):
    """光軸上で、カメラ側の面までが d になる TCP の目標（torso ← TCP）。

    R_tcp_box_face_normal: TCP 座標で見た、カメラに向けたい面の法線。
    """
    a = Rotation.from_rotvec([0, 0, ROLL]).apply([0., 1., 0.])  # 光学座標のスピンドル軸
    z = np.array([0., 0., 1.])
    x = np.array([1., 0, 0])
    u = R_tcp_box_face_normal - x * (R_tcp_box_face_normal @ x)
    u /= np.linalg.norm(u)
    R_opt_tcp = np.column_stack((a, -z, np.cross(a, -z))) @ np.column_stack((x, u, np.cross(x, u))).T
    along = a * (a @ (R_opt_tcp @ t_tcp_box))  # TCP から箱の中心までのスピンドル軸方向の成分
    p = np.array([0., 0., d + half]) - along
    return T_torso_opt @ pose(R_opt_tcp, p)


def self_check(body, q, T_tcp_box, size, spindle_degs=(0.,)):
    """左腕 q で箱を持ったとき（スピンドル角ごと）の自己干渉の余裕の最小と組。body=(関節角の dict, clearance)。"""
    from .body import spindle_rot
    from .self_collision import ARM_NAMES_LEFT, self_margin
    qd = dict(body[0], **dict(zip(ARM_NAMES_LEFT, (float(x) for x in q))))
    return min(self_margin(qd, body[1], ("left", spindle_rot(s) @ T_tcp_box, size, "left_suction_tcp"), limit=.06)
               for s in spindle_degs)


def plan_present(T_torso_opt, T_tcp_box, size, seed_q, K, image_wh, present_cfg, ik_cfg, ik=None, fk=None,
                 accept=None, body=None):
    """fk を渡すと、スピンドルの1回転で箱が胴体に入らないことも条件にする（入るなら 3 cm 遠ざけて解き直す）。
    body=(関節角の dict, clearance) を渡すと、提示の姿勢でスピンドルを1回転する間の自己干渉
    （腕・手・箱 と 胴体・頭・骨盤・脚・右腕。controller/self_collision.py）も条件にする。

    accept(plan) -> (bool, 理由) を渡すと、条件を満たす候補を余裕の大きい順に渡し、最初に通ったものを返す。
    """
    ik = ik or PresentIK()
    self_body = body
    target = present_cfg["face_distance_m"]
    lo, hi = present_cfg["face_distance_range_m"]
    push = present_cfg.get("rotation_push_m", .03)
    clearance = present_cfg.get("body_clearance_m", .005)
    distances = sorted(np.arange(lo, hi + 1e-9, .01), key=lambda d: abs(d - target))
    R_tb = T_tcp_box[:3, :3]
    normals = [s * R_tb[:, i] for i in (0, 1) for s in (1., -1.)]  # 箱の側面（±x、±y）
    reasons = []

    def attempt(n, d):
        half = size[0] / 2 if abs(n @ R_tb[:, 0]) > .5 else size[1] / 2
        goal = tcp_goal(T_torso_opt, n, T_tcp_box[:3, 3], d, half)
        q, ok, dist, angle = ik.solve(goal, np.asarray(seed_q, float), ik_cfg)
        if not ok:
            return None, "d=%.2f: IK 残差 %.1f mm / %.1f°" % (d, 1000 * dist, angle), False
        T_opt_tcp = inverse(T_torso_opt) @ ik.torso_from_tcp(q)
        views = face_views(T_opt_tcp, T_tcp_box, size, K, image_wh, present_cfg)
        if not all(v.ok for v in views):
            bad = [v for v in views if not v.ok][0]
            return None, ("d=%.2f: %d° の面が条件外（入射 %.0f°、余白 %.0f px、短辺 %.0f px、吸着面 %.0f°）"
                          % (d, bad.spindle_deg, bad.incidence_deg, bad.min_margin_px,
                             bad.short_side_px, bad.grip_angle_deg)), False
        body = -np.inf
        if fk is not None:
            body = sweep_intrusion(fk, T_tcp_box, size, q, clearance)
            if body > 0:
                return None, "d=%.2f: スピンドルを回すと箱が胴体に %.1f mm 入る" % (d, 1000 * body), True
        if self_body is not None:
            m, who = self_check(self_body, q, T_tcp_box, size, np.arange(0., 360., 30.))
            if m < 0:
                return None, "d=%.2f: スピンドルを回すと%sの余裕が %.1f mm" % (d, who, 1000 * m), True
        margin = float(np.min(np.minimum(q - ik.arm.bounds[0], ik.arm.bounds[1] - q)))
        return PresentPlan(True, "ok", q, float(d), ik.torso_from_tcp(q), views, margin, body_mm=1000 * body), "", False

    for d in distances:
        found = []
        for n in normals:
            plan, reason, hit_body = attempt(n, d)
            if plan is None and hit_body:
                reasons.append(reason)
                plan, reason, _ = attempt(n, d + push)  # 回転で胴体に当たるなら、光軸方向に遠ざける
                if plan is not None:
                    plan.pushed = True
            if plan is None:
                reasons.append(reason)
            else:
                found.append(plan)
        for plan in sorted(found, key=lambda p: -p.margin_rad):
            if accept is None:
                return plan
            ok, reason = accept(plan)
            if ok:
                return plan
            reasons.append("d=%.2f: %s" % (plan.face_distance_m, reason))
    return PresentPlan(False, reasons[-1] if reasons else "候補なし")


def plan_present_route(T_torso_opt, T_tcp_box, size, lift_q, down, side, K, image_wh, present_cfg, ik_cfg,
                       body=None):
    """持上げ位置から提示位置までの経路ごと計画する。箱が胴体に入らない経路だけを返す（返却は逆にたどる）。

    body=(関節角の dict, clearance) を渡すと、経路の間の自己干渉もない経路だけを返す。
    """
    from .pick import TorsoFK, line, make_ik
    fk, pik = TorsoFK(), PresentIK()
    ik = make_ik(down, side, ik_cfg)
    clearance = present_cfg.get("body_clearance_m", .005)
    lift_q = np.asarray(lift_q, float)
    down = np.asarray(down, float)
    start = ik.transform(lift_q)[0]
    reasons = []
    for raise_m in RAISE_CANDIDATES:
        try:
            raise_path = line(ik, lift_q, start, start - down * raise_m)
        except ValueError as exc:
            reasons.append("%.0f mm 上げられない: %s" % (1000 * raise_m, exc))
            continue

        def accept(plan):
            route = [lift_q] + raise_path + [plan.q]
            depth, _ = path_intrusion(fk, T_tcp_box, size, route, 0., clearance)
            if depth > 0:
                return False, "%.0f mm 上げてから運ぶ途中で、箱が胴体に %.1f mm 入る" % (1000 * raise_m, 1000 * depth)
            if body is not None:
                from .self_collision import ARM_NAMES_LEFT, path_self_margin
                states = [dict(body[0], **dict(zip(ARM_NAMES_LEFT, (float(x) for x in q)))) for q in route]
                held = ("left", T_tcp_box, size, "left_suction_tcp")
                m, who = path_self_margin(states, body[1], held, step=.05)
                if m < 0:
                    return False, "%.0f mm 上げてから運ぶ途中で、%sの余裕が %.1f mm" % (1000 * raise_m, who, 1000 * m)
            plan.route, plan.raise_m = route, raise_m
            plan.body_mm = max(plan.body_mm, 1000 * depth)
            return True, ""
        plan = plan_present(T_torso_opt, T_tcp_box, size, raise_path[-1], K, image_wh, present_cfg, ik_cfg,
                            ik=pik, fk=fk, accept=accept, body=body)
        if plan.ok:
            return plan
        reasons.append(plan.reason)
    return PresentPlan(False, "箱が胴体に当たらない提示の経路がない（%s）" % " / ".join(reasons[-3:]))
