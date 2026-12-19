"""present: 持ち上げた箱を傾けて側面を頭部カメラに正対させる姿勢を、IK で求める。

box_picking_R1 の G1InspectionIK.present と同じ形にする。
- スピンドル軸（TCP の +X）を光軸と直交させる。向きは「画像の下向き」を光軸まわりに -88° 回したもの
- スピンドル軸を光軸上に置き、カメラ側の面までの距離を d にする
- どの側面をカメラに向けるか（4通り）と d（範囲内）を試し、IK が解けて4面とも見える条件を満たすものを選ぶ
座標はすべて torso。カメラは torso に固定なので、腰の角度によらない。
"""
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .g1_kinematics import URDF, TorsoFrames, inverse, pose
from .top_ik import TopIK

ROLL = np.radians(-88.)  # box_picking_R1 と同じ。手先を視野の外に出す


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


def plan_present(T_torso_opt, T_tcp_box, size, seed_q, K, image_wh, present_cfg, ik_cfg, ik=None):
    ik = ik or PresentIK()
    target = present_cfg["face_distance_m"]
    lo, hi = present_cfg["face_distance_range_m"]
    distances = sorted(np.arange(lo, hi + 1e-9, .01), key=lambda d: abs(d - target))
    R_tb = T_tcp_box[:3, :3]
    normals = [s * R_tb[:, i] for i in (0, 1) for s in (1., -1.)]  # 箱の側面（±x、±y）
    reasons = []
    for d in distances:
        best = None
        for n in normals:
            half = size[0] / 2 if abs(n @ R_tb[:, 0]) > .5 else size[1] / 2
            goal = tcp_goal(T_torso_opt, n, T_tcp_box[:3, 3], d, half)
            q, ok, dist, angle = ik.solve(goal, np.asarray(seed_q, float), ik_cfg)
            if not ok:
                reasons.append("d=%.2f: IK 残差 %.1f mm / %.1f°" % (d, 1000 * dist, angle))
                continue
            T_opt_tcp = inverse(T_torso_opt) @ ik.torso_from_tcp(q)
            views = face_views(T_opt_tcp, T_tcp_box, size, K, image_wh, present_cfg)
            if not all(v.ok for v in views):
                bad = [v for v in views if not v.ok][0]
                reasons.append("d=%.2f: %d° の面が条件外（入射 %.0f°、余白 %.0f px、短辺 %.0f px、吸着面 %.0f°）"
                               % (d, bad.spindle_deg, bad.incidence_deg, bad.min_margin_px,
                                  bad.short_side_px, bad.grip_angle_deg))
                continue
            margin = float(np.min(np.minimum(q - ik.arm.bounds[0], ik.arm.bounds[1] - q)))
            plan = PresentPlan(True, "ok", q, float(d), ik.torso_from_tcp(q), views, margin)
            if best is None or margin > best.margin_rad:
                best = plan
        if best is not None:
            return best
    return PresentPlan(False, reasons[-1] if reasons else "候補なし")
