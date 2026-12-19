"""腰ピッチの初期姿勢の目標と、可動範囲の確認。"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class PostureCheck:
    ok: bool
    reason: str
    pitch_target: float  # rad
    pitch_margin: float  # URDF の可動範囲までの余裕 [rad]
    camera_down_deg: float  # 曲げた後の光軸の俯角（参考）


def plan_posture(kin, waist_q, pitch_rad):
    """腰 yaw・roll は計測値のまま、ピッチだけを pitch_rad にする。"""
    lo, hi = kin.waist_bounds[0][2], kin.waist_bounds[1][2]
    margin = float(min(pitch_rad - lo, hi - pitch_rad))
    target = np.array([waist_q[0], waist_q[1], pitch_rad])
    down = float(np.degrees(np.arcsin(-kin.pelvis_from_optical(target)[2, 2])))
    ok = margin >= 0
    return PostureCheck(ok, "ok" if ok else "腰ピッチの目標が URDF の可動範囲外",
                        float(pitch_rad), margin, down)


class Settle:
    """誤差が許容差内に settle_s 続いたら True を返す。"""

    def __init__(self, tolerance, settle_s):
        self.tolerance, self.settle_s = tolerance, settle_s
        self.since = None

    def update(self, error, now_s):
        if abs(error) > self.tolerance:
            self.since = None
            return False
        if self.since is None:
            self.since = now_s
        return now_s - self.since >= self.settle_s
