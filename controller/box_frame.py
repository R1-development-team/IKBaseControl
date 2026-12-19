"""カメラで見た箱を torso 座標に直し、上面の法線を +z にした箱座標を作る。"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class BoxInTorso:
    T: np.ndarray  # torso ← box（4x4）。+z が上面の法線
    size: np.ndarray  # 箱座標 x, y, z の辺の長さ [m]
    desk_gap: float  # 箱の底面の中心と机の平面の距離 [m]（机がなければ nan）
    desk_tags: tuple = ()  # 机の AprilTag の中心（torso 座標、m）。机の広さを決めるのに使う

    @property
    def top_center(self):
        return self.T[:3, 3] + self.T[:3, 2] * self.size[2] / 2


def upright(R_box, size, up):
    """上向き up にもっとも近い箱の軸を +z にした右手系の回転と、並べ替えた寸法。"""
    k = int(np.argmax(np.abs(up @ R_box)))
    z = R_box[:, k] * np.sign(up @ R_box[:, k])
    i = (k + 1) % 3
    x = R_box[:, i]
    y = np.cross(z, x)
    return np.column_stack((x, y, z)), np.array([size[i], size[(k + 2) % 3], size[k]])


def box_in_torso(view, T_torso_optical, T_torso_pelvis, height=None):
    """view は perception.BoxView（head_optical 座標、m）。

    height を渡すと、上面の位置と向きはそのままに、高さを既知の値に置き換える。
    カメラが真上近くから見ると側面がほとんど写らず、測った高さが小さく出るため。
    """
    up = T_torso_pelvis[:3, :3] @ np.array([0., 0., 1.])
    R_opt, t_opt = T_torso_optical[:3, :3], T_torso_optical[:3, 3]
    R, size = upright(R_opt @ view.R, view.size, up)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, R_opt @ view.t + t_opt
    if height is not None:
        top = T[:3, 3] + R[:, 2] * size[2] / 2
        size = np.array([size[0], size[1], height])
        T[:3, 3] = top - R[:, 2] * height / 2
    gap = float("nan")
    if view.desk_normal is not None:
        bottom = T[:3, 3] - R[:, 2] * size[2] / 2  # torso 座標
        bottom_opt = R_opt.T @ (bottom - t_opt)
        gap = abs(float(view.desk_normal @ bottom_opt) - view.desk_offset)
    tags = tuple(R_opt @ np.asarray(p) + t_opt for p in (view.desk_tags or {}).values())
    return BoxInTorso(T, size, gap, tags)


class Acceptance:
    """連続 stable_frames フレームで位置が stable_tol_m 以内、上面の寸法と机との距離が許容内なら採用する。"""

    def __init__(self, cfg, expected_size_m):
        self.cfg, self.expected = cfg, np.asarray(expected_size_m, float)  # x, y, z（z が高さ）
        self.history = []

    def reason(self, box):
        if np.max(np.abs(np.sort(box.size[:2]) - np.sort(self.expected[:2]))) > self.cfg["size_tol_m"]:
            return "size %s" % np.round(box.size, 3)
        if not np.isfinite(box.desk_gap):
            return "no desk plane"
        if box.desk_gap > self.cfg["desk_tol_m"]:
            return "desk gap %.3f m" % box.desk_gap
        return ""

    def update(self, box):
        """採用できたら平均の BoxInTorso を返す。まだなら None と理由。"""
        why = "no box" if box is None else self.reason(box)
        if why:
            self.history = []
            return None, why
        if self.history and np.linalg.norm(box.T[:3, 3] - self.history[-1].T[:3, 3]) > self.cfg["stable_tol_m"]:
            self.history = []
        self.history.append(box)
        if len(self.history) < self.cfg["stable_frames"]:
            return None, "stabilizing %d/%d" % (len(self.history), self.cfg["stable_frames"])
        T = self.history[-1].T.copy()
        T[:3, 3] = np.mean([b.T[:3, 3] for b in self.history], axis=0)
        size = np.mean([b.size for b in self.history], axis=0)
        tags = max((b.desk_tags for b in self.history), key=len)
        return BoxInTorso(T, size, float(np.mean([b.desk_gap for b in self.history])), tags), "accepted"
