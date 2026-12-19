"""頭部カメラの代わり: 物体の直方体に光線を当てて、RGB と RGB に位置合わせした depth（mm）を描く。"""
from collections import namedtuple
import time

import numpy as np

Frame = namedtuple("Frame", "stamp_ns frame_id rgb depth K")  # runtime/ros_camera.py の Frame と同じ形

BACKGROUND = (20, 20, 25)


def render(solids, T_pel_opt, K, size):
    """solids（pelvis）を T_pel_opt のカメラで描く。(rgb uint8, depth uint16 mm)。"""
    w, h = size
    v, u = np.mgrid[0:h, 0:w]
    d_opt = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones((h, w))], -1).reshape(-1, 3)
    origin = T_pel_opt[:3, 3]
    dirs = d_opt @ T_pel_opt[:3, :3].T  # optical の z = 1 の長さなので、交点の t がそのまま depth
    best = np.full(len(dirs), np.inf)
    rgb = np.empty((len(dirs), 3), np.uint8)
    rgb[:] = BACKGROUND
    shade = np.ones(len(dirs))
    for s in solids:
        R, c, half = s.T[:3, :3], s.T[:3, 3], np.asarray(s.size, float) / 2
        o = R.T @ (origin - c)
        d = dirs @ R
        with np.errstate(divide="ignore", invalid="ignore"):
            t1, t2 = (-half - o) / d, (half - o) / d
        lo, hi = np.minimum(t1, t2), np.maximum(t1, t2)
        lo = np.where(np.isnan(lo), -np.inf, lo)
        hi = np.where(np.isnan(hi), np.inf, hi)
        near, far = lo.max(1), hi.min(1)
        hit = (near <= far) & (near > 0) & (near < best)
        if not hit.any():
            continue
        best[hit] = near[hit]
        rgb[hit] = s.color
        axis = lo[hit].argmax(1)  # 当たった面（上面を明るく、側面を暗く）
        shade[hit] = np.where(axis == 2, 1., .7)
    rgb = (rgb * shade[:, None]).clip(0, 255).astype(np.uint8)
    depth = np.where(np.isfinite(best), np.round(best * 1000.), 0).clip(0, 65535).astype(np.uint16)
    return rgb.reshape(h, w, 3), depth.reshape(h, w)


class SimCamera:
    def __init__(self, scene, bridge, K, size, hand_pose):
        from controller.g1_kinematics import TorsoFrames
        self.scene, self.bridge, self.K, self.size = scene, bridge, np.asarray(K, float), tuple(size)
        self.hand_pose = hand_pose  # () → T_pel_H
        self.frames_ = TorsoFrames()

    def T_pel_opt(self, waist):
        Tp = self.frames_.torso_from_pelvis(waist)
        return np.linalg.inv(Tp) @ self.frames_.torso_from_optical()

    def next(self, timeout=1.0):
        sample = self.bridge.latest()
        rgb, depth = render(self.scene.solids(self.hand_pose()), self.T_pel_opt(sample.waist), self.K, self.size)
        return Frame(time.monotonic_ns(), "sim_head_optical", rgb, depth, self.K.copy())

    def close(self):
        pass
