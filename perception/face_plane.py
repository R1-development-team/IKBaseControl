"""depth 画像の多角形の内側に平面を当てはめ、カメラ（光学座標）から見た面の法線を求める。

最初の1面をカメラに正対させるときに使う。多角形は FK と T_tcp_box から予測した面の4隅
（runtime が縮めて渡す）。ロボットを動かさない。
"""
from typing import NamedTuple, Optional

import cv2
import numpy as np

MIN_POINTS = 300


class Plane(NamedTuple):
    normal: np.ndarray  # 光学座標の単位法線。カメラ側（-z 寄り）を向く
    center: np.ndarray  # 当てはめた点の重心 [m]
    points: int
    rms_m: float


def fit_face_plane(depth_mm, K, polygon_px, max_depth_m=1.5) -> Optional[Plane]:
    """polygon_px: (N, 2) の画素の多角形。点が足りなければ None。"""
    h, w = depth_mm.shape
    mask = np.zeros((h, w), np.uint8)
    cv2.fillPoly(mask, [np.round(np.asarray(polygon_px, float)).astype(np.int32)], 1)
    v, u = np.nonzero(mask)
    z = depth_mm[v, u].astype(float) / 1000.
    keep = (z > 0) & (z < max_depth_m)
    if keep.sum() < MIN_POINTS:
        return None
    u, v, z = u[keep], v[keep], z[keep]
    pts = np.c_[(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z]
    for _ in range(2):  # 1回当てはめ、外れた点（手や縁）を除いてもう一度
        c = pts.mean(axis=0)
        n = np.linalg.svd(pts - c, full_matrices=False)[2][2]
        r = (pts - c) @ n
        mad = np.median(np.abs(r - np.median(r))) + 1e-4
        inl = np.abs(r) < 3 * 1.4826 * mad
        if inl.sum() < MIN_POINTS:
            break
        pts = pts[inl]
    c = pts.mean(axis=0)
    n = np.linalg.svd(pts - c, full_matrices=False)[2][2]
    if n @ c > 0:
        n = -n
    rms = float(np.sqrt(np.mean(((pts - c) @ n) ** 2)))
    return Plane(n, c, len(pts), rms)
