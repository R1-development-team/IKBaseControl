"""荷札の山の検出（design §4）。ロボットは動かさない。

1. `labels.roi` の中で RGB を二値化し（明るい厚紙と机の差）、輪郭を minAreaRect で四角形に当てはめる。
2. 四角形の外側 10〜30 mm の帯の depth に机の面を当てはめ、内側へ 10 mm 縮めた範囲の depth の中央値との
   差を山の高さとする（0〜`labels.max_stack_m`）。
3. 4隅を山の上面（机の面を高さだけ持ち上げた平面）へ逆投影し、辺の長さが 60 × 90 mm に合うものを残す。
4. torso 座標の荷札座標（原点は上面中央、+z は UP、+y は長辺）を作る。長辺の 180° の2通りは
   `labels.preferred_yaw_deg` に近い方を選ぶ。
"""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Quad:
    rect: tuple  # cv2.minAreaRect の ((cx, cy), (w, h), angle)
    corners_px: np.ndarray  # (4, 2)。輪郭を4点で近似した隅（近似できなければ外接の長方形の隅）


@dataclass(frozen=True)
class StackView:
    """山1つの観測（optical 座標、m）。"""
    corners: np.ndarray  # 上面の4隅 (4, 3)
    center: np.ndarray
    long: np.ndarray  # 長辺の向き（単位ベクトル）
    normal: np.ndarray  # 机の面の法線（カメラ側を向く）
    height_m: float
    size_m: tuple  # (短辺, 長辺)


def find_quads(rgb, roi, threshold=0, min_area_px=400):
    """ROI の中の明るい四角形。threshold が 0 なら大津の二値化。"""
    x0, y0, x1, y1 = [int(v) for v in roi]
    gray = cv2.cvtColor(rgb[y0:y1, x0:x1], cv2.COLOR_RGB2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    flag = cv2.THRESH_BINARY | (cv2.THRESH_OTSU if threshold <= 0 else 0)
    _, mask = cv2.threshold(gray, threshold, 255, flag)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    found = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = found[0] if len(found) == 2 else found[1]
    quads = []
    for c in contours:
        if cv2.contourArea(c) < min_area_px:
            continue
        rect = cv2.minAreaRect(c)
        if cv2.contourArea(c) < .8 * rect[1][0] * rect[1][1]:  # 四角形でない（重なった山など）
            continue
        corners = cv2.boxPoints(rect)
        hull = cv2.convexHull(c)
        poly = cv2.approxPolyDP(hull, .02 * cv2.arcLength(hull, True), True).reshape(-1, 2)
        if len(poly) == 4:  # 斜めから見ると台形に写るので、外接の長方形より4点の多角形の隅を使う
            corners = poly.astype(np.float32)
        rect = ((rect[0][0] + x0, rect[0][1] + y0), rect[1], rect[2])
        quads.append(Quad(rect, corners + np.float32([x0, y0])))
    return quads


def _mask(shape, rect, grow_px):
    (cx, cy), (w, h), a = rect
    mask = np.zeros(shape[:2], np.uint8)
    if w + 2 * grow_px > 1 and h + 2 * grow_px > 1:
        pts = cv2.boxPoints(((cx, cy), (w + 2 * grow_px, h + 2 * grow_px), a))
        cv2.fillPoly(mask, [np.rint(pts).astype(np.int32)], 1)
    return mask.astype(bool)


def points(depth_mm, K, mask):
    """mask の画素の3次元点（optical、m）。depth が 0 の画素は除く。"""
    v, u = np.nonzero(mask & (depth_mm > 0))
    z = depth_mm[v, u].astype(float) / 1000.
    return np.c_[(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z]


def fit_plane(P):
    """最小二乗の平面 (法線, n·p = d)。法線はカメラ側（−z の成分が負にならない向き）。"""
    c = P.mean(axis=0)
    n = np.linalg.svd(P - c, full_matrices=False)[2][2]  # full だと点の数の2乗の行列を作る
    if n[2] > 0:
        n = -n
    return n, float(n @ c)


def fit_plane_robust(P, tol_m=.003, tries=200):
    """外れ値（台の外の机や側面）に強い平面（RANSAC）。いちばん多くの点が tol_m 以内に入る平面に当てはめ直す。"""
    rng = np.random.default_rng(0)
    best, best_n = None, -1
    for _ in range(tries):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        count = int(np.count_nonzero(np.abs((P - a) @ n) < tol_m))
        if count > best_n:
            best, best_n = (n, a), count
    if best is None:
        return fit_plane(P)
    n, a = best
    return fit_plane(P[np.abs((P - a) @ n) < tol_m])


def ray_plane(K, px, n, d):
    ray = np.array([(px[0] - K[0, 2]) / K[0, 0], (px[1] - K[1, 2]) / K[1, 1], 1.])
    return ray * d / (n @ ray)


def measure(quad, depth_mm, K, cfg):
    """四角形1つを山として測る。合わなければ (None, 理由)。"""
    (cx, cy), (w, h), _ = quad.rect
    z = depth_mm[int(round(cy)), int(round(cx))] / 1000.
    inner_mask = _mask(depth_mm.shape, quad.rect, 0)
    inner = points(depth_mm, K, inner_mask)
    if not z > 0:
        z = float(np.median(inner[:, 2])) if len(inner) else 0.
    if not z > 0:
        return None, "depth がない"
    px_per_m = K[0, 0] / z
    shrink = _mask(depth_mm.shape, quad.rect, -.010 * px_per_m)
    band = _mask(depth_mm.shape, quad.rect, .030 * px_per_m) & ~_mask(depth_mm.shape, quad.rect, .010 * px_per_m)
    top, desk = points(depth_mm, K, shrink), points(depth_mm, K, band)
    if len(top) < 20 or len(desk) < 50:
        return None, "depth の点が足りない（上面 %d、机 %d）" % (len(top), len(desk))
    n, d = fit_plane_robust(desk)  # 帯は台の外（机、台の側面）にかかることがある
    height = float(np.clip(np.median(top @ n - d), 0., cfg["max_stack_m"]))  # n はカメラ側なので、上の点ほど n·p が大きい
    corners = np.array([ray_plane(K, p, n, d + height) for p in quad.corners_px])
    edges = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
    short, long_ = sorted(((edges[0] + edges[2]) / 2, (edges[1] + edges[3]) / 2))
    want, tol = cfg["size_m"], cfg["size_tol_m"]
    if abs(short - want[0]) > tol or abs(long_ - want[1]) > tol:
        return None, "寸法 %.0f × %.0f mm" % (1000 * short, 1000 * long_)
    i = 0 if edges[0] + edges[2] > edges[1] + edges[3] else 1
    direction = corners[i + 1] - corners[i]
    return StackView(corners, corners.mean(axis=0), direction / np.linalg.norm(direction), n, height,
                     (short, long_)), "ok"


@dataclass(frozen=True)
class StackInTorso:
    center: np.ndarray
    up: np.ndarray
    long: np.ndarray
    height_m: float
    corners: np.ndarray


def to_torso(view, T_torso_optical, up, preferred_yaw_deg):
    R, t = T_torso_optical[:3, :3], T_torso_optical[:3, 3]
    long = R @ view.long
    long = long - (long @ up) * up
    long /= np.linalg.norm(long)
    yaw = np.radians(preferred_yaw_deg)
    x = np.array([1., 0., 0.]) - up[0] * up  # torso の x を水平面へ
    x /= np.linalg.norm(x)
    preferred = np.cos(yaw) * x + np.sin(yaw) * np.cross(up, x)
    if long @ preferred < 0:
        long = -long
    return StackInTorso(R @ view.center + t, up, long, view.height_m, view.corners @ R.T + t)


class StackTracker:
    """3つの山が stable_frames 続けて stable_tol_m 以内に留まったら採用する。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.history = []

    def update(self, stacks):
        """stacks は StackInTorso の列。採用したら torso の y の大きい順に並べた列、まだなら None と理由。"""
        n = len(self.cfg["stack_order"])
        if len(stacks) != n:
            self.history = []
            return None, "山が %d 個（%d 個のはず）" % (len(stacks), n)
        stacks = sorted(stacks, key=lambda s: -s.center[1])
        if self.history:
            last = self.history[-1]
            if max(np.linalg.norm(a.center - b.center) for a, b in zip(stacks, last)) > self.cfg["stable_tol_m"]:
                self.history = []
        self.history.append(stacks)
        if len(self.history) < self.cfg["stable_frames"]:
            return None, "安定待ち %d/%d" % (len(self.history), self.cfg["stable_frames"])
        return stacks, "ok"


def name_stacks(stacks, order):
    """torso の y の大きい順（ロボットから見て左から）の山に order の名前を付ける。"""
    return dict(zip(order, stacks))
