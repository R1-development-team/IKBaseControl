"""関節空間の経路を、最短（直線）から始めて、箱と机を避けるように曲げる（TrajOpt 風のペナルティ法）。

変数は両端（開始姿勢と目標）を除く K-2 個の経路点。最小化するのは
    Σ |q[i+1] - q[i]|²                       … 経路を短く、点の間隔をそろえる（初期値の直線が最小）
  + μ² Σ_姿勢 Σ_点 max(0, safe - 余裕)²       … 障害物（箱・机の OBB）に safe より近づいた分
姿勢は経路点と、隣り合う点の中点の両方で見る。μ を段階的に上げ（3 → 30 → 300）、そのたびに
細かい形状で、点の間を 0.05 rad ごとに埋めた経路の干渉を確かめ、通ったところで止める。
最適化は粗い形状（点が少ない）で行い、Jacobian は疎（経路点 i は姿勢 i-1, i, i+1 の残差にしか効かない）として
有限差分の回数を減らす。
"""
import time

import numpy as np
from scipy.optimize import least_squares

from .clearance import joint_path, path_clearance, penalties

MU = (3., 30., 300.)
SAFE = .015  # 粗い形状で、clearance に加えて空ける距離 [m]
SPACING = .12  # 経路点の間隔の目安 [rad]


def densify(path, step=.05):
    out = [np.asarray(path[0], float)]
    for b in path[1:]:
        out += joint_path(out[-1], b, step)
    return out


def resample(path, k):
    """経路を、関節空間の長さに沿って k 点に取り直す（両端を含む）。"""
    pts = np.asarray(path, float)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    cum = np.r_[0., np.cumsum(seg)]
    if cum[-1] <= 0:
        return np.repeat(pts[:1], k, axis=0)
    s = np.linspace(0, cum[-1], k)
    return np.array([np.interp(s, cum, pts[:, j]) for j in range(pts.shape[1])]).T


def optimize(coarse, fine, obstacles, q0, q1, bounds, init=None, deadline=None):
    """q0 → q1 の、障害物を避ける経路（q0 を除く点の列）。見つからなければ None。

    init はほかの初期値（経路の点の列）。渡さなければ直線から始める。
    deadline（time.monotonic の時刻）を過ぎたら、次の μ の段に進まずにあきらめる。
    """
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    base = [q0, q1] if init is None else [q0] + [np.asarray(q, float) for q in init] + [q1]
    length = float(np.sum(np.linalg.norm(np.diff(np.asarray(base), axis=0), axis=1)))
    k = int(np.clip(np.ceil(length / SPACING) + 1, 8, 40))
    Q = resample(base, k)
    n, dof = k - 2, len(q0)
    lo, hi = bounds[0] + 1e-3, bounds[1] - 1e-3
    x0 = np.clip(Q[1:-1], lo, hi).ravel()
    eps = 1e-4

    def full(x):
        return np.vstack([q0, x.reshape(n, dof), q1])

    def residual(x, mu):
        P = full(x)
        pen = penalties(coarse, obstacles, np.vstack([P[1:-1], (P[:-1] + P[1:]) / 2]), SAFE)
        return np.r_[np.diff(P, axis=0).ravel(), mu * pen]

    # smooth の項の Jacobian（定数）
    J_smooth = np.zeros(((k - 1) * dof, n * dof))
    for i in range(k - 1):  # P[i+1] - P[i]
        for j in range(dof):
            if i + 1 <= n:
                J_smooth[i * dof + j, i * dof + j] = 1.
            if i >= 1:
                J_smooth[i * dof + j, (i - 1) * dof + j] = -1.

    def jac(x, mu):
        """障害物の項は、関係する姿勢（経路点 i と、その前後の中点）だけを動かした差分を、まとめて評価する。"""
        P = full(x)
        W, M = P[1:-1], (P[:-1] + P[1:]) / 2
        E = np.eye(dof) * eps
        Wp = (W[:, None, :] + E[None]).reshape(-1, dof)  # 経路点 i を関節 j だけ動かす
        Mp = (M[:, None, :] + E[None] / 2).reshape(-1, dof)  # 中点は両端の片方が動くと半分動く
        pen = penalties(coarse, obstacles, np.vstack([W, M, Wp, Mp]), SAFE)
        w0, m0 = pen[:n], pen[n:n + k - 1]
        dw = (pen[n + k - 1:n + k - 1 + n * dof].reshape(n, dof) - w0[:, None]) / eps
        dm = (pen[n + k - 1 + n * dof:].reshape(k - 1, dof) - m0[:, None]) / eps
        J = np.zeros((n + k - 1, n * dof))
        for i in range(n):
            J[i, i * dof:(i + 1) * dof] = dw[i]
        for i in range(k - 1):  # 中点 i は P[i] と P[i+1]（内部の点だけが変数）
            if i >= 1:
                J[n + i, (i - 1) * dof:i * dof] = dm[i]
            if i + 1 <= n:
                J[n + i, i * dof:(i + 1) * dof] = dm[i]
        return np.vstack([J_smooth, mu * J])

    x = x0
    for mu in MU:
        fit = least_squares(residual, x, jac=jac, args=(mu,), bounds=(np.tile(lo, n), np.tile(hi, n)),
                            max_nfev=50, ftol=1e-6, xtol=1e-6)
        x = fit.x
        path = list(full(x)[1:])
        if path_clearance(fine, obstacles, densify([q0] + path)[1:]) >= 0:
            return path
        if deadline is not None and time.monotonic() > deadline:
            return None
    return None
