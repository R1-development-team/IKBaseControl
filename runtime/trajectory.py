"""関節の経路を、止まらずに1本の軌道としてたどる。

経路点ごとに「着くまで待つ」と、点のたびに減速して速度がむらになる。ここでは経路全体の長さ
（関節ごとの差の最大 = ∞ノルム）に台形の速度で進む位置を決め、その位置の関節角を 100 Hz で指令する。
∞ノルムで速さを決めるので、どの関節も `arm.max_speed_rad_s × SPEED_RATIO` を超えない
（`rt/arm_sdk` の書き手の関節ごとの速度制限に掛からず、指令した経路のとおりに動く）。
最後だけ、目標に入って止まるのを待つ。
"""
import time

import numpy as np

SPEED_RATIO = .8
ACCEL = .4  # [rad/s^2]


def profile(length, v, a):
    """台形（短ければ三角）の速度で length 進む時間と、時刻 t の位置を返す関数。"""
    if length <= 0:
        return 0., lambda t: 0.
    t_acc = v / a
    if a * t_acc ** 2 >= length:  # 三角
        t_acc = np.sqrt(length / a)
        v = a * t_acc
    cruise = (length - a * t_acc ** 2) / v
    total = 2 * t_acc + cruise

    def s(t):
        t = min(max(t, 0.), total)
        if t < t_acc:
            return .5 * a * t * t
        if t < t_acc + cruise:
            return .5 * a * t_acc ** 2 + v * (t - t_acc)
        r = total - t
        return length - .5 * a * r * r
    return total, s


def sampler(points):
    pts = np.asarray(points, float)
    seg = np.max(np.abs(np.diff(pts, axis=0)), axis=1) if len(pts) > 1 else np.zeros(0)
    cum = np.r_[0., np.cumsum(seg)]

    def at(s):
        i = int(np.clip(np.searchsorted(cum, s, side="right") - 1, 0, max(len(seg) - 1, 0)))
        if not len(seg) or seg[i] <= 0:
            return pts[min(i + 1, len(pts) - 1)] if len(seg) else pts[0]
        u = np.clip((s - cum[i]) / seg[i], 0., 1.)
        return pts[i] + u * (pts[i + 1] - pts[i])
    return float(cum[-1]), at


def follow(ctx, path, tol, settle_s=0., speed_ratio=SPEED_RATIO, accel=ACCEL):
    """いまの関節角から path を1本の軌道としてたどり、最後の点で止まるのを待つ。"""
    from .approach import move
    path = [np.asarray(q, float) for q in path]
    if not path:
        return 0.
    from .self_guard import check
    check(ctx, "left", path, what="左腕の経路")  # 自己干渉があれば動かさない
    bridge = ctx.bridge
    length, at = sampler([np.asarray(bridge.latest().arm, float)] + path)
    total, s = profile(length, speed_ratio * ctx.cfg.control.arm_speed, accel)
    t0 = time.monotonic()
    while True:
        t = time.monotonic() - t0
        bridge.set_targets(arm=at(s(t)))
        if bridge.fault:
            raise RuntimeError(bridge.fault)
        if t >= total:
            break
        time.sleep(.01)
    return move(ctx, path[-1], tol, settle_s)

