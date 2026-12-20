"""取る・貼るで共通の右手の動き: 右腕の軌道、マーカーでの水平合わせ、押し付け・保持・持上げ、画像の保存、戻り。"""
import time

import cv2
import numpy as np

from controller.clearance import joint_path
from controller.label import converged, correction
from . import offload
from .trajectory import ACCEL, SPEED_RATIO, profile, sampler


def move(ctx, q, tol, settle_s=0., timeout=None):
    """右腕の目標を q にし、関節の誤差が tol 以内に settle_s とどまるまで待つ。"""
    from controller.waist import Settle
    bridge = ctx.bridge
    bridge.set_targets(right_arm=q)
    start = np.asarray(bridge.latest().right_arm)
    if timeout is None:
        timeout = np.max(np.abs(np.asarray(q) - start)) / ctx.cfg.control.arm_speed + 5.
    settle, deadline = Settle(tol, settle_s), time.monotonic() + timeout
    while True:
        error = float(np.max(np.abs(np.asarray(bridge.latest().right_arm) - q)))
        if settle.update(error, time.monotonic()):
            return error
        if time.monotonic() > deadline:
            raise RuntimeError("右腕が目標に入らない（関節の誤差 %.3f rad）" % error)
        time.sleep(.01)


def follow(ctx, path, tol=None, settle_s=None, speed_ratio=SPEED_RATIO, accel=ACCEL):
    """runtime/trajectory.py の follow の右腕版。いまの右腕から path を1本の軌道としてたどり、最後の点で止まるのを待つ。"""
    ik = ctx.cfg["ik"]
    tol = ik["joint_tol_rad"] if tol is None else tol
    settle_s = ik["settle_s"] if settle_s is None else settle_s
    path = [np.asarray(q, float) for q in path]
    if not path:
        return 0.
    from .self_guard import check
    check(ctx, "right", path, what="右腕の経路")  # 自己干渉があれば動かさない
    bridge = ctx.bridge
    length, at = sampler([np.asarray(bridge.latest().right_arm, float)] + path)
    total, s = profile(length, speed_ratio * ctx.cfg.control.arm_speed, accel)
    t0 = time.monotonic()
    while True:
        t = time.monotonic() - t0
        bridge.set_targets(right_arm=at(s(t)))
        if bridge.fault:
            raise RuntimeError(bridge.fault)
        if t >= total:
            break
        time.sleep(.01)
    return move(ctx, path[-1], tol, settle_s)


def snapshot(ctx, name, draw=None):
    """runs/<時刻>/<箱の判定>_<name>_<i>.png に capture.frames 枚（capture.interval_s 間隔）保存し、パスの列を返す。

    draw(rgb, frame) を渡すと、描き込んだ画像を保存する。保存したパスは ctx.record["images"] にも残す。
    """
    if ctx.run_dir is None:
        return []
    c = ctx.cfg.raw.get("capture", {})
    paths = []
    for i in range(int(c.get("frames", 3))):
        if i:
            time.sleep(float(c.get("interval_s", .2)))
        frame = ctx.camera().next(timeout=2.)
        rgb = frame.rgb.copy()
        if draw is not None:
            draw(rgb, frame)
        path = ctx.run_dir / ("%s_%s_%d.png" % (ctx.box_class, name, i + 1))
        cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        paths.append(path)
    print("画像を保存: %s（%d 枚）" % (ctx.run_dir / ("%s_%s_*.png" % (ctx.box_class, name)), len(paths)))
    ctx.record.setdefault("images", {})[name] = [str(p) for p in paths]
    return paths


def measure_E(ctx):
    """marker.frames フレームで E = T_meas · T_fk⁻¹ の中央値。マーカーが見えなければ None。"""
    from perception.hand_marker import MarkerPose
    from . import plans
    m = ctx.cfg["marker"]
    T_marker_H = ctx.cfg.T_marker_H
    marker = MarkerPose(m["dictionary"], T_marker_H, m["size_m"])
    solver = plans.ik(ctx.cfg.raw)
    camera, frames = ctx.camera(), ctx.frames()
    meas, fk, deadline = [], [], time.monotonic() + m["timeout_s"]
    while len(meas) < m["frames"] and time.monotonic() < deadline:
        frame = camera.next(timeout=2.)
        seen = marker.estimate(frame.rgb, frame.K)
        if not seen:
            continue
        T_opt, _ = frames.at(frame)
        H_fk = solver.H(np.asarray(ctx.bridge.latest().right_arm))
        for i, T_opt_marker in seen.items():  # 見えたマーカーごとに H を1つ測る
            meas.append(T_opt @ T_opt_marker @ T_marker_H[i])
            fk.append(H_fk)
    if len(meas) < max(3, m["frames"] // 2):
        return None
    return correction(meas, fk)


def align(ctx, stage, replan, plan):
    """予備位置でマーカーを測り、補正した目標で解き直して予備位置へ動き直す。収束した E と計画を返す。

    replan(E) は補正した目標の計画を返す（別プロセスで解く）。marker.T_marker_H がなければ補正しない。
    """
    m = ctx.cfg["marker"]
    if ctx.cfg.T_marker_H is None:
        print("[%s] marker.T_marker_H がないので、マーカーの補正はしない" % stage)
        return None, plan
    E_prev = None
    for i in range(m["max_iters"]):
        E = measure_E(ctx)
        if E is None:
            raise RuntimeError("右手のマーカーが見えない（%d フレーム中の半分未満）" % m["frames"])
        from scipy.spatial.transform import Rotation
        print("[%s] マーカーの補正 %d: 回転 %.2f°、並進 %.1f mm" % (
            stage, i + 1, np.degrees(Rotation.from_matrix(E[:3, :3]).magnitude()), 1000 * np.linalg.norm(E[:3, 3])))
        if E_prev is not None and converged(E_prev, E, m["converge_deg"], m["converge_m"]):
            return E, plan
        new = offload.call(replan, E)
        if not new.ok:
            raise RuntimeError("補正した目標が解けない: %s" % new.reason)
        q_pre = new.solutions["pre"].q
        walk(ctx, joint_path(ctx.bridge.latest().right_arm, q_pre), speed_ratio=.3)
        plan, E_prev = new, E
    print("[%s] %d 回で E の変化が収束しない。最後の補正のまま進む" % (stage, m["max_iters"]))
    return E_prev, plan


def press_and_lift(ctx, plan, hold_s, speed_ratio, stage=None):
    """予備位置 → 押し付けの下端（H の直線）、保持、持上げ（H の直線）。stage を渡すと押し付ける前に撮る。"""
    if stage is not None:
        snapshot(ctx, stage + "_pre")
    walk(ctx, plan.press, speed_ratio=speed_ratio)
    time.sleep(hold_s)
    walk(ctx, plan.lift, speed_ratio=speed_ratio)


def walk(ctx, path, **kw):
    """path をたどり、通った姿勢を ctx.trail に足す（戻りは ctx.trail を逆にたどる）。"""
    follow(ctx, path, **kw)
    ctx.trail.extend(np.asarray(q, float) for q in path)


def return_to_start(ctx):
    """通った経路を逆にたどって開始姿勢へ戻る。"""
    if len(ctx.trail) > 1:
        print("通った経路を逆にたどって開始姿勢へ戻る")
        follow(ctx, list(reversed(ctx.trail))[1:])
        ctx.trail = ctx.trail[:1]
