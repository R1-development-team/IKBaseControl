"""posture の工程: 腰を曲げ始めの角度から少しずつ曲げ、頭のカメラ（D435i）の FOV に箱が収まったところで止める。

- `waist.pitch_deg` から `waist.step_deg` ずつ、`waist.max_pitch_deg`（上限 10°）まで曲げる。
- 各角度で止まったら、`waist.look_s` の間カメラで箱を探す。箱の8隅が画像の縁から `waist.fov_margin_px`
  以上内側に `waist.look_frames` 枚続けて写れば、その角度で止める。
- 曲げている間と止まっている間、IMU（pelvis）を見る。曲げ始める前からの roll / pitch の変化が
  `waist.max_tilt_change_deg` を超える、または角速度が `waist.max_gyro_rad_s` を超えたら、バランスが取れて
  いないとして、直前の安定していた角度へ戻して止める。
- 上限まで曲げても箱が見えない、またはバランスで止まったら、工程を止める（IK には進まない）。
"""
import math
import time

import cv2
import numpy as np

from controller.waist import Settle, plan_posture
from robot_io.g1_upper import UpperBody


class Unbalanced(RuntimeError):
    pass


def imu_baseline(bridge, seconds=.5):
    rpy, deadline = [], time.monotonic() + seconds
    while time.monotonic() < deadline:
        rpy.append(bridge.latest().imu_rpy[:2])
        time.sleep(.01)
    return np.median(np.asarray(rpy), axis=0)


def balance_error(sample, base, w):
    tilt = np.degrees(np.max(np.abs(np.asarray(sample.imu_rpy[:2]) - base)))
    gyro = float(np.linalg.norm(sample.imu_gyro))
    if tilt > w["max_tilt_change_deg"]:
        return "IMU の傾きが %.1f° 変わった" % tilt
    if gyro > w["max_gyro_rad_s"]:
        return "IMU の角速度 %.2f rad/s" % gyro
    return None


def bend_to(ctx, pitch, base, check_balance=True):
    """腰ピッチを pitch にして止まるまで待つ。バランスが崩れたら Unbalanced。"""
    w, bridge = ctx.cfg["waist"], ctx.bridge
    bridge.set_targets(waist_pitch=pitch)
    settle = Settle(math.radians(w["tolerance_deg"]), w["settle_s"])
    deadline = time.monotonic() + w["timeout_s"]
    while True:
        now, sample = time.monotonic(), bridge.latest()
        if check_balance:
            why = balance_error(sample, base, w)
            if why:
                raise Unbalanced(why)
        error = sample.waist_pitch - pitch
        if settle.update(error, now):
            return
        if now > deadline:
            raise RuntimeError("腰ピッチが目標に入らない（誤差 %.2f°）" % math.degrees(error))
        time.sleep(.02)


def box_in_view(ctx, base):
    """look_s の間カメラで箱を探し、FOV に look_frames 枚続けて収まったら True。"""
    from perception.box_detector import BoxDetector
    w = ctx.cfg["waist"]
    camera, detector = ctx.camera(), BoxDetector()
    streak, status, deadline = 0, "no frame", time.monotonic() + w["look_s"]
    while time.monotonic() < deadline:
        why = balance_error(ctx.bridge.latest(), base, w)
        if why:
            raise Unbalanced(why)
        frame = camera.next(timeout=2.)
        view = detector.update(frame.depth, cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2GRAY), frame.K, frame.stamp_ns)
        wh = (frame.rgb.shape[1], frame.rgb.shape[0])
        inside = view.in_fov(frame.K, wh, w["fov_margin_px"])
        streak = streak + 1 if inside else 0
        status = "FOV 内" if inside else ("見えるが FOV の縁にかかる" if view.found else view.status)
        if streak >= w["look_frames"]:
            return True, status
    return False, status


def angles(start, top, step):
    out, a = [], start
    while a < top - 1e-9:
        out.append(a)
        a += step
    return out + [top]


def run_posture(ctx):
    from .run_g1 import report_posture
    bridge, w = ctx.bridge, ctx.cfg["waist"]
    sample = bridge.latest()
    ctx.start_arm = sample.arm
    start, top = ctx.cfg.waist_pitch_rad, ctx.cfg.waist_max_pitch_rad
    for pitch in (start, top):
        check = plan_posture(ctx.kin, sample.waist, pitch)
        report_posture(check, sample.waist)
        if not check.ok:
            raise RuntimeError(check.reason)
    ctx.camera()  # カメラの購読を先に開く
    bridge.acquire()
    deadline = time.monotonic() + UpperBody.RAMP_NS / 1e9 + 1.
    while not bridge.ready:  # 計測値のまま重みを上げる
        if time.monotonic() > deadline:
            raise RuntimeError(bridge.fault or "arm_sdk の重みが上がらない")
        time.sleep(.01)
    base = imu_baseline(bridge)
    stable = sample.waist_pitch
    for deg in angles(math.degrees(start), math.degrees(top), w["step_deg"]):
        pitch = math.radians(deg)
        try:
            bend_to(ctx, pitch, base)
            stable = pitch
            seen, status = box_in_view(ctx, base)
        except Unbalanced as exc:
            print("[posture] %.1f° でバランスが取れない（%s）。%.1f° に戻して止める"
                  % (deg, exc, math.degrees(stable)))
            bend_to(ctx, stable, base, check_balance=False)
            ctx.posture_done = True  # 腰は安定した角度で保持している
            raise RuntimeError("バランスが取れる範囲で箱が FOV に入らない。箱を手前に置くか、"
                               "max_tilt_change_deg / max_gyro_rad_s を見直す")
        print("[posture] 腰ピッチ %.1f°: 箱 %s" % (deg, status))
        if seen:
            ctx.posture_done = True
            ctx.posture_pitch = pitch
            print("[posture] 完了: 腰ピッチ %.2f°（箱が頭のカメラの FOV に入った）"
                  % math.degrees(bridge.latest().waist_pitch))
            return
    ctx.posture_done = True
    raise RuntimeError("上限 %.1f° まで曲げても箱が FOV に入らない。箱の位置を見直す（IK には進まない）"
                       % math.degrees(top))
