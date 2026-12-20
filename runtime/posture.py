"""posture の工程: 腰をゆっくり曲げながら箱の検出アルゴリズムを回し、検出が動いたところで止める。

- まず `waist.pitch_deg`（曲げ始める角度）まで曲げる。
- そこから `waist.search_speed_deg_s` でゆっくり `waist.max_pitch_deg`（上限 10°）まで曲げる。
  その間、カメラの毎フレームで箱の検出アルゴリズム（BoxDetector）を回す。
- 検出アルゴリズムが箱を見つけた状態（TRACK / DETECT）が `waist.detect_frames` 枚続いたら、
  そのときの腰の角度で止める（箱の形や大きさの前提で、見え方を判断しない）。
- 曲げている間、IMU（pelvis）を見る。曲げ始める前からの roll / pitch の変化が `waist.max_tilt_change_deg`
  を超える、または角速度が `waist.max_gyro_rad_s` を超えたら、バランスが取れていないとして、
  `waist.back_off_deg` だけ戻して止める。探索中、上限での待機中、検出の直後、止まるまでの静定中のどこでも同じ。
- IMU の値が届かない、または非有限（NaN など）のときも、判定できないのでバランスが取れないとみなす。
  曲げ始める前の基準値が取れなければ、何も動かさずに止める。
- 上限まで曲げても検出が動かない、またはバランスで止まったら、工程を止める（IK には進まない）。
"""
import math
import time

import cv2
import numpy as np

from controller.waist import Settle, plan_posture
from robot_io.g1_upper import UpperBody


class Unbalanced(RuntimeError):
    pass


def imu_error(sample):
    """IMU の値が使えなければ理由、使えれば None。"""
    rpy, gyro = getattr(sample, "imu_rpy", None), getattr(sample, "imu_gyro", None)
    if rpy is None or gyro is None or len(rpy) < 2 or len(gyro) < 3:
        return "IMU の値が届かない"
    if not np.all(np.isfinite(np.asarray(rpy[:2], float))) or not np.all(np.isfinite(np.asarray(gyro[:3], float))):
        return "IMU の値が非有限（rpy %s、角速度 %s）" % (tuple(rpy[:2]), tuple(gyro[:3]))
    return None


def imu_baseline(bridge, seconds=.5):
    """曲げ始める前の roll / pitch の基準。1つでも使えない値があれば RuntimeError（何も動かしていない）。"""
    rpy, deadline = [], time.monotonic() + seconds
    while True:
        sample = bridge.latest()
        why = imu_error(sample)
        if why:
            raise RuntimeError("曲げ始める前の IMU の基準値が取れない（%s）。腰は動かさない" % why)
        rpy.append(sample.imu_rpy[:2])
        if time.monotonic() >= deadline:
            break
        time.sleep(.01)
    return np.median(np.asarray(rpy, float), axis=0)


def balance_error(sample, base, w):
    why = imu_error(sample)
    if why:
        return why
    tilt = np.degrees(np.max(np.abs(np.asarray(sample.imu_rpy[:2], float) - base)))
    gyro = float(np.linalg.norm(np.asarray(sample.imu_gyro[:3], float)))
    if tilt > w["max_tilt_change_deg"]:
        return "IMU の傾きが %.1f° 変わった" % tilt
    if gyro > w["max_gyro_rad_s"]:
        return "IMU の角速度 %.2f rad/s" % gyro
    return None


def bend_to(ctx, pitch, base=None):
    """腰ピッチを pitch にして止まるまで待つ。base を渡すとバランスを見る（崩れたら Unbalanced）。"""
    w, bridge = ctx.cfg["waist"], ctx.bridge
    bridge.set_targets(waist_pitch=pitch)
    settle = Settle(math.radians(w["tolerance_deg"]), w["settle_s"])
    deadline = time.monotonic() + w["timeout_s"]
    while True:
        now, sample = time.monotonic(), bridge.latest()
        if base is not None:
            why = balance_error(sample, base, w)
            if why:
                raise Unbalanced(why)
        error = sample.waist_pitch - pitch
        if settle.update(error, now):
            return
        if now > deadline:
            raise RuntimeError("腰ピッチが目標に入らない（誤差 %.2f°）" % math.degrees(error))
        time.sleep(.02)


class DetectorWatch:
    """カメラの毎フレームで箱の検出アルゴリズムを回し、見つけた状態が何枚続いたかを数える。"""

    def __init__(self, ctx):
        from perception.box_detector import BoxDetector
        self.camera, self.detector = ctx.camera(), BoxDetector()
        self.streak, self.status = 0, "no frame"

    def update(self):
        frame = self.camera.next(timeout=2.)
        view = self.detector.update(frame.depth, cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2GRAY), frame.K,
                                    frame.stamp_ns)
        self.streak = self.streak + 1 if view.found else 0
        self.status = view.status
        return self.streak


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
    from .self_guard import check
    pitches = np.linspace(sample.waist_pitch, top, max(2, int(np.ceil(abs(top - sample.waist_pitch) / .01)) + 1))
    check(ctx, waist_pitches=pitches, what="腰を %.1f° まで曲げる間" % math.degrees(top))  # 手と脚・骨盤
    dummy = getattr(ctx, "dummy", False)
    watch = None if dummy else DetectorWatch(ctx)  # カメラの購読を先に開く
    bridge.acquire()
    deadline = time.monotonic() + UpperBody.RAMP_NS / 1e9 + 1.
    while not bridge.ready:  # 計測値のまま重みを上げる
        if time.monotonic() > deadline:
            raise RuntimeError(bridge.fault or "arm_sdk の重みが上がらない")
        time.sleep(.01)
    base = imu_baseline(bridge)
    back = math.radians(w["back_off_deg"])
    try:
        bend_to(ctx, start, base)
        if dummy:  # 箱がないので検出は動かない。曲げ始める角度で止める
            ctx.posture_done, ctx.posture_pitch = True, start
            print("[posture] ダミーの箱: 検出を待たずに %.2f° で止める" % math.degrees(bridge.latest().waist_pitch))
            return
        print("[posture] %.1f° から %.1f°/s でゆっくり曲げながら、箱の検出を回す"
              % (math.degrees(start), w["search_speed_deg_s"]))
        speed, t0, last_print = math.radians(w["search_speed_deg_s"]), time.monotonic(), 0.
        while True:
            target = min(top, start + speed * (time.monotonic() - t0))
            bridge.set_targets(waist_pitch=target)
            why = balance_error(bridge.latest(), base, w)
            if why:
                raise Unbalanced(why)
            if watch.update() >= w["detect_frames"]:
                why = balance_error(bridge.latest(), base, w)  # 検出した直後
                if why:
                    raise Unbalanced(why)
                break
            now = time.monotonic()
            if now - last_print > 1.:
                print("[posture] 腰ピッチ %.1f°: 検出 %s" % (math.degrees(bridge.latest().waist_pitch), watch.status))
                last_print = now
            if target >= top and abs(bridge.latest().waist_pitch - top) < math.radians(w["tolerance_deg"]):
                # 上限で止まってからも、少しの間だけ検出を待つ
                hold = time.monotonic() + w["settle_s"] + 1.
                while time.monotonic() < hold and watch.update() < w["detect_frames"]:
                    why = balance_error(bridge.latest(), base, w)
                    if why:
                        raise Unbalanced(why)
                if watch.streak >= w["detect_frames"]:
                    break
                ctx.posture_done = True
                raise RuntimeError("上限 %.1f° まで曲げても箱の検出が動かない（%s）。IK には進まない"
                                   % (math.degrees(top), watch.status))
        pitch = bridge.latest().waist_pitch  # 検出が動いた角度で止める（止まるまでの間もバランスを見る）
        bend_to(ctx, pitch, base)
    except Unbalanced as exc:
        now_pitch = bridge.latest().waist_pitch
        safe = max(sample.waist_pitch, now_pitch - back)  # 曲げ始める前の角度より戻さない
        print("[posture] %.1f° でバランスが取れない（%s）。%.1f° に戻して止める"
              % (math.degrees(now_pitch), exc, math.degrees(safe)))
        bend_to(ctx, safe)
        ctx.posture_done = True
        raise RuntimeError("バランスが取れない（%s）。IK には進まない" % exc)
    ctx.posture_done = True
    ctx.posture_pitch = pitch
    print("[posture] 完了: 腰ピッチ %.2f°（箱の検出が %d 枚続いた: %s）"
          % (math.degrees(bridge.latest().waist_pitch), watch.streak, watch.status))
