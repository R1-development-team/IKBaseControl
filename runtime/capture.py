"""inspect の工程: スピンドルを 90° ずつ正方向に送り、止まるたびに頭部カメラで側面を撮る。

撮影時の箱の姿勢は FK から求める: optical ← box = (torso ← optical)⁻¹ · torso ← TCP(関節角, スピンドル角) · TCP ← box
回転が時間内に終わらなければ、それまでの面を記録して残りは打ち切る（スピンドルは途中の角度のまま）。
"""
from pathlib import Path
import threading
import time

import cv2
import numpy as np

from controller.pick import TorsoFK
from controller.spindle import QuarterTurnSpindle
from . import results


def ensure_present(ctx):
    if ctx.present is None:
        from .present import run_present
        print("[inspect] present がまだなので先に動かす")
        run_present(ctx)


def face_toward_camera(T_opt_box):
    """法線がもっともカメラ向き（-z）の側面。"""
    R = T_opt_box[:3, :3]
    faces = [("+x", R[2, 0]), ("-x", -R[2, 0]), ("+y", R[2, 1]), ("-y", -R[2, 1])]
    return min(faces, key=lambda f: f[1])[0]


class SpindleTicker:
    """スピンドルを別スレッドで tick し続ける（撮影中や ocr の間も、止まっている状態を見張るため）。

    QuarterTurnSpindle は tick の間隔が空くと spindle_feedback_gap になる。回す・止めるは target を変えるだけ。
    動いている間は HandService の poll を止める（tick が poll する）。
    """

    def __init__(self, spindle, hand_service):
        self.spindle, self.hand = spindle, hand_service
        self.target, self.error = 0, None
        self._stop = threading.Event()
        hand_service.pause()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                with self.hand.lock:
                    self.spindle.tick(self.target)
            except Exception as exc:
                self.error = str(exc)
                with self.hand.lock:
                    self.spindle.abort(self.error)
                return
            time.sleep(.005)

    def turn_to(self, target, timeout_s):
        """target（0/90/180/270/360）に着いて止まるまで待つ。"""
        self.target = target
        deadline = time.monotonic() + timeout_s + 1.
        while True:
            if self.error:
                raise RuntimeError(self.error)
            if self.spindle.target_deg == target and self.spindle.settled:
                return self.spindle.angle_deg
            if time.monotonic() > deadline:
                raise RuntimeError("spindle_timeout")
            time.sleep(.005)

    def wait(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if self.error:
                raise RuntimeError(self.error)
            time.sleep(.005)

    def stop(self):
        self._stop.set()
        self._thread.join(1.)
        self.hand.pause(False)


def run_inspect(ctx):
    ensure_present(ctx)
    spin = ctx.cfg["spin"]
    hand = ctx.hand()
    run_dir = results.LATEST.parent / time.strftime("%Y%m%d-%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    fk = TorsoFK()
    T_tcp_box = np.asarray(ctx.lift["T_tcp_box"])
    T_to = np.asarray(ctx.present["T_torso_optical"])
    spindle = QuarterTurnSpindle(hand.hand, drive_pct=spin["drive_pct"], brake_lead_deg=spin["brake_lead_deg"],
                                 timeout_s=spin["timeout_s"])
    ctx.spindle = spindle
    # 撮影の間は別スレッドで tick し続ける（間隔が空くと spindle_feedback_gap になるため）。
    # 撮り終えたら止める: 止まっている間のずれ（0.25° 以上）も fault になるので、ocr や確認の待ち時間まで見張らない
    ticker = SpindleTicker(spindle, hand)
    captures = []
    ctx.spindle_ok = False
    try:
        for quarter in range(4):
            target = 90 * quarter
            try:
                ticker.turn_to(target, spin["timeout_s"])
                ticker.wait(spin["settle_s"])
            except Exception as exc:
                print("[inspect] %d° に回せない: %s。残りの面は打ち切る" % (target, exc))
                break
            frame = ctx.camera().next(timeout=2.)
            q = np.asarray(ctx.bridge.latest().arm)
            angle = spindle.angle_deg
            T_opt_box = np.linalg.inv(T_to) @ fk.torso_from_tcp(q, angle) @ T_tcp_box
            face = face_toward_camera(T_opt_box)
            image = run_dir / ("face_%d_%s.png" % (target, face.replace("+", "p").replace("-", "m")))
            cv2.imwrite(str(image), cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR))
            captures.append(dict(spindle_target_deg=target, spindle_deg=angle, face=face,
                                 image=str(image), stamp_ns=frame.stamp_ns, K=frame.K, camera_from_box=T_opt_box))
            print("[inspect] %3d°（計測 %.1f°）: %s 面を撮影 → %s" % (target, angle, face, image.name))
        else:
            ctx.spindle_ok = True  # 270° で止まっている
    finally:
        ticker.stop()
    ctx.captures = captures
    ctx.run_dir = run_dir
    results.save("inspect", dict(run_dir=str(run_dir), captures=captures, spindle_ok=ctx.spindle_ok))
