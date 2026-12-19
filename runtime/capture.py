"""inspect の工程: 最初の1面を depth で正対させ、そこからスピンドルを 90° ずつ正方向に送り、止まるたびに側面を撮る。

1. 正対: 予測した面の内側の depth に平面を当てはめ、法線をスピンドル軸まわりにカメラへ向ける角度を求める。
   デューティは 10% 刻みで 10% が最小なので、1回の送りを spin.align_step_deg（5°）までに区切ってゆっくり回し、
   送るたびに depth で測り直す。残りが spin.align_tol_deg 以内になったら止める。
   最後に測った法線に合わせて T_tcp_box をスピンドル軸まわりに直す（撮影と返却で使う）。
2. 撮影: 合わせた角度 A から A、A+90、A+180、A+270° で撮る。
撮影時の箱の姿勢は FK から求める: optical ← box = (torso ← optical)⁻¹ · torso ← TCP(関節角, スピンドル角) · TCP ← box
スピンドル角は inspect の開始時を 0 とした累計で、ctx.spindle_deg に残す（返却で 360° に戻すのと、干渉の確認に使う）。
回転の監視が異常を出したら（画像を受け取った後でも）、その面は数えず、spindle_ok=false と理由を残して打ち切る。
"""
from pathlib import Path
import threading
import time

import cv2
import numpy as np

from controller.pick import TorsoFK
from controller.present import align_turn_deg, facing_face, signed_angle
from controller.spindle import AngleSpindle
from perception.face_plane import fit_face_plane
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


def spindle_error(ticker, spindle):
    return ticker.error or spindle.fault


def measure_face(ctx, fk, T_to, T_tcp_box, size, angle, shrink):
    """いまの面の法線を depth で測る。(測った法線, 予測した法線, スピンドル軸)。光学座標。測れなければ法線は None。"""
    frame = ctx.camera().next(timeout=2.)
    q = np.asarray(ctx.bridge.latest().arm)
    T_opt_tcp = np.linalg.inv(T_to) @ fk.torso_from_tcp(q, angle)
    _, n_pred, corners = facing_face(T_opt_tcp @ T_tcp_box, size)
    center = corners.mean(axis=0)
    corners = center + shrink * (corners - center)  # 予測のずれと縁の depth を避けて内側だけ使う
    px = (frame.K @ corners.T).T
    plane = fit_face_plane(frame.depth, frame.K, px[:, :2] / px[:, 2:])
    return (None if plane is None else plane.normal), n_pred, T_opt_tcp[:3, 0]


def align_first_face(ctx, ticker, spindle, fk, T_to, T_tcp_box, size):
    """最初の面がカメラに正対するまで、depth で測ってゆっくり回す。(合わせた角度, 直した T_tcp_box)。"""
    spin = ctx.cfg["spin"]
    ticker.turn_to(0, spin["timeout_s"])  # 0° で止まったことを確かめてから回す（止まる前の次の目標は異常になる）
    angle = spindle.angle_deg
    for i in range(spin.get("align_max_iters", 24) + 1):
        n_meas, n_pred, axis = measure_face(ctx, fk, T_to, T_tcp_box, size, angle, spin.get("align_shrink", .6))
        if n_meas is None:
            print("[inspect] 正対: depth で面が測れない。いまの向きで撮る")
            return angle, T_tcp_box
        # 測った法線に合わせて、箱の向きをスピンドル軸まわりに直す（TCP の +x まわり）
        psi = signed_angle(n_pred, n_meas, axis)
        T_tcp_box = Rotation_x(psi) @ T_tcp_box
        turn = align_turn_deg(n_meas, axis, spin.get("align_tol_deg", 2.))
        print("[inspect] 正対 %d: 予測とのずれ %.1f°、あと %.1f° 回す" % (i, np.degrees(psi), turn))
        target = angle + min(turn, spin.get("align_step_deg", 5.))
        if turn == 0. or i == spin.get("align_max_iters", 24) or target <= spindle.target_deg + .5:
            return angle, T_tcp_box  # 残りがブレーキの誤差より小さいときも、これ以上は合わせない
        ticker.turn_to(target, spin["timeout_s"])
        ticker.wait(spin["settle_s"])
        angle = spindle.angle_deg
    return angle, T_tcp_box


def Rotation_x(rad):
    c, s = np.cos(rad), np.sin(rad)
    T = np.eye(4)
    T[1:3, 1:3] = [[c, -s], [s, c]]
    return T


def run_inspect(ctx):
    ensure_present(ctx)
    spin = ctx.cfg["spin"]
    hand = ctx.hand()
    run_dir = results.LATEST.parent / time.strftime("%Y%m%d-%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    fk = TorsoFK()
    T_tcp_box = np.asarray(ctx.lift["T_tcp_box"])
    size = np.asarray(ctx.approach["size_m"])
    T_to = np.asarray(ctx.present["T_torso_optical"])
    spindle = AngleSpindle(hand.hand, drive_pct=spin["drive_pct"],
                           brake_lead_deg=spin.get("align_brake_lead_deg", spin["brake_lead_deg"]),
                           timeout_s=spin["timeout_s"])
    ctx.spindle = spindle
    ctx.spindle_ok, ctx.spindle_deg, ctx.spindle_reason = False, 0., None
    # 撮影の間は別スレッドで tick し続ける（間隔が空くと spindle_feedback_gap になるため）。
    # 撮り終えたら止める: 止まっている間のずれ（0.25° 以上）も fault になるので、ocr や確認の待ち時間まで見張らない
    ticker = SpindleTicker(spindle, hand)
    captures, start, reason, completed = [], 0., None, False
    try:
        try:
            start, T_tcp_box = align_first_face(ctx, ticker, spindle, fk, T_to, T_tcp_box, size)
        except Exception as exc:
            reason = "正対の回転で異常: %s" % exc
        spindle.brake_lead_deg = spin["brake_lead_deg"]
        base = spindle.target_deg  # 指令した角度を基準に 90° ずつ積む（計測値はブレーキの誤差を含む）
        for quarter in range(4) if reason is None else ():
            target = base + 90 * quarter
            try:
                ticker.turn_to(target, spin["timeout_s"])
                ticker.wait(spin["settle_s"])
            except Exception as exc:
                reason = "%.0f° に回せない: %s" % (target, exc)
                break
            frame = ctx.camera().next(timeout=2.)
            q = np.asarray(ctx.bridge.latest().arm)
            angle = spindle.angle_deg
            if spindle_error(ticker, spindle):  # 画像を受け取る間に出た異常。この面は数えない
                reason = "%.0f° の撮影中に異常: %s" % (target, spindle_error(ticker, spindle))
                break
            T_opt_box = np.linalg.inv(T_to) @ fk.torso_from_tcp(q, angle) @ T_tcp_box
            face = face_toward_camera(T_opt_box)
            image = run_dir / ("face_%d_%s.png" % (90 * quarter, face.replace("+", "p").replace("-", "m")))
            cv2.imwrite(str(image), cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR))
            captures.append(dict(spindle_target_deg=target, spindle_deg=angle, face=face,
                                 image=str(image), stamp_ns=frame.stamp_ns, K=frame.K, camera_from_box=T_opt_box))
            print("[inspect] %3.0f°（計測 %.1f°）: %s 面を撮影 → %s" % (target, angle, face, image.name))
        else:
            completed = reason is None
    finally:
        ticker.stop()
        error = spindle_error(ticker, spindle)  # 止めるまでに出た異常も取りこぼさない
        if error and reason is None:
            reason = "撮影の後に異常: %s" % error
        if spindle.angle_deg is not None:
            ctx.spindle_deg = float(spindle.angle_deg)
    ctx.spindle_ok = completed and reason is None
    ctx.spindle_reason = reason
    if reason:
        print("[inspect] %s。撮れた %d 面を残し、残りは打ち切る（スピンドルはこの角度のまま）" % (reason, len(captures)))
    ctx.lift["T_tcp_box"] = T_tcp_box  # 正対で直した箱の向き（撮影と返却で使う）
    results.save("lift", ctx.lift)
    ctx.captures = captures
    ctx.run_dir = run_dir
    results.save("inspect", dict(run_dir=str(run_dir), captures=captures, spindle_ok=ctx.spindle_ok,
                                 reason=reason, spindle_start_deg=start, spindle_deg=ctx.spindle_deg))
