"""IK による箱検査シーケンスの入口。

  python -m runtime.run_g1 --check-ik --until posture [--offline]
  python -m runtime.run_g1 --until detect      # 最初の工程から detect まで
  python -m runtime.run_g1 --only detect       # detect だけ（scripts/ の各スクリプトもこれを呼ぶ）

--check-ik は rt/arm_sdk に何も書かない（--offline なら DDS にもカメラにもつながず、立ち姿勢の記録を使う）。
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

from controller.g1_kinematics import ARM_NAMES, G1Kinematics, WAIST_NAMES
from controller.waist import Settle, plan_posture
from robot_io.g1_bridge import G1Bridge, open_sdk
from robot_io.g1_upper import UpperBody
from .config import DEFAULT, load

STAGES = ("posture", "detect", "approach", "grasp", "lift", "present", "inspect", "ocr", "return")
IMPLEMENTED = STAGES
MOTION = ("posture", "approach", "grasp", "lift", "present", "inspect", "return")  # rt/arm_sdk に指令する工程
HOME = Path(__file__).resolve().parents[1] / "assets/g1/g1_home.json"


def stages_until(stage):
    return STAGES[:STAGES.index(stage) + 1]


def home_state():
    joints = json.loads(HOME.read_text())["joint_positions_rad"]
    return [joints[n] for n in WAIST_NAMES], [joints[n] for n in ARM_NAMES]


class Context:
    """工程の間で受け渡すもの。カメラと tf は使うときに開く。"""

    def __init__(self, cfg, kin, bridge=None):
        self.cfg, self.kin, self.bridge = cfg, kin, bridge
        self._camera = self._frames = None
        self.box_pelvis = None  # detect の結果 (T_pelvis_box, size)
        self.approach = None  # approach の結果
        self.posture_done = False
        self.grasped = False
        self.lift = None
        self.present = None
        self.start_arm = None  # posture 開始時の左腕（return で戻す）
        self.spindle = None
        self.spindle_ok = None
        self.captures = None
        self.run_dir = None
        self.returned = False
        self._hand = None

    def camera(self):
        if self._camera is None:
            from .ros_camera import HeadCamera
            self._camera = HeadCamera(self.cfg["camera"], self.cfg["tf"])
        return self._camera

    def frames(self):
        if self._frames is None:
            from .frames import FrameSource
            camera = None if self.cfg["tf"]["source"] == "urdf" else self.camera()
            self._frames = FrameSource(self.cfg["tf"], camera, self.bridge)
        return self._frames

    def hand(self):
        if self._hand is None:
            from .hand import HandService
            self._hand = HandService(self.cfg["hand"])
            self._hand.wait_ready()
        return self._hand

    def ensure_posture(self):
        """指令する工程の前に、腰が posture の角度になっていなければ曲げる（単独実行のとき）。"""
        if not self.posture_done:
            run_posture(self)

    def close(self):
        if self._hand is not None:
            if self.grasped:  # 箱を下ろせていない。OFF にすると箱が落ちるので吸着は残す
                print("注意: 箱を持ったまま終わる。吸着は ON のまま残す（手で箱を受け取ってから 'l' で OFF）")
            self._hand.close(release=not self.grasped)  # 持っていなければ、ポンプが ON なら OFF にする
        if self._camera is not None:
            self._camera.close()
        if self.bridge is not None:
            self.bridge.close()
            if self.bridge.fault:
                print("fault: %s" % self.bridge.fault)


def report_posture(check, waist_now):
    print("[posture] 腰ピッチ: 現在 %.2f° → 目標 %.2f°（可動範囲までの余裕 %.1f°）"
          % (math.degrees(waist_now[2]), math.degrees(check.pitch_target), math.degrees(check.pitch_margin)))
    print("[posture] 曲げた後の光軸の俯角 %.1f°" % check.camera_down_deg)
    print("[posture] %s" % ("IK/可動範囲 OK" if check.ok else "NG: " + check.reason))


def check_ik(ctx, stages, offline):
    if offline:
        waist, arm = home_state()
        print("[check-ik] オフライン: %s の立ち姿勢を使う" % HOME.name)
    else:
        sample = ctx.bridge.latest(timeout=2.)
        waist, arm = sample.waist, sample.arm
    ok = True
    for stage in stages:
        if stage == "posture":
            check = plan_posture(ctx.kin, waist, ctx.cfg.waist_pitch_rad)
            report_posture(check, waist)
            ok &= check.ok
        elif stage == "detect":
            if offline:
                print("[detect] オフラインではカメラがないので省略")
            else:
                from .detect import run_detect
                run_detect(ctx)  # 認識だけで、指令は出さない
        elif stage in ("present", "inspect", "return"):
            if stage == "present" or not {"present", "inspect"} & set(stages[:stages.index(stage)]):
                from .present import check as check_present  # inspect/return は present の姿勢を通る
                ok &= check_present(ctx, waist, arm, offline)
        elif stage == "ocr":
            print("[ocr] ロボットは動かさない（IK の確認はない）")
        elif stage in ("approach", "grasp", "lift"):
            if stage == "approach" or "approach" not in stages:  # 単独の grasp/lift は approach も動かす
                from .approach import check
                ok &= check(ctx, waist, arm, offline, lift=stage == "lift" or "lift" in stages)
        else:
            print("[%s] 未実装" % stage)
            ok = False
    return ok


def run_posture(ctx):
    bridge = ctx.bridge
    sample = bridge.latest()
    ctx.start_arm = sample.arm
    check = plan_posture(ctx.kin, sample.waist, ctx.cfg.waist_pitch_rad)
    report_posture(check, sample.waist)
    if not check.ok:
        raise RuntimeError(check.reason)
    w = ctx.cfg["waist"]
    bridge.acquire()
    deadline = time.monotonic() + UpperBody.RAMP_NS / 1e9 + 1.
    while not bridge.ready:  # 計測値のまま重みを上げる
        if time.monotonic() > deadline:
            raise RuntimeError(bridge.fault or "arm_sdk の重みが上がらない")
        time.sleep(.01)
    bridge.set_targets(waist_pitch=check.pitch_target)
    settle = Settle(math.radians(w["tolerance_deg"]), w["settle_s"])
    deadline = time.monotonic() + w["timeout_s"]
    while True:
        now = time.monotonic()
        error = bridge.latest().waist_pitch - check.pitch_target
        if settle.update(error, now):
            break
        if now > deadline:
            raise RuntimeError("腰ピッチが目標に入らない（誤差 %.2f°）" % math.degrees(error))
        time.sleep(.02)
    print("[posture] 完了: 腰ピッチ %.2f°" % math.degrees(bridge.latest().waist_pitch))
    ctx.posture_done = True


def warmup(ctx, stages):
    """arm_sdk を握る前に、重い import と IK の初回呼び出しを済ませる。

    初回の import は他のスレッドを止める（scipy で 120 ms ほど）。止まっている間は rt/lowstate を
    受け取れず、状態の途切れとして止まってしまうため。
    """
    t = time.monotonic()
    from . import approach, capture, detect, finish, grasp, ocr, present  # noqa: F401
    if ctx.cfg["tf"]["source"] == "tf" and any(s != "posture" for s in stages):
        ctx.frames()  # rclpy とカメラの購読を先に開く
    if any(s in ("approach", "grasp", "lift", "present", "inspect", "return") for s in stages):
        from controller.pick import make_ik
        from . import offload, trajectory  # noqa: F401
        offload.start()  # 重い計画は別プロセスで解く（runtime/offload.py）
        ik = make_ik([0, 0, -1], [1, 0, 0], ctx.cfg["ik"])  # 持上げ・下ろす直線の IK は、このプロセスで解く
        ik.solve(np.array([.3, .05, .05]), ik.home(np.array([.3, .05, .05])))
    print("[準備] %.1f 秒" % (time.monotonic() - t))


def run_stage(ctx, stage):
    if stage == "posture":
        run_posture(ctx)
    elif stage == "detect":
        from .detect import run_detect
        run_detect(ctx)
    elif stage == "approach":
        from .approach import run_approach
        run_approach(ctx)
    elif stage == "grasp":
        from .grasp import run_grasp
        run_grasp(ctx)
    elif stage == "lift":
        from .grasp import run_lift
        run_lift(ctx)
    elif stage == "present":
        from .present import run_present
        run_present(ctx)
    elif stage == "inspect":
        from .capture import run_inspect
        run_inspect(ctx)
    elif stage == "ocr":
        from .ocr import run_ocr
        run_ocr(ctx)
    elif stage == "return":
        from .finish import run_return
        run_return(ctx)


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--config", default=str(DEFAULT))
    which = p.add_mutually_exclusive_group(required=True)
    which.add_argument("--until", choices=STAGES, help="最初の工程からここまで")
    which.add_argument("--only", choices=STAGES, help="この工程だけ（前の工程の結果は runs/latest/ から読む）")
    p.add_argument("--check-ik", action="store_true", help="実機を動かさず IK と可動範囲だけ確認する")
    p.add_argument("--offline", action="store_true", help="--check-ik で DDS にもカメラにもつながない")
    a = p.parse_args(argv)
    cfg, kin = load(a.config), G1Kinematics()
    sdk = lambda: open_sdk(cfg["robot"]["interface"], cfg["robot"]["domain"])

    stages = (a.only,) if a.only else stages_until(a.until)
    if a.check_ik:
        ctx = Context(cfg, kin, None if a.offline else G1Bridge(sdk()).connect())
        try:
            return 0 if check_ik(ctx, stages, a.offline) else 1
        except Exception as exc:
            print("停止: %s" % exc)
            return 1
        finally:
            ctx.close()

    missing = [s for s in stages if s not in IMPLEMENTED]
    if missing:
        print("未実装の工程: %s" % ", ".join(missing))
        return 1
    moves = any(s in MOTION for s in stages)
    body = None
    if moves:  # 動かない工程だけなら arm_sdk には触れない（読み取り専用）
        lo, hi = kin.arm_bounds
        body = UpperBody(cfg.control, (tuple(lo), tuple(hi)), tuple(kin.waist_bounds[:, 2]))
    ctx = Context(cfg, kin, G1Bridge(sdk(), body).connect())
    try:
        ctx.bridge.latest(timeout=2.)
        if moves:
            warmup(ctx, stages)
            input("外部の非常停止を手元に置いて Enter で開始（Ctrl-C で中止）: ")
        for stage in stages:
            run_stage(ctx, stage)
        if ctx.grasped:
            from .grasp import put_back
            input("箱を持っています。Enter で元の位置に下ろして吸着を OFF にします: ")
            from .finish import home_spindle
            home_spindle(ctx)
            if ctx.present is not None:
                from .present import back_from_present
                back_from_present(ctx)
            put_back(ctx)
            from .finish import retreat
            retreat(ctx)  # 予備位置のまま arm_sdk を手放すと、腕が箱の近くを通って戻るため
        if moves:
            input("姿勢を保持しています。Enter で arm_sdk を手放します: ")
        return 0
    except KeyboardInterrupt:
        print("\n中止")
        return 1
    except Exception as exc:
        print("停止: %s" % exc)
        if ctx.grasped:  # 吸着したまま止まった。OFF だけにすると宙で箱が落ちるので、下ろしてから離す
            put_back_after_error(ctx)
        return 1
    finally:
        ctx.close()
        from . import offload
        offload.stop()


def put_back_after_error(ctx):
    from .finish import home_spindle
    from .grasp import put_back
    from .present import back_from_present
    try:
        input("箱を持っています。Enter で元の位置に下ろして吸着を OFF にします（Ctrl-C で吸着したまま止める）: ")
        home_spindle(ctx)
        if ctx.present is not None:
            back_from_present(ctx)
        put_back(ctx)
        from .finish import retreat
        retreat(ctx)
    except KeyboardInterrupt:
        print("\n吸着したまま止める")
    except Exception as exc:
        print("下ろせない: %s。吸着したまま止める" % exc)


if __name__ == "__main__":
    sys.exit(main())
