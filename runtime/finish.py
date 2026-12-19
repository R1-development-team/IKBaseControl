"""return の工程: スピンドルを元の向きに戻し、箱を元の位置に下ろして吸着を解除し、腕を開始時の姿勢に戻す。"""
import numpy as np

from .trajectory import follow
from .grasp import put_back
from .present import back_from_present


def home_spindle(ctx):
    """4面撮れた（270° で止まっている）ときだけ、スピンドルを正方向に 90° 送って 360°（元の向き）に戻す。

    inspect の QuarterTurnSpindle は撮影の後に tick を止めているので使わない。新しく作り、いまの角度を 0 として
    0 → 90° の1歩を送る（QuarterTurnSpindle は +90° ずつしか受け付けない）。途中で止まったときは回さない。
    """
    if getattr(ctx, "spindle", None) is None:
        return
    if not getattr(ctx, "spindle_ok", False):
        print("[return] スピンドルは途中の角度のまま戻す")
        return
    from controller.spindle import QuarterTurnSpindle
    from .capture import SpindleTicker
    spin, hand = ctx.cfg["spin"], ctx.hand()
    spindle = QuarterTurnSpindle(hand.hand, drive_pct=spin["drive_pct"], brake_lead_deg=spin["brake_lead_deg"],
                                 timeout_s=spin["timeout_s"])
    ticker = SpindleTicker(spindle, hand)
    try:
        print("[return] スピンドルを 270° → 360°（元の向き）へ送る")
        ticker.turn_to(0, spin["timeout_s"])  # いまの角度で止まっていることを確かめる
        ticker.turn_to(90, spin["timeout_s"])
        ctx.spindle_ok = False  # 2回は送らない
    except Exception as exc:
        print("[return] スピンドルを戻せない: %s。途中の角度のまま戻す" % exc)
    finally:
        ticker.stop()


def retreat(ctx):
    """予備位置から開始姿勢へ。approach で干渉を確かめた経路を逆にたどる。"""
    path = (ctx.approach or {}).get("retreat_path")
    if path:
        print("[return] approach の経路を逆にたどって開始姿勢へ")
        follow(ctx, path, ctx.cfg["ik"]["joint_tol_rad"])
    elif ctx.start_arm is not None:
        print("[return] 腕を開始時の姿勢へ")
        follow(ctx, [np.asarray(ctx.start_arm)], ctx.cfg["ik"]["joint_tol_rad"])


def run_return(ctx):
    if ctx.lift is None and not ctx.grasped:  # 単体で動かしたときは、inspect まで（必要な前段ごと）先に動かす
        from .capture import run_inspect
        print("[return] inspect がまだなので先に動かす")
        run_inspect(ctx)
    if not ctx.grasped:
        print("[return] 箱を持っていないので、腕を戻すだけ")
    else:
        home_spindle(ctx)
        if ctx.present is not None:
            back_from_present(ctx)
        put_back(ctx)  # 置く高さへ下ろし、吸着 OFF、予備位置へ退避
    retreat(ctx)
    ctx.returned = True
