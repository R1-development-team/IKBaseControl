"""return の工程: スピンドルを元の向きに戻し、箱を元の位置に下ろして吸着を解除し、腕を開始時の姿勢に戻す。"""
import numpy as np

from .trajectory import follow
from .grasp import put_back
from .present import back_from_present


def home_spindle(ctx):
    """4面撮れたときだけ、スピンドルを正方向に送って累計 360°（持ち上げたときの向き）に戻す。

    inspect の AngleSpindle は撮影の後に tick を止めているので使わない。新しく作り、いまの角度を 0 として
    360° − 累計 だけ送る（最初の面を正対させた分を含めて戻す）。途中で止まった、または回転の監視が
    異常を出したときは回さない（spindle_ok が false）。
    """
    if getattr(ctx, "spindle", None) is None:
        return
    if not getattr(ctx, "spindle_ok", False):
        print("[return] スピンドルは %.1f° のまま戻す（%s）" % (ctx.spindle_deg, ctx.spindle_reason or "4面撮れていない"))
        return
    from controller.spindle import AngleSpindle
    from .capture import SpindleTicker
    spin, hand = ctx.cfg["spin"], ctx.hand()
    turn = 360. - ctx.spindle_deg
    ctx.spindle_ok = False  # 2回は送らない
    if turn < 1.:
        return
    spindle = AngleSpindle(hand.hand, drive_pct=spin["drive_pct"], brake_lead_deg=spin["brake_lead_deg"],
                           timeout_s=spin["timeout_s"])
    ticker = SpindleTicker(spindle, hand)
    try:
        print("[return] スピンドルを %.1f° → 360°（元の向き）へ送る" % ctx.spindle_deg)
        ticker.turn_to(0, spin["timeout_s"])  # いまの角度で止まっていることを確かめる
        ticker.turn_to(round(turn, 1), spin["timeout_s"])
    except Exception as exc:
        print("[return] スピンドルを戻せない: %s。途中の角度のまま戻す" % exc)
    finally:
        ticker.stop()
        if spindle.angle_deg is not None:
            ctx.spindle_deg = (ctx.spindle_deg + spindle.angle_deg) % 360.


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
