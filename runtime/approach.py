"""approach の工程: 箱の上面の上方へ関節空間で移り、予備位置、接触位置へ直線で下ろす。"""
import time

import numpy as np

from controller.g1_kinematics import TorsoFrames
from controller.pick import line, make_ik, plan_approach
from controller.waist import Settle
from . import results

DEFAULT_BOX = (.30, .04, -.16 + .0625)  # オフラインで detect の結果がないときの仮の箱（pelvis）


def box_pelvis(ctx, allow_default=False):
    if getattr(ctx, "box_pelvis", None) is not None:
        return ctx.box_pelvis
    try:
        return results.load_box()
    except RuntimeError:
        if not allow_default:
            raise
        T = np.eye(4)
        T[:3, 3] = DEFAULT_BOX
        print("[approach] detect の結果がないので、仮の箱 %s（pelvis）で確認する" % (DEFAULT_BOX,))
        return T, np.array([.125] * 3)


def report(plan, quiet=False):
    if quiet:
        return
    if not plan.ok:
        print("[approach] NG: %s" % plan.reason)
        return
    print("[approach] 上面の中心 %s m（torso）" % np.round(plan.top_torso, 3))
    print("[approach] IK OK: 最大残差 %.2f mm、最大傾き %.2f°、可動範囲までの最小余裕 %.2f rad"
          % (plan.worst_residual_mm, plan.worst_tilt_deg, plan.min_margin_rad))
    print("[approach] 上面の法線 %s から近づく。箱・机までの余裕 %.0f mm（クリアランスを除く）"
          % (np.round(-plan.down, 3), plan.clearance_mm))


def check(ctx, waist, arm, offline, lift=False, quiet=False):
    """approach（lift=True なら持上げまで）の IK が解けるかを確認する。"""
    T_pb, size = box_pelvis(ctx, allow_default=offline)
    frames = TorsoFrames()
    T_tp = frames.torso_from_pelvis([waist[0], waist[1], ctx.cfg.waist_pitch_rad])  # posture 後の腰
    plan = plan_approach(T_tp @ T_pb, size, T_tp, arm, ctx.cfg["pick"], ctx.cfg["ik"], frames)
    report(plan, quiet)
    if not plan.ok or not lift:
        return plan.ok
    ik = make_ik(plan.down, plan.side, ctx.cfg["ik"])
    try:
        path = line(ik, plan.contact_q, plan.contact_point,
                    plan.contact_point - plan.down * ctx.cfg["pick"]["lift_m"])
    except ValueError as exc:
        print("[lift] NG: %s" % exc)
        return False
    if not quiet:
        print("[lift] IK OK: %.0f mm 持上げ、可動範囲までの最小余裕 %.2f rad"
          % (1000 * ctx.cfg["pick"]["lift_m"], min(ik.margin(q) for q in path)))
    return True


def move(ctx, q, tol, settle_s=0., timeout=None):
    """左腕の目標を q にし、関節の誤差が tol 以内に settle_s とどまるまで待つ。"""
    bridge = ctx.bridge
    bridge.set_targets(arm=q)
    start = np.asarray(bridge.latest().arm)
    if timeout is None:
        timeout = np.max(np.abs(np.asarray(q) - start)) / ctx.cfg.control.arm_speed + 5.
    settle, deadline = Settle(tol, settle_s), time.monotonic() + timeout
    while True:
        error = float(np.max(np.abs(np.asarray(bridge.latest().arm) - q)))
        if settle.update(error, time.monotonic()):
            return error
        if time.monotonic() > deadline:
            raise RuntimeError("左腕が目標に入らない（関節の誤差 %.3f rad）" % error)
        time.sleep(.01)


def run_approach(ctx):
    from . import offload
    from .trajectory import follow
    ctx.ensure_posture()
    T_pb, size = box_pelvis(ctx)
    T_tp = ctx.frames().torso_from_pelvis_now()
    arm0 = ctx.bridge.latest().arm
    print("[approach] 経路を計画する（別プロセス）")
    plan = offload.call(plan_approach, T_tp @ T_pb, size, T_tp, np.asarray(arm0), ctx.cfg["pick"], ctx.cfg["ik"])
    report(plan)
    if not plan.ok:
        raise RuntimeError(plan.reason)
    ik = ctx.cfg["ik"]
    print("[approach] 上方の待機位置を通って予備位置へ（1本の軌道）")
    follow(ctx, plan.via_path + plan.pre_path, ik["joint_tol_rad"])
    print("[approach] 接触位置へ（上面の法線に沿って）")
    error = follow(ctx, plan.contact_path, ik["joint_tol_rad"], ik["settle_s"], speed_ratio=.4)
    print("[approach] ゴール: 関節の誤差 %.3f rad" % error)
    # 戻りの経路（予備位置 → via → 開始姿勢）。干渉を確かめた経路を逆にたどる。
    # やり直し（retry）のときは、開始姿勢が前回の予備位置なので、前回の戻りの経路をつなげる。
    back = list(reversed(plan.pre_path)) + list(reversed(plan.via_path[:-1])) + [np.asarray(arm0)]
    if ctx.approach is not None:
        back += [np.asarray(q) for q in ctx.approach.get("retreat_path", [])]
    ctx.approach = dict(pre_q=plan.pre_path[-1], contact_q=plan.contact_q, top_torso=plan.top_torso, retreat_path=back,
                        T_pelvis_box=T_pb, size_m=size, down=plan.down, side=plan.side,
                        pre_point=plan.pre_point, contact_point=plan.contact_point)
    results.save("approach", ctx.approach)
