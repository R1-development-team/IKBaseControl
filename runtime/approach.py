"""approach の工程: 箱の上面の上方へ関節空間で移り、予備位置、接触位置へ直線で下ろす。"""
import time

import numpy as np

from controller.g1_kinematics import TorsoFrames
from controller.pick import line, make_ik, plan_approach
from controller.self_body import body_joints
from controller.waist import Settle
from . import results

DEFAULT_BOX = (.30, .04, -.16 + .0625)  # オフラインで detect の結果がないときの仮の箱（pelvis）


def box_pelvis(ctx, allow_default=False):
    if getattr(ctx, "box_pelvis", None) is not None:
        return ctx.box_pelvis
    if getattr(ctx, "dummy", False):
        from .dummy import dummy_box_pelvis
        return dummy_box_pelvis(ctx.cfg)
    try:
        return results.load_box()
    except RuntimeError:
        if not allow_default:
            raise
        T = np.eye(4)
        T[:3, 3] = DEFAULT_BOX
        print("[approach] detect の結果がないので、仮の箱 %s（pelvis）で確認する" % (DEFAULT_BOX,))
        return T, np.array([.125] * 3)


def desk_tags(ctx, T_torso_pelvis):
    """机の AprilTag の中心（torso 座標）。detect の結果がなければ空（箱の周りだけを机とみなす）。"""
    if getattr(ctx, "dummy", False):
        return []
    tags = getattr(ctx, "desk_tags_pelvis", None)
    if tags is None:
        tags = results.load_desk_tags()
    return [T_torso_pelvis[:3, :3] @ np.asarray(p) + T_torso_pelvis[:3, 3] for p in tags]


def report(plan, quiet=False):
    if quiet:
        return
    if not plan.ok:
        print("[approach] NG: %s" % plan.reason)
        return
    print("[approach] 上面の中心 %s m（torso）" % np.round(plan.top_torso, 3))
    print("[approach] IK OK: 最大残差 %.2f mm、最大傾き %.2f°、可動範囲までの最小余裕 %.2f rad"
          % (plan.worst_residual_mm, plan.worst_tilt_deg, plan.min_margin_rad))
    print("[approach] 上面の法線 %s から近づく。箱・机・体までの余裕 %.0f mm（クリアランスを除く）"
          % (np.round(-plan.down, 3), plan.clearance_mm))
    print("[approach] 待機位置まで: %s、関節空間の長さ %.2f rad（干渉しない候補 %d 個のうち最短）"
          % (plan.method, plan.path_length_rad, plan.candidates))


def body_now(ctx, waist, offline=False):
    """自己干渉に使う体の関節角。腰は waist、右腕はいまの計測値（オフラインなら立ち姿勢の値）。"""
    right = None
    if not offline and getattr(ctx, "bridge", None) is not None:
        right = getattr(ctx.bridge.latest(), "right_arm", None)
    return body_joints(waist, right)


def check(ctx, waist, arm, offline, lift=False, quiet=False):
    """approach（lift=True なら持上げまで）の IK が解けるかを確認する。"""
    T_pb, size = box_pelvis(ctx, allow_default=offline)
    frames = TorsoFrames()
    bent = [waist[0], waist[1], ctx.cfg.waist_pitch_rad]  # posture 後の腰
    T_tp = frames.torso_from_pelvis(bent)
    from . import offload
    plan = plan_approach(T_tp @ T_pb, size, T_tp, arm, ctx.cfg["pick"], ctx.cfg["ik"], frames,
                         tags_torso=desk_tags(ctx, T_tp), map_fn=offload.map,
                         body_joints=body_now(ctx, bent, offline))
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
    if getattr(ctx, "box_pelvis", None) is None:
        # 動かす工程は、この実行で認識した箱だけを使う（保存した古い detect の結果では IK に進まない）
        from .detect import run_detect
        print("[approach] この実行で箱を認識する")
        run_detect(ctx)  # 箱が見えなければ、ここで止まる
    T_pb, size = ctx.box_pelvis
    T_tp = ctx.frames().torso_from_pelvis_now()
    sample = ctx.bridge.latest()
    arm0 = sample.arm
    print("[approach] 経路を計画する（候補を別プロセスで並列に解く）")
    t = time.monotonic()
    plan = plan_approach(T_tp @ T_pb, size, T_tp, np.asarray(arm0), ctx.cfg["pick"], ctx.cfg["ik"],
                         tags_torso=desk_tags(ctx, T_tp), map_fn=offload.map,
                         body_joints=body_joints(sample.waist, getattr(sample, "right_arm", None)))
    print("[approach] 計画 %.1f 秒" % (time.monotonic() - t))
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
