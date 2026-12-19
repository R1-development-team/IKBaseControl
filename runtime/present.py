"""present の工程: 持ち上げた箱を、側面がカメラに正対する位置へ運ぶ。"""
import numpy as np

from controller.g1_kinematics import TorsoFrames
from controller.pick import TorsoFK, line, make_ik, plan_approach
from controller.present import PresentIK, plan_present
from . import results
from .approach import box_pelvis, move

RAISE_M = .10  # 提示の前に、持上げ位置からさらに上げる量（机と隣の物から離す）


def intrinsics(ctx, nominal=False):
    """K と画像サイズ。カメラがつながっていれば CameraInfo、なければ設定の既定値。"""
    c = ctx.cfg["camera"]
    if not nominal and ctx.cfg["tf"]["source"] == "tf" and ctx.bridge is not None and ctx.bridge.body is not None:
        frame = ctx.camera().next(timeout=2.)
        return frame.K, (frame.rgb.shape[1], frame.rgb.shape[0])
    fx, w, h = c["nominal_fx"], c["nominal_size"][0], c["nominal_size"][1]
    return np.array([[fx, 0, w / 2], [0, fx, h / 2], [0, 0, 1]]), (w, h)


def report(plan, quiet=False):
    if quiet:
        return
    if not plan.ok:
        print("[present] NG: %s" % plan.reason)
        return
    print("[present] IK OK: 面までの距離 %.2f m、可動範囲までの最小余裕 %.2f rad" % (plan.face_distance_m, plan.margin_rad))
    for v in plan.views:
        print("[present]   スピンドル %3d°: %s 面、入射 %.1f°、画像の縁まで %.0f px、短辺 %.0f px"
              % (v.spindle_deg, v.face, v.incidence_deg, v.min_margin_px, v.short_side_px))


def check(ctx, waist, arm, offline, quiet=False):
    """approach → lift → present の IK と、面が見える条件を確認する（T_tcp_box は記録があれば使う）。"""
    frames = TorsoFrames()
    T_pb, size = box_pelvis(ctx, allow_default=offline)
    T_tp = frames.torso_from_pelvis([waist[0], waist[1], ctx.cfg.waist_pitch_rad])
    ap = plan_approach(T_tp @ T_pb, size, T_tp, arm, ctx.cfg["pick"], ctx.cfg["ik"], frames)
    if not ap.ok:
        print("[approach] NG: %s" % ap.reason)
        return False
    ik = make_ik(ap.down, ap.side, ctx.cfg["ik"])
    lift_q = line(ik, ap.contact_q, ap.contact_point, ap.contact_point - ap.down * ctx.cfg["pick"]["lift_m"])[-1]
    try:
        T_tcp_box = np.asarray(results.load("lift")["T_tcp_box"])
    except RuntimeError:
        T_tcp_box = np.linalg.inv(TorsoFK(frames).torso_from_tcp(ap.contact_q)) @ (T_tp @ T_pb)
        if not quiet:
            print("[present] lift の記録がないので、上面の中心で吸着したとして確認する")
    K, wh = intrinsics(ctx, nominal=quiet)
    plan = plan_present(frames.torso_from_optical(), T_tcp_box, size, lift_q, K, wh,
                        ctx.cfg["present"], ctx.cfg["ik"])
    report(plan, quiet)
    return plan.ok


def ensure_lift(ctx):
    if ctx.lift is None:
        from .grasp import run_lift
        print("[present] lift がまだなので先に動かす")
        run_lift(ctx)


def T_torso_optical(ctx):
    frames = ctx.frames()
    if frames.urdf is not None:
        return frames.urdf.torso_from_optical()
    cam = ctx.cfg["tf"].get("camera_frame") or ctx.camera().next(timeout=2.).frame_id
    return ctx.camera().lookup(ctx.cfg["tf"]["torso_frame"], cam, 0)


def run_present(ctx):
    ensure_lift(ctx)
    ik_cfg = ctx.cfg["ik"]
    T_tcp_box = np.asarray(ctx.lift["T_tcp_box"])
    size = np.asarray(ctx.approach["size_m"])
    K, wh = intrinsics(ctx)
    T_to = T_torso_optical(ctx)
    a = ctx.approach
    up_ik = make_ik(a["down"], a["side"], ik_cfg)
    q = np.asarray(ctx.bridge.latest().arm)
    start = up_ik.transform(q)[0]
    raise_path = line(up_ik, q, start, start - np.asarray(a["down"]) * RAISE_M)
    plan = plan_present(T_to, T_tcp_box, size, raise_path[-1], K, wh, ctx.cfg["present"], ik_cfg, PresentIK())
    report(plan)
    if not plan.ok:
        raise RuntimeError(plan.reason)
    print("[present] さらに %.0f mm 上げる" % (1000 * RAISE_M))
    for qq in raise_path:
        move(ctx, qq, 3 * ik_cfg["joint_tol_rad"])
    print("[present] カメラの前へ（関節空間）")
    steps = 20
    q0 = raise_path[-1]
    for i in range(1, steps + 1):
        move(ctx, q0 + (plan.q - q0) * i / steps, 3 * ik_cfg["joint_tol_rad"])
    error = move(ctx, plan.q, ik_cfg["joint_tol_rad"], ik_cfg["settle_s"])
    print("[present] ゴール: 関節の誤差 %.3f rad" % error)
    ctx.present = dict(q=plan.q, raise_q=raise_path[-1], face_distance_m=plan.face_distance_m,
                       T_torso_tcp=plan.T_torso_tcp, T_torso_optical=T_to, K=K, image_wh=wh)
    results.save("present", ctx.present)


def back_from_present(ctx):
    """提示位置から、持上げ位置まで戻る（返却の前半）。"""
    ik_cfg, p = ctx.cfg["ik"], ctx.present
    q0, q1 = np.asarray(ctx.bridge.latest().arm), np.asarray(p["raise_q"])
    for i in range(1, 21):
        move(ctx, q0 + (q1 - q0) * i / 20, 3 * ik_cfg["joint_tol_rad"])
    a = ctx.approach
    ik = make_ik(a["down"], a["side"], ik_cfg)
    start = ik.transform(q1)[0]
    for qq in line(ik, q1, start, start + np.asarray(a["down"]) * RAISE_M):
        move(ctx, qq, 3 * ik_cfg["joint_tol_rad"])
