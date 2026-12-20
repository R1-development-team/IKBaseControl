"""present の工程: 持ち上げた箱を、側面がカメラに正対する位置へ運ぶ。"""
import numpy as np

from controller.g1_kinematics import TorsoFrames
from controller.pick import TorsoFK, line, make_ik, plan_approach
from controller.body import path_intrusion
from controller.present import plan_present_route
from . import results
from .approach import box_pelvis, move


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
    print("[present] IK OK: 面までの距離 %.2f m%s、可動範囲までの最小余裕 %.2f rad、先に %.0f mm 上げる、"
          "箱と胴体の余裕 %.1f mm"
          % (plan.face_distance_m, "（回転時の干渉を避けて 3 cm 遠ざけた）" if plan.pushed else "",
             plan.margin_rad, 1000 * plan.raise_m, -plan.body_mm))
    if plan.self_mm == plan.self_mm:
        print("[present] 腕・吸着ハンドと体の余裕 %s（自己干渉）"
              % ("%.0f mm" % plan.self_mm if np.isfinite(plan.self_mm) else "数 cm 以上"))
    for v in plan.views:
        print("[present]   スピンドル %3d°: %s 面、入射 %.1f°、画像の縁まで %.0f px、短辺 %.0f px"
              % (v.spindle_deg, v.face, v.incidence_deg, v.min_margin_px, v.short_side_px))


def check(ctx, waist, arm, offline, quiet=False):
    """approach → lift → present の IK と、面が見える条件を確認する（T_tcp_box は記録があれば使う）。"""
    frames = TorsoFrames()
    T_pb, size = box_pelvis(ctx, allow_default=offline)
    bent = [waist[0], waist[1], ctx.cfg.waist_pitch_rad]
    T_tp = frames.torso_from_pelvis(bent)
    from . import offload
    from .approach import body_now, desk_tags
    body = body_now(ctx, bent, offline)
    ap = plan_approach(T_tp @ T_pb, size, T_tp, arm, ctx.cfg["pick"], ctx.cfg["ik"], frames,
                       tags_torso=desk_tags(ctx, T_tp), map_fn=offload.map, body_joints=body)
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
    plan = plan_present_route(frames.torso_from_optical(), T_tcp_box, size, lift_q, ap.down, ap.side, K, wh,
                              ctx.cfg["present"], ctx.cfg["ik"], body_joints=body)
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
    from . import offload
    from .trajectory import follow
    ensure_lift(ctx)
    ik_cfg = ctx.cfg["ik"]
    T_tcp_box = np.asarray(ctx.lift["T_tcp_box"])
    size = np.asarray(ctx.approach["size_m"])
    K, wh = intrinsics(ctx)
    T_to = T_torso_optical(ctx)
    a = ctx.approach
    sample = ctx.bridge.latest()
    q = np.asarray(sample.arm)
    # 持上げ後に推定した T_tcp_box で、経路とスピンドルの回転の間に箱が胴体に入らず、
    # 腕が体に当たらないものを選ぶ
    from controller.self_body import body_joints
    plan = offload.call(plan_present_route, T_to, T_tcp_box, size, q, a["down"], a["side"], K, wh,
                        ctx.cfg["present"], ik_cfg,
                        body_joints(sample.waist, getattr(sample, "right_arm", None)))
    report(plan)
    if not plan.ok:
        raise RuntimeError(plan.reason)
    print("[present] さらに %.0f mm 上げてから、カメラの前へ（関節空間、1本の軌道）" % (1000 * plan.raise_m))
    error = follow(ctx, plan.route[1:], ik_cfg["joint_tol_rad"], ik_cfg["settle_s"])
    print("[present] ゴール: 関節の誤差 %.3f rad" % error)
    ctx.present = dict(q=plan.q, route=plan.route, raise_m=plan.raise_m, pushed=plan.pushed,
                       face_distance_m=plan.face_distance_m,
                       T_torso_tcp=plan.T_torso_tcp, T_torso_optical=T_to, K=K, image_wh=wh)
    results.save("present", ctx.present)


def held_box_depth(ctx, path):
    """持っている箱を、いまのスピンドル角で path（関節角の列）に沿って動かしたときに胴体へ入る深さの最大 [m]。

    箱を持っていない、または持上げの記録がないときは -inf（確かめるものがない）。
    """
    if not getattr(ctx, "grasped", False) or not ctx.lift or "T_tcp_box" not in ctx.lift:
        return -np.inf, 0.
    spindle = float(getattr(ctx, "spindle_deg", 0.) or 0.) % 360.
    clearance = ctx.cfg["present"].get("body_clearance_m", .005)
    depth, _ = path_intrusion(TorsoFK(), np.asarray(ctx.lift["T_tcp_box"]), np.asarray(ctx.approach["size_m"]),
                              [np.asarray(ctx.bridge.latest().arm, float)] + [np.asarray(q, float) for q in path],
                              spindle, clearance)
    return depth, spindle


def back_route(ctx):
    """提示位置から持上げ位置へ戻る経路（present で通った経路の逆）と、いまのスピンドル角での箱と胴体の干渉。"""
    route = [np.asarray(q, float) for q in ctx.present["route"]][::-1]
    depth, spindle = held_box_depth(ctx, route)
    return route, spindle, depth


def back_from_present(ctx):
    """提示位置から、持上げ位置まで戻る（返却の前半）。動く前に、いまのスピンドル角で箱が胴体に入らないか確かめる。"""
    from .trajectory import follow
    route, spindle, depth = back_route(ctx)
    if depth > 0:
        raise RuntimeError("返却の経路で箱が胴体に %.1f mm 入る（スピンドル %.0f°）。動かさずに止める"
                           % (1000 * depth, spindle))
    print("[return] present の経路を逆にたどって持上げ位置へ（箱と胴体の余裕 %.1f mm）" % (-1000 * depth))
    follow(ctx, route, ctx.cfg["ik"]["joint_tol_rad"])
