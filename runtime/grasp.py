"""grasp と lift の工程: 吸着 ON → 5 秒待ち → 5 cm 持上げ → 箱が手と一緒に動いたかを判定。

失敗したら吸着を OFF にして予備位置へ戻り、箱を認識し直してもう一度アプローチする。
"""
import time

import numpy as np

from controller.pick import TorsoFK, judge_lift, line, make_ik
from . import results
from .approach import move, run_approach
from .trajectory import follow
from .detect import observe_boxes, run_detect


def ensure_approach(ctx):
    if ctx.approach is None:
        print("[grasp] approach がまだなので先に動かす")
        run_approach(ctx)


def run_grasp(ctx):
    ensure_approach(ctx)
    hand = ctx.hand()
    hand.suction(True)
    wait = ctx.cfg["pick"]["suction_wait_s"]
    print("[grasp] %.1f 秒待つ" % wait)
    time.sleep(wait)
    status = hand.status()
    if status.pump_reported != "on":
        raise RuntimeError("ポンプが ON のまま報告されない（%s）" % status.pump_reported)
    ctx.grasped = True


def lift_path(ctx, distance):
    a, ik = ctx.approach, make_ik(ctx.approach["down"], ctx.approach["side"], ctx.cfg["ik"])
    start = np.asarray(a["contact_point"])
    return line(ik, np.asarray(a["contact_q"]), start, start - np.asarray(a["down"]) * distance, step=.005)


def box_center_now(ctx):
    """detect で見た箱の中心（pelvis 固定）を、いまの torso 座標に直す。"""
    T_pb = np.asarray(ctx.approach["T_pelvis_box"])
    return (ctx.frames().torso_from_pelvis_now() @ T_pb)[:3, 3]


def try_lift(ctx, fk):
    cfg, ik = ctx.cfg["pick"], ctx.cfg["ik"]
    q0 = np.asarray(ctx.bridge.latest().arm)
    T0, box0 = fk.torso_from_tcp(q0), box_center_now(ctx)
    path = lift_path(ctx, cfg["lift_m"])
    print("[lift] %.0f mm 持ち上げる" % (1000 * cfg["lift_m"]))
    follow(ctx, path, ik["joint_tol_rad"], ik["settle_s"], speed_ratio=.4)
    T1 = fk.torso_from_tcp(np.asarray(ctx.bridge.latest().arm))
    boxes = observe_boxes(ctx, cfg["observe_s"])
    if not boxes:
        raise RuntimeError("持ち上げた後に箱が見えない。判定できないので止める（箱は下ろしてから離す）")
    box1 = np.median([b.T[:3, 3] for b in boxes], axis=0)
    ok, delta, hand = judge_lift(T0, T1, box0, box1, cfg["fail_ratio"])
    print("[lift] 手の移動 %.1f mm、手から見た箱の変化 %.1f mm → %s"
          % (1000 * hand, 1000 * delta, "吸着成功" if ok else "吸着失敗（箱が残った）"))
    last = boxes[-1].T.copy()
    last[:3, 3] = box1
    return ok, T1, last, path


def retry(ctx):
    """吸着を OFF にして予備位置まで戻り、認識し直してアプローチし直す。"""
    hand, ik = ctx.hand(), ctx.cfg["ik"]
    hand.suction(False)
    time.sleep(ctx.cfg["place"]["release_wait_s"])
    a = ctx.approach
    back = line(make_ik(a["down"], a["side"], ik), np.asarray(ctx.bridge.latest().arm),
                np.asarray(a["contact_point"]) - np.asarray(a["down"]) * ctx.cfg["pick"]["lift_m"],
                np.asarray(a["pre_point"]))
    follow(ctx, back, ik["joint_tol_rad"])
    ctx.box_pelvis = None
    run_detect(ctx)
    run_approach(ctx)
    run_grasp(ctx)


def run_lift(ctx):
    if not getattr(ctx, "grasped", False):
        run_grasp(ctx)
    fk = TorsoFK()
    retries = ctx.cfg["pick"]["max_retries"]
    for attempt in range(retries + 1):
        if attempt:
            print("[lift] やり直し %d/%d" % (attempt, retries))
            retry(ctx)
        ok, T_tcp, T_box, _ = try_lift(ctx, fk)
        if ok:
            T_tcp_box = np.linalg.inv(T_tcp) @ T_box
            ctx.lift = dict(T_tcp_box=T_tcp_box, lift_q=np.asarray(ctx.bridge.latest().arm), attempts=attempt + 1)
            results.save("lift", ctx.lift)
            return
    raise RuntimeError("吸着に %d 回失敗した" % (retries + 1))


def put_back(ctx):
    """持っている箱を元の高さに下ろして吸着を OFF にし、予備位置へ退避する。

    途中の工程で止めたとき（--until grasp / lift など）に、箱を持ったまま arm_sdk を手放さないため。
    """
    a, ik_cfg, place = ctx.approach, ctx.cfg["ik"], ctx.cfg["place"]
    ik = make_ik(a["down"], a["side"], ik_cfg)
    up = -np.asarray(a["down"])
    contact = np.asarray(a["contact_point"])
    place_point = contact + up * (ctx.cfg["pick"]["press_m"] + place["clearance_m"])  # 箱の底が机の面
    q = np.asarray(ctx.bridge.latest().arm)
    now = ik.transform(q)[0]
    print("[place] 箱を下ろす")
    down_path = line(ik, q, now, place_point)
    from .present import held_box_depth
    depth, spindle = held_box_depth(ctx, down_path)
    if depth > 0:
        raise RuntimeError("箱を下ろす経路で箱が胴体に %.1f mm 入る（スピンドル %.0f°）。動かさずに止める"
                           % (1000 * depth, spindle))
    follow(ctx, down_path, ik_cfg["joint_tol_rad"], ik_cfg["settle_s"], speed_ratio=.4)
    q = down_path[-1]
    ctx.hand().suction(False)
    time.sleep(place["release_wait_s"])
    ctx.grasped = False
    print("[place] 予備位置へ退避")
    follow(ctx, line(ik, q, place_point, np.asarray(a["pre_point"])), ik_cfg["joint_tol_rad"])
