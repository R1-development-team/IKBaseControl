"""label_detect の工程: 3つの荷札の山を検出し、荷札座標を torso と pelvis で保存する。ロボットは動かさない。

単独で動かせる（posture の腰の角度で、別の端末から）。結果は runs/latest/label_detect.json。
"""
import time

import cv2
import numpy as np

from perception.label_stacks import StackTracker, find_quads, measure, name_stacks, to_torso
from . import world as W


def detect_once(frame, T_opt, up_tf, L):
    """1フレームの山（StackInTorso の列）と、捨てた四角形の理由。"""
    stacks, rejected = [], []
    for quad in find_quads(frame.rgb, L["roi"], L["binary_threshold"], L["min_area_px"]):
        view, why = measure(quad, frame.depth, frame.K, L)
        if view is None:
            rejected.append(why)
            continue
        up = T_opt[:3, :3] @ view.normal  # 机の面の法線（カメラ側 = 上）
        if up @ up_tf < np.cos(np.radians(15.)):  # 机と平行でない面（箱の側面など）
            rejected.append("面が机と平行でない")
            continue
        stacks.append(to_torso(view, T_opt, up / np.linalg.norm(up), L["preferred_yaw_deg"]))
    return stacks, rejected


def run_label_detect(ctx):
    L = ctx.cfg["labels"]
    camera, frames = ctx.camera(), ctx.frames()
    tracker = StackTracker(L)
    deadline, last_print, why = time.monotonic() + L["timeout_s"], 0., "no frame"
    while True:
        if time.monotonic() > deadline:
            raise RuntimeError("荷札の山を採用できない（%s）" % why)
        frame = camera.next(timeout=2.)
        T_opt, T_pel = frames.at(frame)
        up_tf = T_pel[:3, :3] @ [0., 0., 1.]
        stacks, rejected = detect_once(frame, T_opt, up_tf, L)
        accepted, why = tracker.update(stacks)
        if rejected:
            why += "（捨てた四角形: %s）" % "、".join(rejected)
        if accepted is not None:
            break
        if time.monotonic() - last_print > 1.:
            print("[label_detect] %s" % why)
            last_print = time.monotonic()
    named = name_stacks(accepted, L["stack_order"])
    stacks = {n: dict(center=s.center, up=s.up, long=s.long, height_m=s.height_m) for n, s in named.items()}
    # 山の周りの面は台の上面かもしれないので、机の高さには使わない（箱の検出の机の AprilTag、なければ設定）
    desk_z = W.desk_z(ctx)
    ctx.world = W.live_world(ctx.cfg, T_pel, stacks, desk_z, (ctx.world or {}).get("box"))
    W.save_stacks(ctx.world, stamp_ns=frame.stamp_ns, T_torso_optical=T_opt,
                  corners_torso={n: s.corners for n, s in named.items()})
    from .motion import snapshot
    from .plans import project

    def draw(view, f):  # 採用した山の枠と名前を描く
        for n, st in named.items():
            uv = project(T_opt, f.K, st.corners)
            cv2.polylines(view, [np.rint(uv).astype(np.int32)], True, (255, 200, 0), 2)
            c = np.nanmean(uv, axis=0)
            cv2.putText(view, n, (int(c[0]) - 6, int(c[1]) + 6), 0, .8, (255, 0, 0), 2)
    snapshot(ctx, "1_label_detect", draw)
    for n, s in named.items():
        p = W.to_pelvis(ctx.world, s.center)
        print("[label_detect] 山 %s: 上面中央 pelvis (%.3f, %.3f, %.3f) m、周りの面からの高さ %.1f mm"
              % (n, p[0], p[1], p[2], 1000 * s.height_m))
    print("[label_detect] 机の面の pelvis z %.3f m（干渉の確認に使う）" % desk_z)
    report_reach(ctx.cfg.raw, ctx.world)


def reachable(raw, world, name):
    """山 name の予備位置と押し付けの下端に、水平の右手が届くか（経路の干渉は label_take で見る）。"""
    from controller.label import solve_chain, take_targets
    from . import plans
    targets = take_targets(plans.stack_of(name, world["stacks"][name]), raw)
    sols, bad = solve_chain(plans.ik(raw), ["pre", "bottom"], targets)
    return bad is None, ("" if bad is None else "%s: %s" % (bad, sols[bad].reason))


def report_reach(raw, world):
    """山の位置は決め打ちしないので、検出したらすぐ、右手が届くかを表示する。"""
    for name in world["stacks"]:
        ok, why = reachable(raw, world, name)
        p = W.to_pelvis(world, world["stacks"][name]["center"])
        print("[label_detect] 山 %s: 右手が%s（pelvis (%.3f, %.3f)）%s"
              % (name, "届く" if ok else "届かない", p[0], p[1], "" if ok else "。" + why))
