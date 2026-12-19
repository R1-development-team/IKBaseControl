"""box_detect の工程: 置いた箱を認識し直す（IKBaseControl の detect と同じ処理）。ロボットは動かさない。

荷札を持った右手が視野に入らないよう、右手は待機位置の高さに保持したまま、または単独では手を動かさずに認識する。
結果は runs/latest/box_detect.json（torso と pelvis）。
"""
import time

import cv2
import numpy as np

from controller.box_frame import Acceptance, box_in_torso
from . import world as W


def run_box_detect(ctx):
    from perception.box_detector import BoxDetector
    cfg = ctx.cfg["perception"]
    camera, frames = ctx.camera(), ctx.frames()
    detector = BoxDetector()
    expected = np.asarray(cfg["box_size_m"], float)
    acc = Acceptance(cfg, expected)
    deadline, last_print, why = time.monotonic() + cfg["timeout_s"], 0., "no frame"
    while True:
        if time.monotonic() > deadline:
            raise RuntimeError("箱を採用できない（%s）" % why)
        frame = camera.next(timeout=2.)
        T_opt, T_pel = frames.at(frame)
        view = detector.update(frame.depth, cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2GRAY), frame.K, frame.stamp_ns)
        box = box_in_torso(view, T_opt, T_pel, height=expected[2]) if view.found else None
        accepted, why = acc.update(box)
        if accepted is not None:
            break
        if time.monotonic() - last_print > 1.:
            print("[box_detect] %s: %s / %s" % (view.status, why, view.message))
            last_print = time.monotonic()
    box = dict(T=accepted.T, size=accepted.size)
    if ctx.world is None:
        try:
            ctx.world = W.live_world(ctx.cfg, T_pel)  # 山は runs/latest の label_detect から
        except RuntimeError:
            ctx.world = W.live_world(ctx.cfg, T_pel, {}, ctx.cfg["labels"]["desk_z_pelvis_m"])
    ctx.world["box"] = box
    Tpt = np.linalg.inv(T_pel)
    tags = [Tpt[:3, :3] @ p + Tpt[:3, 3] for p in accepted.desk_tags]
    if tags:  # 机の面の高さは、机の AprilTag で更新する
        ctx.world["desk_z_pelvis"] = float(np.median([p[2] for p in tags]))
    W.save_box(ctx.world, stamp_ns=frame.stamp_ns, T_torso_optical=T_opt, desk_tags_pelvis=tags)
    from .motion import snapshot
    from .plans import project

    def draw(view, f):  # 箱の上面中央を描く
        u, v = project(T_opt, f.K, [accepted.top_center])[0]
        if np.isfinite(u):
            cv2.drawMarker(view, (int(u), int(v)), (255, 0, 0), cv2.MARKER_CROSS, 30, 2)
    snapshot(ctx, "4_box_detect", draw)
    top = W.to_pelvis(ctx.world, accepted.top_center)
    print("[box_detect] 採用: 上面中央 pelvis (%.3f, %.3f, %.3f) m、寸法 %s m"
          % (top[0], top[1], top[2], np.round(accepted.size, 3)))
