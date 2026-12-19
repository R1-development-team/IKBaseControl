"""detect の工程: 箱を3次元で認識し、torso 座標で採用する。ロボットは動かさない。"""
import time

import cv2
import numpy as np

from controller.box_frame import Acceptance, box_in_torso
from perception.box_detector import BoxDetector
from . import results


def desk_height(view, T_torso_optical, up):
    """机の平面上の点の、torso 座標での高さ（up 方向）。"""
    p_opt = view.desk_normal * view.desk_offset
    p = T_torso_optical[:3, :3] @ p_opt + T_torso_optical[:3, 3]
    return float(p @ up)


def run_detect(ctx):
    if getattr(ctx, "dummy", False):
        from .dummy import run_dummy_detect
        return run_dummy_detect(ctx)
    cfg = ctx.cfg["perception"]
    camera, frames = ctx.camera(), ctx.frames()
    detector = BoxDetector()
    expected = np.asarray(cfg["box_size_m"], float)
    acc = Acceptance(cfg, expected)
    deadline, last_print, checked_tf = time.monotonic() + cfg["timeout_s"], 0., False
    why = "no frame"
    while True:
        if time.monotonic() > deadline:
            raise RuntimeError("箱を採用できない（%s）" % why)
        frame = camera.next(timeout=2.)
        try:
            T_opt, T_pel = frames.at(frame)
        except Exception as exc:
            if not checked_tf:
                print("[detect] tf を取得できない: %s\n利用できるフレーム:\n%s" % (exc, camera.frames()))
                checked_tf = True
            why = "tf"
            continue
        if not checked_tf:
            print("[detect] tf OK: %s ← %s, %s ← %s" % (ctx.cfg["tf"]["torso_frame"], frame.frame_id,
                                                       ctx.cfg["tf"]["torso_frame"], ctx.cfg["tf"]["pelvis_frame"]))
            checked_tf = True
        gray = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2GRAY)
        view = detector.update(frame.depth, gray, frame.K, frame.stamp_ns)
        box = box_in_torso(view, T_opt, T_pel, height=expected[2]) if view.found else None
        accepted, why = acc.update(box)
        now = time.monotonic()
        if accepted is None and now - last_print > 1.:
            print("[detect] %s: %s / %s（机: %s）" % (view.status, why, view.message, view.desk_source))
            last_print = now
        if accepted is not None:
            break
    up = T_pel[:3, :3] @ np.array([0., 0., 1.])
    ctx.box_pelvis = (np.linalg.inv(T_pel) @ accepted.T, accepted.size)
    T_pt = np.linalg.inv(T_pel)
    ctx.desk_tags_pelvis = [T_pt[:3, :3] @ p + T_pt[:3, 3] for p in accepted.desk_tags]
    results.save_box(accepted, T_pel, stamp_ns=frame.stamp_ns, camera_frame=frame.frame_id,
                     T_torso_optical=T_opt)
    print("[detect] 採用: 中心 %s m（torso）、寸法 %s m、上面の中心 %s m"
          % (np.round(accepted.T[:3, 3], 3), np.round(accepted.size, 3), np.round(accepted.top_center, 3)))
    print("[detect] 机と箱の底面の距離 %.1f mm、机の高さ（torso の上方向）%.3f m"
          % (1000 * accepted.desk_gap, desk_height(view, T_opt, up)))
    print("[detect] 机の広さに使う AprilTag: %d 個%s" % (len(accepted.desk_tags),
          "" if accepted.desk_tags else "（箱の周りだけを机とみなす）"))


def observe_boxes(ctx, duration_s):
    """duration_s の間、箱を認識し続けて torso 座標の BoxInTorso の列を返す（採用の条件は見ない）。"""
    if getattr(ctx, "dummy", False):
        from .dummy import dummy_observe
        print("[lift] ダミーの箱: 箱は手と一緒に動いたとみなす")
        return dummy_observe(ctx)
    camera, frames = ctx.camera(), ctx.frames()
    detector = BoxDetector()
    height = ctx.cfg["perception"]["box_size_m"][2]
    boxes, deadline = [], time.monotonic() + duration_s
    while time.monotonic() < deadline:
        frame = camera.next(timeout=2.)
        T_opt, T_pel = frames.at(frame)
        view = detector.update(frame.depth, cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2GRAY), frame.K, frame.stamp_ns)
        if view.found:
            boxes.append(box_in_torso(view, T_opt, T_pel, height=height))
    return boxes
