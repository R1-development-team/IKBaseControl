"""ダミーの箱（`--dummy-box`）: 箱を置かずに、実機で同じ動作を確かめるための仮想の箱。

- 箱の位置・向き・寸法は `config/sequence.yaml` の `dummy_box`（pelvis 座標）で決める。
- detect はカメラを使わずにこの箱を採用する。机は箱の底面にあるとみなす（AprilTag は使わない）。
- posture は検出を待たずに `waist.pitch_deg` まで曲げて止める（箱がないので検出は動かない）。
- lift の判定は、箱が手と一緒に動いたとみなす（吸着に成功した場合と同じ動作で進む）。
"""
import math

import numpy as np

from controller.box_frame import BoxInTorso
from controller.pick import TorsoFK


def dummy_box_pelvis(cfg):
    d = cfg["dummy_box"]
    a = math.radians(d.get("yaw_deg", 0.))
    T = np.eye(4)
    T[:3, :3] = [[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]
    T[:3, 3] = d["center_pelvis_m"]
    return T, np.asarray(d["size_m"], float)


def run_dummy_detect(ctx):
    from . import results
    T_pb, size = dummy_box_pelvis(ctx.cfg)
    T_tp = ctx.frames().torso_from_pelvis_now()
    box = BoxInTorso(T_tp @ T_pb, size, 0.)
    ctx.box_pelvis, ctx.desk_tags_pelvis = (T_pb, size), []
    results.save_box(box, T_tp, dummy=True)
    print("[detect] ダミーの箱を使う: 中心 %s m（pelvis）、yaw %.0f°、寸法 %s m（カメラは使わない）"
          % (np.round(T_pb[:3, 3], 3), ctx.cfg["dummy_box"].get("yaw_deg", 0.), np.round(size, 3)))


def dummy_observe(ctx):
    """持上げの判定用: 箱が手と一緒に動いたとみなした、いまの箱（torso 座標）。"""
    fk = TorsoFK()
    T_pb, size = ctx.box_pelvis
    box0 = ctx.frames().torso_from_pelvis_now() @ T_pb
    T0 = fk.torso_from_tcp(np.asarray(ctx.approach["contact_q"]))
    T1 = fk.torso_from_tcp(np.asarray(ctx.bridge.latest().arm))
    return [BoxInTorso(T1 @ np.linalg.inv(T0) @ box0, size, 0.)]
