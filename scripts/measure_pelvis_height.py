#!/usr/bin/env python3
"""立っているときの、床から pelvis までの高さと、机の面の pelvis z を求める（読み取り専用）。

rt/lowstate の脚12軸の関節角と pelvis の IMU（roll・pitch）を数秒記録し、URDF の FK で
両足の足裏の点（left/right_ankle_roll_link の collision の球の下端）までの鉛直の距離を求める。
rt/arm_sdk には何も書かない。

  python scripts/measure_pelvis_height.py                     # 実機（机の高さ 0.72 m）
  python scripts/measure_pelvis_height.py --desk-m 0.72 --seconds 3
  python scripts/measure_pelvis_height.py --offline           # 脚を伸ばした姿勢で計算だけ
"""
import argparse
import sys
import time
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from controller.g1_kinematics import URDF  # noqa: E402

# G1 29DoF の motor_state の 0〜11 番
LEGS = tuple("%s_%s_joint" % (side, name) for side in ("left", "right")
             for name in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll"))
FEET = ("left_ankle_roll_link", "right_ankle_roll_link")


def sole_points(urdf, q, rpy=(0., 0., 0.)):
    """pelvis を原点、z を鉛直上にした座標で、両足の足裏の点（球の下端）を返す。"""
    tree = ElementTree.parse(str(urdf))
    joints = {j.find("child").get("link"): j for j in tree.findall("joint")}
    links = {link.get("name"): link for link in tree.findall("link")}
    level = Rotation.from_euler("xyz", (rpy[0], rpy[1], 0.)).as_matrix()  # IMU の yaw は使わない
    out = {}
    for foot in FEET:
        chain, link = [], foot
        while link in joints:
            chain.append(joints[link])
            link = joints[link].find("parent").get("link")
        if link != "pelvis":
            raise ValueError("%s が pelvis につながらない" % foot)
        p, rot = np.zeros(3), level
        for joint in reversed(chain):
            origin = joint.find("origin")
            attr = {} if origin is None else origin.attrib
            p = p + rot @ np.fromstring(attr.get("xyz", "0 0 0"), sep=" ")
            rot = rot @ Rotation.from_euler("xyz", np.fromstring(attr.get("rpy", "0 0 0"), sep=" ")).as_matrix()
            name = joint.get("name")
            if name in q:
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                rot = rot @ Rotation.from_rotvec(axis * q[name]).as_matrix()
        points = []
        for col in links[foot].findall("collision"):
            sphere = col.find("geometry/sphere")
            if sphere is None:
                continue
            origin = col.find("origin")
            xyz = np.fromstring("0 0 0" if origin is None else origin.get("xyz", "0 0 0"), sep=" ")
            points.append(p + rot @ xyz - [0., 0., float(sphere.get("radius"))])
        if not points:
            raise ValueError("%s に足裏の球がない" % foot)
        out[foot] = np.array(points)
    return out


def record(interface, domain, seconds):
    from unitree_sdk2py.core import channel
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    channel.ChannelFactoryInitialize(domain, interface)
    samples = []

    def receive(state):
        if len(state.motor_state) == 35:
            samples.append([state.motor_state[i].q for i in range(12)] + list(state.imu_state.rpy[:2]))

    reader = channel.ChannelSubscriber("rt/lowstate", LowState_)
    reader.Init(receive)
    time.sleep(seconds)
    if len(samples) < 10:
        raise RuntimeError("rt/lowstate を受信できない（%d 件）" % len(samples))
    data = np.array(samples)
    span = np.ptp(data[:, :12], axis=0).max()
    median = np.median(data, axis=0)
    return dict(zip(LEGS, median[:12])), tuple(median[12:14]), len(samples), span


def main(argv=None):
    from runtime.config import load

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--desk-m", type=float, default=0.72, help="床から机の面までの高さ [m]")
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--offline", action="store_true", help="脚を伸ばした姿勢（関節角 0）で計算する")
    args = ap.parse_args(argv)

    if args.offline:
        q, rpy = dict.fromkeys(LEGS, 0.), (0., 0.)
        print("[offline] 脚の関節角 0、IMU 水平")
    else:
        cfg = load()
        q, rpy, n, span = record(cfg["robot"]["interface"], cfg["robot"]["domain"], args.seconds)
        print("記録 %d 件、脚の関節角の最大の変動 %.4f rad" % (n, span))
        if span > 0.02:
            print("警告: 記録中に脚が動いている。静止して測り直すこと")
    print("脚の関節角 [deg]: " + ", ".join("%s %.1f" % (k.replace("_joint", ""), np.degrees(v)) for k, v in q.items()))
    print("IMU roll %.2f°, pitch %.2f°" % tuple(np.degrees(rpy)))

    soles = sole_points(URDF, q, rpy)
    for foot, points in soles.items():
        print("%s: 足裏の z %s" % (foot, np.array2string(points[:, 2], precision=4)))
    height = -min(points[:, 2].min() for points in soles.values())
    print("床から pelvis までの高さ: %.3f m" % height)
    print("机の面（床から %.3f m）の pelvis z（鉛直にそろえた座標）: %.3f m" % (args.desk_m, args.desk_m - height))
    return 0


if __name__ == "__main__":
    sys.exit(main())
