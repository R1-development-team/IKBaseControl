"""腰の角度を入れた G1 の FK。

box_picking_R1 7584484 r1_runtime/hardware/g1_observation.py の G1Kinematics を元にしている。
ArmKinematics は腰を 0 に固定して解くので、腰を曲げたときの手先とカメラの位置はここで求める。
"""
from pathlib import Path
from xml.etree import ElementTree

import numpy as np

from .kinematics import ArmKinematics
from ik_base_control.paths import share

URDF = share() / "assets/g1/G1_EDU_29DOF_NIDEC_V2_Ejector_B.urdf"
WAIST_NAMES = ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")
ARM_NAMES = ("left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
             "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint")
SPINDLE = "left_suction_spindle_joint"
# head_optical の x 右、y 下、z 前を、d435_link の前・左・上で表したもの
OPTICAL_AXES = np.array(((0, 0, 1), (-1, 0, 0), (0, -1, 0)), dtype=float)


def pose(rotation, position):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = rotation, position
    return t


def _chain(urdf, joints, tip, expected):
    """腰とスピンドルも動く関節として扱う ArmKinematics を作る。"""
    model = ArmKinematics(urdf, 0., tip_link=tip)
    limits = []
    for index, (xyz, rotation, _, name, _) in enumerate(model.chain):
        joint = joints[name]
        if joint.get("type") == "fixed":
            continue
        axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
        bound = joint.find("limit").attrib
        model.chain[index] = xyz, rotation, axis, name, bound
        limits.append((-np.inf, np.inf) if name == SPINDLE else (float(bound["lower"]), float(bound["upper"])))
    model.names = tuple(name for _, _, axis, name, _ in model.chain if axis is not None)
    if model.names != expected:
        raise ValueError("unexpected G1 chain: %s" % (model.names,))
    model.bounds = np.asarray(limits).T
    return model


class G1Kinematics:
    def __init__(self, urdf=URDF):
        joints = {j.get("name"): j for j in ElementTree.parse(str(urdf)).findall("joint")}
        self._tcp = _chain(urdf, joints, "left_suction_tcp", WAIST_NAMES + ARM_NAMES + (SPINDLE,))
        self._camera = _chain(urdf, joints, "d435_link", WAIST_NAMES)
        self.waist_bounds = self._camera.bounds
        self.arm_bounds = self._tcp.bounds[:, 3:10]

    def pelvis_from_tcp(self, waist_q, arm_q, spindle_deg=0.):
        q = np.r_[np.asarray(waist_q, float), np.asarray(arm_q, float), np.deg2rad(spindle_deg)]
        if q.shape != (11,) or not np.isfinite(q).all():
            raise ValueError("invalid G1 joint sample")
        p, r = self._tcp.transform(q)
        return pose(r, p)

    def pelvis_from_optical(self, waist_q):
        waist = np.asarray(waist_q, float)
        if waist.shape != (3,) or not np.isfinite(waist).all():
            raise ValueError("invalid G1 waist sample")
        eye, mount = self._camera.transform(waist)
        return pose(mount @ OPTICAL_AXES, eye)


def inverse(T):
    R, t = T[:3, :3], T[:3, 3]
    return pose(R.T, -R.T @ t)


class TorsoFrames:
    """tf が使えないときの代わり: URDF と計測した腰角度から torso 基準の変換を作る。"""

    def __init__(self, urdf=URDF):
        joints = {j.get("name"): j for j in ElementTree.parse(str(urdf)).findall("joint")}
        self._torso = _chain(urdf, joints, "torso_link", WAIST_NAMES)
        self._camera = _chain(urdf, joints, "d435_link", WAIST_NAMES)

    def torso_from_pelvis(self, waist_q):
        p, r = self._torso.transform(np.asarray(waist_q, float))
        return inverse(pose(r, p))

    def torso_from_optical(self):
        """カメラは torso に固定なので、腰が 0 のときの値で求めてよい。"""
        zero = np.zeros(3)
        eye, mount = self._camera.transform(zero)
        return self.torso_from_pelvis(zero) @ pose(mount @ OPTICAL_AXES, eye)
