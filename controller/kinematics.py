"""[box_picking_R1 7584484 controller/kinematics.py からコピー] Position/normal IK in the workcell frame, with the pelvis pose measured at rest."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


class ArmKinematics:
    def __init__(self, urdf: Path, tip_offset, *, tip_link="left_wrist_roll_link"):
        tree = ET.parse(urdf)
        joints = {j.find("child").attrib["link"]: j for j in tree.findall("joint")}
        link = tip_link
        chain = []
        while link in joints:
            j = joints[link]
            origin = j.find("origin")
            attr = {} if origin is None else origin.attrib
            xyz = np.fromstring(attr.get("xyz", "0 0 0"), sep=" ")
            orientation = Rotation.from_euler("xyz", np.fromstring(attr.get("rpy", "0 0 0"), sep=" ")).as_matrix()
            moving = j.attrib["name"].startswith("left_") and j.attrib["type"] == "revolute"
            axis = np.fromstring(j.find("axis").attrib["xyz"], sep=" ") if moving else None
            bounds = j.find("limit").attrib if moving else {}
            chain.append((xyz, orientation, axis, j.attrib["name"], bounds))
            link = j.find("parent").attrib["link"]
        self.chain = list(reversed(chain))
        self.base_position, self.base_rotation = np.zeros(3), np.eye(3)
        self.names = [name for _, _, axis, name, _ in self.chain if axis is not None]
        self.bounds = np.array([[float(l["lower"]), float(l["upper"])] for _, _, a, _, l in self.chain if a is not None]).T
        offset = np.asarray(tip_offset, dtype=float)
        self.tip_offset = np.array([float(offset), 0, 0]) if offset.ndim == 0 else offset

    def transform(self, q):
        """Return position and orientation with waist and independent tool joints at zero."""
        p, rot = self.base_position, self.base_rotation
        angles = iter(q)
        for translation, orientation, axis, _, _ in self.chain:
            p = p + rot @ translation
            rot = rot @ orientation
            if axis is not None:
                rot = rot @ Rotation.from_rotvec(axis * next(angles)).as_matrix()
        return p + rot @ self.tip_offset, rot

    def pose(self, q):
        position, rotation = self.transform(q)
        return position, rotation[:, 0]

    def solve(self, point, initial):
        def residual(q):
            p, normal = self.pose(q)
            return np.r_[p - point, 0.12 * (normal - [1, 0, 0]), 0.002 * q[-1]]
        fit = least_squares(residual, initial, bounds=self.bounds, max_nfev=100)
        return fit.x
