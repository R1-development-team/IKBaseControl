"""持っている箱と胴体（torso_link のメッシュ）の干渉。座標は torso。

胴体のメッシュ assets/g1/meshes/torso_link_rev_1_0.STL は box_picking_R1 06533d9 からコピーした
（Unitree の g1_29dof_rev_1_0。torso_link の visual で、原点のずれはない）。
頂点を箱座標に直し、箱（寸法 + clearance）の内側に入った深さの最大を「侵入」とする。
"""
from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

from .clearance import joint_path
from .g1_kinematics import URDF

TORSO_MESH = URDF.parent / "meshes" / "torso_link_rev_1_0.STL"
SWEEP_STEP_DEG = 5.  # スピンドルの1回転を調べる刻み
PATH_STEP_RAD = .005  # 経路を調べる関節の刻み（箱の移動は 1 刻みで数 mm 以下）


def stl_vertices(path):
    """バイナリ STL の頂点（重複を除く）。"""
    data = path.read_bytes()
    n = int(np.frombuffer(data, "<u4", 1, 80)[0])
    tri = np.frombuffer(data, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), n, 84)
    return np.unique(tri["v"].reshape(-1, 3).astype(float).round(5), axis=0)


@lru_cache(maxsize=1)
def torso_points():
    return stl_vertices(TORSO_MESH)


def intrusion(T_torso_box, size, clearance=0., points=None):
    """胴体の頂点が箱（各辺を clearance だけ広げたもの）に入る深さの最大 [m]。正なら干渉。"""
    pts = torso_points() if points is None else points
    T = np.asarray(T_torso_box, float)
    local = (pts - T[:3, 3]) @ T[:3, :3]
    depth = np.asarray(size, float) / 2 + clearance - np.abs(local)
    return float(np.max(np.min(depth, axis=1)))


def spindle_rot(deg):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec([np.radians(deg), 0, 0]).as_matrix()
    return T


def dense(path, step=PATH_STEP_RAD):
    """follow と同じく、点の間を関節空間の直線で埋める。"""
    path = [np.asarray(q, float) for q in path]
    out = path[:1]
    for a, b in zip(path[:-1], path[1:]):
        out += joint_path(a, b, step)
    return out


def path_intrusion(fk, T_tcp_box, size, path, spindle_deg=0., clearance=0.):
    """経路（関節角の列）を通る間の侵入の最大 [m] と、その点の番号（dense にした後）。"""
    T_tb = spindle_rot(spindle_deg) @ np.asarray(T_tcp_box, float)
    worst, at = -np.inf, -1
    for i, q in enumerate(dense(path)):
        d = intrusion(fk.torso_from_tcp(q) @ T_tb, size, clearance)
        if d > worst:
            worst, at = d, i
    return worst, at


def sweep_intrusion(fk, T_tcp_box, size, q, clearance=0., step=SWEEP_STEP_DEG):
    """その姿勢でスピンドルを1回転させる間の侵入の最大 [m]。"""
    T_torso_tcp = fk.torso_from_tcp(q)
    T_tb = np.asarray(T_tcp_box, float)
    return max(intrusion(T_torso_tcp @ spindle_rot(s) @ T_tb, size, clearance)
               for s in np.arange(0., 360., step))
