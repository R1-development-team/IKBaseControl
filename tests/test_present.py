"""present: 吸着位置がずれても、4面とも見える提示姿勢が見つかる。"""
import numpy as np
import pytest

from controller.g1_kinematics import TorsoFrames
from controller.pick import TorsoFK, line, make_ik, plan_approach
from controller.present import plan_present
from runtime import config, run_g1

K = np.array([[615., 0, 320], [0, 615., 240], [0, 0, 1]])


@pytest.mark.parametrize("offset", [(0, 0), (.01, .01)])
def test_present_all_faces_visible(offset):
    cfg, frames = config.load(), TorsoFrames()
    T_tp = frames.torso_from_pelvis([0, 0, np.radians(7)])
    T_pb = np.eye(4)
    T_pb[:3, 3] = .30, .04, -.16 + .0625
    _, arm = run_g1.home_state()
    ap = plan_approach(T_tp @ T_pb, np.array([.125] * 3), T_tp, arm, cfg["pick"], cfg["ik"], frames)
    ik = make_ik(ap.down, ap.side, cfg["ik"])
    lift_q = line(ik, ap.contact_q, ap.contact_point, ap.contact_point - ap.down * .05)[-1]
    T_tcp_box = np.linalg.inv(TorsoFK(frames).torso_from_tcp(ap.contact_q)) @ (T_tp @ T_pb)
    T_tcp_box[:3, 3] += T_tcp_box[:3, :3] @ np.array([offset[0], offset[1], 0])
    plan = plan_present(frames.torso_from_optical(), T_tcp_box, np.array([.125] * 3), lift_q, K, (640, 480),
                        cfg["present"], cfg["ik"])
    assert plan.ok, plan.reason
    assert .18 <= plan.face_distance_m <= .26
    assert all(v.ok for v in plan.views) and len({v.face for v in plan.views}) == 4
