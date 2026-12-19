"""approach: 腰を曲げても、torso 座標で解いた接触位置が pelvis で上面の中心の真上・真下向きになる。"""
import numpy as np
import pytest

from controller.g1_kinematics import G1Kinematics, TorsoFrames
from controller.pick import plan_approach
from runtime import config, run_g1


@pytest.mark.parametrize("pitch_deg,yaw_deg", [(5, 0), (10, 30)])
def test_contact_is_above_top_center(pitch_deg, yaw_deg):
    cfg, frames, kin = config.load(), TorsoFrames(), G1Kinematics()
    waist = [0, 0, np.radians(pitch_deg)]
    T_tp = frames.torso_from_pelvis(waist)
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    T_pb = np.eye(4)
    T_pb[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T_pb[:3, 3] = .30, .04, -.16 + .0625
    _, arm = run_g1.home_state()
    plan = plan_approach(T_tp @ T_pb, np.array([.125] * 3), T_tp, arm, cfg["pick"], cfg["ik"], frames)
    assert plan.ok, plan.reason
    tcp = kin.pelvis_from_tcp(waist, plan.contact_q)
    top = T_pb[:3, 3] + [0, 0, .0625]
    assert np.allclose(tcp[:3, 3], top - [0, 0, cfg["pick"]["press_m"]], atol=.002)
    assert tcp[:3, 0] @ [0, 0, -1] > np.cos(np.radians(1))
