"""右腕の IK: 水平の H が机の高さの山に届くこと、判定が傾きと長辺の向きを見ること。"""
import numpy as np
import pytest

from controller.g1_kinematics import TorsoFrames
from controller.right_ik import NAMES, RightChain, RightIK, T_tcp_H_default, level_target


@pytest.fixture(scope="module")
def ik():
    return RightIK(T_tcp_H_default(.0004))


def target(pitch_deg, x, y, z, yaw_deg=0.):
    Tp = TorsoFrames().torso_from_pelvis([0, 0, np.radians(pitch_deg)])
    R, t = Tp[:3, :3], Tp[:3, 3]
    a = np.radians(yaw_deg)
    return level_target(R @ [x, y, z] + t, R @ [0, 0, 1.], R @ [np.cos(a), np.sin(a), 0])


def test_chain():
    assert RightChain().bounds.shape == (2, 7) and len(NAMES) == 7


def test_H_long_edge_follows_the_forearm():
    T = T_tcp_H_default(.0004)
    assert np.allclose(T[:3, 1], [1, 0, 0]) and np.allclose(T[:3, 2], [0, 0, 1])
    assert T[2, 3] == pytest.approx(-(.000745 + .0004))


@pytest.mark.parametrize("pitch,x,y", [(7, .22, -.20), (7, .25, -.10), (15, .30, -.25)])
def test_level_hand_reaches_desk(ik, pitch, x, y):
    sol = ik.solve(target(pitch, x, y, -.065))
    assert sol.ok, sol.reason
    assert sol.tilt_deg < .5 and abs(sol.yaw_deg) < 1.


def test_evaluate_reports_tilt_and_yaw(ik):
    T = target(7, .25, -.10, -.065)
    sol = ik.solve(T)
    tilted = T.copy()
    c, s = np.cos(np.radians(5)), np.sin(np.radians(5))
    tilted[:3, :3] = T[:3, :3] @ np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    assert "傾き" in ik.evaluate(sol.q, tilted).reason
    turned = target(7, .25, -.10, -.065, 10.)
    assert "長辺" in ik.evaluate(sol.q, turned).reason


def test_line_keeps_level(ik):
    a = target(7, .25, -.10, -.015)
    b = target(7, .25, -.10, -.065)
    sol = ik.solve(a)
    path, err = ik.line(sol.q, a, b)
    assert err is None and len(path) in (25, 26)
    assert ik.evaluate(path[-1], b).ok
