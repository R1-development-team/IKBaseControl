"""目標の高さ、マーカーの補正 E の向き、収束の判定。"""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from controller.label import Stack, attach_targets, converged, correction, corrected, take_targets
from controller.right_ik import level_target, pose
from runtime.label_config import load


def test_take_heights():
    """山の上面の standoff 上まで IK、そこから stroke だけ垂直に下ろす。厚さは数えない。"""
    cfg = load().raw
    s = Stack("A", np.array([.2, -.1, -.05]), np.array([0, 0, 1.]), np.array([1., 0, 0]), .01)
    t, c = take_targets(s, cfg), cfg["take"]
    assert t["pre"][2, 3] == pytest.approx(-.05 + c["standoff_m"])
    assert t["bottom"][2, 3] == pytest.approx(t["pre"][2, 3] - c["stroke_m"])
    assert t["wait"][2, 3] == pytest.approx(t["pre"][2, 3] + c["wait_height_m"])
    assert t["lift"][2, 3] == pytest.approx(t["bottom"][2, 3] + c["lift_m"])


def test_attach_heights():
    cfg = load().raw
    top = level_target([.3, 0, .06], [0, 0, 1.], [1., 0, 0])
    a, c = attach_targets(top, np.array([0, 0, 1.]), cfg), cfg["attach"]
    assert a["pre"][2, 3] == pytest.approx(.06 + c["standoff_m"])
    assert a["bottom"][2, 3] == pytest.approx(a["pre"][2, 3] - c["stroke_m"])


def test_correction_moves_the_real_hand_onto_the_target():
    E = pose(Rotation.from_euler("xyz", [1.5, -1., 2.], degrees=True).as_matrix(), [.004, -.003, .002])
    fk = [pose(Rotation.from_rotvec(np.random.default_rng(i).normal(0, .1, 3)).as_matrix(), [.2, -.1, 0])
          for i in range(5)]
    meas = [E @ T for T in fk]
    E_hat = correction(meas, fk)
    assert np.allclose(E_hat, E, atol=1e-9)
    T = level_target([.25, -.1, -.05], [0, 0, 1.], [1., 0, 0])
    T_fk = corrected(E_hat, T)  # FK をここに合わせると
    assert np.allclose(E @ T_fk, T, atol=1e-9)  # 実際の H は目標に来る
    assert converged(E, E_hat, 1., .002)
    assert not converged(np.eye(4), E, 1., .002)
