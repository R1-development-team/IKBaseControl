import numpy as np

from controller.pick import judge_lift


def _T(z):
    T = np.eye(4)
    T[2, 3] = z
    return T


def test_box_moving_with_hand_is_success():
    ok, delta, hand = judge_lift(_T(0), _T(.05), np.array([0, 0, -.1]), np.array([0, 0, -.05]), .5)
    assert ok and delta < 1e-9 and abs(hand - .05) < 1e-9


def test_box_left_on_table_is_failure():
    ok, delta, _ = judge_lift(_T(0), _T(.05), np.array([0, 0, -.1]), np.array([0, 0, -.1]), .5)
    assert not ok and abs(delta - .05) < 1e-9
