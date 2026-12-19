"""右腕の目標が LowCmd に入り、左腕と腰 yaw・roll は計測値のままであること。"""
import types

import pytest

from robot_io.g1_upper import G1Control, G1Sample, LEFT_ARM, RIGHT_ARM, UPPER, UpperBody

CONTROL = G1Control(5, 60., 1.5, .2, 60., 1.5, .05)
BOUNDS = (tuple([-3.] * 7), tuple([3.] * 7))


def sample(t_ns, upper=None):
    return G1Sample(tuple(upper or [0.] * 17), t_ns, t_ns, 5)


def command():
    return types.SimpleNamespace(motor_cmd=[types.SimpleNamespace() for _ in range(35)])


def test_right_target_moves_only_the_right_arm():
    body = UpperBody(CONTROL, BOUNDS, (-.5, .5), right_bounds=BOUNDS)
    t = 0
    while not body.ready:
        t += 10_000_000
        body.fill(command(), sample(t))
    body.set_targets(right_arm=[.5] * 7)
    for _ in range(20):
        t += 10_000_000
        cmd = body.fill(command(), sample(t))
    right = [cmd.motor_cmd[i].q for i in RIGHT_ARM]
    left = [cmd.motor_cmd[i].q for i in LEFT_ARM]
    assert all(0 < q <= .06 + 1e-9 for q in right)  # 計測値からの先行量の上限まで
    assert left == [0.] * 7 and cmd.motor_cmd[12].q == 0.


def test_right_target_needs_bounds():
    body = UpperBody(CONTROL, BOUNDS, (-.5, .5))
    with pytest.raises(ValueError):
        body.set_targets(right_arm=[0.] * 7)
    body = UpperBody(CONTROL, BOUNDS, (-.5, .5), right_bounds=BOUNDS)
    with pytest.raises(ValueError):
        body.set_targets(right_arm=[4.] * 7)


def test_sample_right_arm():
    s = sample(1, list(range(17)))
    assert s.right_arm == tuple(float(UPPER.index(i)) for i in RIGHT_ARM)
