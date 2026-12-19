"""1本の軌道: どの関節も速度の上限を超えず、経路点を順に通って終点で止まる。"""
import numpy as np

from controller.pick import smooth
from runtime.trajectory import profile, sampler


def test_speed_limit_and_waypoints():
    path = [np.zeros(7), np.r_[.3, np.zeros(6)], np.r_[.3, .2, np.zeros(5)], np.r_[0, .2, .1, np.zeros(4)]]
    length, at = sampler(path)
    v, a = .16, .4
    total, s = profile(length, v, a)
    t = np.arange(0, total + .01, .01)
    q = np.array([at(s(x)) for x in t])
    assert np.max(np.abs(np.diff(q, axis=0))) / .01 <= v + 1e-6
    assert np.allclose(q[0], path[0]) and np.allclose(q[-1], path[-1])
    for p in path:  # 角の点を通る
        assert np.min(np.max(np.abs(q - p), axis=1)) < v * .01 + 1e-9


def test_smooth_keeps_ends():
    path = [np.zeros(7)] + [np.r_[i * .05, np.zeros(6)] for i in range(1, 6)] + \
           [np.r_[.25, i * .05, np.zeros(5)] for i in range(1, 6)]
    out = smooth(path, keep_head=1, keep_tail=3)
    assert np.allclose(out[0], path[0])
    assert all(np.allclose(a, b) for a, b in zip(out[-3:], path[-3:]))
    assert not np.allclose(out[5], path[5])  # 角は丸まる
