"""posture の探索: 曲げる角度の刻み、箱が FOV に収まる判定、バランスの判定。"""
from types import SimpleNamespace as NS

import numpy as np

from perception.box_detector import BoxView
from runtime.posture import angles, balance_error

K = np.array([[615., 0, 320], [0, 615., 240], [0, 0, 1]])


def view(t):
    return BoxView("TRACK", "", np.eye(3), np.asarray(t, float), np.array([.125] * 3))


def test_angles_end_at_the_limit():
    assert angles(5., 10., 1.) == [5., 6., 7., 8., 9., 10.]
    assert angles(5., 9.5, 2.) == [5., 7., 9., 9.5]


def test_box_in_fov():
    assert view([0, 0, .6]).in_fov(K, (640, 480), 20)
    assert not view([0, .25, .6]).in_fov(K, (640, 480), 20)  # 下の縁にかかる
    assert not BoxView("SEARCH", "").in_fov(K, (640, 480), 20)


def test_balance_error():
    w = dict(max_tilt_change_deg=2., max_gyro_rad_s=.3)
    base = np.zeros(2)
    assert balance_error(NS(imu_rpy=(0, .01, 0), imu_gyro=(0, 0, .1)), base, w) is None
    assert "傾き" in balance_error(NS(imu_rpy=(0, .05, 0), imu_gyro=(0, 0, 0)), base, w)
    assert "角速度" in balance_error(NS(imu_rpy=(0, 0, 0), imu_gyro=(.4, 0, 0)), base, w)
