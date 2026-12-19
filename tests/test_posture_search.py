"""posture の探索: バランスの判定と、設定の範囲。"""
from types import SimpleNamespace as NS

import numpy as np

from runtime.posture import balance_error


def test_balance_error():
    w = dict(max_tilt_change_deg=2., max_gyro_rad_s=.3)
    base = np.zeros(2)
    assert balance_error(NS(imu_rpy=(0, .01, 0), imu_gyro=(0, 0, .1)), base, w) is None
    assert "傾き" in balance_error(NS(imu_rpy=(0, .05, 0), imu_gyro=(0, 0, 0)), base, w)
    assert "角速度" in balance_error(NS(imu_rpy=(0, 0, 0), imu_gyro=(.4, 0, 0)), base, w)
