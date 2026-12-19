"""posture の工程: 設定、目標の計算、LowCmd の生成を、実機なしで確認する。"""
import math
from types import SimpleNamespace

import pytest

from controller.g1_kinematics import G1Kinematics
from controller.waist import plan_posture
from robot_io.g1_upper import G1Sample, UpperBody, WAIST_PITCH, WEIGHT
from runtime import config, run_g1

KIN = G1Kinematics()


def test_config_rejects_pitch_outside_range(tmp_path):
    for old, new in (("  pitch_deg: 5.0", "  pitch_deg: 12.0"), ("max_pitch_deg: 10.0", "max_pitch_deg: 12.0")):
        text = config.DEFAULT.read_text()
        assert old in text
        p = tmp_path / "c.yaml"
        p.write_text(text.replace(old, new))
        with pytest.raises(ValueError):
            config.load(p)


def test_forward_pitch_lowers_camera_view():
    waist, _ = run_g1.home_state()
    a = plan_posture(KIN, waist, math.radians(5))
    b = plan_posture(KIN, waist, math.radians(10))
    assert a.ok and b.ok and b.camera_down_deg > a.camera_down_deg


def test_check_ik_offline_posture():
    assert run_g1.main(["--check-ik", "--offline", "--until", "posture"]) == 0


def _cmd():
    return SimpleNamespace(mode_pr=None, mode_machine=None,
                           motor_cmd=[SimpleNamespace(q=0., dq=0., tau=0., kp=0., kd=0.) for _ in range(35)])


def test_waist_pitch_ramps_toward_target():
    cfg = config.load()
    lo, hi = KIN.arm_bounds
    body = UpperBody(cfg.control, (tuple(lo), tuple(hi)), tuple(KIN.waist_bounds[:, 2]))
    upper = [0.] * 17
    t = 0
    for _ in range(int(UpperBody.RAMP_NS / 10_000_000) + 1):  # 重みを上げきる
        t += 10_000_000
        cmd = body.fill(_cmd(), G1Sample(tuple(upper), t, t, 5))
    assert body.ready and cmd.motor_cmd[WEIGHT].q == 1.
    body.set_targets(waist_pitch=cfg.waist_pitch_rad)
    for _ in range(50):
        t += 10_000_000
        cmd = body.fill(_cmd(), G1Sample(tuple(upper), t, t, 5))
        upper[2] = cmd.motor_cmd[WAIST_PITCH].q  # 指令どおり追従したとみなす
    step = cfg.control.waist_speed * .01
    assert upper[2] == pytest.approx(min(50 * step, cfg.waist_pitch_rad))
