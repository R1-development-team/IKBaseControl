"""posture: IMU の異常で、探索中・上限での待機中・検出の直後・静定中のどこでも戻して止まる。欠損と非有限は進まない。

実機・DDS・カメラは使わない。腰は 3°/s で目標を追い、カメラは 20 Hz、41 枚目から箱が見つかる。
時計は偽物で、sleep とフレームの取得で進む。
"""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from runtime import posture, run_g1

DEG = math.radians
WAIST = dict(pitch_deg=5., max_pitch_deg=10., search_speed_deg_s=1., detect_frames=3, back_off_deg=1.,
             max_tilt_change_deg=2., max_gyro_rad_s=.3, tolerance_deg=.5, settle_s=1., timeout_s=15.)
GOOD = ((0., 0., 0.), (0., 0., 0.))


class World:
    def __init__(self, imu=None, found_from=41):
        self.t, self.pitch, self.target = 0., -.03, -.03
        self.frames, self.found_from = 0, found_from
        self.imu = imu or (lambda w: GOOD)  # (rpy, gyro) を返す。異常を入れる条件を書く
        self.targets, self.detected_at, self.fault_pitch = [], None, None

    # 時計
    def monotonic(self):
        return self.t

    def sleep(self, dt):
        step = min(max(dt, 1e-3), .05)
        while dt > 1e-9:
            d = min(step, dt)
            self.t += d
            dt -= d
            move = DEG(3.) * d
            self.pitch += max(-move, min(move, self.target - self.pitch))

    # 機体
    def latest(self):
        rpy, gyro = self.imu(self)
        if (rpy, gyro) != GOOD and self.fault_pitch is None:
            self.fault_pitch = self.pitch  # 最初に異常を返したときの角度
        return NS(waist_pitch=self.pitch, waist=(0., 0., self.pitch), arm=(0.,) * 7, imu_rpy=rpy, imu_gyro=gyro)

    def set_targets(self, waist_pitch):
        self.target = waist_pitch
        self.targets.append(waist_pitch)

    def acquire(self):
        pass

    ready, fault = True, None

    # カメラと検出
    def update(self):
        self.sleep(.05)
        self.frames += 1
        if self.frames >= self.found_from:
            self.detected_at = self.detected_at or self.t
        self.streak = max(0, self.frames - self.found_from + 1)
        return self.streak

    status = "TRACK"


class Cfg(dict):
    waist_pitch_rad = DEG(WAIST["pitch_deg"])
    waist_max_pitch_rad = DEG(WAIST["max_pitch_deg"])


@pytest.fixture
def run(monkeypatch):
    def go(world, dummy=False):
        monkeypatch.setattr(posture, "time", NS(monotonic=world.monotonic, sleep=world.sleep))
        monkeypatch.setattr(posture, "plan_posture", lambda *a: NS(ok=True))
        monkeypatch.setattr(run_g1, "report_posture", lambda *a: None)
        monkeypatch.setattr(posture, "DetectorWatch", lambda ctx: world)
        ctx = NS(bridge=world, cfg=Cfg(waist=WAIST), kin=None, dummy=dummy)
        posture.run_posture(ctx)
        return ctx
    return go


def tilt(deg):
    return (0., DEG(deg), 0.), (0., 0., 0.)


def gyro(value):
    return (0., 0., 0.), (value, 0., 0.)


def assert_backed_off(world, exc):
    """異常を返した角度から back_off_deg だけ戻す指令を出し、その角度で止まった。"""
    assert "バランス" in str(exc.value)
    assert world.fault_pitch is not None
    assert abs(world.targets[-1] - (world.fault_pitch - DEG(WAIST["back_off_deg"]))) < DEG(.2)
    assert abs(world.pitch - world.targets[-1]) < DEG(.5)


@pytest.mark.parametrize("dummy", [False, True])
def test_normal_values_succeed(run, dummy):
    world = World()
    ctx = run(world, dummy)
    assert ctx.posture_done and world.fault_pitch is None
    if dummy:  # 曲げ始める角度で止める
        assert abs(math.degrees(world.pitch) - WAIST["pitch_deg"]) < .5
    else:  # 41 枚目から検出、3 枚続いたところで止める
        assert WAIST["pitch_deg"] < math.degrees(ctx.posture_pitch) < WAIST["max_pitch_deg"]


@pytest.mark.parametrize("bad", [tilt(3.), gyro(.4)])
def test_search_backs_off(run, bad):
    world = World(lambda w: bad if w.pitch > DEG(6.) and w.frames < 41 else GOOD)
    with pytest.raises(RuntimeError) as exc:
        run(world)
    assert_backed_off(world, exc)
    assert math.degrees(world.pitch) < 6.  # 6° を超えたところで異常 → 1° 戻す


def test_third_detection_frame_tilt_backs_off(run):
    world = World(lambda w: tilt(3.) if w.frames == 43 else GOOD)  # 3 枚続いた検出の 3 枚目
    with pytest.raises(RuntimeError) as exc:
        run(world)
    assert_backed_off(world, exc)


def test_settle_gyro_backs_off(run):
    world = World()
    world.imu = lambda w: gyro(.4) if w.detected_at and w.t - w.detected_at >= .2 + .1 else GOOD
    with pytest.raises(RuntimeError) as exc:
        run(world)
    assert_backed_off(world, exc)


def test_tilt_while_waiting_at_top_backs_off(run):
    world = World(found_from=10 ** 6)  # 箱は見つからない
    world.imu = lambda w: tilt(3.) if abs(w.pitch - DEG(10.)) < DEG(.3) else GOOD
    with pytest.raises(RuntimeError) as exc:
        run(world)
    assert "検出が動かない" not in str(exc.value)
    assert_backed_off(world, exc)


@pytest.mark.parametrize("dummy", [False, True])
def test_nan_roll_does_not_succeed(run, dummy):
    world = World()
    world.imu = lambda w: ((float("nan"), DEG(3.), 0.), (0., 0., 0.)) if w.pitch > DEG(2.) else GOOD
    with pytest.raises(RuntimeError) as exc:
        run(world, dummy)
    assert "非有限" in str(exc.value)
    assert_backed_off(world, exc)


@pytest.mark.parametrize("dummy", [False, True])
@pytest.mark.parametrize("bad", [(None, (0., 0., 0.)), ((0., 0., 0.), None), ((0., 0., 0.), (float("nan"), .4, 0.))])
def test_unusable_imu_before_bending_moves_nothing(run, dummy, bad):
    world = World(lambda w: bad)
    with pytest.raises(RuntimeError, match="基準値"):
        run(world, dummy)
    assert world.targets == []  # 腰に何も指令していない
