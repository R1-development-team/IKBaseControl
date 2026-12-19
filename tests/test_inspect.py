"""inspect: 回転の監視が画像の受け取り中に異常を出したら、その面を数えず、原点復帰で回さない。"""
import types

import numpy as np
import pytest

from runtime import capture, finish, results


class FakeSpindle:
    def __init__(self, *a, **k):
        self.angle_deg, self.target_deg, self.fault, self.brake_lead_deg = 0., 0, None, 2.


class FakeTicker:
    made = []

    def __init__(self, spindle, hand):
        self.spindle, self.error, self.targets = spindle, None, []
        FakeTicker.made.append(self)

    def turn_to(self, target, timeout_s):
        self.targets.append(target)
        self.spindle.target_deg = target
        self.spindle.angle_deg = float(target)
        return self.spindle.angle_deg

    def wait(self, seconds):
        if self.error:
            raise RuntimeError(self.error)

    def stop(self):
        pass


class FakeCamera:
    def __init__(self, on_fourth=None):
        self.calls, self.on_fourth = 0, on_fourth
        self.spindle = None

    def next(self, timeout=1.):
        self.calls += 1
        if self.calls == 4 and self.on_fourth:
            self.on_fourth(self)
        return types.SimpleNamespace(rgb=np.zeros((4, 4, 3), np.uint8), stamp_ns=self.calls, K=np.eye(3))


def make_ctx(camera):
    cfg = dict(spin=dict(drive_pct=10, brake_lead_deg=2., timeout_s=3., settle_s=0.))
    ctx = types.SimpleNamespace(cfg=cfg, present=dict(T_torso_optical=np.eye(4)), approach=dict(size_m=[.125] * 3),
                                lift=dict(T_tcp_box=np.eye(4)), spindle_reason=None)
    ctx.hand = lambda: types.SimpleNamespace(hand=None)
    ctx.camera = lambda: camera
    ctx.bridge = types.SimpleNamespace(latest=lambda: types.SimpleNamespace(arm=np.zeros(7)))
    return ctx


@pytest.fixture(autouse=True)
def fakes(monkeypatch, tmp_path):
    FakeTicker.made.clear()
    monkeypatch.setattr(capture, "AngleSpindle", FakeSpindle)
    monkeypatch.setattr(capture, "SpindleTicker", FakeTicker)
    monkeypatch.setattr(capture, "align_first_face", lambda ctx, t, s, fk, to, T, size: (0., T))
    monkeypatch.setattr(capture, "TorsoFK", lambda: types.SimpleNamespace(torso_from_tcp=lambda q, a=0.: np.eye(4)))
    monkeypatch.setattr(capture.cv2, "imwrite", lambda *a: True)
    monkeypatch.setattr(results, "LATEST", tmp_path / "latest")
    saved = {}
    monkeypatch.setattr(results, "save", lambda stage, data, root=None: saved.__setitem__(stage, data))
    return saved


def pump_off(camera):
    FakeTicker.made[-1].error = "spindle_hold_lost"


def overshoot(camera):
    ticker = FakeTicker.made[-1]
    ticker.spindle.angle_deg += 6.
    ticker.spindle.fault = ticker.error = "spindle_overshoot"


@pytest.mark.parametrize("inject, reason", [(pump_off, "spindle_hold_lost"), (overshoot, "spindle_overshoot")])
def test_fault_during_last_image_is_not_success(fakes, monkeypatch, inject, reason):
    ctx = make_ctx(FakeCamera(inject))
    capture.run_inspect(ctx)
    saved = fakes["inspect"]
    assert len(saved["captures"]) == 3 and saved["spindle_ok"] is False and reason in saved["reason"]
    monkeypatch.setattr("controller.spindle.AngleSpindle", lambda *a, **k: pytest.fail("原点復帰で回した"))
    finish.home_spindle(ctx)


def test_normal_four_faces_then_home_to_360(fakes, monkeypatch):
    ctx = make_ctx(FakeCamera())
    capture.run_inspect(ctx)
    saved = fakes["inspect"]
    assert len(saved["captures"]) == 4 and saved["spindle_ok"] is True and saved["reason"] is None
    assert ctx.spindle_deg == 270.
    monkeypatch.setattr("controller.spindle.AngleSpindle", FakeSpindle)
    monkeypatch.setattr(capture, "SpindleTicker", FakeTicker)
    finish.home_spindle(ctx)
    assert FakeTicker.made[-1].targets == [0, 90.]
    assert ctx.spindle_deg % 360 == 0.
