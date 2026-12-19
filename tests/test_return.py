"""return: 箱を持って戻る・下ろす前に、箱が胴体に入るなら腕を動かさずに止める。"""
import types

import numpy as np
import pytest

from runtime import grasp, present, run_g1, trajectory


def held_ctx(clearance):
    _, arm = run_g1.home_state()
    q = np.asarray(arm, float)
    T_tcp_box = np.eye(4)
    T_tcp_box[:3, 3] = 0., 0., -.0625
    cfg = dict(present=dict(body_clearance_m=clearance), ik=dict(joint_tol_rad=.02, settle_s=0., max_residual_m=.005,
                                                                  max_tilt_deg=10.),
               pick=dict(press_m=.005), place=dict(clearance_m=.003, release_wait_s=0.))
    return types.SimpleNamespace(
        cfg=cfg, grasped=True, spindle_deg=0., lift=dict(T_tcp_box=T_tcp_box),
        approach=dict(size_m=[.125] * 3, down=[0., 0., -1.], side=[1., 0., 0.],
                      contact_point=[.3, .05, .05], pre_point=[.3, .05, .10]),
        present=dict(route=[q, q + .05]),
        bridge=types.SimpleNamespace(latest=lambda: types.SimpleNamespace(arm=q)))


@pytest.fixture
def no_motion(monkeypatch):
    monkeypatch.setattr(trajectory, "follow", lambda *a, **k: pytest.fail("腕を動かした"))
    monkeypatch.setattr(grasp, "follow", lambda *a, **k: pytest.fail("腕を動かした"))


def test_back_from_present_stops_when_box_hits_torso(no_motion):
    with pytest.raises(RuntimeError, match="胴体"):
        present.back_from_present(held_ctx(clearance=1.))  # 1 m 空けるのは無理 = 必ず当たる


def test_put_back_stops_when_box_hits_torso(no_motion, monkeypatch):
    monkeypatch.setattr(grasp, "line", lambda ik, q, a, b: [np.asarray(q) + .01])
    monkeypatch.setattr(grasp, "make_ik", lambda *a: types.SimpleNamespace(transform=lambda q: (np.zeros(3), None)))
    with pytest.raises(RuntimeError, match="胴体"):
        grasp.put_back(held_ctx(clearance=1.))
