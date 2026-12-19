"""label_detect と box_detect の結果を pelvis で保存し、別の腰の角度の torso 座標に直して読めること（単独実行の前提）。"""
import numpy as np
import pytest

from controller.g1_kinematics import TorsoFrames
from runtime import results, world as W
from runtime.label_config import load


@pytest.fixture
def latest(tmp_path, monkeypatch):
    monkeypatch.setattr(results, "LATEST", tmp_path)
    monkeypatch.setattr(results.save, "__defaults__", (tmp_path,))
    monkeypatch.setattr(results.load, "__defaults__", (tmp_path,))
    return tmp_path


def test_round_trip_through_pelvis(latest):
    cfg = load()
    world = W.offline_world(cfg, [0, 0, np.radians(7)])
    W.save_stacks(world)
    W.save_box(world)
    Tp2 = TorsoFrames().torso_from_pelvis([0, 0, np.radians(12)])  # 腰の角度が変わっても
    stacks, desk_z = W.load_stacks(Tp2)
    box = W.load_box(Tp2)
    Tpt = np.linalg.inv(Tp2)
    for name, s in stacks.items():
        p_old = W.to_pelvis(world, world["stacks"][name]["center"])
        p_new = Tpt[:3, :3] @ s["center"] + Tpt[:3, 3]
        assert np.allclose(p_old, p_new, atol=1e-9)
    assert desk_z == pytest.approx(cfg["labels"]["desk_z_pelvis_m"])
    assert np.allclose(Tpt @ box["T"], np.linalg.inv(world["T_torso_pelvis"]) @ world["box"]["T"], atol=1e-9)


def test_missing_result_says_which_stage(latest):
    with pytest.raises(RuntimeError, match="label_detect"):
        W.load_stacks(np.eye(4))
