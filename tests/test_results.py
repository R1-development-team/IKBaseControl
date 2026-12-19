import numpy as np

from controller.box_frame import BoxInTorso
from runtime import results


def test_box_roundtrip(tmp_path, monkeypatch):
    monkeypatch.setattr(results, "LATEST", tmp_path)
    T = np.eye(4)
    T[:3, 3] = .3, .04, -.1
    box = BoxInTorso(T, np.array([.125] * 3), .002)
    results.save("detect", dict(T_torso_box=box.T, size_m=box.size, desk_gap_m=box.desk_gap), root=tmp_path)
    d = results.load("detect", root=tmp_path)
    assert np.allclose(d["T_torso_box"], T) and d["desk_gap_m"] == .002
