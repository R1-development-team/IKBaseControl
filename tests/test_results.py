import numpy as np

from runtime import results


def test_box_roundtrip(tmp_path, monkeypatch):
    monkeypatch.setattr(results, "LATEST", tmp_path)
    T = np.eye(4)
    T[:3, 3] = .3, .04, -.1
    results.save("detect", dict(T_pelvis_box=T, size_m=[.125] * 3), root=tmp_path)
    d = results.load("detect", root=tmp_path)
    assert np.allclose(d["T_pelvis_box"], T)
