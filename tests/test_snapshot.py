"""要所ごとの画像を capture.frames 枚、箱の判定と時点の名前で保存すること。"""
import types

import numpy as np
import pytest

pytest.importorskip("cv2")

from runtime.label_config import from_raw, load  # noqa: E402
from runtime.motion import snapshot  # noqa: E402


class FakeCamera:
    def next(self, timeout=1.):
        return types.SimpleNamespace(rgb=np.zeros((48, 64, 3), np.uint8), K=np.eye(3))


def test_snapshot_saves_frames(tmp_path):
    raw = load().raw
    cfg = from_raw(dict(raw, capture=dict(frames=2, interval_s=0.)))
    drawn = []
    ctx = types.SimpleNamespace(cfg=cfg, run_dir=tmp_path, box_class="B", record={}, camera=lambda: FakeCamera())
    paths = snapshot(ctx, "3_take", draw=lambda rgb, f: drawn.append(rgb.shape))
    assert [p.name for p in paths] == ["B_3_take_1.png", "B_3_take_2.png"]
    assert all(p.exists() for p in paths) and len(drawn) == 2
    assert ctx.record["images"]["3_take"] == [str(p) for p in paths]


def test_no_images_without_run_dir():
    ctx = types.SimpleNamespace(cfg=load(), run_dir=None, box_class="A", record={})
    assert snapshot(ctx, "1_label_detect") == []
