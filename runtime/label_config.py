"""config/labeling.yaml の読み込み。腰と腕の値の確かめ方は runtime/config.py（sequence.yaml）と同じ。"""
from pathlib import Path

import numpy as np
import yaml

from . import config

DEFAULT = Path(__file__).resolve().parents[1] / "config/labeling.yaml"
BOX_CLASSES = ("A", "B", "C", "excluded")


class LabelConfig(config.Config):
    @property
    def T_tcp_H(self):
        from controller.right_ik import T_tcp_H_default
        value = self.raw["hand"].get("T_tcp_H")
        return T_tcp_H_default(0.) if value is None else np.asarray(value, float)  # H はゲル面

    @property
    def T_marker_H(self):
        """{マーカー ID: T_marker_H}。marker.T_tcp_marker が null なら None。"""
        value = self.raw["marker"].get("T_tcp_marker")
        if value is None:
            return None
        T_tcp_H = self.T_tcp_H
        return {int(i): np.linalg.inv(np.asarray(T, float)) @ T_tcp_H for i, T in value.items()}


def load(path=DEFAULT):
    with open(str(path), encoding="utf-8") as f:
        return from_raw(yaml.safe_load(f))


def from_raw(raw):
    """dict から LabelConfig を作る（計画用の別プロセスにも dict で渡す）。"""
    cfg = config.from_raw(raw, LabelConfig)
    stub = raw["box_class"]["stub"]
    if stub not in BOX_CLASSES + ("random",):
        raise ValueError("box_class.stub=%r は %s/random のどれでもない" % (stub, "/".join(BOX_CLASSES)))
    if sorted(raw["labels"]["stack_order"]) != ["A", "B", "C"]:
        raise ValueError("labels.stack_order は A, B, C の並べ替え")
    return cfg
