"""config/sequence.yaml の読み込み。工程ごとの値は dict のまま渡す。"""
from dataclasses import dataclass
import math
from pathlib import Path

import yaml

from robot_io.g1_upper import G1Control

DEFAULT = Path(__file__).resolve().parents[1] / "config/sequence.yaml"
PITCH_RANGE_DEG = (5.0, 10.0)


@dataclass(frozen=True)
class Config:
    raw: dict
    control: G1Control

    def __getitem__(self, key):
        return self.raw[key]

    @property
    def waist_pitch_rad(self):
        """曲げ始める角度（IK の事前確認はこの角度で行う）。"""
        return math.radians(self.raw["waist"]["pitch_deg"])

    @property
    def waist_max_pitch_rad(self):
        return math.radians(self.raw["waist"].get("max_pitch_deg", self.raw["waist"]["pitch_deg"]))


def load(path=DEFAULT):
    with open(str(path), encoding="utf-8") as f:
        return from_raw(yaml.safe_load(f))


def from_raw(raw, cls=Config):
    """dict から Config を作る（計画用の別プロセスにも dict で渡せるように）。"""
    pitch = raw["waist"]["pitch_deg"]
    if not PITCH_RANGE_DEG[0] <= pitch <= PITCH_RANGE_DEG[1]:
        raise ValueError("waist.pitch_deg=%r は %s〜%s° の範囲外" % ((pitch,) + PITCH_RANGE_DEG))
    top = raw["waist"].get("max_pitch_deg", pitch)
    if not pitch <= top <= PITCH_RANGE_DEG[1]:
        raise ValueError("waist.max_pitch_deg=%r は pitch_deg〜%s° の範囲外" % (top, PITCH_RANGE_DEG[1]))
    arm, waist = raw["arm"], raw["waist"]
    control = G1Control(mode_machine=int(raw["robot"]["mode_machine"]),
                        kp=float(arm["kp"]), kd=float(arm["kd"]),
                        arm_speed=float(arm["max_speed_rad_s"]),
                        waist_kp=float(waist["kp"]), waist_kd=float(waist["kd"]),
                        waist_speed=math.radians(float(waist["max_speed_deg_s"])))
    return cls(raw, control)
