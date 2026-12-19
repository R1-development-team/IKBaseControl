"""G1 EDU 29DoF の上半身を rt/arm_sdk で指令するための、通信を含まない部分。

box_picking_R1 7584484 robot_io/g1_arm.py を元に、腰ピッチも目標を持てるようにした。
腰 yaw・roll と、目標を与えていない腕は、最初に受け取った計測値のまま固定する。
"""
import math
from dataclasses import dataclass
from typing import Optional

# HG LowCmd / LowState の motor index（G1 29DoF）
WAIST_YAW, WAIST_ROLL, WAIST_PITCH = 12, 13, 14
LEFT_ARM = tuple(range(15, 22))
RIGHT_ARM = tuple(range(22, 29))
UPPER = tuple(range(12, 29))  # 腰3 + 左腕7 + 右腕7
WEIGHT = 29  # motor_cmd[29].q が arm_sdk の重み（0〜1）
G1_MODES = (2, 5, 11, 13, 15, 18)
MAX_AGE_NS = 100_000_000
_PITCH = UPPER.index(WAIST_PITCH)
_LEFT = tuple(UPPER.index(i) for i in LEFT_ARM)
_RIGHT = tuple(UPPER.index(i) for i in RIGHT_ARM)


def _finite(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


@dataclass(frozen=True)
class G1Sample:
    upper: tuple  # UPPER の順の関節角 [rad]
    stamp_ns: int  # 受信時刻（time.monotonic_ns）
    tick: int
    mode_machine: int
    imu_rpy: Optional[tuple] = None  # pelvis の IMU の姿勢 [rad]。届かなければ None（0 で埋めない）
    imu_gyro: Optional[tuple] = None  # pelvis の IMU の角速度 [rad/s]。届かなければ None

    @property
    def waist(self):
        return self.upper[:3]

    @property
    def arm(self):
        return tuple(self.upper[i] for i in _LEFT)

    @property
    def right_arm(self):
        return tuple(self.upper[i] for i in _RIGHT)

    @property
    def waist_pitch(self):
        return self.upper[_PITCH]

    @classmethod
    def from_lowstate(cls, state, stamp_ns):
        if (len(state.motor_state) != 35 or state.mode_pr != 0
                or state.mode_machine not in G1_MODES):
            raise ValueError("G1 29DoF の HG LowState（PR モード）ではない")
        upper = tuple(float(state.motor_state[i].q) for i in UPPER)
        if not all(_finite(x) for x in upper):
            raise ValueError("G1 の関節角が不正")
        # IMU は姿勢の工程のバランスの判定にだけ使う。欠けていても腕の指令は止めず、
        # 値はそのまま渡す（欠けたら None、非有限はそのまま）。判定する側が拒否する
        imu = getattr(state, "imu_state", None)
        rpy, gyro = getattr(imu, "rpy", None), getattr(imu, "gyroscope", None)
        rpy = None if rpy is None else tuple(float(x) for x in rpy)
        gyro = None if gyro is None else tuple(float(x) for x in gyro)
        return cls(upper, stamp_ns, int(state.tick), int(state.mode_machine), rpy, gyro)


@dataclass(frozen=True)
class G1Control:
    """現場で確認する設定。速度は rad/s。"""
    mode_machine: int
    kp: float
    kd: float
    arm_speed: float
    waist_kp: float
    waist_kd: float
    waist_speed: float
    track_limit: float = .06  # 指令と計測の差の上限 [rad]

    def __post_init__(self):
        ok = (self.mode_machine in G1_MODES
              and 0 < self.kp <= 60 and 0 < self.kd <= 1.5 and 0 < self.arm_speed <= 1.0
              and 0 < self.waist_kp <= 200 and 0 < self.waist_kd <= 5 and 0 < self.waist_speed <= .35
              and 0 < self.track_limit <= .1)
        if not ok:
            raise ValueError("G1Control の値が範囲外: %r" % (self,))


class UpperBody:
    """新しい計測1つにつき LowCmd を1つ作る。重みは RAMP_NS かけて上げ下げする。"""
    RAMP_NS = 2_000_000_000

    def __init__(self, control, arm_bounds, waist_pitch_bounds, right_bounds=None):
        self.control = control
        self.arm_bounds = arm_bounds  # 左腕 ((lo...), (hi...))
        self.right_bounds = right_bounds  # 右腕。None なら右腕は指令しない
        self.pitch_bounds = waist_pitch_bounds
        self.cmd_q = None
        self.last_ns = None
        self.blend_ns = 0
        self.arm_target = None
        self.right_target = None
        self.pitch_target = None

    @property
    def ready(self):
        return self.blend_ns == self.RAMP_NS

    @staticmethod
    def _checked(q, bounds, side):
        q = tuple(float(x) for x in q)
        if bounds is None:
            raise ValueError("%sの可動範囲が設定されていない" % side)
        lo, hi = bounds
        if len(q) != 7 or any(not (_finite(x) and l <= x <= h) for x, l, h in zip(q, lo, hi)):
            raise ValueError("%sの目標が URDF の可動範囲外" % side)
        return q

    def set_targets(self, arm=None, waist_pitch=None, right_arm=None):
        if arm is not None:
            self.arm_target = self._checked(arm, self.arm_bounds, "左腕")
        if right_arm is not None:
            self.right_target = self._checked(right_arm, self.right_bounds, "右腕")
        if waist_pitch is not None:
            lo, hi = self.pitch_bounds
            if not (_finite(waist_pitch) and lo <= waist_pitch <= hi):
                raise ValueError("腰ピッチの目標が範囲外")
            self.pitch_target = float(waist_pitch)

    def fill(self, cmd, sample, release=False):
        c = self.control
        if sample.mode_machine != c.mode_machine or len(cmd.motor_cmd) != 35:
            raise ValueError("G1 の mode_machine が設定と違う")
        if self.cmd_q is None:
            self.cmd_q = list(sample.upper)
            dt = 0
        else:
            dt = sample.stamp_ns - self.last_ns
            if not 0 < dt <= MAX_AGE_NS:
                raise ValueError("G1 の状態が途切れた、または重複した")
        worst = max(abs(a - b) for a, b in zip(sample.upper, self.cmd_q))
        if worst > c.track_limit + 1e-9:
            raise ValueError("上半身の追従誤差が大きい: %.3f rad" % worst)
        self.last_ns = sample.stamp_ns
        dt = min(dt, 20_000_000)  # 遅れても一度に大きく動かさない
        self.blend_ns = max(0, min(self.RAMP_NS, self.blend_ns + (-dt if release else dt)))
        if self.ready and not release:
            moves = []
            if self.arm_target is not None:
                moves += [(i, g, c.arm_speed) for i, g in zip(_LEFT, self.arm_target)]
            if self.right_target is not None:
                moves += [(i, g, c.arm_speed) for i, g in zip(_RIGHT, self.right_target)]
            if self.pitch_target is not None:
                moves.append((_PITCH, self.pitch_target, c.waist_speed))
            for i, goal, speed in moves:
                step = speed * dt / 1e9
                prev, actual = self.cmd_q[i], sample.upper[i]
                # 速度上限と、計測値からの先行量の上限
                self.cmd_q[i] = max(prev - step, actual - c.track_limit,
                                    min(prev + step, actual + c.track_limit, goal))
        cmd.mode_pr = 0
        cmd.mode_machine = sample.mode_machine
        cmd.motor_cmd[WEIGHT].q = self.blend_ns / self.RAMP_NS
        for i, q in zip(UPPER, self.cmd_q):
            waist = i in (WAIST_YAW, WAIST_ROLL, WAIST_PITCH)
            m = cmd.motor_cmd[i]
            m.q, m.dq, m.tau = float(q), 0., 0.
            m.kp = float(c.waist_kp if waist else c.kp)
            m.kd = float(c.waist_kd if waist else c.kd)
        return cmd
