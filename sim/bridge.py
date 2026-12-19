"""rt/lowstate と rt/arm_sdk の代わり。関節を目標へ速度上限つきで動かし、毎回、吸着のルールを回す。

robot_io/g1_bridge.py の G1Bridge と同じ使い方（latest、acquire、ready、set_targets、release、close、fault）。
目標の範囲の確認は robot_io/g1_upper.py の UpperBody に任せる。脚とバランスは扱わない（IMU は常に水平で静止）。
"""
import threading
import time

import numpy as np

from robot_io.g1_upper import G1Sample, UPPER, _LEFT, _PITCH, _RIGHT


class SimBridge:
    def __init__(self, body, upper0, mode_machine, on_step=None, rate_hz=200.):
        self.body, self.mode = body, int(mode_machine)
        self.q = np.array(upper0, float)
        assert len(self.q) == len(UPPER)
        self.on_step, self.dt = on_step, 1. / rate_hz
        self.fault, self.ready, self.tick = None, False, 0
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def connect(self):
        self._thread.start()
        return self

    def latest(self, timeout=1.0):
        with self._lock:
            return G1Sample(tuple(float(x) for x in self.q), time.monotonic_ns(), self.tick, self.mode,
                            (0., 0., 0.), (0., 0., 0.))

    def acquire(self):
        self.ready = True

    def release(self):
        self.ready = False

    def set_targets(self, arm=None, waist_pitch=None, right_arm=None):
        if self.fault:
            raise RuntimeError(self.fault)
        self.body.set_targets(arm=arm, waist_pitch=waist_pitch, right_arm=right_arm)

    def _run(self):
        c = self.body.control
        next_t = time.monotonic()
        while not self._stop.is_set():
            with self._lock:
                if self.ready:
                    b = self.body
                    moves = []
                    if b.arm_target is not None:
                        moves += [(i, g, c.arm_speed) for i, g in zip(_LEFT, b.arm_target)]
                    if b.right_target is not None:
                        moves += [(i, g, c.arm_speed) for i, g in zip(_RIGHT, b.right_target)]
                    if b.pitch_target is not None:
                        moves.append((_PITCH, b.pitch_target, c.waist_speed))
                    for i, goal, speed in moves:
                        step = speed * self.dt
                        self.q[i] += float(np.clip(goal - self.q[i], -step, step))
                self.tick += 1
                q = self.q.copy()
            if self.on_step is not None:
                try:
                    self.on_step(q)
                except Exception as exc:  # 吸着のルールの失敗で止める
                    self.fault = "sim: %s" % exc
            next_t += self.dt
            time.sleep(max(0., next_t - time.monotonic()))

    def close(self, timeout=1.):
        self._stop.set()
        self._thread.join(timeout)


class SimHand:
    """右手 ESP32 の代わり（識別と HOME だけ）。"""
    identity = "sim"
    homed = True

    def home(self, timeout=None):
        self.homed = True

    def close(self):
        pass
