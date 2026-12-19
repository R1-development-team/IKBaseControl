"""rt/lowstate を受け、rt/arm_sdk に書く唯一の窓口。

box_picking_R1 7584484 robot_io/g1_bridge.py を簡略化した。
書き込みは専用スレッドが、新しい計測を受けるたびに1回だけ行う。
異常（状態の途切れ、追従誤差、DDS 書き込み失敗）では fault を立て、重みを 0 にして手放す。
外部の非常停止は別途用意すること（DDS の書き込みでは止まったことを確認できない）。
"""
from threading import Event, RLock, Thread
import time

from .g1_upper import G1Sample, MAX_AGE_NS, UpperBody, WEIGHT


def open_sdk(interface, domain):
    from unitree_sdk2py.core import channel
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

    channel.ChannelFactoryInitialize(domain, interface)
    crc = CRC()
    return dict(subscriber=lambda: channel.ChannelSubscriber("rt/lowstate", LowState_),
                publisher=lambda: channel.ChannelPublisher("rt/arm_sdk", LowCmd_),
                new_command=unitree_hg_msg_dds__LowCmd_, crc=crc.Crc)


class G1Bridge:
    def __init__(self, sdk, body=None):
        self.sdk = sdk
        self.body = body  # None なら読み取り専用
        self._lock, self._wake = RLock(), Event()
        self._sample = None
        self._sent_ns = None
        self._reader = self._writer = self._worker = None
        self._release = False
        self.fault = None
        self.released = Event()

    # -- 受信 --
    def connect(self):
        self._reader = self.sdk["subscriber"]()
        self._reader.Init(self._receive)
        return self

    def _receive(self, state):
        stamp = time.monotonic_ns()
        try:
            if self.sdk["crc"](state) != state.crc:
                raise ValueError("G1 LowState の CRC が合わない")
            sample = G1Sample.from_lowstate(state, stamp)
            with self._lock:
                old = self._sample
                if old is not None and sample.tick == old.tick:
                    return
                self._sample = sample
            self._wake.set()
        except Exception as exc:
            self.abort(str(exc))

    def latest(self, timeout=1.0):
        deadline = time.monotonic() + timeout
        while True:
            with self._lock:
                if self.fault:
                    raise RuntimeError(self.fault)
                s = self._sample
                if s is not None and time.monotonic_ns() - s.stamp_ns <= MAX_AGE_NS:
                    return s
            if time.monotonic() > deadline:
                raise RuntimeError("G1 の状態を受信できない（rt/lowstate）")
            time.sleep(.005)

    # -- 送信 --
    def acquire(self):
        if self.body is None:
            raise RuntimeError("読み取り専用の接続では指令できない")
        if self._worker is not None:
            raise RuntimeError("すでに指令中")
        self.latest()
        self._writer = self.sdk["publisher"]()
        self._writer.Init()
        self._worker = Thread(target=self._run, name="g1-arm-sdk", daemon=True)
        self._worker.start()

    @property
    def ready(self):
        with self._lock:
            return bool(self.body and self.body.ready and not self._release and not self.fault)

    def set_targets(self, arm=None, waist_pitch=None, right_arm=None):
        with self._lock:
            if self.fault:
                raise RuntimeError(self.fault)
            self.body.set_targets(arm=arm, waist_pitch=waist_pitch, right_arm=right_arm)

    def release(self):
        """重みを徐々に 0 にして手放す。"""
        with self._lock:
            self._release = True
        self._wake.set()

    def abort(self, reason):
        with self._lock:
            self.fault = self.fault or reason
        self._wake.set()

    def _write(self, cmd):
        cmd.crc = self.sdk["crc"](cmd)
        if not self._writer.Write(cmd, .02):
            raise RuntimeError("rt/arm_sdk への書き込みに失敗")

    def _run(self):
        try:
            while True:
                self._wake.wait(.01)
                self._wake.clear()
                with self._lock:
                    if self.fault:
                        raise RuntimeError(self.fault)
                    sample = self._sample
                    if sample is None or sample.stamp_ns == self._sent_ns:
                        if sample is not None and time.monotonic_ns() - sample.stamp_ns > MAX_AGE_NS:
                            raise RuntimeError("G1 の状態が途切れた")
                        continue
                    cmd = self.body.fill(self.sdk["new_command"](), sample, release=self._release)
                    self._sent_ns = sample.stamp_ns
                    done = self._release and self.body.blend_ns == 0
                self._write(cmd)
                if done:
                    break
        except Exception as exc:
            self.abort(str(exc))
            if self._sent_ns is not None:
                try:
                    cmd = self.sdk["new_command"]()
                    cmd.mode_machine = self.body.control.mode_machine
                    cmd.motor_cmd[WEIGHT].q = 0.
                    self._write(cmd)
                except Exception:
                    self.fault += "（手放しの書き込みを確認できない）"
        finally:
            self.released.set()
            try:
                self._writer.Close()
            except Exception:
                pass

    def close(self, timeout=4.):
        if self._worker is not None and self._worker.is_alive():
            self.release()
            self._worker.join(timeout)
            if self._worker.is_alive():
                self.abort("手放しが時間内に終わらない")
                self._worker.join(.5)
        if self._reader is not None:
            self._reader.Close()
