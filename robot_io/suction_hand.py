"""[box_picking_R1 7584484 robot_io/suction_hand.py からコピー] Left suction hand: pump, spindle and the Teleplot stream of suction_hand_esp32.

Firmware 5d37634 emits an ordered six-line report at 115200 bps. 'v' closes
the valve and starts the pump, 'l' stops the pump and opens the valve. The
encoder is cumulative across motor stops. The adapter never sends 'z'.
Older state/relative-angle logs remain readable in automatic mode.
"""

from __future__ import annotations

import math
import re
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

from .hand_link import LinkError, classify, LEFT, HandLink, SUCTION_DEVICE
from .spindle_encoder import MOTOR_ANGLE, SPINDLE_ANGLE, SpindleCounter
from .tool_model import (CONFIRMED, HELD, LINK_DISCONNECTED, LINK_OK, LINK_STALE, NOT_HELD, TIMEOUT, UNKNOWN,
                         UNSUPPORTED, Request, ToolStatus, describe)

TELEMETRY_KEYS = ("current_avg_A", "state", "bldc_speed_pct")
COUNT_KEYS = ("current_avg_A", "pump_state", "valve_state", "bldc_speed_pct", "enc_rpm", "enc_count")
ANGLE_KEYS = (SPINDLE_ANGLE, MOTOR_ANGLE)


@dataclass(frozen=True)
class HoldRule:
    """Infer suction hold from the pump current. Thresholds come from E3."""

    threshold_a: float
    when: str
    dwell_s: float = 0.3

    def __post_init__(self):
        if self.when not in ("above", "below") or not math.isfinite(self.threshold_a) or self.dwell_s < 0:
            raise ValueError("A hold rule needs a finite current and when=above|below")

    def satisfied(self, current_a: float) -> bool:
        return current_a > self.threshold_a if self.when == "above" else current_a < self.threshold_a

    @property
    def basis(self) -> str:
        return f"current_{self.when}:{self.threshold_a:g}A"


def parse_teleplot(line: str) -> Optional[Tuple[str, float]]:
    """Return (key, value) for one Teleplot sample, or None for other text."""
    if not line.startswith(">") or ":" not in line:
        return None
    key, _, value = line[1:].partition(":")
    if key not in TELEMETRY_KEYS and key not in ANGLE_KEYS and key not in COUNT_KEYS:
        return None
    if key == "enc_count":
        # ESP32 fixed-point output. Never round fractional counts.
        if value.endswith(".00"):
            value = value[:-3]
        if not re.fullmatch(r"-?[0-9]{1,10}", value):
            return None
        count = int(value)
        return (key, count) if -(2**31) <= count < 2**31 else None
    if key in ("pump_state", "valve_state"):
        return (key, int(value)) if value in ("0", "1") else None
    try:
        number = float(value)
    except ValueError:
        return None
    if not math.isfinite(number):
        return None
    if key in ("state", "bldc_speed_pct") and number != int(number):
        return None
    return key, number


def spindle_commands(pct: int) -> List[str]:
    """Characters for a signed spindle duty in whole tens of percent."""
    if isinstance(pct, bool) or not isinstance(pct, int) or not -100 <= pct <= 100 or pct % 10:
        raise ValueError("Spindle speed must be a multiple of 10 in [-100, 100] percent")
    if pct == 0:
        return ["x"]
    direction = "w" if pct > 0 else "c"
    magnitude = abs(pct)
    return [direction, "m" if magnitude == 100 else str(magnitude // 10)]


class SuctionHand:
    """Track requests to and reports from the left hand. Call ``poll`` often."""

    source = SUCTION_DEVICE
    angle_supported = False

    def __init__(self, link: HandLink, clock: Callable[[], float] = time.monotonic,
                 hold_rule: Optional[HoldRule] = None, telemetry_timeout: float = 0.25,
                 confirm_timeout: float = 0.5, *, require_counts=False, encoder_sign=1):
        self.link = link
        self.clock = clock
        self.hold_rule = hold_rule
        self.telemetry_timeout = telemetry_timeout
        self.confirm_timeout = confirm_timeout
        self.samples: Dict[str, Tuple[float, float]] = {}
        self.counter = SpindleCounter(encoder_sign)
        self.uses_counts = require_counts
        self._frame = {}
        self.feedback_error = ""
        self._angle_sequence = 0
        self.pump_requested = "none"
        self.angle_target: Optional[float] = None
        self.pending: List[Request] = []
        self.last: Optional[Request] = None
        self.fault = ""
        self.pump_on_since: Optional[float] = None
        self.rule_since: Optional[float] = None
        self.text: List[str] = []

    # -- observation -------------------------------------------------
    def poll(self) -> Optional[float]:
        """Return the latest spindle angle only when received in this read."""
        now = self.clock()
        previous_angle = self._angle_sequence
        if not self.fault and not self.feedback_error:
            try:
                lines = self.link.read_lines()
            except LinkError as exc:
                self.fault = str(exc)
                lines = []
            for line in lines:
                self._receive(line, now)
                if self.fault or self.feedback_error:
                    break
        for request in list(self.pending):
            self._settle(request, now)
            if request.done:
                self.pending.remove(request)
        if previous_angle != self._angle_sequence and self.link_state(now) == LINK_OK:
            return self._reported(SPINDLE_ANGLE, now)
        return None

    def _receive(self, line: str, now: float) -> None:
        if line == "Encoder reset":
            self._invalidate("spindle_encoder_reset")
            return
        if line.startswith("Zero offset:") and self.samples:
            # The ESP32 has rebooted and all incremental references are lost.
            self._clear_angles()
            self.fault = "suction_hand_reboot"
            return
        sample = parse_teleplot(line)
        if sample is None:
            if self.uses_counts and line.startswith(">"):
                self._invalidate("malformed_hand_telemetry")
                return
            for key in ANGLE_KEYS:
                if line.startswith(f">{key}"):
                    self.samples.pop(key, None)
                    return
            found = classify(line)
            if found is not None and found.side != LEFT:
                self.fault = f"{self.link.name}: the right labeler answered on the suction port"
            elif line:
                # Command echoes such as "Forward" or "BLDC speed: 50% (CW)".
                self.text = (self.text + [line])[-8:]
            return
        key, value = sample
        if not self.uses_counts and key in ("pump_state", "valve_state", "enc_rpm", "enc_count"):
            if "state" in self.samples:
                self._invalidate("hand_protocol_changed")
                return
            self.uses_counts = True
            # Auto-detection occurs at the second line. Recover only its own
            # leading current, never a cached sample from an earlier report.
            if key == "pump_state" and "current_avg_A" in self.samples:
                self._frame["current_avg_A"] = self.samples.pop("current_avg_A")
        if self.uses_counts:
            self._receive_count_field(key, value, now)
        else:
            self._accept(key, value, now)

    def _invalidate(self, reason):
        # Inhibit starts while allowing a zero-duty command to reach this board.
        self.feedback_error = reason
        self._clear_angles()
        self.rule_since = None
        self._frame.clear()

    def _receive_count_field(self, key, value, now):
        if key not in COUNT_KEYS:
            self._invalidate("unexpected_hand_protocol")
            return
        if not self._frame and key != COUNT_KEYS[0] and self.counter.previous is None:
            return  # Port identification can finish partway through a report.
        if key != COUNT_KEYS[len(self._frame)]:
            self._invalidate("incomplete_hand_telemetry")
            return
        self._frame[key] = (now, value)
        if key != "enc_count":
            return
        frame, self._frame = self._frame, {}
        start, amps = frame["current_avg_A"]
        if not 0 <= now - start <= min(.05, self.telemetry_timeout):
            self._invalidate("stale_hand_telemetry")
            return
        # Only a complete report updates the live pump, valve, duty and angle.
        # Each line retains its original receipt time even across serial reads.
        self.samples.update(frame)
        pump, valve = frame["pump_state"][1], frame["valve_state"][1]
        self._accept("state", pump, frame["pump_state"][0])
        self._accept("current_avg_A", amps, start, pump=pump)
        if pump != valve:
            self.rule_since = None
        motor, spindle = self.counter.update(value)
        self._accept(MOTOR_ANGLE, motor, now)
        self._accept(SPINDLE_ANGLE, spindle, now)

    def _accept(self, key, value, now, *, pump=None):
        if key == "bldc_speed_pct" and value and not self.uses_counts:
            previous = self._reported(key, now)
            if previous is None or previous == 0:
                # Travel restarts from rest. Reversing alone preserves the firmware origin.
                self._clear_angles()
        elif key in ANGLE_KEYS:
            # Serial buffers may still contain the previous turn while waiting
            # for the speed report that acknowledges a new request.
            for request in self.pending:
                if request.kind == "spindle" and request.value:
                    speed = self.samples.get("bldc_speed_pct")
                    if not speed or speed[0] <= request.sent_at or speed[1] != request.value:
                        return
            if key == SPINDLE_ANGLE:
                self._angle_sequence += 1
        self.samples[key] = (now, value)
        if key == "state":
            running = value == 1
            if running and self.pump_on_since is None:
                self.pump_on_since = now
            elif not running:
                self.pump_on_since = None
                self.rule_since = None
        elif (key == "current_avg_A" and self.hold_rule
              and (self._reported("state", now) if pump is None else pump) == 1):
            if self.hold_rule.satisfied(value):
                if self.rule_since is None:
                    self.rule_since = now
            else:
                self.rule_since = None

    def _clear_angles(self) -> None:
        for key in ANGLE_KEYS:
            self.samples.pop(key, None)

    def _reported(self, key: str, now: float) -> Optional[float]:
        if self.fault or self.feedback_error or key not in self.samples:
            return None
        stamp, value = self.samples[key]
        if self.uses_counts and now < stamp:
            return None
        return value if now - stamp <= self.telemetry_timeout else None

    def link_state(self, now: Optional[float] = None) -> str:
        now = self.clock() if now is None else now
        if self.fault or self.link.closed or not self.samples:
            return LINK_DISCONNECTED
        keys = COUNT_KEYS if self.uses_counts else TELEMETRY_KEYS
        fresh = all(self._reported(key, now) is not None for key in keys)
        return LINK_OK if fresh else LINK_STALE

    def hold(self, now: Optional[float] = None) -> Tuple[str, str]:
        now = self.clock() if now is None else now
        if self.link_state(now) != LINK_OK:
            return UNKNOWN, "telemetry_" + self.link_state(now)
        if self.uses_counts and self._reported("valve_state", now) != self._reported("pump_state", now):
            return UNKNOWN, "valve_mismatch"
        if self._reported("state", now) != 1:
            return NOT_HELD, "pump_off"
        if self.hold_rule is None:
            return UNKNOWN, "no_rule"
        if self.rule_since is not None and now - self.rule_since >= self.hold_rule.dwell_s:
            return HELD, self.hold_rule.basis
        if self.pump_on_since is not None and now - self.pump_on_since < self.hold_rule.dwell_s:
            return UNKNOWN, "settling"
        if self.rule_since is not None:
            return UNKNOWN, "settling"
        return NOT_HELD, self.hold_rule.basis

    # -- requests ----------------------------------------------------
    def _send(self, kind: str, value, chars: List[str]) -> Request:
        now = self.clock()
        request = Request(kind, value, now, now + self.confirm_timeout)
        self.last = request
        if self.fault:
            request.resolve("rejected:link", self.fault)
            return request
        try:
            for char in chars:
                self.link.write(char)
        except LinkError as exc:
            self.fault = str(exc)
            request.resolve("rejected:link", str(exc))
            return request
        # Supersede an older request of the same kind: only the latest can match.
        for older in [r for r in self.pending if r.kind == kind]:
            older.resolve("superseded", "a newer request was sent")
            self.pending.remove(older)
        self.pending.append(request)
        return request

    def request_suction(self, on: bool) -> Request:
        now = self.clock()
        if on and self.link_state(now) != LINK_OK:
            request = Request("suction", True, now, now)
            request.resolve("rejected:" + self.link_state(now), "link not fresh; pump not commanded")
            self.last = request
            return request
        # Release is always attempted, even on a stale link.
        self.pump_requested = "on" if on else "off"
        return self._send("suction", bool(on), ["v" if on else "l"])

    def request_spindle(self, pct: int) -> Request:
        chars = spindle_commands(pct)
        now = self.clock()
        if pct and self.link_state(now) != LINK_OK:
            request = Request("spindle", pct, now, now)
            request.resolve("rejected:" + self.link_state(now), "link not fresh; spindle not started")
            self.last = request
            return request
        if pct:
            # Wait for fresh feedback on any speed command, even if the origin is unchanged.
            self._clear_angles()
        return self._send("spindle", pct, chars)

    def request_angle(self, degrees: float) -> Request:
        now = self.clock()
        request = Request("angle", degrees, now, now)
        if not math.isfinite(degrees):
            request.resolve("rejected:value", "angle must be finite")
        else:
            self.angle_target = float(degrees)
            request.resolve(UNSUPPORTED, "suction_hand_esp32 does not accept angle targets")
        self.last = request
        return request

    def _settle(self, request: Request, now: float) -> None:
        key = {"suction": "state", "spindle": "bldc_speed_pct"}[request.kind]
        expected = (1 if request.value else 0) if request.kind == "suction" else request.value
        stamp_value = self.samples.get(key)
        if self.uses_counts:
            if (self.samples.get("current_avg_A", (0.,))[0] <= request.sent_at
                    or self.samples.get("enc_count", (math.inf,))[0] > request.deadline):
                stamp_value = None
            if request.kind == "suction" and self._reported("valve_state", now) != expected:
                stamp_value = None
        # A report first received after the deadline does not confirm the request.
        if (stamp_value and request.sent_at < stamp_value[0] <= request.deadline
                and stamp_value[1] == expected and self.link_state(now) == LINK_OK):
            request.resolve(CONFIRMED, f"{key}={int(stamp_value[1])} reported")
        elif now >= request.deadline:
            request.resolve(TIMEOUT, f"{key} did not report {expected}; tool state unknown")

    # -- status ------------------------------------------------------
    def status(self) -> ToolStatus:
        now = self.clock()
        link = self.link_state(now)
        hold, basis = self.hold(now)
        state = self._reported("state", now)
        current = self._reported("current_avg_A", now)
        speed = self._reported("bldc_speed_pct", now)
        angle = self._reported(SPINDLE_ANGLE, now) if link == LINK_OK else None
        motor = self._reported(MOTOR_ANGLE, now) if link == LINK_OK else None
        keys = COUNT_KEYS if self.uses_counts else TELEMETRY_KEYS
        ages = [now - self.samples[key][0] for key in keys if key in self.samples]
        extra = {MOTOR_ANGLE: motor} if motor is not None else {}
        if self.uses_counts and link == LINK_OK:
            extra.update({k: self.samples[k][1] for k in ("pump_state", "valve_state", "enc_rpm", "enc_count")})
        return ToolStatus(
            source=self.source, hardware_id=f"{SUCTION_DEVICE}:{self.link.name}", link=link,
            pump_requested=self.pump_requested,
            pump_reported=UNKNOWN if state is None else ("on" if state == 1 else "off"),
            current_avg_a=current, hold=hold, hold_basis=basis, angle_supported=False,
            angle_target_deg=self.angle_target, angle_measured_deg=angle,
            spindle_reported_pct=None if speed is None else int(speed),
            last_request=describe(self.last), last_result=(self.last.result or "pending") if self.last else "",
            age_s=max(ages) if ages else None, detail=self.fault or self.feedback_error, extra=extra)
