"""[box_picking_R1 7584484 controller/spindle.py からコピー。保持の条件を電流（HELD）からポンプ ON の報告に変更] Measure a four-stop Minimum turn with the ESP32 speed-only hand."""
import math
import time

from robot_io.spindle_encoder import MAX_GAP_S, MIN_REPORTS, STILL_DEG, STILL_S
from robot_io.suction_hand import SPINDLE_ANGLE, spindle_commands
from robot_io.tool_model import LINK_OK


class QuarterTurnSpindle:
    """Own one turn and one SuctionHand poll loop. All times use its monotonic clock.

    The configured duty must produce positive, calibrated output-axis degrees.
    The caller establishes the initial tool orientation, monitors independent
    physical hold and supplies a local watchdog if the poll loop itself dies.
    """

    @staticmethod
    def validate(*, drive_pct, brake_lead_deg, timeout_s):
        spindle_commands(drive_pct)
        if (not drive_pct or type(brake_lead_deg) not in (float, int)
                or not 0 <= brake_lead_deg < 85 or type(timeout_s) not in (float, int)
                or not STILL_S < timeout_s < math.inf):
            raise ValueError("invalid_spindle_settings")

    def __init__(self, hand, *, drive_pct, brake_lead_deg, timeout_s):
        self.validate(drive_pct=drive_pct, brake_lead_deg=brake_lead_deg, timeout_s=timeout_s)
        self.hand = hand
        self.drive_pct = drive_pct
        self.brake_lead_deg = brake_lead_deg
        self.timeout_s = timeout_s
        self.angle_deg = self.last_sample = None
        self.target_deg = 0
        self.settled = False
        self.fault = None
        self._last_poll = self._deadline = self._request = None
        self._offset = self._stationary_since = None
        self._peak = 0.
        self._progress_at = None

    def reference(self, origin):
        """Share the measured preflight zero with the controller across the turn boundary."""
        if self._offset is not None or not math.isfinite(origin):
            raise ValueError("invalid_spindle_reference")
        self._offset = -origin

    def abort(self, reason="spindle_aborted"):
        """Latch failure and ask for zero duty once. Never alter suction or claim a stop."""
        if self.fault is None:
            self.fault = reason
            self.settled = False
            self._abort_at = self.hand.clock()
            self._stationary_since = self._stop_pair = None
            self._stop_confirmed = False
            if self._request is None or self._request.value != 0 or self._request.ok:
                self._request = self.hand.request_spindle(0)

    def stopped_after_abort(self, relative):
        """Observe the owner's hand.poll() result. No command, retry or target acceptance."""
        req = self._request
        if self.fault is None or req is None or req.value != 0 or not req.ok:
            return False
        now = self.hand.clock()
        status = self.hand.status()
        speed_at, duty = self.hand.samples.get("bldc_speed_pct", (0., None))
        angle_at, angle = self.hand.samples.get(SPINDLE_ANGLE, (0., None))
        if (status.link != LINK_OK or status.age_s is None or not 0 <= status.age_s <= MAX_GAP_S
                or duty != 0 or angle is None or not math.isfinite(angle)
                or not all(t > self._abort_at and 0 <= now - t <= MAX_GAP_S for t in (speed_at, angle_at))
                or (relative is not None and relative != angle)):
            self._stationary_since = self._stop_pair = None
            self._stop_confirmed = False
            return False
        # Polling can be faster than the board. Never accumulate cached reports.
        if self._stop_pair is not None:
            if (now - min(self._stop_pair) > MAX_GAP_S
                    or max(self._high, angle) - min(self._low, angle) >= STILL_DEG):
                self._stationary_since = self._stop_pair = None
                self._stop_confirmed = False
            elif speed_at <= self._stop_pair[0] or angle_at <= self._stop_pair[1]:
                return self._stop_confirmed
        if relative is not None:
            self._stop_pair = speed_at, angle_at
            self._stop_confirmed = self._still_window(angle_at, relative)
        return self._stop_confirmed

    def tick(self, target_deg):
        """Poll once. Return fresh cumulative degrees, or None between encoder samples."""
        if self.fault is not None:
            raise ValueError(self.fault)
        try:
            return self._poll(target_deg)
        except Exception as exc:
            self.abort(str(exc))
            raise

    def parked_angle(self, relative_deg):
        """Convert post-turn encoder samples while the caller owns the pump and poll loop."""
        if self.fault is not None or self.target_deg != 360 or not self.settled:
            raise ValueError("spindle_not_parked")
        if relative_deg is None:
            return None
        if type(relative_deg) not in (float, int) or not math.isfinite(relative_deg):
            raise ValueError("invalid_spindle_angle")
        angle = self._offset + relative_deg
        if abs(angle - self.target_deg) > 5 or max(self._high, angle) - min(self._low, angle) >= STILL_DEG:
            raise ValueError("spindle_drift")
        return angle

    def _target_ok(self, target):
        return (type(target) in (int, float) and target in (0, 90, 180, 270, 360)
                and (target == self.target_deg or (self.settled and target == self.target_deg + 90)))

    def _poll(self, target):
        if not self._target_ok(target):
            raise ValueError("spindle_target_sequence")
        now = self.hand.clock()
        if not math.isfinite(now) or (self._last_poll is not None and now <= self._last_poll):
            raise ValueError("spindle_clock")
        self._last_poll = now
        if self._deadline is None:
            self._deadline = now + self.timeout_s
        if not self.settled and now > self._deadline:
            raise ValueError("spindle_timeout")
        if self.last_sample is not None and now - self.last_sample > MAX_GAP_S:
            raise ValueError("spindle_feedback_gap")
        relative = self.hand.poll()
        status = self.hand.status()
        if status.link != LINK_OK or status.age_s is None or not 0 <= status.age_s <= MAX_GAP_S:
            raise ValueError("spindle_link_lost")
        if status.pump_reported != "on":  # IKBaseControl: 電流による保持判定は使わない
            raise ValueError("spindle_hold_lost")

        speed = status.spindle_reported_pct
        req = self._request
        if req is not None and req.done and not req.ok:
            raise ValueError("spindle_command_failed")
        if req is not None and not req.done:
            if speed not in (0, self.drive_pct):
                raise ValueError("spindle_unexpected_duty")
            if req.value:
                # Await the start echo. The last run's angle may still be in the serial buffer.
                return None
        elif speed != (req.value if req else 0):
            raise ValueError("spindle_unexpected_duty")
        if relative is None:
            return None
        if not math.isfinite(relative):
            raise ValueError("invalid_spindle_angle")
        if self._offset is None:
            self._offset = -relative
        angle = self._offset + relative
        if self.target_deg == 0 and abs(angle) >= STILL_DEG:
            raise ValueError("spindle_drift")
        if angle < self._peak - .25 or (self.angle_deg is not None and angle - self.angle_deg > 8):
            raise ValueError("spindle_discontinuity")
        if angle > self.target_deg + 5:
            raise ValueError("spindle_overshoot")
        self.last_sample, self.angle_deg = now, angle
        self._peak = max(self._peak, angle)

        if req is not None and req.value:
            if self.hand.uses_counts:
                # A disconnected AB input still produces fresh, identical count
                # reports. Require actual travel whenever duty is acknowledged.
                if angle > self._progress_angle:
                    self._progress_angle, self._progress_at = angle, now
                elif now - self._progress_at >= .1:
                    raise ValueError("spindle_no_encoder_motion")
            if angle >= self.target_deg - self.brake_lead_deg:
                self._send(0)
        elif req is None or req.ok:
            self._check_stopped(now, angle)
            if target != self.target_deg:
                # 5d37634 keeps enc_count across starts. Only legacy firmware
                # re-zeroes its relative angle at the beginning of each run.
                if not self.hand.uses_counts:
                    self._offset = angle
                self._progress_angle, self._progress_at = angle, now
                self.settled = False
                self.target_deg = target
                self._deadline = now + self.timeout_s
                self._stationary_since = None
                self._send(self.drive_pct)
        return angle

    def _send(self, duty):
        self._request = self.hand.request_spindle(duty)
        if self._request.done and not self._request.ok:
            raise ValueError("spindle_command_failed")

    def _check_stopped(self, now, angle):
        if self._still_window(now, angle):
            if abs(angle - self.target_deg) > 5:
                raise ValueError("spindle_short_turn")
            self.settled = True

    def _still_window(self, now, angle):
        if self._stationary_since is not None:
            self._low = min(self._low, angle)
            self._high = max(self._high, angle)
            if self._high - self._low >= STILL_DEG:
                if self.settled:
                    raise ValueError("spindle_drift")
                self._stationary_since = None
        if self._stationary_since is None:
            self._stationary_since = now
            self._low = self._high = angle
            self._count = 0
        self._count += 1
        return self._count >= MIN_REPORTS and now - self._stationary_since >= STILL_S


class AngleSpindle(QuarterTurnSpindle):
    """IKBaseControl: 止まった後に、いまより先の任意の角度（0〜450°）へ正方向に送れる版。

    最初の1面を depth で正対させる小さな回転と、合わせた角度からの 90° 送り、元の向きへの戻しに使う。
    ゆっくり回すときは drive_pct を小さくする（止まっている間なら変えてよい）。
    """

    def _target_ok(self, target):
        return (type(target) in (int, float) and math.isfinite(target) and 0 <= target <= 450
                and (target == self.target_deg or (self.settled and target > self.target_deg)))


def turn_measured(arm, spindle, tick, expose=None):
    """Hold the arm while the I/O owner polls and aborts the spindle independently."""
    previous = spindle._last_poll
    seen = time.monotonic()

    def advance(command):
        nonlocal previous, seen
        tick(command)
        if spindle.fault is not None:
            raise ValueError(spindle.fault)
        now = time.monotonic()
        if previous != spindle._last_poll:
            previous, seen = spindle._last_poll, now
        if now - seen > MAX_GAP_S:
            raise ValueError("spindle_not_polled")

    for quarter in range(5):
        arm.angle = 90 * quarter
        deadline = time.monotonic() + spindle.timeout_s
        while True:
            advance(arm.command())
            if time.monotonic() > deadline:
                raise ValueError("spindle_timeout")
            if spindle.target_deg == arm.angle and spindle.settled:
                break
        # Fill the task's stationary history at camera cadence, separately from encoder samples.
        arm.settle(16, advance)
        if spindle.target_deg != arm.angle or not spindle.settled:
            raise ValueError("spindle_not_stopped")
        if quarter < 4 and expose:
            expose(quarter)
