"""[box_picking_R1 7584484 robot_io/spindle_encoder.py からコピー] Nidec motor counter and 9:89 output angle for suction_hand_esp32."""
import argparse
import json
import math
import time

from .hand_link import open_serial
from .tool_model import LINK_OK


SPINDLE_ANGLE = "spindle_relative_deg"
MOTOR_ANGLE = "motor_relative_deg"
COUNTS_PER_MOTOR_TURN = 400
MAX_GAP_S = .05
STILL_S = .15
STILL_DEG = .25
MIN_REPORTS = 16


class SpindleCounter:
    """Extend signed int32 enc_count across wraps. The ESP32 owns the count origin."""
    def __init__(self, sign=1):
        if type(sign) is not int or sign not in (-1, 1):
            raise ValueError("encoder_sign must be +1 or -1")
        self.sign = sign
        self.previous = None
        self.total = 0

    def update(self, count):
        if type(count) is not int or not -(2**31) <= count < 2**31:
            raise ValueError("invalid_enc_count")
        if self.previous is None:
            self.total = count
        else:
            self.total += (count - self.previous + 2**31) % 2**32 - 2**31
        self.previous = count
        motor = self.total * 360. / COUNTS_PER_MOTOR_TURN
        return motor, self.sign * motor * 9 / 89


class SpindleReference:
    """Qualify a stationary relative reference before the first PWM start.

    Nothing here energizes the hand. Absolute home is an independent station
    interlock. The main firmware retains its count between starts.
    """
    def __init__(self):
        self._reset()

    def _reset(self):
        self.first = self.last = self.speed_at = None
        self.count = 0

    def observe(self, hand, relative):
        """Consume the result of one poll and return the stable reference or None."""
        if hand.fault:
            raise ValueError(hand.fault)
        if hand.feedback_error:
            raise ValueError(hand.feedback_error)
        now = hand.clock()
        status = hand.status()
        if status.link != LINK_OK or status.angle_measured_deg is None:
            self._reset()
            return None
        if (status.spindle_reported_pct != 0 or status.pump_reported != "off"
                or status.extra.get("valve_state", 0) != 0):
            raise ValueError("g1_hand_not_idle")
        t, angle = hand.samples[SPINDLE_ANGLE]
        speed_at, _ = hand.samples["bldc_speed_pct"]
        if (not math.isfinite(angle) or not 0 <= now - t <= MAX_GAP_S
                or not 0 <= now - speed_at <= MAX_GAP_S or abs(t - speed_at) > .020):
            self._reset()
            return None
        if relative is None or (self.last is not None and (t <= self.last or speed_at <= self.speed_at)):
            return None
        if relative != angle:
            raise ValueError("inconsistent_spindle_reading")
        if (self.last is None or max(t - self.last, speed_at - self.speed_at) > MAX_GAP_S
                or max(self.high, angle) - min(self.low, angle) >= STILL_DEG):
            self.first = t
            self.low = self.high = angle
            self.count = 0
        self.low = min(self.low, angle)
        self.high = max(self.high, angle)
        self.last, self.speed_at = t, speed_at
        self.count += 1
        if self.count >= MIN_REPORTS and t - self.first >= STILL_S:
            return angle
        return None


def monitor(link, seconds, *, motor_only=False, encoder_sign=1, clock=time.monotonic, sleep=time.sleep, diagnostics=None):
    """Yield fresh readings only. Opening a serial port can reset the ESP32."""
    from .suction_hand import SuctionHand
    hand = SuctionHand(link, clock=clock, telemetry_timeout=MAX_GAP_S, encoder_sign=encoder_sign)
    key = MOTOR_ANGLE if motor_only else SPINDLE_ANGLE
    # Legacy relative-angle firmware sends motor diagnostics only every 100 ms.
    gap = .25 if motor_only else MAX_GAP_S
    start = clock()
    last = None
    previous = start
    overdue = False
    while clock() - start < seconds:
        now = clock()
        if diagnostics is not None:
            diagnostics["max_poll_ms"] = max(diagnostics["max_poll_ms"], (now-previous)*1000)
            previous = now
        hand.poll()
        if hand.fault or hand.feedback_error:
            raise ValueError(hand.fault or hand.feedback_error)
        status = hand.status()
        stamp = hand.samples.get(key, (None,))[0]
        angle = status.extra.get(MOTOR_ANGLE) if motor_only else status.angle_measured_deg
        if last is not None and clock() - last > (MAX_GAP_S if hand.uses_counts else gap):
            if diagnostics is None:
                raise TimeoutError("spindle_feedback_gap")
            if not overdue:
                overdue = True
                diagnostics["gaps"] += 1
                diagnostics.setdefault("first_gap_after_s", round(last-start, 4))
            diagnostics["worst_age_ms"] = max(diagnostics["worst_age_ms"], (clock()-last)*1000)
        if angle is not None and stamp != last:
            overdue = False
            last = stamp
            yield dict(elapsed_s=round(last - start, 6),
                       enc_count=status.extra.get("enc_count"), enc_rpm=status.extra.get("enc_rpm"),
                       pump_state=status.extra.get("pump_state"), valve_state=status.extra.get("valve_state"),
                       current_avg_A=status.current_avg_a,
                       spindle_relative_deg=None if motor_only else angle,
                       motor_relative_deg=status.extra.get(MOTOR_ANGLE)
                       if hand.samples.get(MOTOR_ANGLE, (None,))[0] == last else None,
                       bldc_speed_pct=status.spindle_reported_pct)
        sleep(.005)
    if last is None:
        raise TimeoutError("No motor_relative_deg observed" if motor_only else
                           "No calibrated spindle_relative_deg observed")


def idle_summary(rows):
    """Check reported idle state only. No calibrated current or absolute home claim."""
    amps, angles, times = [], [], []
    for row in rows:
        if row["enc_count"] is None or row["current_avg_A"] is None:
            raise ValueError("Missing ESP32 count or current telemetry")
        if any(row[key] != 0 for key in ("pump_state", "valve_state", "bldc_speed_pct", "enc_rpm")):
            raise ValueError("Hand not reporting idle: " + json.dumps(row))
        amps.append(row["current_avg_A"])
        angles.append(row["spindle_relative_deg"])
        times.append(row["elapsed_s"])
    if len(times) < MIN_REPORTS or times[-1] - times[0] < STILL_S:
        raise ValueError("Insufficient hand reports")
    span = max(angles) - min(angles)
    if span >= STILL_DEG:
        raise ValueError("Spindle drift during idle check")
    return dict(commands=0, reports=len(times), duration_s=times[-1]-times[0],
                idle_reported=True, current_range_a=[min(amps), max(amps)],
                angle_span_deg=span, max_gap_s=max(b-a for a, b in zip(times, times[1:])))


def diagnose_idle(link, seconds, encoder_sign=1, **timing):
    """Collect evidence after a timeout, but never pass a run containing a gap."""
    from .suction_hand import COUNT_KEYS
    fields = dict.fromkeys(COUNT_KEYS, 0)
    info = dict(commands=0, ok=False, gaps=0, max_poll_ms=0., worst_age_ms=0., fields=fields)
    previous = link.record

    def record(direction, line):
        if previous:
            previous(direction, line)
        key = line[1:].partition(":")[0]
        if direction == "rx" and line.startswith(">") and key in fields:
            fields[key] += 1

    link.record = record
    try:
        rows = monitor(link, seconds, encoder_sign=encoder_sign, diagnostics=info, **timing)
        info.update(idle_summary(rows))
        info["ok"] = info["gaps"] == 0
    except (ValueError, TimeoutError) as exc:
        info["error"] = str(exc)
    finally:
        link.record = previous
    if info["gaps"]:
        info.setdefault("error", "spindle_feedback_gap")
    return info


def main():
    parser = argparse.ArgumentParser(description="Read encoder telemetry only. No serial commands.")
    parser.add_argument("--port", required=True)
    parser.add_argument("--seconds", type=float, default=30.)
    parser.add_argument("--motor-only", action="store_true", help="Read motor degrees without an output ratio")
    parser.add_argument("--encoder-sign", choices=(-1, 1), type=int, default=1)
    parser.add_argument("--idle-summary", action="store_true")
    args = parser.parse_args()
    if args.motor_only and args.idle_summary:
        parser.error("Idle summary needs spindle feedback")
    if not 0 < args.seconds < math.inf:
        parser.error("--seconds must be positive and finite")
    link = open_serial(args.port)
    try:
        if args.idle_summary:
            report = diagnose_idle(link, args.seconds, args.encoder_sign)
            print(json.dumps(report), flush=True)
            if not report["ok"]:
                raise SystemExit(1)
            return
        rows = monitor(link, args.seconds, motor_only=args.motor_only, encoder_sign=args.encoder_sign)
        for reading in rows:
            print(json.dumps(reading), flush=True)
    finally:
        link.close()


if __name__ == "__main__":
    main()
