"""[box_picking_R1 7584484 robot_io/hand_link.py からコピー] Serial line transport and port identification for the R1 hand ESP32 boards.

Both boards run at 115200 bps on separate ports. The left suction hand
executes single characters ('v', digits, 'l', 'm', ...) as motor commands
and has no identification reply, so it is recognised by its Teleplot
stream. The right labeler answers '?' with an ID line. Until a port is
identified only '?' and LF may be written: the left firmware ignores both.
"""

from __future__ import annotations

import os
import re
import time
from dataclasses import dataclass
from typing import Callable, List, Optional

LEFT, RIGHT = "left", "right"
SUCTION_DEVICE, LABELER_DEVICE = "suction_hand_esp32", "labeler_hand_esp32"
BAUD = 115200
TELEPLOT_KEYS = (">current_avg_A:", ">state:", ">pump_state:", ">valve_state:", ">bldc_speed_pct:",
                 ">enc_rpm:", ">enc_count:", ">motor_relative_deg:", ">spindle_relative_deg:")
ID_LINE = re.compile(r"ID,R,LABELER,([12]),([0-9A-Fa-f]{8}),([0-9]{1,3})")  # ファームの版 1 と 2
# The labeler protocol limits a line to 128 bytes including LF.
MAX_LINE = 128


class LinkError(RuntimeError):
    """The port is closed, silent or carries an unexpected device."""


class WrongDevice(LinkError):
    """The port carries the other hand. Nothing but '?' was written."""


@dataclass(frozen=True)
class Identity:
    side: str
    device: str
    boot: Optional[str] = None
    servo_id: Optional[int] = None
    version: Optional[int] = None  # 右手のファームの版


def classify(line: str) -> Optional[Identity]:
    """Identify a board from one received line, or None if the line is neutral."""
    if line.startswith(TELEPLOT_KEYS):
        return Identity(LEFT, SUCTION_DEVICE)
    match = ID_LINE.fullmatch(line)
    if match:
        sid = int(match.group(3))
        if sid <= 253:
            return Identity(RIGHT, LABELER_DEVICE, match.group(2).upper(), sid, int(match.group(1)))
    return None


class HandLink:
    """Non-blocking LF-terminated ASCII lines over a byte stream.

    ``stream`` needs ``read(n) -> bytes`` that returns at once (pyserial with
    ``timeout=0``), ``write(bytes) -> int`` and ``close()``. ``record`` receives
    ``(direction, line)`` for every complete line sent or received.
    """

    def __init__(self, stream, name: str = "", record: Optional[Callable[[str, str], None]] = None):
        self.stream = stream
        self.name = name
        self.record = record
        self.partial = b""
        self.discarding = False
        self.overruns = 0
        self.closed = False

    def write(self, text: str) -> None:
        if self.closed:
            raise LinkError(f"{self.name or 'hand link'} is closed")
        data = text.encode("ascii")
        try:
            written = self.stream.write(data)
        except (OSError, ValueError) as exc:
            raise LinkError(f"write failed on {self.name}: {exc}") from exc
        if written is not None and written != len(data):
            raise LinkError(f"short write on {self.name}")
        if self.record:
            self.record("tx", text.rstrip("\n"))

    def read_lines(self) -> List[str]:
        if self.closed:
            return []
        try:
            data = self.stream.read(4096)
        except (OSError, ValueError) as exc:
            raise LinkError(f"read failed on {self.name}: {exc}") from exc
        lines = []
        buffer = self.partial + (data or b"")
        *complete, self.partial = buffer.split(b"\n")
        for raw in complete:
            if self.discarding or len(raw) + 1 > MAX_LINE:
                # Drop an oversized line up to and including its LF.
                if not self.discarding:
                    self.overruns += 1
                self.discarding = False
                continue
            line = raw.rstrip(b"\r").decode("ascii", errors="replace")
            if self.record:
                self.record("rx", line)
            lines.append(line)
        if len(self.partial) + 1 > MAX_LINE:
            self.partial = b""
            if not self.discarding:
                self.overruns += 1
            self.discarding = True
        return lines

    def close(self) -> None:
        if not self.closed:
            self.closed = True
            try:
                self.stream.close()
            except OSError:
                pass


def identify(link: HandLink, expect: Optional[str] = None, timeout: float = 3.0,
             clock: Callable[[], float] = time.monotonic,
             sleep: Callable[[float], None] = time.sleep, listen: float = 0.06) -> Identity:
    """Return the board on ``link``; raise ``WrongDevice`` if it is not ``expect``.

    The port is first only listened to, then probed with '?' every 0.5 s.
    Opening a port may reset the ESP32, so the full timeout covers its boot.
    """
    start = clock()
    probe_at = start + listen
    while clock() < start + timeout:
        for line in link.read_lines():
            found = classify(line)
            if found is None:
                continue
            if expect is not None and found.side != expect:
                raise WrongDevice(f"{link.name}: expected the {expect} hand, found the {found.side} {found.device}")
            return found
        if clock() >= probe_at:
            link.write("?\n")
            probe_at = clock() + 0.5
        sleep(0.01)
    raise LinkError(f"{link.name}: no hand identified within {timeout:.1f} s")


def open_serial(port: str, record=None) -> HandLink:
    """Open a hand port. pySerial is imported only for real hardware."""
    try:
        import serial
    except ImportError as exc:  # pragma: no cover - depends on the host
        raise LinkError("Install pyserial (python3 -m pip install pyserial) for the ESP32 hands") from exc
    kwargs = {"timeout": 0, "write_timeout": 0.5}
    if os.name == "posix":
        kwargs["exclusive"] = True
    try:
        stream = serial.Serial(port, BAUD, **kwargs)
    except (OSError, ValueError) as exc:
        raise LinkError(f"cannot open {port}: {exc}") from exc
    return HandLink(stream, port, record)
