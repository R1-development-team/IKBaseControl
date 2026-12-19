"""[box_picking_R1 7584484 robot_io/tool_model.py からコピー] ROS-independent tool observations shared by every end-effector backend.

A request being written, the state the firmware reports and whether the
box is held are separate facts. ``ToolStatus`` keeps them apart so that the
upper process never mistakes an accepted pump command for a held box.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

HELD, NOT_HELD, UNKNOWN = "held", "not_held", "unknown"
LINK_OK, LINK_STALE, LINK_DISCONNECTED, LINK_UNAVAILABLE = "ok", "stale", "disconnected", "unavailable"
CONFIRMED, TIMEOUT, UNSUPPORTED = "confirmed", "timeout", "unsupported"


class Unsupported(RuntimeError):
    """The connected tool cannot perform or observe this operation."""


@dataclass
class Request:
    """One operation sent to a tool. ``result`` stays None until resolved."""

    kind: str
    value: object
    sent_at: float
    deadline: float
    result: Optional[str] = None
    detail: str = ""

    @property
    def done(self) -> bool:
        return self.result is not None

    def resolve(self, result: str, detail: str = "") -> None:
        if self.result is None:
            self.result, self.detail = result, detail

    @property
    def ok(self) -> bool:
        return self.result == CONFIRMED


@dataclass(frozen=True)
class ToolStatus:
    source: str
    hardware_id: str = ""
    link: str = LINK_UNAVAILABLE
    pump_requested: str = "none"
    pump_reported: str = UNKNOWN
    current_avg_a: Optional[float] = None
    hold: str = UNKNOWN
    hold_basis: str = "no_observation"
    angle_supported: bool = False
    angle_target_deg: Optional[float] = None
    angle_measured_deg: Optional[float] = None
    spindle_reported_pct: Optional[int] = None
    last_request: str = ""
    last_result: str = ""
    age_s: Optional[float] = None
    detail: str = ""
    extra: dict = field(default_factory=dict)

    def values(self):
        """Flat key/value pairs in a stable order for diagnostics and logs."""
        def text(value):
            if value is None:
                return ""
            if isinstance(value, bool):
                return "true" if value else "false"
            if isinstance(value, float):
                return f"{value:.4g}"
            return str(value)

        keys = ("source", "link", "pump_requested", "pump_reported", "current_avg_a", "hold", "hold_basis",
                "angle_supported", "angle_target_deg", "angle_measured_deg", "spindle_reported_pct",
                "last_request", "last_result", "age_s")
        pairs = [(key, text(getattr(self, key))) for key in keys]
        pairs.extend((key, text(value)) for key, value in sorted(self.extra.items()))
        return pairs


def describe(request: Optional[Request]) -> str:
    if request is None:
        return ""
    return f"{request.kind}:{request.value}"
