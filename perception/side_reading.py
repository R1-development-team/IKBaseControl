"""[box_picking_R1 7584484 r1_perception/side_reading.py からコピー] Visible facts from one exposure of a side. No route or catalog knowledge."""
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class Print:
    part: str
    name: str
    quantity: str

    def readable(self):
        return all(isinstance(v, str) and v.strip() for v in (self.part, self.name, self.quantity))


@dataclass(frozen=True)
class SideView:
    box_id: str
    trial_id: str
    operation: int
    stamp_ns: int
    calibration: str
    camera: str
    angle_deg: float
    face: str
    visible: bool
    # () is empty only for a full view. (None,) is a detected unreadable label.
    labels: Tuple[Optional[Print], ...]
