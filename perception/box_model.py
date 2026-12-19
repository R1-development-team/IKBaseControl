"""[box_picking_R1 7584484 r1_perception/box_model.py からコピー] The box observation every recognizer returns, and the geometry built from it.

ROS-independent. The stub (P02) and the depth recognizer (R01) fill the same
``BoxObservation``; downstream code builds the box frame, 8 vertices and 6
faces from it and decides with ``assess`` whether it may act on it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

SCHEMA = "r1.box_observation/1"
TOPIC_SCHEMA = "r1.box_observation/2"

# Reasons a recognizer reports with valid=False.
LOST = "lost"                # no box found in the image
AMBIGUOUS = "ambiguous"      # several poses explain the image equally (symmetric box, face IDs unknown)
INSUFFICIENT = "insufficient"  # too little of the box seen to fix pose or size
NO_CALIBRATION = "no_calibration"  # the reference frame is not available

# Reasons ``assess`` adds on the consumer side.
NO_OBSERVATION = "no_observation"
STALE = "stale"
FUTURE = "future_stamp"
OTHER_BOX = "other_box"
REPLAYED = "not_newer"

# Face IDs follow the box frame: +x is the face whose outward normal is +X.
FACE_IDS = ("+x", "-x", "+y", "-y", "+z", "-z")
_AXIS = {"x": 0, "y": 1, "z": 2}

# Vertex order: index bits (x, y, z) -> sign; vertex i has x = +h if i & 1.
_SIGNS = np.array([[1 if i & 1 else -1, 1 if i & 2 else -1, 1 if i & 4 else -1] for i in range(8)], float)


@dataclass(frozen=True)
class BoxObservation:
    """One recognizer output for one box at one capture time."""

    stamp_s: float                 # capture time of the image the result comes from
    box_id: str                    # recognizer track ID; stable while the same box is followed
    frame_id: str                  # reference frame of the pose (shelf, head_optical, world)
    valid: bool
    source: str                    # stub:<scenario>, stub:dataset:<sequence>, depth:<version>
    size_m: Optional[Tuple[float, float, float]] = None   # box frame extents along x, y, z
    T_frame_box: Optional[Tuple[Tuple[float, ...], ...]] = None  # 4x4, box frame in frame_id
    reason: str = ""               # empty when valid
    sequence: int = 0              # increases with every new capture handled by the recognizer
    detail: Dict[str, str] = field(default_factory=dict)
    stamp_ns: Optional[int] = None  # exact ROS capture time when available

    def __post_init__(self):
        if self.valid:
            if self.reason:
                raise ValueError("A valid observation has no reason")
            if self.size_m is None or self.T_frame_box is None:
                raise ValueError("A valid observation needs a size and a pose")
        if self.size_m is not None:
            if len(self.size_m) != 3 or not all(math.isfinite(s) and s > 0 for s in self.size_m):
                raise ValueError(f"Box size must be 3 positive lengths, got {self.size_m}")
        if self.T_frame_box is not None:
            T = np.asarray(self.T_frame_box, float)
            if T.shape != (4, 4) or not np.all(np.isfinite(T)):
                raise ValueError("Pose must be a finite 4x4 matrix")
            R = T[:3, :3]
            if not np.allclose(R @ R.T, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(R), 1, atol=1e-6) \
                    or not np.allclose(T[3], [0, 0, 0, 1]):
                raise ValueError("Pose must be a rigid transform")
        if not math.isfinite(self.stamp_s):
            raise ValueError("Capture time must be finite")
        if self.stamp_ns is None:
            object.__setattr__(self, "stamp_ns", seconds_to_ns(self.stamp_s))
        elif type(self.stamp_ns) is not int:
            raise ValueError("Capture time in nanoseconds must be an integer")
        else:
            object.__setattr__(self, "stamp_s", self.stamp_ns / 1_000_000_000)

    @property
    def pose(self) -> np.ndarray:
        return np.asarray(self.T_frame_box, float)

    @property
    def size(self) -> np.ndarray:
        return np.asarray(self.size_m, float)

    @property
    def child_frame(self) -> str:
        return box_frame(self.box_id)


def seconds_to_ns(seconds: float) -> int:
    whole = math.floor(seconds)
    return whole * 1_000_000_000 + round((seconds - whole) * 1_000_000_000)


def box_frame(box_id: str) -> str:
    return f"box_{box_id}"


def make_pose(R, t) -> Tuple[Tuple[float, ...], ...]:
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, float)
    T[:3, 3] = np.asarray(t, float)
    return tuple(tuple(float(v) for v in row) for row in T)


def vertices(obs: BoxObservation) -> np.ndarray:
    """8x3 vertices in ``obs.frame_id``. Vertex i has +x half if bit 0, +y if bit 1, +z if bit 2."""
    local = _SIGNS * (obs.size / 2)
    T = obs.pose
    return local @ T[:3, :3].T + T[:3, 3]


@dataclass(frozen=True)
class Face:
    face_id: str
    normal: np.ndarray       # outward unit normal in the reference frame
    center: np.ndarray
    corners: np.ndarray      # 4x3, counter-clockwise seen from outside, starting nearest -u, -v
    size_m: Tuple[float, float]  # extent along the first and second in-plane axes


def faces(obs: BoxObservation) -> Dict[str, Face]:
    """The 6 faces in ``obs.frame_id``, keyed by the face ID in the box frame."""
    T, half = obs.pose, obs.size / 2
    out = {}
    for face_id in FACE_IDS:
        sign = 1.0 if face_id[0] == "+" else -1.0
        axis = _AXIS[face_id[1]]
        n = np.zeros(3)
        n[axis] = sign
        # In-plane axes (u, v) with u x v = n, so the corner order is counter-clockwise from outside.
        u_axis, v_axis = (axis + 1) % 3, (axis + 2) % 3
        u, v = np.zeros(3), np.zeros(3)
        u[u_axis], v[v_axis] = 1.0, 1.0
        if sign < 0:
            u, v = v, u
            u_axis, v_axis = v_axis, u_axis
        c = n * half[axis]
        hu, hv = half[u_axis], half[v_axis]
        local = [c - hu * u - hv * v, c + hu * u - hv * v, c + hu * u + hv * v, c - hu * u + hv * v]
        R, p = T[:3, :3], T[:3, 3]
        out[face_id] = Face(face_id, R @ n, R @ c + p, np.asarray([R @ q + p for q in local]),
                            (2 * hu, 2 * hv))
    return out


def project(K, T_optical_frame, points) -> Optional[np.ndarray]:
    """Pinhole projection of Nx3 points given in the observation frame. None if any is behind the camera."""
    pts = np.c_[np.asarray(points, float), np.ones(len(points))] @ np.asarray(T_optical_frame, float).T
    if np.any(pts[:, 2] <= 1e-6):
        return None
    uv = (pts[:, :3] / pts[:, 2:3]) @ np.asarray(K, float).T
    return uv[:, :2]


def _hull(points: np.ndarray) -> np.ndarray:
    """Convex hull (monotone chain), counter-clockwise in image coordinates."""
    pts = sorted(map(tuple, np.asarray(points, float)))
    if len(pts) <= 2:
        return np.asarray(pts)

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and np.cross(np.subtract(out[-1], out[-2]), np.subtract(p, out[-2])) <= 0:
                out.pop()
            out.append(p)
        return out[:-1]
    return np.asarray(half(pts) + half(pts[::-1]))


def _area(poly: np.ndarray) -> float:
    if len(poly) < 3:
        return 0.0
    x, y = poly[:, 0], poly[:, 1]
    return abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))) / 2


def _clip(poly: np.ndarray, width: float, height: float) -> np.ndarray:
    """Sutherland-Hodgman clip of a convex polygon to [0, width] x [0, height]."""
    edges = [(0, 0.0, 1), (0, width, -1), (1, 0.0, 1), (1, height, -1)]
    out = list(map(np.asarray, poly))
    for axis, bound, sign in edges:
        src, out = out, []
        for i, p in enumerate(src):
            q = src[i - 1]
            p_in, q_in = sign * (p[axis] - bound) >= 0, sign * (q[axis] - bound) >= 0
            if p_in != q_in:
                t = (bound - q[axis]) / (p[axis] - q[axis])
                out.append(q + t * (p - q))
            if p_in:
                out.append(p)
        if not out:
            return np.zeros((0, 2))
    return np.asarray(out)


def visible_fraction(K, T_optical_frame, obs: "BoxObservation", width: int, height: int) -> float:
    """Share of the box silhouette area inside the image; 0 if any vertex is behind the camera."""
    uv = project(K, T_optical_frame, vertices(obs))
    if uv is None:
        return 0.0
    hull = _hull(uv)
    total = _area(hull)
    return _area(_clip(hull, width, height)) / total if total > 0 else 0.0


@dataclass(frozen=True)
class Assessment:
    usable: bool
    reason: str = ""
    age_s: Optional[float] = None


def assess(obs: Optional[BoxObservation], now_s: float, max_age_s: float, *,
           box_id: Optional[str] = None, frame_id: Optional[str] = None,
           after_sequence: Optional[int] = None, now_ns: Optional[int] = None) -> Assessment:
    """Decide whether a consumer may act on ``obs`` at ``now_s``.

    A consumer holds (does not act) on: no observation, an invalid one (the
    recognizer's reason is kept), one older than ``max_age_s``, one stamped in
    the future, one for another box or frame, and one not newer than the
    sequence the consumer already used.
    """
    if obs is None:
        return Assessment(False, NO_OBSERVATION)
    now_ns = seconds_to_ns(now_s) if now_ns is None else now_ns
    age = (now_ns - obs.stamp_ns) / 1_000_000_000
    if box_id is not None and obs.box_id != box_id:
        return Assessment(False, OTHER_BOX, age)
    if frame_id is not None and obs.frame_id != frame_id:
        return Assessment(False, f"frame:{obs.frame_id}", age)
    if not obs.valid:
        return Assessment(False, obs.reason or "invalid", age)
    if age < -0.05:
        return Assessment(False, FUTURE, age)
    if age > max_age_s:
        return Assessment(False, STALE, age)
    if after_sequence is not None and obs.sequence <= after_sequence:
        return Assessment(False, REPLAYED, age)
    return Assessment(True, "", age)


# --- flat key/value form used on the ROS topic ---------------------------------------------

def _geometry_values(obs: BoxObservation) -> List[Tuple[str, str]]:
    values = []
    if obs.size_m is not None:
        values.append(("size_m", ",".join(repr(float(s)) for s in obs.size_m)))
    if obs.T_frame_box is not None:
        values.append(("T_frame_box", ",".join(repr(float(v)) for row in obs.T_frame_box for v in row)))
    return values


def to_values(obs: BoxObservation) -> List[Tuple[str, str]]:
    """Encode a standalone v1 record for saved data and older callers."""
    values = [("schema", SCHEMA), ("box_id", obs.box_id), ("frame_id", obs.frame_id),
              ("valid", "true" if obs.valid else "false"), ("reason", obs.reason), ("source", obs.source),
              ("stamp_ns", str(obs.stamp_ns)), ("sequence", str(int(obs.sequence)))]
    values.extend(_geometry_values(obs))
    values.extend((f"detail.{k}", str(v)) for k, v in sorted(obs.detail.items()))
    return values


def to_topic_values(obs: BoxObservation) -> List[Tuple[str, str]]:
    """Encode box fields; the ROS message carries time, frame, and source."""
    values = [("schema", TOPIC_SCHEMA), ("box_id", obs.box_id),
              ("valid", "true" if obs.valid else "false")]
    if obs.valid:
        values.extend(_geometry_values(obs))
        values.extend((f"detail.{k}", str(v)) for k, v in sorted(obs.detail.items()))
    elif obs.reason:
        values.append(("reason", obs.reason))
    return values


def from_values(values: Sequence[Tuple[str, str]], *, stamp_ns: Optional[int] = None,
                frame_id: Optional[str] = None, source: str = "") -> BoxObservation:
    kv = dict(values)
    schema = kv.get("schema")
    if schema == SCHEMA:
        stamp_ns = int(kv["stamp_ns"])
        frame_id = kv["frame_id"]
        source = kv["source"]
        sequence = int(kv.get("sequence", "0"))
    elif schema == TOPIC_SCHEMA:
        if stamp_ns is None or not frame_id:
            raise ValueError("A box topic observation needs a capture stamp and frame")
        # Use the original capture time as the order key, including on retransmission.
        sequence = stamp_ns
    else:
        raise ValueError(f"Unknown box observation schema {kv.get('schema')!r}")
    valid = kv["valid"]
    if valid not in ("true", "false"):
        raise ValueError("valid must be true or false")
    size = tuple(float(s) for s in kv["size_m"].split(",")) if kv.get("size_m") else None
    pose = None
    if kv.get("T_frame_box"):
        flat = [float(v) for v in kv["T_frame_box"].split(",")]
        if len(flat) != 16:
            raise ValueError("T_frame_box needs 16 values")
        pose = tuple(tuple(flat[i * 4:(i + 1) * 4]) for i in range(4))
    detail = {k[len("detail."):]: v for k, v in kv.items() if k.startswith("detail.")}
    return BoxObservation(stamp_s=stamp_ns / 1_000_000_000, stamp_ns=stamp_ns, box_id=kv["box_id"], frame_id=frame_id,
                          valid=valid == "true", source=source, size_m=size, T_frame_box=pose,
                          reason=kv.get("reason", ""), sequence=sequence, detail=detail)
