"""[box_picking_R1 7584484 r1_perception/face_visibility.py からコピー] Measure which parts of a projected face agree with registered optical depth."""

import numpy as np

from .box_model import FACE_IDS, faces, project


def measure_face_visibility(box, stamp_ns, frame_id, intrinsics, depth_mm):
    """Sample 25 × 25 cell centres, including the outermost 2% of each edge."""
    if not box.valid or not box.box_id or box.stamp_ns != stamp_ns or box.frame_id != frame_id:
        raise ValueError("A valid box pose and registered depth from the same exposure are required")
    k = np.asarray(intrinsics, float)
    if (k.shape != (3, 3) or not np.all(np.isfinite(k)) or min(k[0, 0], k[1, 1]) <= 0
            or not np.allclose(k[2], [0, 0, 1]) or depth_mm.dtype != np.uint16 or depth_mm.ndim != 2):
        raise ValueError("Expected a pinhole camera and 16UC1 depth in millimetres")
    height, width = depth_mm.shape
    fractions = (np.arange(25) + 0.5) / 25
    u, v = np.stack(np.meshgrid(fractions, fractions)).reshape(2, -1, 1)
    coverage = dict.fromkeys(FACE_IDS, 0.0)
    for name, face in faces(box).items():
        if face.normal @ face.center >= 0:
            continue
        corners = project(k, np.eye(4), face.corners)
        if corners is None or np.any(corners < 0) or np.any(corners > (width - 1, height - 1)):
            continue
        edges = np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1)
        if min(edges) < 50:
            continue
        origin, right, _, up = face.corners
        points = origin + u * (right - origin) + v * (up - origin)
        pixels = project(k, np.eye(4), points).astype(int)
        if len(np.unique(pixels, axis=0)) != len(points):
            continue
        measured = depth_mm[pixels[:, 1], pixels[:, 0]]
        visible = (measured > 0) & (np.abs(measured - 1000 * points[:, 2]) <= 3)
        coverage[name] = float(visible.mean())
    return coverage


def confirmed_faces(views, box_id):
    """Count each fully visible physical face once, within this box attempt."""
    if any(view["box_id"] != box_id for view in views):
        raise ValueError("Tracking changed during inspection")
    return sorted({name for view in views for name in FACE_IDS if view["coverage"][name] == 1.0})
