"""[box_picking_R1 7584484 r1_perception/camera_tracker.py からコピー] Cuboid tracking in the camera frame, shared by live and offline RGB-D tools."""
import numpy as np

from .cuboid_tracker import BoxTracker
from .desk import detect_tags, estimate_desk


def support_plane(depth, k, cfg):
    """Estimate the dominant nearby surface from a sparse grid in camera millimetres."""
    v, u = np.mgrid[0:depth.shape[0]:10, 0:depth.shape[1]:10]
    z = depth[v, u].astype(float)
    low, high = cfg.z_range_mm
    valid = (z >= low) & (z <= high)
    if valid.sum() < 100:
        return None
    z = z[valid]
    points = np.column_stack(((u[valid] - k[0, 2]) * z / k[0, 0],
                              (v[valid] - k[1, 2]) * z / k[1, 1], z))
    if len(points) > 3000:
        points = points[::int(np.ceil(len(points) / 3000))]
    rng = np.random.default_rng(0)
    a, b, c = points[rng.integers(len(points), size=(3, 128))]
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1)
    normals /= np.maximum(lengths, 1e-9)[:, None]
    offsets = np.sum(normals * a, axis=1)
    close = np.abs(points @ normals.T - offsets) <= cfg.plane_dist_mm
    # The optical frame has Y down. Exclude near-vertical walls and tiny patches.
    votes = close.sum(axis=0) * (np.abs(normals[:, 1]) > 0.25) * (lengths > 1000)
    best = int(np.argmax(votes))
    if votes[best] < 0.20 * len(points):
        return None
    surface = points[close[:, best]]
    center = surface.mean(axis=0)
    normal = np.linalg.svd(surface - center, full_matrices=False)[2][-1]
    if normal @ center > 0:
        normal = -normal
    return normal, normal @ center


class CameraTracker:
    """Test the tracker without the shelf mask or a fabricated shelf transform."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.find_tags = detect_tags
        if getattr(cfg, "stationary_table", False):
            from .roi_tags import MarkerSearch
            self.find_tags = MarkerSearch()
        self.reset()

    def reset(self):
        self.tracker = None
        self.last_ns = None
        self.plane = None
        self.desk = None
        self.plane_source = "disabled"

    def update(self, depth, gray, k, stamp):
        cfg = self.cfg
        if (self.tracker is None or not 0 < stamp - self.last_ns <= cfg.reset_gap_s * 1e9
                or self.tracker.valid_mask.shape != depth.shape or not np.array_equal(k, self.tracker.P)):
            self.tracker = BoxTracker(k.copy(), cfg, np.ones(depth.shape, bool))
        self.last_ns = stamp
        tr = self.tracker
        mode = getattr(cfg, "desk_surface", "depth")
        self.desk = None
        if mode == "apriltag" and gray is not None:
            self.desk = estimate_desk(self.find_tags(gray), depth, k, cfg)
        if self.desk is not None:
            self.plane = self.desk.normal, self.desk.offset
            self.plane_source = "apriltag"
        elif mode == "disabled":
            self.plane = None
            self.plane_source = "disabled"
        elif not tr.tracking or self.plane_source != "depth":
            self.plane = support_plane(depth, k, cfg)
            self.plane_source = "depth"
        region = None
        if self.plane is not None:
            normal, offset = self.plane

            def region(xyz):
                above = xyz @ normal - offset
                return (above > cfg.plane_dist_mm) & (above < cfg.max_edge_mm)

        def accept_size(size):
            return any(np.max(np.abs(np.sort(size) - np.sort(s))) <= cfg.tolerance_mm for s in cfg.sizes_mm)

        ok, tracked = tr.update(depth, gray, region, accept_size=accept_size if cfg.sizes_mm else None)
        if not ok:
            if tr.rejected_size is not None:
                return "SIZE REJECTED", "Measured %.0f x %.0f x %.0f mm" % tuple(tr.rejected_size)
            return "SEARCH", "Show two adjacent faces of the box"
        size = 2 * tr.half
        if (not np.isfinite(size).all() or size.min() < cfg.min_edge_mm or size.max() > cfg.max_edge_mm
                or tr.inliers < cfg.min_inliers or not np.isfinite(tr.rms) or tr.rms > cfg.max_rms_mm):
            tr.reset()
            return "SEARCH", "Poor fit"
        if tracked and cfg.sizes_mm and not accept_size(size):
            tr.reset()
            return "SIZE REJECTED", "Measured %.0f x %.0f x %.0f mm" % tuple(size)
        xyz = "XYZ  %.0f  %.0f  %.0f mm" % tuple(tr.t)
        edges = "%.0f x %.0f x %.0f mm" % tuple(size)
        return "TRACK" if tracked else "DETECT", f"{xyz}      Size  {edges}      RMS  {tr.rms:.2f} mm"
