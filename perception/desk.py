"""[box_picking_R1 7584484 r1_perception/desk.py からコピー] Metric tabletop geometry from AprilTag corners and registered depth (mm)."""

from dataclasses import dataclass
from itertools import combinations

import cv2
import numpy as np

from .cuboid_tracker import project


@dataclass
class Desk:
    normal: np.ndarray
    offset: float
    poses: dict  # tag ID -> T_camera_tag, translations in mm
    corners: dict  # tag ID -> measured image corners
    k: np.ndarray

    def draw(self, view, depth):
        """Draw the tag footprint, local axes, and the extended plane in camera view."""
        origins = np.array([pose[:3, 3] for pose in self.poses.values()])
        center = origins.mean(axis=0)
        x = self.poses[min(self.poses)][:3, 0]
        y = np.cross(self.normal, x)

        def pixel(p):
            return tuple(np.rint(project(self.k, p)[0]).astype(int))

        layer = view.copy()
        for step in range(-4, 9):
            for a, b in ((x, y), (y, x)):
                p = center + step * 50 * a
                cv2.line(layer, pixel(p - 450 * b), pixel(p + 450 * b), (255, 210, 40), 1, cv2.LINE_AA)
        # Limit grid lines to the observed surface, excluding the box and background.
        v, u = np.nonzero(np.any(layer != view, axis=2))
        nx, ny, nz = self.normal
        k = self.k
        heights = depth[v, u] * (nx * (u - k[0, 2]) / k[0, 0] + ny * (v - k[1, 2]) / k[1, 1] + nz)
        keep = np.abs(heights - self.offset) < 12
        u, v = u[keep], v[keep]
        view[v, u] = 0.6 * layer[v, u] + 0.4 * view[v, u]
        for tag, pose in self.poses.items():
            cv2.polylines(
                view, [np.rint(self.corners[tag]).astype(np.int32)], True, (255, 225, 50), 2, cv2.LINE_AA
            )
            origin = pose[:3, 3]
            for axis, color in zip(pose[:3, :3].T, ((30, 30, 255), (40, 255, 40), (255, 110, 45))):
                cv2.arrowedLine(view, pixel(origin), pixel(origin + 24 * axis), color, 2, cv2.LINE_AA)
            u, v = pixel(origin)
            for ink, width in (((0, 0, 0), 3), ((255, 255, 255), 1)):
                cv2.putText(view, str(tag), (u - 22, v + 15), 0, 0.47, ink, width, cv2.LINE_AA)
        tip = pixel(center + 155 * self.normal)
        for ink, width in (((20, 20, 20), 6), ((0, 215, 255), 3)):
            cv2.arrowedLine(view, pixel(center), tip, ink, width, cv2.LINE_AA, tipLength=0.14)
            cv2.putText(view, "N", (tip[0] + 6, tip[1]), 0, 0.65, ink, width - 1, cv2.LINE_AA)


def detect_tags(gray):
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("AprilTag desk mode needs OpenCV with aruco support")
    ar = cv2.aruco
    dictionary = ar.getPredefinedDictionary(ar.DICT_APRILTAG_16h5)
    if hasattr(ar, "ArucoDetector"):
        corners, ids, _ = ar.ArucoDetector(dictionary).detectMarkers(gray)
    else:
        corners, ids, _ = ar.detectMarkers(gray, dictionary)
    if ids is None:
        return {}
    ids = ids.ravel().tolist()
    return {tag: c.reshape(4, 2) for tag, c in zip(ids, corners) if 11 <= tag <= 16 and ids.count(tag) == 1}


def estimate_desk(corners, depth, k, cfg):
    """Fit a plane to tag interiors, rejecting bad tags and outlying depth pixels."""
    groups = {}
    low, high = cfg.z_range_mm
    for tag, quad in corners.items():
        # Sample inside the border to avoid mixed depth at the paper edges.
        center = quad.mean(axis=0)
        inner = np.rint(center + 0.8 * (quad - center)).astype(np.int32)
        x, y, w, h = cv2.boundingRect(inner)
        mask = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(mask, inner - (x, y), 1)
        v, u = np.nonzero(mask[::2, ::2])
        u, v = x + u * 2, y + v * 2
        z = depth[v, u].astype(float)
        good = (z >= low) & (z <= high)
        if good.sum() < max(16, len(z) // 3):
            continue
        z = z[good]
        groups[tag] = np.column_stack(
            ((u[good] - k[0, 2]) * z / k[0, 0], (v[good] - k[1, 2]) * z / k[1, 1], z)
        )
    if len(groups) < 2:
        return None
    centers = np.array([np.median(g, axis=0) for g in groups.values()])
    samples = np.vstack(list(groups.values()))
    # Two centers alone define a line. Use the extent of both measured
    # patches when only two tags are visible or the centers are collinear.
    if np.linalg.svd(centers - centers.mean(axis=0), compute_uv=False)[1] < 15:
        rng = np.random.default_rng(0)
        a, b, c = samples[rng.integers(len(samples), size=(3, 96))]
    else:
        a, b, c = np.array(list(combinations(centers, 3))).transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    areas = np.linalg.norm(normals, axis=1)
    normals /= np.maximum(areas, 1e-9)[:, None]
    offsets = np.sum(normals * a, axis=1)
    tol = cfg.plane_dist_mm
    votes = (np.abs(samples @ normals.T - offsets) < tol).sum(axis=0)
    votes[areas < 1000] = 0
    if not votes.any():
        return None
    best = votes.argmax()
    normal, offset = normals[best], offsets[best]
    for _ in range(3):
        pts = samples[np.abs(samples @ normal - offset) < tol]
        if len(pts) < 30:
            return None
        center = pts.mean(axis=0)
        normal = np.linalg.svd(pts - center, full_matrices=False)[2][-1]
        if normal @ center > 0:
            normal = -normal
        offset = normal @ center

    poses = {}
    for tag, pts in groups.items():
        if np.mean(np.abs(pts @ normal - offset) < tol) < 0.5:
            continue
        # Intersect the four calibrated corner rays with the shared plane.
        rays = np.column_stack((corners[tag], np.ones(4))) @ np.linalg.inv(k).T
        denom = rays @ normal
        if np.any(denom >= -1e-3):
            continue
        q = rays * (offset / denom)[:, None]
        x = q[1] + q[2] - q[0] - q[3]
        x /= np.linalg.norm(x)
        pose = np.eye(4)
        pose[:3, :3] = np.column_stack((x, np.cross(normal, x), normal))
        pose[:3, 3] = q.mean(axis=0)
        poses[tag] = pose
    if len(poses) < 2:
        return None
    return Desk(normal, offset, poses, corners, k)
