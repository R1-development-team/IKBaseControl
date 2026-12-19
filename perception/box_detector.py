"""RGB-D の1フレームから、head_optical 座標の箱と机を出す。ロボットは動かさない。"""
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
from typing import Optional

import numpy as np
import yaml

from .camera_tracker import CameraTracker

CONFIG = Path(__file__).resolve().parents[1] / "config/perception.yaml"


def load_estimator(path=CONFIG):
    with open(str(path), encoding="utf-8") as f:
        data = yaml.safe_load(f)
    cfg = SimpleNamespace(**data["box"], **data["estimator"])
    cfg.detect_gate_mm = getattr(cfg, "detect_gate_mm", cfg.gate_mm)
    return cfg


@dataclass(frozen=True)
class BoxView:
    """長さは m、座標は head_optical。"""
    status: str  # TRACK / DETECT / SEARCH / SIZE REJECTED
    message: str
    R: Optional[np.ndarray] = None  # 列が箱の軸
    t: Optional[np.ndarray] = None  # 箱の中心
    size: Optional[np.ndarray] = None  # R の列の順の辺の長さ
    desk_normal: Optional[np.ndarray] = None  # 机の法線（カメラ側を向く）
    desk_offset: Optional[float] = None  # normal·x = offset
    desk_source: str = "disabled"  # apriltag / depth / disabled
    desk_tags: Optional[dict] = None  # 机の AprilTag の中心 {ID: 位置 [m]}（apriltag のときだけ）

    @property
    def found(self):
        return self.status in ("TRACK", "DETECT")

    def corners(self):
        """箱の8隅（光学座標、m）。"""
        signs = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
        return self.t + (signs * self.size / 2) @ self.R.T

    def in_fov(self, K, image_wh, margin_px):
        """箱の8隅がすべてカメラの前にあり、画像の縁から margin_px 以上内側に写るか。"""
        if not self.found:
            return False
        p = self.corners()
        if np.any(p[:, 2] <= .05):
            return False
        uv = (np.asarray(K, float) @ p.T).T
        uv = uv[:, :2] / uv[:, 2:]
        w, h = image_wh
        return bool(np.all((uv[:, 0] >= margin_px) & (uv[:, 0] <= w - margin_px)
                           & (uv[:, 1] >= margin_px) & (uv[:, 1] <= h - margin_px)))


class BoxDetector:
    def __init__(self, cfg=None):
        self.tracker = CameraTracker(cfg or load_estimator())

    def update(self, depth_mm, gray, K, stamp_ns):
        status, message = self.tracker.update(depth_mm, gray, np.asarray(K, float), stamp_ns)
        tr, plane = self.tracker.tracker, self.tracker.plane
        normal = offset = None
        if plane is not None:
            normal, offset = np.asarray(plane[0], float), float(plane[1]) / 1000.
        desk = getattr(self.tracker, "desk", None)
        tags = None
        if self.tracker.plane_source == "apriltag" and desk is not None:
            tags = {int(i): np.asarray(T, float)[:3, 3] / 1000. for i, T in desk.poses.items()}
        if status not in ("TRACK", "DETECT"):
            return BoxView(status, message, desk_normal=normal, desk_offset=offset,
                           desk_source=self.tracker.plane_source, desk_tags=tags)
        # cuboid_tracker の R は箱→カメラの回転（box_corners: p = R·(s·half) + t）
        R = np.asarray(tr.R, float)
        return BoxView(status, message, R, np.asarray(tr.t, float) / 1000., 2 * np.asarray(tr.half, float) / 1000.,
                       normal, offset, self.tracker.plane_source, tags)
