"""[box_picking_R1 7584484 r1_perception/saved_face_ocr.py からコピー] Rectify one saved box face and read the printed SKU and lot."""

from __future__ import annotations

import argparse
import csv
import io
import json
import re
import subprocess
from pathlib import Path

import cv2
import numpy as np

from .box_model import BoxObservation, FACE_IDS, faces, from_values, project

MIN_FACE_EDGE_PX = 16
RECTIFIED_LONG_EDGE_PX = 480
MIN_WORD_CONFIDENCE = 65
DASHES = str.maketrans("‐‑‒–—−", "------")
FIELD_LINE = re.compile(r"(SKU|LOT)(?:\s*:\s*|\s+)([A-Z0-9]+(?:-[A-Z0-9]+)*)")


def _face_pixels(box: BoxObservation, face_id: str, K, width: int, height: int):
    face = faces(box)[face_id]
    if np.dot(face.normal, face.center) >= 0:
        return face, None, "back_facing"
    # P02 orders corners counter-clockwise from -u,-v with +v up on the face.
    pixels = project(K, np.eye(4), face.corners[[3, 2, 1, 0]])
    if pixels is None:
        return face, None, "behind_camera"
    if np.any(pixels < 0) or np.any(pixels > (width - 1, height - 1)):
        return face, pixels, "face_clipped"
    edges = np.linalg.norm(pixels - np.roll(pixels, 1, axis=0), axis=1)
    if edges.min() < MIN_FACE_EDGE_PX or abs(cv2.contourArea(pixels.astype(np.float32))) < MIN_FACE_EDGE_PX ** 2:
        return face, pixels, "low_resolution"
    return face, pixels, ""


def _rectify(rgb: np.ndarray, pixels, size_m):
    scale = RECTIFIED_LONG_EDGE_PX / max(size_m)
    width, height = (max(2, round(float(length * scale))) for length in size_m)
    corners = np.float32([[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]])
    H = cv2.getPerspectiveTransform(np.float32(pixels), corners)
    return cv2.warpPerspective(rgb, H, (width, height))


def _ocr_region(gray):
    # The supported label is dark print on a light substrate. Isolate a large
    # white region from the box surround when one is visible.
    mask = cv2.inRange(gray, 180, 255)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return gray, (0, 0)
    best = max(contours, key=cv2.contourArea)
    x, y, width, height = cv2.boundingRect(best)
    if cv2.contourArea(best) < gray.size * 0.08 or min(width, height) < 24:
        return gray, (0, 0)
    # Remove the printed border near the page edge without changing coordinates
    # of the recognized words reported on the saved face.
    margin_x, margin_y = max(3, round(width * .025)), max(3, round(height * .025))
    x, y = x + margin_x, y + margin_y
    return gray[y:y + height - 2 * margin_y, x:x + width - 2 * margin_x], (x, y)


def _ocr_words(rgb, executable: str):
    gray, (x, y) = _ocr_region(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
    ok, png = cv2.imencode(".png", gray)
    if not ok:
        raise ValueError("Could not encode rectified face")
    completed = subprocess.run(
        [executable, "stdin", "stdout", "-l", "eng", "--oem", "1", "--psm", "6", "tsv"],
        input=png.tobytes(), capture_output=True, check=True, timeout=5,
    )
    lines = {}
    for row in csv.DictReader(io.StringIO(completed.stdout.decode("utf-8")), delimiter="\t"):
        if row["level"] != "5" or not row["text"].strip():
            continue
        key = (row["block_num"], row["par_num"], row["line_num"])
        lines.setdefault(key, []).append({
            "text": row["text"].strip(),
            "confidence": float(row["conf"]),
            "bbox_px": [int(row["left"]) + x, int(row["top"]) + y, int(row["width"]), int(row["height"])],
        })
    return list(lines.values())


def _parse(lines):
    values = {"SKU": [], "LOT": []}
    for words in lines:
        line = " ".join(word["text"] for word in words)
        match = FIELD_LINE.fullmatch(line.upper().translate(DASHES))
        if match and all(word["confidence"] >= MIN_WORD_CONFIDENCE for word in words):
            values[match[1]].append(match[2])
    return values


def _ocr_face(rgb, executable: str):
    scans = []
    for turns in range(4):
        image = np.ascontiguousarray(np.rot90(rgb, turns))
        lines = _ocr_words(image, executable)
        fields = _parse(lines)
        scans.append((turns, image, lines, fields))

    def score(scan):
        _, _, lines, fields = scan
        return (sum(len(values) == 1 for values in fields.values()),
                sum(word["confidence"] >= MIN_WORD_CONFIDENCE for line in lines for word in line))

    best = max(scans, key=score)
    turns, image, lines, fields = best
    conflicts = {
        field for field in fields
        if len({value for _, _, _, reading in scans for value in reading[field]}) > 1
        or any(len(reading[field]) > 1 for _, _, _, reading in scans)
    }
    sku = fields["SKU"][0] if fields["SKU"] and "SKU" not in conflicts else None
    lot = fields["LOT"][0] if fields["LOT"] and "LOT" not in conflicts else None
    if conflicts:
        status, reason = "unread", "conflicting_fields"
    elif sku is None or lot is None:
        status, reason = "unread", "missing_or_low_confidence"
    else:
        status, reason = "read", ""
    return image, {
        "status": status, "reason": reason, "sku": sku, "lot": lot,
        "rotation_ccw_deg": turns * 90,
        "text": "\n".join(" ".join(word["text"] for word in row) for row in lines),
        "words": [word for row in lines for word in row],
    }


def observe_face(rgb: np.ndarray, K, camera_frame: str, stamp_ns: int,
                 box: BoxObservation, face_id: str, tesseract: str = "tesseract"):
    """Return the result fields and a rectified RGB image, when geometry permits."""
    if face_id not in FACE_IDS:
        raise ValueError(f"Unknown box face: {face_id}")
    if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8 or not rgb.size:
        raise ValueError("Expected a non-empty RGB8 image")
    K = np.asarray(K, dtype=float)
    if K.shape != (3, 3) or not np.all(np.isfinite(K)) or K[0, 0] <= 0 or K[1, 1] <= 0 \
            or not np.array_equal(K[2], [0, 0, 1]):
        raise ValueError("Expected a finite pinhole camera matrix")
    if type(stamp_ns) is not int:
        raise ValueError("Image capture timestamp must be an integer number of nanoseconds")

    result = {
        "box_id": box.box_id, "face_id": face_id, "stamp_ns": stamp_ns, "frame_id": camera_frame,
        "status": "unobserved", "reason": "", "corners_px": None, "image": None,
        "sku": None, "lot": None, "text": "", "words": [], "rotation_ccw_deg": None,
    }
    if camera_frame != box.frame_id:
        result["reason"] = "frame_mismatch"
    elif stamp_ns != box.stamp_ns:
        result["reason"] = "stamp_mismatch"
    elif not box.valid:
        result["reason"] = box.reason or "invalid"
    if result["reason"]:
        return result, None

    height, width = rgb.shape[:2]
    face, pixels, reason = _face_pixels(box, face_id, K, width, height)
    if pixels is not None:
        result["corners_px"] = pixels.tolist()
    if reason:
        result["reason"] = reason
        return result, None

    image = _rectify(rgb, pixels, face.size_m)
    try:
        image, reading = _ocr_face(image, tesseract)
    except (OSError, subprocess.SubprocessError, ValueError, KeyError) as exc:
        reading = {"status": "ocr_error", "reason": type(exc).__name__}
    result.update(reading)
    return result, image


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="JSON describing the saved RGB frame and P02 observation")
    parser.add_argument("--output", required=True, type=Path, help="new directory for the rectified PNG and JSON")
    parser.add_argument("--tesseract", default="tesseract", help="path to the OCR executable")
    args = parser.parse_args(argv)

    try:
        data = json.loads(args.input.read_text(encoding="utf-8"))
        camera = data["camera"]
        if np.any(np.asarray(camera.get("D", []), dtype=float) != 0):
            raise ValueError("Use a distortion-corrected pinhole image and camera matrix")
        image_path = args.input.parent / data["image"]
        image = cv2.imdecode(np.frombuffer(image_path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"Cannot decode RGB image {image_path}")
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        observation_header = data.get("observation_header", {})
        box = from_values(list(data["observation"].items()), stamp_ns=observation_header.get("stamp_ns"),
                          frame_id=observation_header.get("frame_id"))
        result, crop = observe_face(rgb, camera["K"], camera["frame_id"], data["stamp_ns"],
                                    box, data["face_id"], args.tesseract)
        args.output.mkdir(parents=True)
        if crop is not None:
            ok, png = cv2.imencode(".png", cv2.cvtColor(crop, cv2.COLOR_RGB2BGR))
            if not ok:
                raise ValueError("Could not encode rectified face")
            result["image"] = "face.png"
            (args.output / result["image"]).write_bytes(png.tobytes())
        (args.output / "result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    except (KeyError, OSError, TypeError, ValueError, cv2.error) as exc:
        parser.exit(2, f"{parser.prog}: {exc}\n")
    print(f"{result['status']}: {args.output / 'result.json'}")
    return int(result["status"] == "ocr_error")


if __name__ == "__main__":
    raise SystemExit(main())
