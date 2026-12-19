"""[box_picking_R1 7584484 r1_perception/side_ocr.py からコピー] Read a rectified RGB side with dark, fixed-pitch print on white stock."""
from string import ascii_uppercase, digits
from unicodedata import normalize

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .box_model import BoxObservation
from .face_visibility import measure_face_visibility
from .saved_face_ocr import _face_pixels, _rectify
from .side_reading import Print


def _glyph(font, char):
    tile = Image.new("L", (68, 68))
    left, top, right, bottom = font.getbbox(char)
    ImageDraw.Draw(tile).text((34 - (left + right) // 2, 34 - (top + bottom) // 2),
                              char, fill=255, font=font)
    mask = (np.asarray(tile) >= 128).astype(np.float32)
    return cv2.GaussianBlur(mask, (7, 7), 1.3)


class SideOCR:
    """Recognize individual glyphs. No catalog, route or expected strings are retained."""
    def __init__(self, font, vocabulary):
        alphabet = set("".join(vocabulary)) - set(ascii_uppercase + digits + "- ")
        self.kana_kanji = "".join(sorted(alphabet))
        if not self.kana_kanji:
            raise ValueError("Supply the Japanese print alphabet including units")
        face = ImageFont.truetype(str(font), 60)
        self.tiles = {c: _glyph(face, c) for c in ascii_uppercase + digits + "-" + self.kana_kanji}
        # A missing or different dakuten must not be silently corrected to the
        # nearest allowed letter. Compare its unvoiced and voiced alternatives.
        katakana = [chr(i) for i in range(0x30a1, 0x30fb)]
        self.alternatives = {
            c: [_glyph(face, k) for k in katakana if k != c and normalize("NFD", k)[0] == normalize("NFD", c)[0]]
            for c in self.kana_kanji
        }

    def _character(self, cell, choices):
        # Search locally for each glyph. A small perspective or registration error can
        # translate the ink by several pixels even after rectifying the paper corners.
        scores = sorted(((float(cv2.matchTemplate(cell, self.tiles[c], cv2.TM_CCORR_NORMED).max()), c)
                         for c in choices), reverse=True)
        score, winner = scores[0]
        if score < .90 or (len(scores) > 1 and score - scores[1][0] < .035):
            return None
        if any(cv2.matchTemplate(cell, tile, cv2.TM_CCORR_NORMED).max() >= score
               for tile in self.alternatives.get(winner, ())):
            return None
        return winner

    def _read_upright(self, ink):
        fields = []
        for row in range(3):
            y = 72 + row * 144
            cells = [ink[y-48:y+48, x-42:x+42] for x in range(68, 640, 72)]
            filled = [i for i, cell in enumerate(cells) if (cell[13:-13, 12:-12] > .5).sum() > 45]
            n = len(filled)
            if not n or filled != list(range(n)):
                return None
            if row == 0:
                if n != 5:
                    return None
                alphabets = [ascii_uppercase, "-", digits, digits, digits]
            elif row == 1:
                alphabets = [self.kana_kanji] * n
            else:
                if n < 2:
                    return None
                alphabets = [digits] * (n - 1) + [self.kana_kanji]
            text = [self._character(c, a) for c, a in zip(cells, alphabets)]
            if None in text:
                return None
            fields.append("".join(text))
        return Print(*fields)

    def _read_sheet(self, patch):
        height, width = patch.shape
        if height > width:
            patch = np.rot90(patch)
            height, width = patch.shape
        if height < 96 or not 1.36 < width / height < 1.60:
            return None
        gray = cv2.resize(patch, (640, 432), interpolation=cv2.INTER_LINEAR)
        black, white = np.percentile(gray[10:-10, 10:-10], (1, 80))
        if white - black < 40:
            return None
        ink = np.clip((white - gray.astype(np.float32)) / (white - black), 0, 1).astype(np.float32)
        ink = cv2.GaussianBlur(ink, (5, 5), 1.)
        readings = [self._read_upright(arr) for arr in (ink, np.rot90(ink, 2))]
        found = [p for p in readings if p is not None]
        return found[0] if len(found) == 1 else None

    def read(self, rgb):
        """Return one reading per visible sheet. Only a fully observed bare side is empty."""
        if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8 or not rgb.size:
            raise ValueError("Expected a rectified RGB8 side")
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        chroma = np.ptp(rgb, axis=2)
        paper = ((chroma < 45) & (gray > 90)).astype(np.uint8)
        # Interpolation at the carton silhouette can include a bright, narrow
        # band of table or tool. The print stock leaves a 5% margin on each side.
        border = max(1, round(.02 * min(gray.shape)))
        if paper.mean() < .8:
            paper[:border] = paper[-border:] = 0
            paper[:, :border] = paper[:, -border:] = 0
        contours, _ = cv2.findContours(paper, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        boxes = [cv2.boundingRect(c) for c in contours if cv2.contourArea(c) > .015 * gray.size]
        if not boxes:
            return () if (chroma >= 45).mean() > .8 else (None,)
        readings = []
        for x, y, w, h in sorted(boxes):
            # Thin highlights along a carton marker can join the paper contour.
            # Locate the broad white edges before normalizing the cell pitch.
            mask = paper[y:y+h, x:x+w]
            rows = np.flatnonzero(mask.mean(axis=1) > .4)
            cols = np.flatnonzero(mask.mean(axis=0) > .4)
            if not len(rows) or not len(cols):
                readings.append(None)
                continue
            sheet = gray[y+rows[0]:y+rows[-1]+1, x+cols[0]:x+cols[-1]+1]
            readings.append(self._read_sheet(sheet))
        return tuple(readings)

    def observe(self, rgb, K, camera_from_box, face, side_m=.125, depth_m=None):
        """Project one tracked side into RGB. Optional registered depth is optical Z in metres.

        The caller verifies the exposure time and tracking identity. The constant
        local geometry ID conveys no product, trial or registration information.
        """
        if face not in ("-x", "-y", "+x", "+y"):
            raise ValueError("Expected a lateral box face")
        if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8 or not rgb.size:
            raise ValueError("Expected an RGB8 exposure")
        K = np.asarray(K, float)
        if (K.shape != (3, 3) or not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0
                or not np.allclose(K[2], (0, 0, 1))):
            raise ValueError("Invalid camera intrinsics")
        box = BoxObservation(0., "side", "optical", True, "tracked", (side_m,) * 3, camera_from_box)
        surface, quad, issue = _face_pixels(box, face, K, rgb.shape[1], rgb.shape[0])
        if issue:
            return False, (None,), None, quad
        rectified = _rectify(rgb, quad, surface.size_m)
        width = np.linalg.norm(quad - np.roll(quad, 1, axis=0), axis=1).max()
        if cv2.contourArea(quad.astype(np.float32)) / width < 50:
            return False, (None,), rectified, quad
        if depth_m is not None:
            z = np.asarray(depth_m).squeeze()
            if z.shape != rgb.shape[:2]:
                raise ValueError("Expected optical depth registered to RGB")
            depth_mm = np.rint(np.where((z > 0) & (z < 65.535), z, 0) * 1000).astype(np.uint16)
            coverage = measure_face_visibility(box, 0, "optical", K, depth_mm)
            if coverage[face] != 1.0:
                return False, (None,), rectified, quad
        return True, self.read(rectified), rectified, quad
