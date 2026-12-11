"""OpenCV QR detect + decode helpers for venue_25 ground stickers.

Step A can emit geometry without a valid target_* payload.
Step B requires plaintext target_01…target_06.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

TARGET_RE = re.compile(r"^target_0[1-6]$")


@dataclass(frozen=True)
class QrObservation:
    """One QR-like quad in the image; payload may be empty if undecoded."""

    corners_px: Tuple[Tuple[float, float], ...]
    payload: str = ""
    confidence: float = 0.6

    @property
    def center_px(self) -> Tuple[float, float]:
        xs = [p[0] for p in self.corners_px]
        ys = [p[1] for p in self.corners_px]
        return (sum(xs) / len(xs), sum(ys) / len(ys))

    @property
    def has_valid_target(self) -> bool:
        return is_valid_target(self.payload)


# Back-compat alias used by older smoke helpers.
DecodeHit = QrObservation


def is_valid_target(payload: str) -> bool:
    return bool(TARGET_RE.match((payload or "").strip()))


def _corners_from_points(points, idx: int = 0) -> Optional[Tuple[Tuple[float, float], ...]]:
    if points is None:
        return None
    arr = np.asarray(points, dtype=float)
    if arr.ndim == 3:
        # (N, 4, 2)
        if idx >= arr.shape[0]:
            return None
        pts = arr[idx].reshape(-1, 2)
    elif arr.ndim == 2:
        pts = arr.reshape(-1, 2)
    else:
        return None
    if pts.shape[0] < 4:
        return None
    return tuple((float(x), float(y)) for x, y in pts[:4])


def detect_bgr(image_bgr: np.ndarray) -> List[QrObservation]:
    """Step A: find QR quads; include payload when OpenCV also decodes it."""
    if image_bgr is None or image_bgr.size == 0:
        return []

    detector = cv2.QRCodeDetector()
    out: List[QrObservation] = []

    # Prefer multi detect+decode when available.
    if hasattr(detector, "detectAndDecodeMulti"):
        ok, infos, points, _ = detector.detectAndDecodeMulti(image_bgr)
        if ok and points is not None:
            infos = list(infos) if infos is not None else []
            n = int(np.asarray(points).shape[0])
            for i in range(n):
                corners = _corners_from_points(points, i)
                if corners is None:
                    continue
                raw = ""
                if i < len(infos) and infos[i]:
                    raw = str(infos[i]).strip()
                conf = 0.95 if is_valid_target(raw) else (0.75 if raw else 0.6)
                out.append(QrObservation(corners_px=corners, payload=raw, confidence=conf))
            if out:
                return out

    # Single detectAndDecode.
    data, points, _ = detector.detectAndDecode(image_bgr)
    corners = _corners_from_points(points, 0)
    if corners is not None:
        raw = str(data).strip() if data else ""
        conf = 0.95 if is_valid_target(raw) else (0.75 if raw else 0.6)
        return [QrObservation(corners_px=corners, payload=raw, confidence=conf)]

    # Detect-only fallback (geometry, no payload).
    if hasattr(detector, "detect"):
        ok, points = detector.detect(image_bgr)
        if ok:
            # points may be (1,4,2) or (N,4,2)
            arr = np.asarray(points, dtype=float)
            if arr.ndim == 2:
                arr = arr.reshape(1, -1, 2)
            for i in range(arr.shape[0]):
                corners = _corners_from_points(arr, i)
                if corners is not None:
                    out.append(
                        QrObservation(corners_px=corners, payload="", confidence=0.55)
                    )
    return out


def decode_bgr(image_bgr: np.ndarray) -> Optional[QrObservation]:
    """Step B helper: first observation with valid target_* plaintext."""
    for obs in detect_bgr(image_bgr):
        if obs.has_valid_target:
            return QrObservation(
                corners_px=obs.corners_px,
                payload=obs.payload.strip(),
                confidence=max(obs.confidence, 0.95),
            )
    return None


def decode_path(path: str) -> Optional[QrObservation]:
    img = cv2.imread(path, cv2.IMREAD_COLOR)
    return decode_bgr(img)


def detect_path(path: str) -> List[QrObservation]:
    img = cv2.imread(path, cv2.IMREAD_COLOR)
    return detect_bgr(img)


def quad_iou(
    a: Sequence[Tuple[float, float]], b: Sequence[Tuple[float, float]]
) -> float:
    """Axis-aligned IoU of two quads (for detection_id tracking)."""
    ax = [p[0] for p in a]
    ay = [p[1] for p in a]
    bx = [p[0] for p in b]
    by = [p[1] for p in b]
    ax0, ax1 = min(ax), max(ax)
    ay0, ay1 = min(ay), max(ay)
    bx0, bx1 = min(bx), max(bx)
    by0, by1 = min(by), max(by)
    ix0, iy0 = max(ax0, bx0), max(ay0, by0)
    ix1, iy1 = min(ax1, bx1), min(ay1, by1)
    iw, ih = max(0.0, ix1 - ix0), max(0.0, iy1 - iy0)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(0.0, ax1 - ax0) * max(0.0, ay1 - ay0)
    area_b = max(0.0, bx1 - bx0) * max(0.0, by1 - by0)
    union = area_a + area_b - inter
    return float(inter / union) if union > 0 else 0.0
