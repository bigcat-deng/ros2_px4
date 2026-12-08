"""OpenCV QR decode helpers for venue_25 ground stickers."""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np

TARGET_RE = re.compile(r"^target_0[1-6]$")


@dataclass(frozen=True)
class DecodeHit:
    payload: str
    confidence: float
    # Quad corners in image pixels (TL, TR, BR, BL) when available.
    corners_px: Optional[Tuple[Tuple[float, float], ...]] = None


def is_valid_target(payload: str) -> bool:
    return bool(TARGET_RE.match(payload.strip()))


def decode_bgr(image_bgr: np.ndarray) -> Optional[DecodeHit]:
    """Decode one BGR frame; return first valid target_* hit or None."""
    if image_bgr is None or image_bgr.size == 0:
        return None

    detector = cv2.QRCodeDetector()
    # Multi when available (OpenCV 4.x+); fall back to single.
    payloads: Sequence[str] = ()
    points = None
    if hasattr(detector, "detectAndDecodeMulti"):
        ok, infos, points, _ = detector.detectAndDecodeMulti(image_bgr)
        if ok and infos:
            payloads = [str(p) for p in infos if p]
    if not payloads:
        data, points, _ = detector.detectAndDecode(image_bgr)
        if data:
            payloads = [str(data)]

    for idx, raw in enumerate(payloads):
        payload = raw.strip()
        if not is_valid_target(payload):
            continue
        corners = None
        if points is not None and len(points) > idx:
            pts = np.asarray(points[idx], dtype=float).reshape(-1, 2)
            if pts.shape[0] >= 4:
                corners = tuple((float(x), float(y)) for x, y in pts[:4])
        # Detector has no score; treat a valid plaintext hit as high confidence.
        return DecodeHit(payload=payload, confidence=0.95, corners_px=corners)
    return None


def decode_path(path: str) -> Optional[DecodeHit]:
    img = cv2.imread(path, cv2.IMREAD_COLOR)
    return decode_bgr(img)
