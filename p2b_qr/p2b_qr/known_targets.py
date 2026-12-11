"""Load venue_25 prior (x, y) for decoded target_id."""

from __future__ import annotations

import re
from pathlib import Path
from typing import Dict, Optional, Tuple

DEFAULT_TARGETS: Dict[str, Dict[str, float]] = {
    "target_01": {"x": 6.3043, "y": 6.0500, "z": 0.015},
    "target_02": {"x": -2.8642, "y": 5.3995, "z": 0.015},
    "target_03": {"x": 4.3331, "y": 0.6206, "z": 0.015},
    "target_04": {"x": -7.5420, "y": -1.8900, "z": 0.015},
    "target_05": {"x": 7.1937, "y": -4.6209, "z": 0.015},
    "target_06": {"x": -2.9058, "y": -6.6310, "z": 0.015},
}

_TARGET_LINE = re.compile(
    r"^\s*(target_0[1-6])\s*:\s*\{?\s*x:\s*([-\d.]+)\s*,\s*y:\s*([-\d.]+)"
    r"(?:\s*,\s*z:\s*([-\d.]+))?\s*\}?\s*$"
)


def _parse_simple_yaml(text: str) -> Tuple[str, Dict[str, Dict[str, float]]]:
    """Minimal parser for known_targets.yaml (no PyYAML required)."""
    frame_id = "map"
    targets: Dict[str, Dict[str, float]] = {}
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        if line.strip().startswith("frame_id:"):
            frame_id = line.split(":", 1)[1].strip().strip("'\"") or "map"
            continue
        m = _TARGET_LINE.match(line)
        if m:
            tid, xs, ys, zs = m.group(1), m.group(2), m.group(3), m.group(4)
            targets[tid] = {
                "x": float(xs),
                "y": float(ys),
                "z": float(zs) if zs is not None else 0.0,
            }
    return frame_id, targets


def load_known_targets(
    path: Optional[str] = None,
) -> Tuple[str, Dict[str, Dict[str, float]]]:
    if not path:
        return "map", dict(DEFAULT_TARGETS)
    p = Path(path)
    if not p.is_file():
        return "map", dict(DEFAULT_TARGETS)
    try:
        import yaml  # type: ignore

        data = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
        frame_id = str(data.get("frame_id") or "map")
        raw_targets = data.get("targets") or {}
        out: Dict[str, Dict[str, float]] = {}
        for tid, pose in raw_targets.items():
            out[str(tid)] = {
                "x": float(pose["x"]),
                "y": float(pose["y"]),
                "z": float(pose.get("z", 0.0)),
            }
        if out:
            return frame_id, out
    except Exception:
        pass
    frame_id, parsed = _parse_simple_yaml(p.read_text(encoding="utf-8"))
    return frame_id, parsed or dict(DEFAULT_TARGETS)


def prior_xy(
    target_id: str, table: Dict[str, Dict[str, float]]
) -> Optional[Tuple[float, float]]:
    pose = table.get(target_id)
    if not pose:
        return None
    return float(pose["x"]), float(pose["y"])
