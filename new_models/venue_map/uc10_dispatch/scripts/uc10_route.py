#!/usr/bin/env python3
"""Temporary lawnmower cruise route for the P1 parallel-start slice.

Locked numbers come from the system baseline (P1 temporary layout). This is
not a full UC-09 planner, is not field.yaml, and does not randomize.

Hover layout (implementation choice):
  - 5 coverage rows on ROWS_Y
  - odd-indexed rows (0,2,4): 3 hover points on COLS_X_3
  - even-indexed rows (1,3): 2 hover points on COLS_X_2 (midpoints of the 3)
  - serpentine: even rows west→east, odd rows east→west
  - total coverage hover points: 13 (wp_id 1–13); land is wp_id 14

Implementation choices (unratified, do not treat as already decided):
  - takeoff and land z also 5.0 m (locked text only names hover z = 5 m)
  - first coverage row is the southernmost y = -14.0
  - optional yaw is the heading toward the next waypoint
  - no speed field
"""

from __future__ import annotations

import math
from typing import Any, Optional

from uc10_common import ros_stamp

# Locked temporary layout (do not change these numbers).
PAD1_XY = (-0.1668, 15.9527)
COVER_X = (-12.5, 12.5)
COVER_Y = (-14.0, 11.0)
ROWS_Y = (-14.0, -7.75, -1.5, 4.75, 11.0)
# 3-point rows (aligned). Midpoints of adjacent pairs form the 2-point rows.
COLS_X_3 = (-12.5, 0.0, 12.5)
COLS_X_2 = (-6.25, 6.25)
HOVER_Z = 5.0
POINT_SPACING_M = 6.25
CANVAS_ORIGIN = (-16.0, -16.0)
CANVAS_SIZE_M = 32.0

# Coverage hover count: 3+2+3+2+3
COVERAGE_COUNT = 13

# Implementation choice, unratified: takeoff/land share hover altitude.
TAKEOFF_LAND_Z = 5.0


def _waypoint(x: float, y: float, z: float, *, scan: bool, wp_id: int, yaw: Optional[float] = None) -> dict[str, Any]:
    wp: dict[str, Any] = {
        "x": float(x),
        "y": float(y),
        "z": float(z),
        "scan": bool(scan),
        "wp_id": int(wp_id),
    }
    if yaw is not None:
        wp["yaw"] = float(yaw)
    return wp


def _fill_yaw(waypoints: list[dict[str, Any]]) -> None:
    for i, wp in enumerate(waypoints):
        if i + 1 < len(waypoints):
            nxt = waypoints[i + 1]
            wp["yaw"] = math.atan2(nxt["y"] - wp["y"], nxt["x"] - wp["x"])
        elif i > 0:
            wp["yaw"] = float(waypoints[i - 1].get("yaw") or 0.0)
        else:
            wp["yaw"] = 0.0


def build_temp_lawnmower_route(
    route_id: str,
    mission_id: str = "",
    frame_id: str = "map",
    now: Optional[float] = None,
) -> dict[str, Any]:
    """Return a route dict aligned with the UC-09 field set (implementation choice)."""
    waypoints: list[dict[str, Any]] = []
    waypoints.append(
        _waypoint(PAD1_XY[0], PAD1_XY[1], TAKEOFF_LAND_Z, scan=False, wp_id=0)
    )
    wp_id = 1
    for row_i, y in enumerate(ROWS_Y):
        # 3-2-3-2-3: even rows use 3 cols; odd rows use midpoint 2 cols.
        if row_i % 2 == 0:
            xs = list(COLS_X_3)
        else:
            xs = list(COLS_X_2)
        if row_i % 2 == 1:
            xs = list(reversed(xs))
        for x in xs:
            waypoints.append(_waypoint(x, y, HOVER_Z, scan=True, wp_id=wp_id))
            wp_id += 1
    land_id = wp_id
    waypoints.append(
        _waypoint(PAD1_XY[0], PAD1_XY[1], TAKEOFF_LAND_Z, scan=False, wp_id=land_id)
    )
    _fill_yaw(waypoints)
    return {
        "route_id": str(route_id),
        "frame_id": str(frame_id),
        "mission_id": str(mission_id),
        "stamp": ros_stamp(now),
        "source": "C",
        "waypoints": waypoints,
        "coverage_count": COVERAGE_COUNT,
        "notes": {
            "implementation_choices_unratified": True,
            "temporary_layout": True,
            "not_uc09_full": True,
            "not_randomized": True,
            "hover_pattern": "3-2-3-2-3",
        },
    }


def route_in_canvas(route: dict[str, Any]) -> bool:
    ox, oy = CANVAS_ORIGIN
    size = CANVAS_SIZE_M
    for wp in route.get("waypoints") or []:
        if not (ox <= float(wp["x"]) <= ox + size and oy <= float(wp["y"]) <= oy + size):
            return False
    return True
