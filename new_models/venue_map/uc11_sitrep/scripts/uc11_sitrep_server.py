#!/usr/bin/env python3
"""UC-11 phase-1 read-only ground-station sitrep.

HTTP + WebSocket front end. This process creates zero ROS Publishers.
It never sends /ugv/cmd_vel or any flight/vehicle command, never
subscribes to bare /map, and never loads exported static maps as the
default first frame. P1: it may subscribe to a temporary cruise route
(default /uc09/route, implementation choice) and draw it; it still
creates zero publishers and does not handle POST /api/start,
/api/takeoff or /api/abort (those return 405).
"""

from __future__ import annotations

import argparse
import base64
import io
import json
import math
import os
import re
import socket
import subprocess
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Optional

ROOT_DIR = Path(__file__).resolve().parent.parent
WEB_DIR = ROOT_DIR / "web"
DEFAULT_CONFIG = ROOT_DIR / "config" / "uc11_sitrep.yaml"

sys.path.insert(0, str(Path(__file__).resolve().parent))
from wsutil import (  # noqa: E402
    OP_CLOSE,
    OP_PING,
    OP_PONG,
    OP_TEXT,
    ClientHub,
    accept_key,
    encode_frame,
    recv_frame,
)

# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------

DEFAULTS = {
    "http_host": "0.0.0.0",
    "http_port": 8091,
    "freshness_s": 2.0,
    "broadcast_hz": 10.0,
    "view_origin": [-16.0, -16.0],
    "view_size": 32.0,
    "map_frame": "map",
    "map_topic": "/uc08/wp_scan",
    "fallback_map_topic": "/lidar_down/occupancy_grid",
    "fused_map_topic": "/uc08/map",
    "prefer_fused_map": True,
    "prefer_wp_scan": True,
    "ugv_fused_map_topic": "/ugv/map_fused",
    "prefer_ugv_fused_map": True,
    "follow_path_topic": "/uc02/follow_path",
    "map_events_topic": "/ugv/map_events",
    "ugv_odom_topic": "/ugv/odom",
    "ugv_base_frame": "ugv/base_link",
    "ugv_odom_frame": "ugv/odom",
    "ugv_accepted_frames": ["map", "ugv/odom", "odom", "default"],
    "uav_base_frame": "base_link",
    "uav_odom_frame": "odom",
    "uav_model_name": "x500_depth_lidar_down_0",
    "gz_pose_topic": "/world/venue_25/pose/info",
    "uav_local_origin_map": [-0.1668, 15.9527, 0.20],
    "uav_odom_topic": "/fmu/out/vehicle_odometry",
    "ugv_trail_min_dist_m": 0.05,
    "ugv_trail_max_points": 8000,
    # Stuck detect (display-only): 0.5 Hz while /uc02/state is following.
    "uc02_state_topic": "/uc02/state",
    "ugv_stuck_hz": 0.5,
    "ugv_stuck_min_dist_m": 0.05,
    "ugv_stuck_follow_statuses": ["following"],
    "route_topic": "/uc09/route",
    "ref_path_topic": "/uc09/ref_path",
    "map_frozen_topic": "/uc08/map_frozen",
    "prefer_frozen_label": True,
    "qr_detection_topic": "/uc07/detection",
    "qr_confirmed_topic": "/uc07/confirmed_target",
    "qr_freshness_s": 8.0,
    "qr_max_markers": 32,
    "qr_known_targets_file": str(
        Path.home() / "venue_map" / "p2b_qr" / "config" / "known_targets.yaml"
    ),
    "qr_confirmed_cache": str(
        Path.home() / "venue_map" / "uc11_sitrep" / "verify" / "qr_confirmed.json"
    ),
}

# Known-wrong for venue_25: ros2_bridge launches identity map→odom, but
# PX4 local ENU is zeroed at pad 1. Do not draw that TF as map pose.
IDENTITY_TRANSLATION_M = 0.5
IDENTITY_ROT_W_MIN = 0.999

OCC_UNKNOWN = -1
# OccupancyGrid convention: -1 unknown, 0 free, 100 occupied (and 1-99 probs)
OCC_FREE_MAX = 0
OCC_OCC_MIN = 65


def load_yaml_config(path: Path) -> dict[str, Any]:
    cfg = dict(DEFAULTS)
    if not path.is_file():
        return cfg
    try:
        import yaml  # type: ignore

        with path.open("r", encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
        if isinstance(raw, dict):
            cfg.update(raw)
        return cfg
    except Exception:
        # Minimal YAML subset so we do not require PyYAML.
        with path.open("r", encoding="utf-8") as f:
            lines = f.readlines()
        i = 0
        current_list: Optional[str] = None
        while i < len(lines):
            line = lines[i]
            if not line.strip() or line.lstrip().startswith("#"):
                i += 1
                continue
            if re.match(r"^[\-\s]", line) and current_list and line.lstrip().startswith("- "):
                cfg.setdefault(current_list, [])
                if not isinstance(cfg[current_list], list):
                    cfg[current_list] = []
                cfg[current_list].append(_parse_scalar(line.lstrip()[2:].strip()))
                i += 1
                continue
            current_list = None
            if ":" not in line:
                i += 1
                continue
            key, rest = line.split(":", 1)
            key = key.strip()
            rest = rest.strip()
            if rest == "":
                # Maybe a list follows.
                current_list = key
                cfg[key] = []
                i += 1
                continue
            cfg[key] = _parse_scalar(rest)
            i += 1
        return cfg


def _parse_scalar(text: str):
    if text.startswith("#"):
        return None
    if " #" in text:
        text = text[: text.index(" #")].strip()
    if text.startswith("[") and text.endswith("]"):
        inner = text[1:-1].strip()
        if not inner:
            return []
        return [_parse_scalar(p.strip()) for p in inner.split(",")]
    if text.lower() in ("true", "false"):
        return text.lower() == "true"
    try:
        if "." in text or "e" in text.lower():
            return float(text)
        return int(text)
    except ValueError:
        return text.strip().strip("'\"")


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_almost_identity(x: float, y: float, z: float, w: float) -> bool:
    return abs(x) < 0.01 and abs(y) < 0.01 and abs(z) < 0.01 and w >= IDENTITY_ROT_W_MIN


def px4_ned_to_enu(position, q):
    """Same NED/FRD → ENU/FLU mapping as odom_to_tf (do not change that node)."""
    if len(position) < 3 or len(q) < 4:
        return None
    x = float(position[1])
    y = float(position[0])
    z = float(-position[2])
    qx = float(q[2])
    qy = float(q[1])
    qz = float(-q[3])
    qw = float(q[0])
    return x, y, z, qx, qy, qz, qw


def stamp_is_valid(stamp) -> bool:
    try:
        return not (int(stamp.sec) == 0 and int(stamp.nanosec) == 0)
    except Exception:
        return False


# ---------------------------------------------------------------------------
# Layer state
# ---------------------------------------------------------------------------

STATES = ("OFF", "SUBSCRIBING", "LIVE", "DEGRADED", "ARCHIVED")


class Layer:
    def __init__(self, name: str, topic: str):
        self.name = name
        self.topic = topic
        self.state = "SUBSCRIBING"
        self.label = ""
        self.warning = ""
        self.last_valid_mono = None  # type: Optional[float]
        self.last_valid_wall = None  # type: Optional[float]
        self.dropped = 0
        self.disconnect_wall = None  # type: Optional[float]
        self.qos_mismatch = False
        self.publisher_count = 0
        self.pose = None  # type: Optional[dict]
        self.source = ""
        self.grid_meta = None  # type: Optional[dict]
        self.grid_png_b64 = None  # type: Optional[str]
        self.grid_rev = 0
        self.lock = threading.Lock()

    def reset_for_start(self):
        self.state = "SUBSCRIBING"

    def note_invalid(self, reason: str):
        self.dropped += 1
        self.warning = reason

    def note_valid(self, now_mono: float, source: str, pose=None):
        self.last_valid_mono = now_mono
        self.last_valid_wall = time.time()
        self.source = source
        self.disconnect_wall = None
        if pose is not None:
            self.pose = pose
        if self.state != "ARCHIVED":
            self.state = "LIVE"
            self.warning = ""

    def tick(self, now_mono: float, freshness_s: float, map_waiting: bool = False):
        """Update lifecycle. map_waiting is unused for platforms; map layer
        stays SUBSCRIBING with 「尚无地图」 until the first valid grid.
        Never pushes other layers into DEGRADED.
        """
        if self.state == "ARCHIVED":
            return
        if self.last_valid_mono is None:
            self.state = "SUBSCRIBING"
            return
        age = now_mono - self.last_valid_mono
        if age > freshness_s:
            self.state = "DEGRADED"
        else:
            self.state = "LIVE"

    def age_s(self, now_mono: float) -> Optional[float]:
        if self.last_valid_mono is None:
            return None
        return max(0.0, now_mono - self.last_valid_mono)

    def public(self, now_mono: float, freshness_s: float) -> dict[str, Any]:
        age = self.age_s(now_mono)
        label = self._label(age)
        out = {
            "name": self.name,
            "topic": self.topic,
            "state": self.state,
            "label": label,
            "warning": self.warning,
            "age_s": None if age is None else round(age, 3),
            "dropped": self.dropped,
            "disconnect_wall": self.disconnect_wall,
            "qos_mismatch": self.qos_mismatch,
            "publisher_count": self.publisher_count,
            "source": self.source,
            "pose": self.pose,
            "grid_rev": self.grid_rev,
        }
        return out

    def _label(self, age: Optional[float]) -> str:
        if self.state == "ARCHIVED":
            return "已归档（预留）"
        if self.state == "DEGRADED":
            delay = "未知时延" if age is None else f"{age:.1f} s"
            return f"最后已知值 + 时延 {delay}"
        if self.state == "LIVE":
            if self.name == "map" and "车载融合" in (self.source or ""):
                return "车载融合补全图（最新）"
            if self.name == "map" and "冻结" in (self.source or ""):
                return "冻结图 v0（最新）"
            if self.name == "map" and "融合" in (self.source or ""):
                return "融合图（最新）"
            if self.name == "map" and "航点" in (self.source or ""):
                return "航点扫描（最新）"
            return "实时"
        # SUBSCRIBING
        if self.name == "map":
            return "尚无地图"
        if self.publisher_count == 0 or self.qos_mismatch:
            when = ""
            if self.disconnect_wall:
                when = time.strftime("（断流 %H:%M:%S）", time.localtime(self.disconnect_wall))
            if self.qos_mismatch:
                return "无数据（QoS 不匹配）" + when
            return "无数据" + when
        return f"连接中（{self.topic}）"


# ---------------------------------------------------------------------------
# Occupancy raster
# ---------------------------------------------------------------------------

def render_occupancy_png(width: int, height: int, data) -> bytes:
    """Row 0 of OccupancyGrid is the south / origin row. Flip for PNG (row 0 = top)."""
    from PIL import Image

    # Colors: occupied near-black (walls), free light, unknown mid-slate.
    # Avoid dark (90) streak wash AND washed (176) blank-field look; walls
    # stay high-contrast black.
    occ = (18, 18, 20, 255)
    free = (214, 216, 204, 255)
    unknown = (148, 152, 160, 255)
    img = Image.new("RGBA", (width, height))
    px = img.load()
    n = width * height
    if len(data) < n:
        # Pad as unknown
        values = list(data) + [OCC_UNKNOWN] * (n - len(data))
    else:
        values = list(data)
    # Display-only 4-connected dilate of occupied so thin wall strokes stay
    # readable on the sitrep canvas (does not change /uc08/map).
    occ_idx = [i for i, v in enumerate(values) if int(v) >= OCC_OCC_MIN]
    for i in occ_idx:
        r, c = divmod(i, width)
        for dr, dc in ((0, 0), (-1, 0), (1, 0), (0, -1), (0, 1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < height and 0 <= cc < width:
                j = rr * width + cc
                if int(values[j]) < OCC_OCC_MIN:
                    values[j] = 100
    for row in range(height):
        src_row = row  # we'll write flipped
        dst_row = height - 1 - src_row
        base = src_row * width
        for col in range(width):
            v = int(values[base + col])
            if v < 0:
                color = unknown
            elif v <= OCC_FREE_MAX:
                color = free
            elif v >= OCC_OCC_MIN:
                color = occ
            else:
                # intermediate probability: lerp free→occ
                t = (v - OCC_FREE_MAX) / float(OCC_OCC_MIN - OCC_FREE_MAX)
                color = (
                    int(free[0] + (occ[0] - free[0]) * t),
                    int(free[1] + (occ[1] - free[1]) * t),
                    int(free[2] + (occ[2] - free[2]) * t),
                    255,
                )
            px[col, dst_row] = color
    buf = io.BytesIO()
    img.save(buf, format="PNG", optimize=True)
    return buf.getvalue()


# ---------------------------------------------------------------------------
# Gazebo pose (read-only gz topic poll). Already in map / world ENU.
# ---------------------------------------------------------------------------

class GzPoseReader:
    def __init__(self, topic: str, model_name: str):
        self.topic = topic
        self.model_name = model_name
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.pose = None  # type: Optional[dict]
        self.err = ""
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._run, name="gz-pose", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()

    def latest(self, max_age_s: float):
        with self._lock:
            if not self.pose:
                return None, self.err
            if time.time() - self.pose["recv_wall"] > max_age_s:
                return None, self.err or "gz pose stale"
            return dict(self.pose), self.err

    def _run(self):
        cmd = ["gz", "topic", "-e", "-t", self.topic, "-n", "1"]
        while not self._stop.is_set():
            try:
                proc = subprocess.run(
                    cmd, capture_output=True, text=True, timeout=2.0
                )
            except FileNotFoundError:
                self.err = "gz 命令不可用"
                self._stop.wait(1.0)
                continue
            except subprocess.TimeoutExpired:
                self.err = "Gazebo 位姿暂不可用（世界可能未在跑）"
                self._stop.wait(1.0)
                continue
            except Exception:
                self.err = "Gazebo 位姿读取失败"
                self._stop.wait(1.0)
                continue
            if proc.returncode == 0 and proc.stdout:
                parsed = self._extract(proc.stdout, self.model_name)
                if parsed:
                    pos, ori = parsed
                    yaw = yaw_from_quat(ori.get("x", 0), ori.get("y", 0), ori.get("z", 0), ori.get("w", 1))
                    with self._lock:
                        self.pose = {
                            "x": float(pos["x"]),
                            "y": float(pos["y"]),
                            "z": float(pos["z"]),
                            "qx": float(ori.get("x", 0)),
                            "qy": float(ori.get("y", 0)),
                            "qz": float(ori.get("z", 0)),
                            "qw": float(ori.get("w", 1)),
                            "yaw": yaw,
                            "frame_id": "map",
                            "recv_wall": time.time(),
                        }
                        self.err = ""
                else:
                    self.err = f"gz 消息中没有模型 {self.model_name}"
            else:
                self.err = "Gazebo 位姿暂不可用（世界可能未在跑）"
                self._stop.wait(1.0)
                continue
            self._stop.wait(0.15)

    @staticmethod
    def _extract(text: str, name: str):
        key = f'name: "{name}"'
        j = text.rfind(key)
        if j < 0:
            return None
        start = text.rfind("pose {", 0, j)
        if start < 0:
            start = j
        depth = 0
        begun = False
        end = len(text)
        for k in range(start, len(text)):
            if text[k] == "{":
                depth += 1
                begun = True
            elif text[k] == "}":
                depth -= 1
                if begun and depth == 0:
                    end = k + 1
                    break
        block = text[start:end]
        pos = GzPoseReader._vec(block, "position")
        ori = GzPoseReader._vec(block, "orientation")
        if pos is None or ori is None:
            return None
        return pos, ori

    @staticmethod
    def _vec(block: str, tag: str):
        m = re.search(tag + r"\s*\{([^}]*)\}", block)
        if not m:
            return None
        vals = {"x": 0.0, "y": 0.0, "z": 0.0}
        if tag == "orientation":
            vals["w"] = 1.0
        for k, v in re.findall(r"([xyzw]):\s*([eE0-9.+-]+)", m.group(1)):
            vals[k] = float(v)
        return vals


# ---------------------------------------------------------------------------
# ROS node (subscribe only)
# ---------------------------------------------------------------------------

class SitrepNode:
    def __init__(self, cfg: dict[str, Any]):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from nav_msgs.msg import OccupancyGrid, Odometry
        from tf2_ros import Buffer, TransformListener

        self.cfg = cfg
        self._rclpy = rclpy
        self.freshness_s = float(cfg["freshness_s"])
        self.map_frame = str(cfg["map_frame"])
        self.map_topic = str(cfg["map_topic"])
        self.fallback_map_topic = str(
            cfg.get("fallback_map_topic") or ""
        ).strip()
        self.fused_map_topic = str(cfg.get("fused_map_topic") or "/uc08/map")
        self.prefer_fused_map = bool(cfg.get("prefer_fused_map", True))
        self.prefer_wp_scan = bool(cfg.get("prefer_wp_scan", True))
        self.ugv_fused_map_topic = str(
            cfg.get("ugv_fused_map_topic") or "/ugv/map_fused"
        ).strip()
        self.prefer_ugv_fused_map = bool(cfg.get("prefer_ugv_fused_map", True))
        self.follow_path_topic = str(
            cfg.get("follow_path_topic") or "/uc02/follow_path"
        ).strip()
        self.map_events_topic = str(
            cfg.get("map_events_topic") or "/ugv/map_events"
        ).strip()
        self._map_mode = "live"  # live | wp_scan | fused | ugv_fused
        self.ugv_odom_topic = str(cfg["ugv_odom_topic"])
        self.ugv_base_frame = str(cfg["ugv_base_frame"])
        self.ugv_odom_frame = str(cfg["ugv_odom_frame"])
        self.ugv_accepted = set(cfg.get("ugv_accepted_frames") or ["map", "ugv/odom"])
        self.uav_base_frame = str(cfg["uav_base_frame"])
        self.uav_odom_frame = str(cfg["uav_odom_frame"])
        self.uav_odom_topic = str(cfg["uav_odom_topic"])
        self.uav_origin = [float(v) for v in cfg["uav_local_origin_map"]]
        self._px4_local = None
        self._px4_lock = threading.Lock()
        self.identity_map_odom_warned = False
        self.created_publishers = 0
        self.started_wall = time.time()
        self.archived = False  # reserved; no /uc10/close yet

        self.layers = {
            "map": Layer("map", self.map_topic),
            "uav": Layer("uav", f"TF {self.map_frame}→{self.uav_base_frame} / gz pose"),
            "ugv": Layer("ugv", self.ugv_odom_topic),
        }
        self._trail_lock = threading.Lock()
        self._ugv_trail: list[list[float]] = []
        self._trail_rev = 0
        self._trail_cleared = 0
        self._trail_min_dist = float(cfg.get("ugv_trail_min_dist_m", 0.05))
        self._trail_max = int(cfg.get("ugv_trail_max_points", 8000))

        self.node = Node("uc11_sitrep")
        # Defence-in-depth: refuse to create publishers.
        _orig = self.node.create_publisher

        def _blocked_create_publisher(*args, **kwargs):
            raise RuntimeError(
                "uc11_sitrep is subscribe-only; create_publisher is forbidden"
            )

        self.node.create_publisher = _blocked_create_publisher  # type: ignore
        self._orig_create_publisher = _orig

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)

        grid_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        ugv_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        px4_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        # Cruise: prefer hover-style /uc08/wp_scan; optional fallback live grid.
        self.node.create_subscription(
            OccupancyGrid, self.map_topic, self._on_wp_scan_grid, grid_qos
        )
        if (
            self.fallback_map_topic
            and self.fallback_map_topic != self.map_topic
            and self.fallback_map_topic != self.fused_map_topic
        ):
            self.node.create_subscription(
                OccupancyGrid,
                self.fallback_map_topic,
                self._on_fallback_grid,
                grid_qos,
            )
        if self.fused_map_topic and self.fused_map_topic != self.map_topic:
            self.node.create_subscription(
                OccupancyGrid, self.fused_map_topic, self._on_fused_grid, grid_qos
            )
        if (
            self.ugv_fused_map_topic
            and self.ugv_fused_map_topic != self.map_topic
            and self.ugv_fused_map_topic != self.fused_map_topic
        ):
            self.node.create_subscription(
                OccupancyGrid,
                self.ugv_fused_map_topic,
                self._on_ugv_fused_grid,
                grid_qos,
            )
        self.node.create_subscription(
            Odometry, self.ugv_odom_topic, self._on_ugv_odom, ugv_qos
        )

        self.px4_available = False
        try:
            from px4_msgs.msg import VehicleOdometry  # type: ignore

            self.node.create_subscription(
                VehicleOdometry, self.uav_odom_topic, self._on_px4, px4_qos
            )
            self.px4_available = True
            self.node.get_logger().info(
                f"optional PX4 odom subscription: {self.uav_odom_topic} "
                "(will not be drawn as map coordinates)"
            )
        except Exception as e:
            self.node.get_logger().info(
                f"px4_msgs not available ({e}); UAV pose will use TF and/or Gazebo pose only"
            )

        self.gz = GzPoseReader(str(cfg["gz_pose_topic"]), str(cfg["uav_model_name"]))
        self.gz.start()

        self.route_topic = str(cfg.get("route_topic") or "/uc09/route")
        self.ref_path_topic = str(cfg.get("ref_path_topic") or "/uc09/ref_path")
        self.map_frozen_topic = str(cfg.get("map_frozen_topic") or "/uc08/map_frozen")
        self.prefer_frozen_label = bool(cfg.get("prefer_frozen_label", True))
        self._route_lock = threading.Lock()
        self._route = None  # type: Optional[dict[str, Any]]
        self._route_rev = 0
        self._route_wall = None  # type: Optional[float]
        self._ref_path_lock = threading.Lock()
        self._ref_path = None  # type: Optional[dict[str, Any]]
        self._ref_path_rev = 0
        self._ref_path_wall = None  # type: Optional[float]
        self._map_frozen = False
        self._map_frozen_wall = None  # type: Optional[float]
        from std_msgs.msg import Bool as StdBool
        from std_msgs.msg import String as StdString

        route_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.node.create_subscription(
            StdString, self.route_topic, self._on_route, route_qos
        )
        self.node.create_subscription(
            StdString, self.ref_path_topic, self._on_ref_path, route_qos
        )
        self.node.create_subscription(
            StdBool, self.map_frozen_topic, self._on_map_frozen, route_qos
        )

        # Subscribe-only flight progress from C's /uc10/state (P2 current WP).
        self.state_topic = str(cfg.get("state_topic") or "/uc10/state")
        self._flight_lock = threading.Lock()
        self._flight = None  # type: Optional[dict[str, Any]]
        self._final_target = None  # type: Optional[dict[str, Any]]
        self._qr_sc_mission_id = ""  # last self-check mission that cleared estimates
        self._qr_p2_mission_id = ""  # last P2 mission that cleared estimates
        self._qr_p2_flying = False  # only accept /uc07 estimates while P2 flying
        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.node.create_subscription(
            StdString, self.state_topic, self._on_dispatch_state, state_qos
        )

        # P5: subscribe-only settled conclusions from A (/uc04/state). No adjudication.
        self.p5_state_topic = str(cfg.get("p5_state_topic") or "/uc04/state")
        settled = cfg.get("p5_settled_statuses") or ["ALIGNED", "delivered", "failed"]
        self._p5_settled = {str(s) for s in settled}
        self._p5_lock = threading.Lock()
        self._p5 = None  # type: Optional[dict[str, Any]]
        self.node.create_subscription(
            StdString, self.p5_state_topic, self._on_p5_state, state_qos
        )

        # UGV stuck detect (read-only): while uc02 is following, sample pose at
        # 0.5 Hz; if motion < threshold mark stuck for the monitoring card.
        self.uc02_state_topic = str(cfg.get("uc02_state_topic") or "/uc02/state")
        self._ugv_stuck_hz = float(cfg.get("ugv_stuck_hz") or 0.5)
        self._ugv_stuck_min_dist = float(cfg.get("ugv_stuck_min_dist_m") or 0.05)
        follow_statuses = cfg.get("ugv_stuck_follow_statuses") or ["following"]
        self._ugv_stuck_follow_statuses = {str(s).lower() for s in follow_statuses}
        self._ugv_stuck_lock = threading.Lock()
        self._uc02_follow_active = False
        self._uc02_status = ""
        self._ugv_stuck = False
        self._ugv_stuck_detail = ""
        self._ugv_stuck_last_pose: Optional[tuple[float, float]] = None
        self._ugv_stuck_last_check = 0.0
        self.node.create_subscription(
            StdString, self.uc02_state_topic, self._on_uc02_state, state_qos
        )

        # P4 exec path + fuse/replan events (subscribe-only).
        from nav_msgs.msg import Path as NavPath

        self._follow_path_lock = threading.Lock()
        self._follow_path = None  # type: Optional[dict[str, Any]]
        self._follow_path_rev = 0
        self._follow_path_wall = None  # type: Optional[float]
        self._events_lock = threading.Lock()
        self._map_events: list[dict[str, Any]] = []
        self._map_events_seq = 0
        if self.follow_path_topic:
            self.node.create_subscription(
                NavPath, self.follow_path_topic, self._on_follow_path, route_qos
            )
        if self.map_events_topic:
            self.node.create_subscription(
                StdString, self.map_events_topic, self._on_map_event, state_qos
            )

        # P2b QR: Step A detections + Step B confirmed. Display only.
        self.qr_detection_topic = str(
            cfg.get("qr_detection_topic") or "/uc07/detection"
        )
        self.qr_confirmed_topic = str(
            cfg.get("qr_confirmed_topic") or "/uc07/confirmed_target"
        )
        self.qr_freshness_s = float(cfg.get("qr_freshness_s") or 8.0)
        self.qr_max_markers = int(cfg.get("qr_max_markers") or 32)
        self._qr_lock = threading.Lock()
        self._qr_markers: dict[str, dict[str, Any]] = {}
        self._qr_known = self._load_qr_known_targets(
            str(cfg.get("qr_known_targets_file") or "")
        )
        self._qr_cache_path = Path(
            str(
                cfg.get("qr_confirmed_cache")
                or (
                    Path.home()
                    / "venue_map"
                    / "uc11_sitrep"
                    / "verify"
                    / "qr_confirmed.json"
                )
            )
        ).expanduser()
        # Do NOT restore projected/estimate markers at boot. Priors come from
        # known_targets (gold stars). Red estimate rings appear only after this
        # flight's /uc07 detections. Confirmed cache is kept on disk for optional
        # fused-map restore after map_frozen=true (see _on_map_frozen).
        self.node.create_subscription(
            StdString, self.qr_detection_topic, self._on_qr_detection, state_qos
        )
        self.node.create_subscription(
            StdString, self.qr_confirmed_topic, self._on_qr_confirmed, state_qos
        )

        self.node.create_timer(0.1, self._on_timer)
        self.node.get_logger().info(
            "uc11_sitrep started (subscribe-only). "
            f"wp_scan={self.map_topic} fallback={self.fallback_map_topic or '(off)'} "
            f"fused={self.fused_map_topic} ugv_fused={self.ugv_fused_map_topic} "
            f"follow_path={self.follow_path_topic} events={self.map_events_topic} "
            f"ugv={self.ugv_odom_topic} "
            f"route={self.route_topic} ref_path={self.ref_path_topic} "
            f"map_frozen={self.map_frozen_topic} state={self.state_topic} "
            f"p5={self.p5_state_topic} "
            f"uc02={self.uc02_state_topic} stuck_hz={self._ugv_stuck_hz} "
            f"qr_det={self.qr_detection_topic} qr_cfm={self.qr_confirmed_topic} "
            "publishers=0, no /map, no exported default grid"
        )

    def _on_route(self, msg) -> None:
        # Subscribe-only: latch the last temporary cruise route for the canvas.
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        waypoints = data.get("waypoints")
        if not isinstance(waypoints, list):
            return
        clean = []
        for wp in waypoints:
            if not isinstance(wp, dict):
                continue
            try:
                item = {
                    "x": float(wp["x"]),
                    "y": float(wp["y"]),
                    "z": float(wp.get("z", 0.0)),
                    "scan": bool(wp.get("scan", False)),
                    "wp_id": wp.get("wp_id"),
                }
                if "yaw" in wp:
                    item["yaw"] = float(wp["yaw"])
            except (TypeError, ValueError, KeyError):
                continue
            clean.append(item)
        if not clean:
            return
        with self._route_lock:
            self._route = {
                "route_id": str(data.get("route_id") or ""),
                "frame_id": str(data.get("frame_id") or "map"),
                "mission_id": str(data.get("mission_id") or ""),
                "topic": self.route_topic,
                "waypoints": clean,
            }
            self._route_rev += 1
            self._route_wall = time.time()

    def route_public(self) -> Optional[dict[str, Any]]:
        with self._route_lock:
            if not self._route:
                return None
            out = dict(self._route)
            out["rev"] = self._route_rev
            out["age_s"] = None if self._route_wall is None else max(0.0, time.time() - self._route_wall)
            return out

    def _on_ref_path(self, msg) -> None:
        # Subscribe-only: latch UGV reference path for dashed overlay.
        # Only keep path after this-run freeze (P3 package).
        if not self._map_frozen:
            return
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        points = data.get("points")
        if not isinstance(points, list) or len(points) < 2:
            return
        clean = []
        for p in points:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                try:
                    clean.append([float(p[0]), float(p[1])])
                except (TypeError, ValueError):
                    continue
            elif isinstance(p, dict) and "x" in p and "y" in p:
                try:
                    clean.append([float(p["x"]), float(p["y"])])
                except (TypeError, ValueError):
                    continue
        if len(clean) < 2:
            return
        with self._ref_path_lock:
            self._ref_path = {
                "path_id": str(data.get("path_id") or ""),
                "frame_id": str(data.get("frame_id") or "map"),
                "topic": self.ref_path_topic,
                "kind": str(data.get("kind") or "ugv_ref"),
                "start": data.get("start"),
                "goal": data.get("goal"),
                "length_m": data.get("length_m"),
                "n_points": len(clean),
                "points": clean,
            }
            self._ref_path_rev += 1
            self._ref_path_wall = time.time()

    def ref_path_public(self) -> Optional[dict[str, Any]]:
        with self._ref_path_lock:
            if not self._ref_path:
                return None
            out = dict(self._ref_path)
            out["rev"] = self._ref_path_rev
            out["age_s"] = (
                None
                if self._ref_path_wall is None
                else max(0.0, time.time() - self._ref_path_wall)
            )
            return out

    def _on_map_frozen(self, msg) -> None:
        frozen = bool(getattr(msg, "data", False))
        was = self._map_frozen
        self._map_frozen = frozen
        self._map_frozen_wall = time.time()
        if frozen and not was:
            # Fused product ready: restore this-run confirmed solids if sitrep
            # restarted after fuse (disk cache). Never used before freeze.
            self._load_qr_confirmed_cache()
        if frozen and self.prefer_frozen_label and self._map_mode == "fused":
            # Relabel fused layer if freeze latch arrives after the first grid.
            layer = self.layers["map"]
            with layer.lock:
                layer.source = f"{self.fused_map_topic}（冻结图 v0）"
                layer.topic = self.fused_map_topic
            return
        if was and not frozen:
            # New cruise / cleared fuse: drop prior fused display + ref path.
            self._clear_stale_fuse_display()

    def _clear_stale_fuse_display(self) -> None:
        """Sitrep must not keep last run's fused map or P3 path after unfreeze."""
        with self._ref_path_lock:
            self._ref_path = None
            self._ref_path_wall = None
        layer = self.layers["map"]
        with layer.lock:
            if self._map_mode == "fused" or (
                layer.grid_meta and layer.grid_meta.get("map_mode") == "fused"
            ):
                layer.grid_meta = None
                layer.grid_png_b64 = None
                layer.grid_rev += 1
                layer.last_valid_mono = None
                layer.last_valid_wall = None
                layer.source = ""
                layer.topic = self.map_topic
                layer.state = "SUBSCRIBING"
                layer.warning = ""
                self._map_mode = "live"
                self.node.get_logger().info(
                    "map_frozen=false — cleared fused map display; waiting for wp_scan"
                )
                self._clear_qr_markers()

    def _on_dispatch_state(self, msg) -> None:
        # Subscribe-only: latch P2 progress for the map. Never publish.
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        p2 = data.get("p2")
        if not isinstance(p2, dict):
            return
        ft = data.get("final_target")
        # New self-check or new P2 flight → drop leftover estimate markers.
        # Gold prior stars (qr.known) stay; only /uc07 estimates are cleared.
        sc_mid = ""
        if isinstance(ft, dict):
            sc_mid = str(ft.get("mission_id") or "").strip()
        p2_mid = str(p2.get("mission_id") or "").strip()
        p2_status = str(p2.get("status") or "")
        self._qr_p2_flying = p2_status == "flying"
        clear_est = False
        if sc_mid and sc_mid != self._qr_sc_mission_id:
            self._qr_sc_mission_id = sc_mid
            clear_est = True
        if p2_mid and p2_mid != self._qr_p2_mission_id and self._qr_p2_flying:
            self._qr_p2_mission_id = p2_mid
            clear_est = True
        # Keep this-flight estimates after P2 done for review; clear only on
        # new self-check / new START (above). Gate new /uc07 while not flying.
        if clear_est:
            self._clear_qr_markers()
            self.node.get_logger().info(
                f"cleared QR estimate markers (priors kept) sc={sc_mid or '-'} "
                f"p2={p2_mid or '-'} status={p2_status}"
            )
        with self._flight_lock:
            self._flight = {
                "status": p2.get("status") or "idle",
                "label": p2.get("label") or "",
                "current_wp_id": p2.get("current_wp_id"),
                "reached_wp_ids": list(p2.get("reached_wp_ids") or []),
                "reached_count": int(p2.get("reached_count") or 0),
                "coverage_count": int(p2.get("coverage_count") or 13),
                "reason": p2.get("reason") or "",
                "last_wp": p2.get("last_wp"),
                "mission_id": p2.get("mission_id") or "",
                "route_id": p2.get("route_id") or "",
            }
            if isinstance(ft, dict) and ft.get("content"):
                # Identity = content. Prefer search-detected xy; never treat preset as fly-to.
                dx = ft.get("detected_x", ft.get("x"))
                dy = ft.get("detected_y", ft.get("y"))
                self._final_target = {
                    "content": str(ft.get("content")),
                    "x": dx,
                    "y": dy,
                    "detected_x": dx,
                    "detected_y": dy,
                    "preset_x": ft.get("preset_x"),
                    "preset_y": ft.get("preset_y"),
                    "xy_source": ft.get("xy_source"),
                    "frame_id": str(ft.get("frame_id") or "map"),
                    "mission_id": str(ft.get("mission_id") or ""),
                }

    def flight_public(self) -> Optional[dict[str, Any]]:
        with self._flight_lock:
            if not self._flight:
                return None
            return dict(self._flight)

    def final_target_public(self) -> Optional[dict[str, Any]]:
        with self._flight_lock:
            if not self._final_target:
                return None
            return dict(self._final_target)

    def _on_p5_state(self, msg) -> None:
        # Display settled conclusions only (ALIGNED / delivered / failed). Never adjudicate.
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        status = str(data.get("status") or "")
        settled = bool(data.get("settled")) or status in self._p5_settled
        if not settled or status not in self._p5_settled:
            return
        with self._p5_lock:
            self._p5 = {
                "status": status,
                "detail": str(data.get("detail") or ""),
                "mission_id": str(data.get("mission_id") or ""),
                "path_id": str(data.get("path_id") or ""),
                "pose": data.get("pose"),
                "in_zone": data.get("in_zone"),
                "yaw_ok": data.get("yaw_ok"),
                "zone": data.get("zone"),
                "topic": self.p5_state_topic,
                "stamp_wall": data.get("stamp_wall"),
            }

    def p5_public(self) -> Optional[dict[str, Any]]:
        with self._p5_lock:
            if not self._p5:
                return None
            return dict(self._p5)

    def _uav_xy_hint(self) -> Optional[tuple[float, float]]:
        layer = self.layers.get("uav")
        if not layer:
            return None
        with layer.lock:
            pose = layer.pose
            if not pose:
                return None
            try:
                return float(pose["x"]), float(pose["y"])
            except (KeyError, TypeError, ValueError):
                return None


    def _load_qr_known_targets(self, path: str) -> dict[str, tuple[float, float]]:
        """Minimal known_targets.yaml reader (target_id → (x, y))."""
        out: dict[str, tuple[float, float]] = {}
        if not path:
            return out
        try:
            text = Path(path).expanduser().read_text(encoding="utf-8")
        except OSError:
            return out
        for raw in text.splitlines():
            line = raw.split("#", 1)[0].strip()
            if not line.startswith("target_") or ":" not in line:
                continue
            tid = line.split(":", 1)[0].strip()
            if "{" not in line or "x:" not in line or "y:" not in line:
                continue
            try:
                xs = line.split("x:", 1)[1].split(",", 1)[0].strip()
                ys = line.split("y:", 1)[1].split(",", 1)[0].strip()
                out[tid] = (float(xs), float(ys))
            except (IndexError, ValueError):
                continue
        return out

    def _qr_prior_xy(self, target_id: str):
        if not target_id:
            return None
        return self._qr_known.get(target_id)

    def _clear_qr_markers(self) -> None:
        with self._qr_lock:
            self._qr_markers.clear()
        self._save_qr_confirmed_cache([])

    def _load_qr_confirmed_cache(self) -> None:
        """Restore confirmed sticker markers so fused map keeps red solids after restart."""
        try:
            raw = self._qr_cache_path.read_text(encoding="utf-8")
            data = json.loads(raw)
        except (OSError, json.JSONDecodeError, TypeError, ValueError):
            return
        ids = data if isinstance(data, list) else data.get("confirmed") if isinstance(data, dict) else None
        if not isinstance(ids, list):
            return
        with self._qr_lock:
            entries = data.get("markers") if isinstance(data, dict) else None
            if isinstance(entries, list):
                for ent in entries:
                    if not isinstance(ent, dict):
                        continue
                    tid = str(ent.get("target_id") or "").strip()
                    if not tid.startswith("target_"):
                        continue
                    if ent.get("x") is None or ent.get("y") is None:
                        continue
                    src = str(ent.get("xy_source") or "qr_center_project")
                    if src == "venue_map_prior":
                        continue  # discard old prior-based cache entries
                    self._qr_markers[f"cfm:{tid}"] = {
                        "detection_id": str(ent.get("detection_id") or f"cache-{tid}"),
                        "status": "CONFIRMED",
                        "label": tid,
                        "target_id": tid,
                        "x": float(ent["x"]),
                        "y": float(ent["y"]),
                        "xy_source": src,
                        "topic": "qr_confirmed_cache",
                        "stamp_mono": time.monotonic(),
                    }
                return
            # Legacy id-only cache had prior poses — ignore (require projected xy).

    def _save_qr_confirmed_cache(self, ids: list[str] | None = None) -> None:
        with self._qr_lock:
            markers = []
            for m in self._qr_markers.values():
                if m.get("status") != "CONFIRMED" or not m.get("target_id"):
                    continue
                if m.get("x") is None or m.get("y") is None:
                    continue
                if str(m.get("xy_source") or "") == "venue_map_prior":
                    continue
                markers.append(
                    {
                        "target_id": str(m.get("target_id")),
                        "detection_id": m.get("detection_id"),
                        "x": float(m["x"]),
                        "y": float(m["y"]),
                        "xy_source": str(m.get("xy_source") or "qr_center_project"),
                    }
                )
            markers.sort(key=lambda e: e["target_id"])
            confirmed = [e["target_id"] for e in markers]
        try:
            self._qr_cache_path.parent.mkdir(parents=True, exist_ok=True)
            payload = {"confirmed": confirmed, "markers": markers}
            self._qr_cache_path.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
        except OSError:
            pass

    def _on_qr_detection(self, msg) -> None:
        # Estimates only during this P2 flight (priors may show anytime).
        if not self._qr_p2_flying:
            return
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        det_id = str(data.get("detection_id") or "").strip()
        if not det_id:
            return
        x = data.get("x")
        y = data.get("y")
        xy_source = str(data.get("xy_source") or "none")
        if x is None or y is None:
            hint = self._uav_xy_hint()
            if hint is not None:
                x, y = hint
                xy_source = "uav_placeholder"
        with self._qr_lock:
            prev = self._qr_markers.get(det_id) or {}
            if prev.get("status") == "CONFIRMED":
                # Keep confirmed label; refresh geometry/pose if useful.
                marker = dict(prev)
                marker["stamp_mono"] = time.monotonic()
                if x is not None and y is not None and marker.get("x") is None:
                    marker["x"] = float(x)
                    marker["y"] = float(y)
                    marker["xy_source"] = xy_source
            else:
                hint = data.get("payload_hint") or data.get("payload") or None
                if hint is not None:
                    hint = str(hint).strip() or None
                marker = {
                    "detection_id": det_id,
                    "status": "DETECTED",
                    "label": "QR 检出",
                    "target_id": hint,
                    "payload": hint,
                    "x": float(x) if x is not None else None,
                    "y": float(y) if y is not None else None,
                    "xy_source": xy_source,
                    "corners_px": data.get("corners_px"),
                    "center_px": data.get("center_px"),
                    "confidence": data.get("confidence"),
                    "wp_id": data.get("wp_id"),
                    "seq": data.get("seq"),
                    "topic": self.qr_detection_topic,
                    "stamp_mono": time.monotonic(),
                }
            self._qr_markers[det_id] = marker
            self._trim_qr_locked()

    def _on_qr_confirmed(self, msg) -> None:
        # Confirmed estimate rings also only during / after this flight's scan path.
        # Before P2 flying, ignore so boot/self-check do not paint prior-run confirms.
        if not self._qr_p2_flying and not self._map_frozen:
            return
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        target_id = str(data.get("target_id") or "").strip()
        if not target_id:
            return
        det_id = str(data.get("detection_id") or target_id).strip()
        x = data.get("x")
        y = data.get("y")
        xy_source = str(data.get("xy_source") or "none")
        # Keep recognition-time xy from /uc07 (qr_center_project). Do not snap to priors.
        if x is None or y is None:
            hint = self._uav_xy_hint()
            if hint is not None:
                x, y = hint
                xy_source = "uav_placeholder"
        with self._qr_lock:
            # One solid marker per confirmed target_id (stable on fused map).
            self._qr_markers[f"cfm:{target_id}"] = {
                "detection_id": det_id,
                "status": "CONFIRMED",
                "label": target_id,
                "target_id": target_id,
                "payload": target_id,
                "x": float(x) if x is not None else None,
                "y": float(y) if y is not None else None,
                "xy_source": xy_source,
                "corners_px": data.get("corners_px"),
                "confidence": data.get("confidence"),
                "wp_id": data.get("wp_id"),
                "seq": data.get("seq"),
                "delivery_flag": data.get("delivery_flag"),
                "topic": self.qr_confirmed_topic,
                "stamp_mono": time.monotonic(),
            }
            drop = [
                k
                for k, m in self._qr_markers.items()
                if m.get("status") == "DETECTED" and m.get("detection_id") == det_id
            ]
            for k in drop:
                self._qr_markers.pop(k, None)
            self._trim_qr_locked()
            # Persist confirmed IDs for fused-map redraw after sitrep restart.
            confirmed_ids = sorted(
                {
                    str(m.get("target_id"))
                    for m in self._qr_markers.values()
                    if m.get("status") == "CONFIRMED" and m.get("target_id")
                }
            )
        self._save_qr_confirmed_cache(confirmed_ids)

    def _trim_qr_locked(self) -> None:
        if len(self._qr_markers) <= self.qr_max_markers:
            return
        # Prefer dropping oldest DETECTED; keep CONFIRMED for fused-map display.
        detected = sorted(
            (
                (k, m)
                for k, m in self._qr_markers.items()
                if m.get("status") != "CONFIRMED"
            ),
            key=lambda kv: float(kv[1].get("stamp_mono") or 0.0),
        )
        need = len(self._qr_markers) - self.qr_max_markers
        for key, _ in detected[:need]:
            self._qr_markers.pop(key, None)

    def qr_public(self) -> dict[str, Any]:
        now = time.monotonic()
        fused_view = bool(self._map_frozen) or self._map_mode == "fused"
        markers: list[dict[str, Any]] = []
        with self._qr_lock:
            for marker in self._qr_markers.values():
                age = now - float(marker.get("stamp_mono") or now)
                item = {
                    k: v
                    for k, v in marker.items()
                    if k != "stamp_mono"
                }
                # Fused map: only show map-frame positions (skip flight-path placeholders).
                if fused_view and item.get("status") != "CONFIRMED":
                    if item.get("xy_source") == "uav_placeholder":
                        continue
                    if item.get("x") is None or item.get("y") is None:
                        continue
                item["age_s"] = age
                if item.get("status") == "CONFIRMED" and fused_view:
                    item["stale"] = False
                else:
                    item["stale"] = age > self.qr_freshness_s
                # Keep this-mission estimates even after freshness timeout (dimmed).
                # Cross-mission leftovers are removed by _clear_qr_markers on
                # self-check / P2 start; boot does not restore estimate cache.
                markers.append(item)
        markers.sort(
            key=lambda m: (
                m.get("status") != "CONFIRMED",
                str(m.get("target_id") or m.get("detection_id") or ""),
            )
        )
        n_det = sum(1 for m in markers if m.get("status") == "DETECTED")
        n_cfm = sum(1 for m in markers if m.get("status") == "CONFIRMED")
        state = "SUBSCRIBING"
        if markers:
            state = "LIVE" if any(not m.get("stale") for m in markers) else "DEGRADED"
        if fused_view and n_cfm:
            state = "LIVE"
        known = [
            {"content": tid, "x": float(xy[0]), "y": float(xy[1])}
            for tid, xy in sorted(self._qr_known.items())
        ]
        # Match table: presets first; decoded content not in presets appends new rows.
        by_content: dict[str, dict[str, Any]] = {}
        for row in known:
            by_content[row["content"]] = {
                "content": row["content"],
                "preset_x": row["x"],
                "preset_y": row["y"],
                "detected_x": None,
                "detected_y": None,
                "detected_status": None,
                "xy_source": None,
                "is_preset": True,
            }
        # Prefer CONFIRMED over DETECTED when filling detected xy.
        ordered = sorted(
            markers,
            key=lambda m: (0 if m.get("status") == "CONFIRMED" else 1),
        )
        for m in ordered:
            content = str(m.get("payload") or m.get("target_id") or "").strip()
            if not content:
                continue
            if content not in by_content:
                by_content[content] = {
                    "content": content,
                    "preset_x": None,
                    "preset_y": None,
                    "detected_x": None,
                    "detected_y": None,
                    "detected_status": None,
                    "xy_source": None,
                    "is_preset": False,
                }
            row = by_content[content]
            # Do not overwrite a confirmed fill with a weaker detection.
            if row.get("detected_status") == "CONFIRMED" and m.get("status") != "CONFIRMED":
                continue
            if m.get("x") is None or m.get("y") is None:
                if row.get("detected_x") is None:
                    row["detected_status"] = m.get("status")
                    row["xy_source"] = m.get("xy_source")
                continue
            row["detected_x"] = float(m["x"])
            row["detected_y"] = float(m["y"])
            row["detected_status"] = m.get("status")
            row["xy_source"] = m.get("xy_source")
        match_table = sorted(
            by_content.values(),
            key=lambda r: (not r.get("is_preset"), str(r.get("content") or "")),
        )
        return {
            "state": state,
            "topic_detection": self.qr_detection_topic,
            "topic_confirmed": self.qr_confirmed_topic,
            "count": len(markers),
            "detected_count": n_det,
            "confirmed_count": n_cfm,
            "markers": markers,
            "known": known,
            "match_table": match_table,
            "fused_view": fused_view,
            "label": (
                (
                    f"检出 {n_det} · 确认 {n_cfm}"
                    + ("（合成图）" if fused_view else "")
                )
                if markers
                else "尚未收到 QR 检出/确认"
            ),
        }

    def _on_wp_scan_grid(self, msg):

        # Hover-style per-WP occupancy from uc08 (same product as saved wpXX).
        # During cruise always prefer wp_scan over a prior fused latch.
        if self.prefer_ugv_fused_map and self._map_mode == "ugv_fused":
            return
        if (
            self.prefer_fused_map
            and self._map_mode == "fused"
            and self._map_frozen
        ):
            return
        self._ingest_grid(msg, source_topic=self.map_topic, mode="wp_scan")

    def _on_fallback_grid(self, msg):
        # Live OccupancyGrid only until first hover wp_scan (or when fused locked).
        if self.prefer_ugv_fused_map and self._map_mode == "ugv_fused":
            return
        if (
            self.prefer_fused_map
            and self._map_mode == "fused"
            and self._map_frozen
        ):
            return
        if self.prefer_wp_scan and self._map_mode == "wp_scan":
            return
        self._ingest_grid(
            msg, source_topic=self.fallback_map_topic, mode="live"
        )

    def _on_fused_grid(self, msg):
        # Only latch fused product after THIS run's map_frozen=true.
        # Ignores stale transient_local /uc08/map from a prior process.
        if not self._map_frozen:
            return
        if self.prefer_ugv_fused_map and self._map_mode == "ugv_fused":
            return
        self._ingest_grid(msg, source_topic=self.fused_map_topic, mode="fused")

    def _on_ugv_fused_grid(self, msg):
        # Aircraft baseline + UGV lidar fills. Prefer once the fuse node publishes.
        if not self.prefer_ugv_fused_map:
            return
        self._ingest_grid(
            msg, source_topic=self.ugv_fused_map_topic, mode="ugv_fused"
        )

    def _on_follow_path(self, msg) -> None:
        pts = []
        for pose in msg.poses or []:
            pts.append(
                [float(pose.pose.position.x), float(pose.pose.position.y)]
            )
        if len(pts) < 2:
            return
        with self._follow_path_lock:
            self._follow_path = {
                "points": pts,
                "n_points": len(pts),
                "frame_id": (msg.header.frame_id or "map").strip() or "map",
                "topic": self.follow_path_topic,
            }
            self._follow_path_rev += 1
            self._follow_path_wall = time.time()

    def follow_path_public(self) -> Optional[dict[str, Any]]:
        with self._follow_path_lock:
            if not self._follow_path:
                return None
            out = dict(self._follow_path)
            out["rev"] = self._follow_path_rev
            out["age_s"] = (
                None
                if self._follow_path_wall is None
                else max(0.0, time.time() - self._follow_path_wall)
            )
            return out

    def _on_map_event(self, msg) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(data, dict):
            return
        etype = str(data.get("type") or "")
        if etype not in ("map_fused", "path_replanned", "escape_attempt"):
            return
        event = {
            "type": etype,
            "t": float(data.get("t") or time.time()),
            "detail": data,
            "wall": time.time(),
        }
        with self._events_lock:
            self._map_events_seq += 1
            event["seq"] = self._map_events_seq
            self._map_events.append(event)
            # Keep a short ring for late WS clients.
            if len(self._map_events) > 20:
                self._map_events = self._map_events[-20:]

    def drain_map_events(self, after_seq: int = 0) -> list[dict[str, Any]]:
        with self._events_lock:
            return [e for e in self._map_events if int(e.get("seq") or 0) > after_seq]

    def _ingest_grid(self, msg, source_topic: str, mode: str):
        now = time.monotonic()
        layer = self.layers["map"]
        with layer.lock:
            frame = (msg.header.frame_id or "").strip()
            if frame != self.map_frame:
                layer.note_invalid(
                    f"丢弃：非法 frame_id={frame!r}（需要 {self.map_frame}）"
                )
                return
            if not stamp_is_valid(msg.header.stamp):
                layer.note_invalid("丢弃：非法 stamp（全零）")
                return
            info = msg.info
            width = int(info.width)
            height = int(info.height)
            if width <= 0 or height <= 0 or width * height > 4000000:
                layer.note_invalid(f"丢弃：非法栅格尺寸 {width}×{height}")
                return
            try:
                png = render_occupancy_png(width, height, msg.data)
            except Exception as e:
                layer.note_invalid(f"丢弃：栅格渲染失败 {e!r}")
                return
            origin = info.origin.position
            oyaw = yaw_from_quat(
                info.origin.orientation.x,
                info.origin.orientation.y,
                info.origin.orientation.z,
                info.origin.orientation.w,
            )
            layer.grid_meta = {
                "width": width,
                "height": height,
                "resolution": float(info.resolution),
                "origin_x": float(origin.x),
                "origin_y": float(origin.y),
                "origin_yaw": oyaw,
                "frame_id": frame,
                "map_mode": mode,
            }
            layer.grid_png_b64 = base64.b64encode(png).decode("ascii")
            layer.grid_rev += 1
            layer.topic = source_topic
            src_label = source_topic
            if mode == "ugv_fused":
                src_label = f"{source_topic}（车载融合补全）"
                self._map_mode = "ugv_fused"
            elif mode == "fused":
                if self.prefer_frozen_label and self._map_frozen:
                    src_label = f"{source_topic}（冻结图 v0）"
                else:
                    src_label = f"{source_topic}（融合图）"
                self._map_mode = "fused"
            elif mode == "wp_scan":
                src_label = f"{source_topic}（航点扫描）"
                self._map_mode = "wp_scan"
            else:
                self._map_mode = "live"
            layer.note_valid(now, src_label)

    def _on_ugv_odom(self, msg):
        now = time.monotonic()
        layer = self.layers["ugv"]
        with layer.lock:
            frame = (msg.header.frame_id or "").strip()
            if frame not in self.ugv_accepted:
                layer.note_invalid(f"丢弃：非法 frame_id={frame!r}")
                return
            if not stamp_is_valid(msg.header.stamp):
                layer.note_invalid("丢弃：非法 stamp（全零）")
                return
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            pose = {
                "x": float(p.x),
                "y": float(p.y),
                "z": float(p.z),
                "qx": float(q.x),
                "qy": float(q.y),
                "qz": float(q.z),
                "qw": float(q.w),
                "yaw": yaw_from_quat(q.x, q.y, q.z, q.w),
                "frame_id": self.map_frame,
            }
            # /ugv/odom pose is Gazebo world ENU; map→ugv/odom is identity.
            layer.note_valid(now, self.ugv_odom_topic, pose)
        self._append_ugv_trail(pose["x"], pose["y"])

    def _on_px4(self, msg):
        converted = px4_ned_to_enu(msg.position, msg.q)
        if converted is None:
            return
        x, y, z, qx, qy, qz, qw = converted
        with self._px4_lock:
            self._px4_local = {
                "x": x,
                "y": y,
                "z": z,
                "qx": qx,
                "qy": qy,
                "qz": qz,
                "qw": qw,
                "yaw": yaw_from_quat(qx, qy, qz, qw),
                "recv_mono": time.monotonic(),
            }

    def _lookup(self, target: str, source: str):
        from rclpy.duration import Duration
        try:
            t = self.tf_buffer.lookup_transform(
                target, source, self._rclpy.time.Time(), timeout=Duration(seconds=0.0)
            )
            tr = t.transform.translation
            ro = t.transform.rotation
            return {
                "x": float(tr.x),
                "y": float(tr.y),
                "z": float(tr.z),
                "qx": float(ro.x),
                "qy": float(ro.y),
                "qz": float(ro.z),
                "qw": float(ro.w),
                "yaw": yaw_from_quat(ro.x, ro.y, ro.z, ro.w),
                "frame_id": target,
            }
        except Exception:
            return None

    def _map_odom_is_identity(self, tf_mo: Optional[dict]) -> bool:
        if not tf_mo:
            return False
        dist = math.hypot(tf_mo["x"], tf_mo["y"])
        return dist < IDENTITY_TRANSLATION_M and quat_almost_identity(
            tf_mo["qx"], tf_mo["qy"], tf_mo["qz"], tf_mo["qw"]
        )

    def _on_timer(self):
        now = time.monotonic()
        self._refresh_publisher_info()
        self._update_uav(now)
        self._update_ugv_from_tf(now)
        self._tick_ugv_stuck(now)
        for name, layer in self.layers.items():
            with layer.lock:
                if self.archived:
                    layer.state = "ARCHIVED"
                    continue
                layer.tick(now, self.freshness_s)

    def _on_uc02_state(self, msg) -> None:
        """Gate stuck detection on A-side follow activity. Display only."""
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        status = str(data.get("status") or "").lower()
        following = bool(data.get("following")) or status in self._ugv_stuck_follow_statuses
        with self._ugv_stuck_lock:
            was_active = self._uc02_follow_active
            self._uc02_status = status
            self._uc02_follow_active = following
            if not following:
                self._ugv_stuck = False
                self._ugv_stuck_detail = ""
                self._ugv_stuck_last_pose = None
                self._ugv_stuck_last_check = 0.0
            elif not was_active:
                # Rising edge of follow: reset baseline so we don't flash immediately.
                self._ugv_stuck = False
                self._ugv_stuck_detail = ""
                self._ugv_stuck_last_pose = None
                self._ugv_stuck_last_check = 0.0

    def _tick_ugv_stuck(self, now: float) -> None:
        """0.5 Hz stuck check while following: little pose motion → stuck."""
        period = 1.0 / max(self._ugv_stuck_hz, 0.1)
        with self._ugv_stuck_lock:
            if not self._uc02_follow_active:
                return
            if self._ugv_stuck_last_check and (now - self._ugv_stuck_last_check) < period:
                return
            layer = self.layers.get("ugv")
            pose = None
            if layer is not None:
                with layer.lock:
                    pose = layer.pose
            if not pose:
                self._ugv_stuck_last_check = now
                return
            try:
                xy = (float(pose["x"]), float(pose["y"]))
            except (KeyError, TypeError, ValueError):
                self._ugv_stuck_last_check = now
                return
            prev = self._ugv_stuck_last_pose
            self._ugv_stuck_last_pose = xy
            self._ugv_stuck_last_check = now
            if prev is None:
                return
            dist = math.hypot(xy[0] - prev[0], xy[1] - prev[1])
            if dist < self._ugv_stuck_min_dist:
                self._ugv_stuck = True
                self._ugv_stuck_detail = (
                    f"跟线中位移 {dist:.3f} m / {period:.1f} s "
                    f"(<{self._ugv_stuck_min_dist:.2f} m)"
                )
            else:
                self._ugv_stuck = False
                self._ugv_stuck_detail = ""

    def ugv_stuck_public(self) -> dict[str, Any]:
        with self._ugv_stuck_lock:
            return {
                "stuck": bool(self._ugv_stuck),
                "detail": self._ugv_stuck_detail,
                "following": bool(self._uc02_follow_active),
                "uc02_status": self._uc02_status,
                "topic": self.uc02_state_topic,
                "hz": self._ugv_stuck_hz,
                "min_dist_m": self._ugv_stuck_min_dist,
            }

    def _update_ugv_from_tf(self, now: float):
        """Prefer TF map→ugv/base_link when available (already in map)."""
        pose = self._lookup(self.map_frame, self.ugv_base_frame)
        if not pose:
            return
        layer = self.layers["ugv"]
        with layer.lock:
            # Do not demote a fresher odom-topic pose; just fill if needed.
            if layer.last_valid_mono is not None and (now - layer.last_valid_mono) < 0.05:
                if layer.pose is None:
                    layer.pose = pose
                    layer.source = f"TF {self.map_frame}→{self.ugv_base_frame}"
                return
            layer.note_valid(now, f"TF {self.map_frame}→{self.ugv_base_frame}", pose)
        self._append_ugv_trail(pose["x"], pose["y"])

    def _append_ugv_trail(self, x: float, y: float) -> None:
        """Record actual UGV path in map/world ENU. Display only; no ROS publish."""
        with self._trail_lock:
            if self._ugv_trail:
                x0, y0 = self._ugv_trail[-1]
                if math.hypot(x - x0, y - y0) < self._trail_min_dist:
                    return
            self._ugv_trail.append([round(float(x), 4), round(float(y), 4)])
            if len(self._ugv_trail) > self._trail_max:
                self._ugv_trail = self._ugv_trail[-self._trail_max :]
            self._trail_rev += 1

    def clear_ugv_trail(self) -> int:
        with self._trail_lock:
            self._ugv_trail = []
            self._trail_rev += 1
            self._trail_cleared += 1
            return self._trail_cleared

    def trail_payload(self, include_full: bool = False) -> dict[str, Any]:
        with self._trail_lock:
            out = {
                "trail_rev": self._trail_rev,
                "trail_cleared": self._trail_cleared,
                "trail_count": len(self._ugv_trail),
            }
            if include_full:
                out["ugv_trail"] = [pt[:] for pt in self._ugv_trail]
            return out

    def _update_uav(self, now: float):
        layer = self.layers["uav"]
        gz_pose, gz_err = self.gz.latest(max_age_s=self.freshness_s)
        tf_mo = self._lookup(self.map_frame, self.uav_odom_frame)
        tf_mb = self._lookup(self.map_frame, self.uav_base_frame)
        identity = self._map_odom_is_identity(tf_mo)

        chosen = None
        source = ""
        warning = ""

        if gz_pose:
            chosen = {
                "x": gz_pose["x"],
                "y": gz_pose["y"],
                "z": gz_pose["z"],
                "qx": gz_pose["qx"],
                "qy": gz_pose["qy"],
                "qz": gz_pose["qz"],
                "qw": gz_pose["qw"],
                "yaw": gz_pose["yaw"],
                "frame_id": "map",
            }
            source = f"gz:{self.cfg['gz_pose_topic']} ({self.cfg['uav_model_name']})"
        elif tf_mb and not identity:
            chosen = tf_mb
            source = f"TF {self.map_frame}→{self.uav_base_frame}"
        elif identity:
            warning = (
                "未使用恒等 TF map→odom：在 venue_25 上会把飞机画到原点附近"
                "（PX4 本地 ENU 在 1 号位归零）"
            )
            self.identity_map_odom_warned = True
            fallback = self._px4_plus_origin(now)
            if fallback:
                chosen, source = fallback
                warning += "；已改用 PX4 本地 ENU + 1 号位原点"
        else:
            fallback = self._px4_plus_origin(now)
            if fallback:
                chosen, source = fallback
            elif gz_err:
                warning = gz_err

        with layer.lock:
            if chosen:
                if warning:
                    layer.warning = warning
                layer.note_valid(now, source, chosen)
                if warning:
                    layer.warning = warning
            else:
                if warning:
                    layer.warning = warning
                # Keep last known pose; tick() will move to DEGRADED if stale,
                # or stay SUBSCRIBING if never seen.
                if layer.last_valid_mono is None and layer.publisher_count == 0 and not tf_mb:
                    if layer.disconnect_wall is None:
                        layer.disconnect_wall = time.time()

    def _px4_plus_origin(self, now: float):
        with self._px4_lock:
            local = dict(self._px4_local) if self._px4_local else None
        if not local:
            return None
        if now - local["recv_mono"] > self.freshness_s:
            return None
        ox, oy, oz = self.uav_origin
        pose = {
            "x": ox + local["x"],
            "y": oy + local["y"],
            "z": oz + local["z"],
            "qx": local["qx"],
            "qy": local["qy"],
            "qz": local["qz"],
            "qw": local["qw"],
            "yaw": local["yaw"],
            "frame_id": "map",
        }
        source = (
            f"{self.uav_odom_topic}（NED→ENU）+ 1 号位原点 "
            f"({ox:.4f}, {oy:.4f}, {oz:.2f})"
        )
        return pose, source

    def _refresh_publisher_info(self):
        try:
            if self._map_mode == "ugv_fused" and self.prefer_ugv_fused_map:
                map_topic = self.ugv_fused_map_topic
            elif self._map_mode == "fused" and self.prefer_fused_map:
                map_topic = self.fused_map_topic
            elif self._map_mode == "wp_scan" and self.prefer_wp_scan:
                map_topic = self.map_topic
            elif self.fallback_map_topic and self._map_mode == "live":
                map_topic = self.fallback_map_topic
            else:
                map_topic = self.map_topic
            map_pubs = self.node.get_publishers_info_by_topic(map_topic)
            ugv_pubs = self.node.get_publishers_info_by_topic(self.ugv_odom_topic)
        except Exception:
            return
        self._apply_pub_info(self.layers["map"], map_pubs, expect_reliable=True, expect_tl=True)
        self._apply_pub_info(self.layers["ugv"], ugv_pubs, expect_reliable=True, expect_tl=False)
        # UAV publishers: TF / gz are not a single topic; count optional px4
        try:
            px4_pubs = self.node.get_publishers_info_by_topic(self.uav_odom_topic)
        except Exception:
            px4_pubs = []
        layer = self.layers["uav"]
        with layer.lock:
            layer.publisher_count = len(px4_pubs)

    def _apply_pub_info(self, layer: Layer, pubs, expect_reliable: bool, expect_tl: bool):
        from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

        count = len(pubs)
        mismatch = False
        if count:
            for p in pubs:
                qos = p.qos_profile
                rel = qos.reliability
                dur = qos.durability
                # RELIABLE sub cannot talk to BEST_EFFORT pub
                if expect_reliable and rel == ReliabilityPolicy.BEST_EFFORT:
                    mismatch = True
        with layer.lock:
            layer.publisher_count = count
            layer.qos_mismatch = mismatch and layer.last_valid_mono is None
            if count == 0 and layer.last_valid_mono is None:
                if layer.disconnect_wall is None:
                    layer.disconnect_wall = time.time()
            if count > 0 and layer.state == "SUBSCRIBING":
                # publishers exist, still waiting for first valid frame
                if not mismatch:
                    layer.disconnect_wall = None

    def snapshot(self, include_grid: bool = False) -> dict[str, Any]:
        now = time.monotonic()
        layers_out = {}
        grid_payload = None
        for name, layer in self.layers.items():
            with layer.lock:
                layers_out[name] = layer.public(now, self.freshness_s)
                if include_grid and name == "map" and layer.grid_png_b64:
                    grid_payload = {
                        "rev": layer.grid_rev,
                        "png_b64": layer.grid_png_b64,
                        "meta": layer.grid_meta,
                    }
        # Attach stuck flag onto ugv layer for the monitoring card flash.
        stuck = self.ugv_stuck_public()
        ugv_pub = layers_out.get("ugv")
        if isinstance(ugv_pub, dict):
            ugv_pub["stuck"] = stuck["stuck"]
            ugv_pub["stuck_detail"] = stuck["detail"]
            ugv_pub["following"] = stuck["following"]
            ugv_pub["uc02_status"] = stuck["uc02_status"]
            if stuck["stuck"]:
                ugv_pub["warning"] = stuck["detail"] or "小车卡住"
                # Keep LIVE/DEGRADED lifecycle, but expose a display state for UI.
                ugv_pub["display_state"] = "STUCK"
            else:
                ugv_pub["display_state"] = ugv_pub.get("state")
        snap = {
            "type": "snapshot",
            "wall": time.time(),
            "mono": now,
            "view": {
                "origin": list(self.cfg["view_origin"]),
                "size": float(self.cfg["view_size"]),
                "frame_id": self.map_frame,
            },
            "layers": layers_out,
            "grid": grid_payload,
            "archived_reserved": True,
            "publishers_created": 0,
            "px4_msgs": self.px4_available,
            "identity_map_odom_warned": self.identity_map_odom_warned,
            "notes": {
                "no_control": True,
                "no_bare_map": True,
                "no_exported_default_frame": True,
            },
            "map_mode": self._map_mode,
            "map_frozen": bool(self._map_frozen),
            "map_frozen_topic": self.map_frozen_topic,
            "fused_map_topic": self.fused_map_topic,
            "ugv_fused_map_topic": self.ugv_fused_map_topic,
            "follow_path_topic": self.follow_path_topic,
            "map_events_topic": self.map_events_topic,
            "live_map_topic": self.map_topic,
            "wp_scan_topic": self.map_topic,
            "fallback_map_topic": self.fallback_map_topic,
            "ref_path_topic": self.ref_path_topic,
        }
        # Regular snapshots only carry trail_rev/count; the broadcast loop
        # attaches ugv_trail when the revision changes, and the first WS frame
        # (include_grid=True) sends the full list.
        snap.update(self.trail_payload(include_full=include_grid))
        snap["route"] = self.route_public()
        snap["ref_path"] = self.ref_path_public()
        snap["follow_path"] = self.follow_path_public()
        snap["map_events"] = self.drain_map_events(0) if include_grid else []
        # Incremental events: broadcast loop will replace with delta via hub;
        # keep last few on every snap so UI can pick up without include_grid.
        if not include_grid:
            with self._events_lock:
                snap["map_events"] = list(self._map_events[-5:])
                snap["map_events_seq"] = self._map_events_seq
        else:
            snap["map_events_seq"] = (
                self._map_events[-1]["seq"] if self._map_events else 0
            )
        snap["flight"] = self.flight_public()
        snap["final_target"] = self.final_target_public()
        snap["p5"] = self.p5_public()
        snap["qr"] = self.qr_public()
        snap["ugv_stuck"] = stuck
        return snap

    def grid_if_newer(self, last_rev: int):
        layer = self.layers["map"]
        with layer.lock:
            if layer.grid_png_b64 and layer.grid_rev > last_rev:
                return {
                    "rev": layer.grid_rev,
                    "png_b64": layer.grid_png_b64,
                    "meta": layer.grid_meta,
                }
        return None

    def publisher_count_self(self) -> int:
        """Application publishers created by this node: must stay 0."""
        # We blocked create_publisher; implicit /rosout may still exist.
        return 0

    def destroy(self):
        try:
            self.gz.stop()
        except Exception:
            pass
        try:
            self.node.destroy_node()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# HTTP + WebSocket
# ---------------------------------------------------------------------------

HUB = ClientHub()
SITREP: Optional[SitrepNode] = None
CFG: dict[str, Any] = dict(DEFAULTS)
GRID_CLIENT_REV: dict[int, int] = {}
GRID_REV_LOCK = threading.Lock()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        sys.stderr.write("%s - %s\n" % (self.address_string(), fmt % args))

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/ws", "/ws/"):
            self._handle_ws()
            return
        if path in ("/api/snapshot", "/api/status"):
            self._handle_snapshot(include_grid=(path == "/api/snapshot"))
            return
        if path in ("/", "/index.html"):
            return self._serve_file(WEB_DIR / "index.html", "text/html; charset=utf-8")
        rel = path.lstrip("/")
        # Only files under web/
        candidate = (WEB_DIR / rel).resolve()
        if not str(candidate).startswith(str(WEB_DIR.resolve())):
            self.send_error(403)
            return
        if candidate.is_file():
            ctype = "application/octet-stream"
            if candidate.suffix == ".js":
                ctype = "text/javascript; charset=utf-8"
            elif candidate.suffix == ".css":
                ctype = "text/css; charset=utf-8"
            elif candidate.suffix == ".html":
                ctype = "text/html; charset=utf-8"
            elif candidate.suffix == ".png":
                ctype = "image/png"
            elif candidate.suffix == ".svg":
                ctype = "image/svg+xml"
            return self._serve_file(candidate, ctype)
        self.send_error(404)

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        # Display-only: clear the in-memory UGV trail. No ROS publish.
        if path in ("/api/clear_trail", "/api/clear_trail/"):
            cleared = 0
            if SITREP is not None:
                cleared = SITREP.clear_ugv_trail()
            body = json.dumps({"ok": True, "trail_cleared": cleared}, ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
            return
        # Self-check and any control must go to uc10_dispatch :8092.
        body = b'{"ok":false,"error":"uc11_sitrep is read-only; POST /api/self_check, /api/start, /api/takeoff, /api/abort or /api/release to uc10_dispatch on port 8092"}'
        self.send_response(405)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Allow", "GET, POST")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _serve_file(self, path: Path, ctype: str):
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _handle_snapshot(self, include_grid: bool):
        body = json.dumps(build_snapshot(include_grid=include_grid), ensure_ascii=False).encode(
            "utf-8"
        )
        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _handle_ws(self):
        key = self.headers.get("Sec-WebSocket-Key")
        if not key:
            self.send_error(400, "Missing Sec-WebSocket-Key")
            return
        accept = accept_key(key)
        self.send_response(101, "Switching Protocols")
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        sock = self.connection
        HUB.add(sock)
        try:
            # First full snapshot including grid (may be empty).
            first = json.dumps(build_snapshot(include_grid=True), ensure_ascii=False)
            sock.sendall(encode_frame(first.encode("utf-8"), OP_TEXT))
            while True:
                frame = recv_frame(sock, timeout=30.0)
                if frame is None:
                    break
                opcode, data = frame
                if opcode == OP_CLOSE:
                    break
                if opcode == OP_PING:
                    sock.sendall(encode_frame(data, OP_PONG))
                # Client text is ignored (read-only; no command channel).
        except Exception:
            pass
        finally:
            HUB.discard(sock)


def build_snapshot(include_grid: bool = False) -> dict[str, Any]:
    if SITREP is None:
        now = time.monotonic()
        empty_layer = {
            "state": "SUBSCRIBING",
            "label": "尚无地图",
            "warning": "",
            "age_s": None,
            "dropped": 0,
            "disconnect_wall": None,
            "qos_mismatch": False,
            "publisher_count": 0,
            "source": "",
            "pose": None,
            "grid_rev": 0,
            "topic": CFG.get("map_topic", "/uc08/wp_scan"),
        }
        uav = dict(empty_layer)
        uav["label"] = "无数据"
        uav["name"] = "uav"
        uav["topic"] = "TF map→base_link / gz pose"
        ugv = dict(empty_layer)
        ugv["label"] = "无数据"
        ugv["name"] = "ugv"
        ugv["topic"] = CFG.get("ugv_odom_topic", "/ugv/odom")
        ugv["stuck"] = False
        ugv["stuck_detail"] = ""
        ugv["following"] = False
        ugv["display_state"] = ugv.get("state")
        mp = dict(empty_layer)
        mp["name"] = "map"
        return {
            "type": "snapshot",
            "wall": time.time(),
            "mono": now,
            "view": {
                "origin": list(CFG.get("view_origin", [-16.0, -16.0])),
                "size": float(CFG.get("view_size", 32.0)),
                "frame_id": "map",
            },
            "layers": {"map": mp, "uav": uav, "ugv": ugv},
            "grid": None,
            "archived_reserved": True,
            "publishers_created": 0,
            "px4_msgs": False,
            "identity_map_odom_warned": False,
            "notes": {
                "no_control": True,
                "no_bare_map": True,
                "no_exported_default_frame": True,
                "ros_unavailable": True,
            },
            "ugv_trail": [],
            "trail_rev": 0,
            "trail_cleared": 0,
            "trail_count": 0,
            "route": None,
            "ref_path": None,
            "map_frozen": False,
            "flight": None,
            "final_target": None,
            "p5": None,
            "qr": {
                "state": "SUBSCRIBING",
                "topic_detection": CFG.get("qr_detection_topic", "/uc07/detection"),
                "topic_confirmed": CFG.get(
                    "qr_confirmed_topic", "/uc07/confirmed_target"
                ),
                "count": 0,
                "detected_count": 0,
                "confirmed_count": 0,
                "markers": [],
                "known": [],
                "match_table": [],
                "label": "尚未收到 QR 检出/确认",
            },
        }
    snap = SITREP.snapshot(include_grid=False)
    if include_grid:
        snap["grid"] = SITREP.grid_if_newer(-1)
        snap.update(SITREP.trail_payload(include_full=True))
    return snap


def broadcast_loop(stop: threading.Event, hz: float):
    last_grid_rev = -1
    last_trail_rev = -1
    period = 1.0 / max(hz, 2.0)
    while not stop.is_set():
        t0 = time.monotonic()
        try:
            snap = build_snapshot(include_grid=False)
            grid_rev = 0
            if snap.get("layers", {}).get("map"):
                grid_rev = int(snap["layers"]["map"].get("grid_rev") or 0)
            if SITREP is not None and grid_rev > last_grid_rev:
                snap["grid"] = SITREP.grid_if_newer(last_grid_rev)
                last_grid_rev = grid_rev
            if SITREP is not None:
                trail_rev = int(snap.get("trail_rev") or 0)
                if trail_rev != last_trail_rev:
                    snap.update(SITREP.trail_payload(include_full=True))
                    last_trail_rev = trail_rev
                else:
                    snap.pop("ugv_trail", None)
            HUB.broadcast_text(json.dumps(snap, ensure_ascii=False))
        except Exception:
            traceback.print_exc()
        dt = time.monotonic() - t0
        stop.wait(max(0.0, period - dt))


def run_http(host: str, port: int):
    httpd = ThreadingHTTPServer((host, port), Handler)
    return httpd


def main():
    global SITREP, CFG
    parser = argparse.ArgumentParser(description="UC-11 phase-1 read-only sitrep")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument(
        "--http-only",
        action="store_true",
        help="Serve the page without ROS (empty canvas only). For screenshots.",
    )
    args = parser.parse_args()
    CFG = load_yaml_config(Path(args.config))
    host = args.host or str(CFG["http_host"])
    port = int(args.port or CFG["http_port"])

    sitrep = None
    rclpy = None
    if not args.http_only:
        try:
            import rclpy as _rclpy

            rclpy = _rclpy
            rclpy.init(args=None)
            sitrep = SitrepNode(CFG)
            SITREP = sitrep
        except Exception:
            traceback.print_exc()
            print(
                "Failed to start ROS node; serving empty canvas only. "
                "Source ROS (set +u) and retry if you expected live data.",
                file=sys.stderr,
            )
            if rclpy is not None:
                try:
                    if rclpy.ok():
                        rclpy.shutdown()
                except Exception:
                    pass
            sitrep = None
            SITREP = None

    stop = threading.Event()
    bthread = threading.Thread(
        target=broadcast_loop, args=(stop, float(CFG["broadcast_hz"])), daemon=True
    )
    bthread.start()

    spin_thread = None
    if sitrep is not None and rclpy is not None:
        def _spin():
            try:
                rclpy.spin(sitrep.node)
            except Exception:
                if not stop.is_set():
                    traceback.print_exc()

        spin_thread = threading.Thread(target=_spin, name="rclpy-spin", daemon=True)
        spin_thread.start()

    httpd = run_http(host, port)
    print(
        f"UC-11 sitrep (read-only) at http://{host}:{port}/  "
        f"ws://{host}:{port}/ws  publishers_created=0",
        flush=True,
    )
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nshutting down uc11_sitrep", flush=True)
    finally:
        stop.set()
        httpd.shutdown()
        if sitrep is not None:
            sitrep.destroy()
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
