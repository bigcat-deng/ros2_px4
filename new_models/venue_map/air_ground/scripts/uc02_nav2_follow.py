#!/usr/bin/env python3
"""A-side P4: on RELEASE_CMD, follow /uc09/ref_path via Nav2 FollowPath.

Listens for:
  - latched /uc09/ref_path (std_msgs/String JSON with points)
  - /uc10/cmd RELEASE_CMD
  - /uc10/state (if p3 already released before this node started)
  - /ugv/map_fused for path-obstacle intersection checks

Builds a densified nav_msgs/Path and sends FollowPath to controller_server.
When fused obstacles intersect the remaining path, ComputePathToPose detour
then re-FollowPath onto the orange suffix. On stuck / block: reverse → sleep 1s
→ temp global inflation 0.28→0.55 for plan only → restore → spin nose toward
the *new* planned path → resume FollowPath. FollowPath may abort; the follow
loop does not exit on keep-out/replan soft failures. Publishes path_replanned /
escape_attempt on /uc02/state and /ugv/map_events (sitrep toast: 尝试脱困).

After the orange ref path succeeds, plans a second leg to this mission's
final QR center (/uc07/confirmed_target or /uc10/state final_target) under
the UAV final hover, then publishes arrived for P5.

Falls back to NavigateThroughPoses when --mode through_poses.
Never published by C; only this A-side node may drive /ugv/cmd_vel via Nav2.
Does not publish bare /map or /cmd_vel.
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
from typing import Any, Optional

import rclpy
from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from nav2_msgs.action import (
    BackUp,
    ComputePathToPose,
    FollowPath,
    NavigateThroughPoses,
    Spin,
)
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def yaw_to_quat(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def quat_to_yaw(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_pi(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def densify_points(points: list[list[float]], step_m: float) -> list[list[float]]:
    if len(points) < 2:
        return [list(p) for p in points]
    out: list[list[float]] = [list(points[0])]
    for a, b in zip(points, points[1:]):
        ax, ay = float(a[0]), float(a[1])
        bx, by = float(b[0]), float(b[1])
        dist = math.hypot(bx - ax, by - ay)
        if dist < 1e-6:
            continue
        n = max(1, int(math.ceil(dist / max(step_m, 0.05))))
        for i in range(1, n + 1):
            t = i / n
            out.append([ax + t * (bx - ax), ay + t * (by - ay)])
    return out


def prune_from_nearest(
    points: list[list[float]], x: float, y: float, skip_behind_m: float = 0.3
) -> list[list[float]]:
    """Drop path prefix behind the robot so RPP does not hunt old waypoints."""
    if len(points) < 2:
        return points
    best_i = 0
    best_d = float("inf")
    for i, p in enumerate(points):
        d = math.hypot(float(p[0]) - x, float(p[1]) - y)
        if d < best_d:
            best_d = d
            best_i = i
    i = best_i
    traveled = 0.0
    while i + 1 < len(points) and traveled < skip_behind_m:
        traveled += math.hypot(
            float(points[i + 1][0]) - float(points[i][0]),
            float(points[i + 1][1]) - float(points[i][1]),
        )
        i += 1
    pruned = points[i:]
    if len(pruned) < 2:
        return points[-2:]
    return pruned


def points_to_path(
    points: list[list[float]],
    frame_id: str,
    stamp,
    step_m: float,
) -> Path:
    dense = densify_points(points, step_m)
    path = Path()
    path.header.frame_id = frame_id
    path.header.stamp = stamp
    for i, (x, y) in enumerate(dense):
        if i + 1 < len(dense):
            yaw = math.atan2(dense[i + 1][1] - y, dense[i + 1][0] - x)
        elif i > 0:
            yaw = math.atan2(y - dense[i - 1][1], x - dense[i - 1][0])
        else:
            yaw = -math.pi / 2.0
        ps = PoseStamped()
        ps.header.frame_id = frame_id
        ps.header.stamp = stamp
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.position.z = 0.0
        ps.pose.orientation = yaw_to_quat(yaw)
        path.poses.append(ps)
    return path


def points_to_poses(
    points: list[list[float]],
    frame_id: str,
    stamp,
) -> list[PoseStamped]:
    poses: list[PoseStamped] = []
    for i, (x, y) in enumerate(points):
        if i + 1 < len(points):
            yaw = math.atan2(points[i + 1][1] - y, points[i + 1][0] - x)
        elif i > 0:
            yaw = math.atan2(y - points[i - 1][1], x - points[i - 1][0])
        else:
            yaw = -math.pi / 2.0
        ps = PoseStamped()
        ps.header.frame_id = frame_id
        ps.header.stamp = stamp
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation = yaw_to_quat(yaw)
        poses.append(ps)
    return poses


def path_msg_to_points(path: Path) -> list[list[float]]:
    return [[float(p.pose.position.x), float(p.pose.position.y)] for p in path.poses]


class Uc02Nav2Follow(Node):
    def __init__(
        self,
        mode: str,
        step_m: float,
        auto_if_released: bool,
        lookahead_m: float,
        check_hz: float,
        stuck_min_dist_m: float,
        stuck_period_s: float,
        robot_radius_m: float,
        backup_m: float,
        spin_rad: float,
        body_length_m: float,
        escape_min_clear_m: float,
        map_topic: str,
        scan_topic: str,
        events_topic: str,
    ):
        super().__init__("uc02_nav2_follow")
        self.mode = mode
        self.step_m = step_m
        self.auto_if_released = auto_if_released
        self.lookahead_m = float(lookahead_m)
        self.check_period = 1.0 / max(check_hz, 0.2)
        self.stuck_min_dist_m = float(stuck_min_dist_m)
        self.stuck_period_s = float(stuck_period_s)
        self.robot_radius_m = float(robot_radius_m)
        self.backup_m = float(backup_m)
        self.spin_rad = float(spin_rad)
        self.body_length_m = float(body_length_m)
        self.escape_min_clear_m = float(escape_min_clear_m)
        self.map_topic = map_topic
        self.scan_topic = scan_topic
        self.events_topic = events_topic

        self._cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._ref: Optional[dict[str, Any]] = None
        self._following = False
        self._followed_keys: set[str] = set()
        self._goal_handle = None
        self._cancel_requested = False
        self._pending_release: Optional[tuple[str, str]] = None
        self._odom_xy: Optional[tuple[float, float]] = None
        self._odom_yaw: Optional[float] = None
        self._fused_map: Optional[OccupancyGrid] = None
        self._scan: Optional[LaserScan] = None
        # Soft keep-out disks (preference only) + temporary plan-time inflation.
        self._keepouts: list[tuple[float, float, float]] = []
        self._clearance_level = 0
        self._final_target: Optional[dict[str, Any]] = None
        self._confirmed_qr: Optional[dict[str, Any]] = None
        self._base_global_inflation = 0.28
        self._base_local_inflation = 0.35
        self._base_nav_robot_radius = 0.25
        self._plan_global_inflation = 0.55  # ~2× baseline; planning only
        self._post_reverse_settle_s = 1.0
        # Do not treat "just started / still accelerating" as stuck.
        self._stuck_grace_s = 6.0
        # After a new FollowPath is accepted, skip path-blocked cancels briefly so
        # Euclidean checks that still disagree with Nav2 cannot instant-loop.
        self._block_cancel_grace_s = 3.0
        self.create_timer(0.5, self._tick_pending, callback_group=self._cb)

        latch_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        volatile_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(
            String, "/uc09/ref_path", self._on_ref_path, latch_qos, callback_group=self._cb
        )
        self.create_subscription(
            String, "/uc10/cmd", self._on_cmd, volatile_qos, callback_group=self._cb
        )
        self.create_subscription(
            String, "/uc10/state", self._on_state, volatile_qos, callback_group=self._cb
        )
        self.create_subscription(
            String,
            "/uc07/confirmed_target",
            self._on_confirmed_qr,
            volatile_qos,
            callback_group=self._cb,
        )
        self.create_subscription(
            String, "/uc07/detection", self._on_confirmed_qr, volatile_qos, callback_group=self._cb
        )
        self.create_subscription(
            Odometry, "/ugv/odom", self._on_odom, volatile_qos, callback_group=self._cb
        )
        self.create_subscription(
            OccupancyGrid, map_topic, self._on_fused_map, latch_qos, callback_group=self._cb
        )
        scan_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            LaserScan, scan_topic, self._on_scan, scan_qos, callback_group=self._cb
        )
        self.state_pub = self.create_publisher(String, "/uc02/state", volatile_qos)
        self.path_pub = self.create_publisher(Path, "/uc02/follow_path", latch_qos)
        self.event_pub = self.create_publisher(String, events_topic, volatile_qos)

        self._follow_client = ActionClient(
            self, FollowPath, "follow_path", callback_group=self._cb
        )
        self._through_client = ActionClient(
            self, NavigateThroughPoses, "navigate_through_poses", callback_group=self._cb
        )
        self._compute_client = ActionClient(
            self, ComputePathToPose, "compute_path_to_pose", callback_group=self._cb
        )
        self._backup_client = ActionClient(self, BackUp, "backup", callback_group=self._cb)
        self._spin_client = ActionClient(self, Spin, "spin", callback_group=self._cb)
        self._clear_local = self.create_client(
            ClearEntireCostmap,
            "/local_costmap/clear_entirely_local_costmap",
            callback_group=self._cb,
        )
        self._clear_global = self.create_client(
            ClearEntireCostmap,
            "/global_costmap/clear_entirely_global_costmap",
            callback_group=self._cb,
        )
        self._set_global_params = self.create_client(
            SetParameters,
            "/global_costmap/global_costmap/set_parameters",
            callback_group=self._cb,
        )
        self._set_local_params = self.create_client(
            SetParameters,
            "/local_costmap/local_costmap/set_parameters",
            callback_group=self._cb,
        )

        self._publish_state("idle", "waiting for RELEASE_CMD + /uc09/ref_path")
        self.get_logger().info(
            f"uc02_nav2_follow ready mode={self.mode} step_m={self.step_m} "
            f"lookahead={self.lookahead_m} map={self.map_topic} scan={self.scan_topic} "
            f"body_length={self.body_length_m} auto_if_released={self.auto_if_released}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._odom_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        self._odom_yaw = quat_to_yaw(msg.pose.pose.orientation)

    def _on_scan(self, msg: LaserScan) -> None:
        with self._lock:
            self._scan = msg

    def _on_fused_map(self, msg: OccupancyGrid) -> None:
        with self._lock:
            self._fused_map = msg

    def _publish_state(self, status: str, detail: str, **extra: Any) -> None:
        payload = {
            "cmd": "UC02_STATE",
            "status": status,
            "detail": detail,
            "mode": self.mode,
            "following": self._following,
            **extra,
        }
        if self._ref:
            payload["path_id"] = self._ref.get("path_id")
            payload["n_points"] = self._ref.get("n_points") or len(self._ref.get("points") or [])
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.state_pub.publish(msg)

    def _publish_event(self, event_type: str, **extra: Any) -> None:
        payload = {"type": event_type, "t": time.time(), **extra}
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.event_pub.publish(msg)

    def _on_ref_path(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warn(f"bad ref_path JSON: {exc}")
            return
        points = data.get("points") or []
        if len(points) < 2:
            self.get_logger().warn("ref_path has <2 points — ignore")
            return
        path_id = str(data.get("path_id") or "")
        with self._lock:
            prev_id = str((self._ref or {}).get("path_id") or "")
            self._ref = data
        if path_id != prev_id:
            self.get_logger().info(
                f"latched ref_path path_id={path_id} n={len(points)} "
                f"len_m={data.get('length_m')}"
            )
            self._publish_state("ref_ready", "reference path latched")

    def _on_cmd(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        cmd = str(data.get("cmd") or "").upper()
        if cmd != "RELEASE_CMD":
            return
        self.get_logger().info("RELEASE_CMD received — start follow")
        self._try_start(trigger="RELEASE_CMD", mission_id=str(data.get("mission_id") or ""))

    def _on_confirmed_qr(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(data, dict):
            return
        if data.get("x") is None or data.get("y") is None:
            return
        src = str(data.get("xy_source") or "")
        if src in ("uav_placeholder", "none", "venue_map_prior"):
            return
        with self._lock:
            self._confirmed_qr = {
                "x": float(data["x"]),
                "y": float(data["y"]),
                "content": str(data.get("content") or data.get("target_id") or ""),
                "xy_source": src or "qr",
            }

    def _on_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        ft = data.get("final_target")
        if isinstance(ft, dict):
            with self._lock:
                self._final_target = dict(ft)
        if not self.auto_if_released:
            return
        p3 = data.get("p3") or {}
        if str(p3.get("status") or "").lower() != "released":
            return
        mission_id = str(p3.get("mission_id") or "")
        key = mission_id or str((p3.get("ref_path") or {}).get("path_id") or "released")
        with self._lock:
            if key in self._followed_keys or self._following or self._pending_release:
                return
            self._followed_keys.add(key)
            self._pending_release = ("STATE_RELEASED", mission_id)
        self.get_logger().info(
            f"/uc10/state shows p3 already released ({key}) — queue follow once"
        )

    def _try_start(self, trigger: str, mission_id: str = "") -> None:
        with self._lock:
            if self._following:
                self.get_logger().warn("already following — ignore new trigger")
                return
            ref = dict(self._ref) if self._ref else None
        if not ref:
            self.get_logger().warn("RELEASE but no /uc09/ref_path yet — wait")
            self._publish_state("waiting_path", "RELEASE seen; waiting for ref_path")
            with self._lock:
                self._pending_release = (trigger, mission_id)
            return
        path_id = str(ref.get("path_id") or "ref")
        key = f"{mission_id}:{path_id}" if (mission_id and trigger == "RELEASE_CMD") else (
            mission_id or path_id
        )
        with self._lock:
            if trigger == "RELEASE_CMD" and key in self._followed_keys and not self._following:
                self._followed_keys.discard(key)
            if key in self._followed_keys and self._following:
                self.get_logger().info(f"already following {key} — skip")
                return
            if self._following:
                self.get_logger().warn("already following — ignore new trigger")
                return
            self._following = True
            self._followed_keys.add(key)
            self._pending_release = None
            self._cancel_requested = False

        threading.Thread(
            target=self._run_follow,
            args=(ref, trigger, key),
            daemon=True,
            name="uc02-follow",
        ).start()

    def _tick_pending(self) -> None:
        with self._lock:
            pending = self._pending_release
            busy = self._following
            has_ref = self._ref is not None
        if pending and has_ref and not busy:
            trigger, mission_id = pending
            self._try_start(trigger=trigger, mission_id=mission_id)

    # --- map / path collision helpers -------------------------------------------------

    def _cell_occupied(
        self, grid: OccupancyGrid, x: float, y: float, radius_m: Optional[float] = None
    ) -> bool:
        """True if an occupied cell center is within radius of (x, y).

        Match Nav2 global robot_radius (0.25 m) by default: Euclidean distance
        to cell centers, not a ceil(r/res) index disk.
        """
        info = grid.info
        res = float(info.resolution)
        if res <= 0.0:
            return False
        ox = float(info.origin.position.x)
        oy = float(info.origin.position.y)
        col = int(math.floor((x - ox) / res))
        row = int(math.floor((y - oy) / res))
        w = int(info.width)
        h = int(info.height)
        if col < 0 or row < 0 or col >= w or row >= h:
            return False
        r = float(self.robot_radius_m if radius_m is None else radius_m)
        # Neighbor window only; final decision is Euclidean to cell center.
        r_cells = max(1, int(math.ceil(r / res)) + 1)
        r2 = r * r
        for dc in range(-r_cells, r_cells + 1):
            for dr in range(-r_cells, r_cells + 1):
                cc = col + dc
                rr = row + dr
                if cc < 0 or rr < 0 or cc >= w or rr >= h:
                    continue
                v = int(grid.data[rr * w + cc])
                if v < 50:
                    continue
                cx = ox + (cc + 0.5) * res
                cy = oy + (rr + 0.5) * res
                dx = x - cx
                dy = y - cy
                if dx * dx + dy * dy < r2:
                    return True
        return False

    def _check_radius_m(self) -> float:
        return float(self.robot_radius_m)

    def _add_keepout(self, xy: tuple[float, float]) -> None:
        r = float(self.robot_radius_m) * 1.5
        # Merge if overlapping an existing disk strongly.
        for i, (kx, ky, kr) in enumerate(self._keepouts):
            if math.hypot(xy[0] - kx, xy[1] - ky) < max(kr, r) * 0.5:
                self._keepouts[i] = (kx, ky, max(kr, r))
                self.get_logger().info(
                    f"keepout merge ({kx:.2f},{ky:.2f}) r={max(kr, r):.2f}"
                )
                return
        self._keepouts.append((float(xy[0]), float(xy[1]), r))
        self.get_logger().info(
            f"keepout add ({xy[0]:.2f},{xy[1]:.2f}) r={r:.2f}"
        )

    def _point_in_keepout(self, x: float, y: float) -> bool:
        for kx, ky, kr in self._keepouts:
            if math.hypot(x - kx, y - ky) < kr:
                return True
        return False

    def _path_hits_keepout(
        self, points: list[list[float]], start_i: int = 0
    ) -> Optional[int]:
        for i in range(start_i, len(points)):
            if self._point_in_keepout(float(points[i][0]), float(points[i][1])):
                return i
        return None

    def _double_param(self, name: str, value: float) -> Parameter:
        return Parameter(
            name=name,
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)),
        )

    def _set_costmap_params(self, client, params: list[Parameter], label: str) -> bool:
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn(f"set_parameters ({label}) not ready")
            return False
        req = SetParameters.Request()
        req.parameters = params
        fut = client.call_async(req)
        res = self._wait_future(fut, 5.0)
        if res is None:
            self.get_logger().warn(f"set_parameters ({label}) timeout")
            return False
        return True

    def _apply_plan_inflation(self) -> None:
        """Planning-only: global inflation 0.28 → 0.55. Local / robot_radius unchanged."""
        g_inf = float(self._plan_global_inflation)
        self.get_logger().info(
            f"plan inflation apply global_inf={g_inf:.2f} "
            f"(baseline={self._base_global_inflation:.2f}; local untouched)"
        )
        self._set_costmap_params(
            self._set_global_params,
            [self._double_param("inflation_layer.inflation_radius", g_inf)],
            "global",
        )
        self._clear_costmaps()
        time.sleep(0.2)

    def _restore_plan_inflation(self) -> None:
        self.get_logger().info(
            f"plan inflation restore global_inf={self._base_global_inflation:.2f}"
        )
        self._set_costmap_params(
            self._set_global_params,
            [
                self._double_param(
                    "inflation_layer.inflation_radius", self._base_global_inflation
                ),
            ],
            "global",
        )
        self._clear_costmaps()

    def _path_blocked(
        self, points: list[list[float]], start_i: int = 0
    ) -> Optional[int]:
        """Return index of first blocked point ahead, or None."""
        with self._lock:
            grid = self._fused_map
        if grid is None or not points:
            return None
        radius = self._check_radius_m()
        # Only check lookahead corridor ahead of robot (no +1 m pad).
        if self._odom_xy is not None:
            rx, ry = self._odom_xy
            best_i = start_i
            best_d = float("inf")
            for i in range(start_i, len(points)):
                d = math.hypot(float(points[i][0]) - rx, float(points[i][1]) - ry)
                if d < best_d:
                    best_d = d
                    best_i = i
            start_i = best_i
        traveled = 0.0
        for i in range(start_i, len(points)):
            if i > start_i:
                traveled += math.hypot(
                    float(points[i][0]) - float(points[i - 1][0]),
                    float(points[i][1]) - float(points[i - 1][1]),
                )
            if traveled > self.lookahead_m:
                break
            px, py = float(points[i][0]), float(points[i][1])
            if self._point_in_keepout(px, py):
                return i
            if self._cell_occupied(grid, px, py, radius_m=radius):
                return i
        return None

    def _find_rejoin_index(
        self, orange: list[list[float]], from_i: int, min_skip_m: Optional[float] = None
    ) -> int:
        """First free orange point at least min_skip_m past from_i (or end)."""
        with self._lock:
            grid = self._fused_map
        if not orange:
            return 0
        skip = float(self.lookahead_m if min_skip_m is None else min_skip_m)
        radius = self._check_radius_m()
        from_i = max(0, min(from_i, len(orange) - 1))
        traveled = 0.0
        for i in range(from_i, len(orange)):
            if i > from_i:
                traveled += math.hypot(
                    float(orange[i][0]) - float(orange[i - 1][0]),
                    float(orange[i][1]) - float(orange[i - 1][1]),
                )
            if traveled < skip:
                continue
            px, py = float(orange[i][0]), float(orange[i][1])
            if self._point_in_keepout(px, py):
                continue
            if grid is None or not self._cell_occupied(grid, px, py, radius_m=radius):
                return i
        # Fall back to last free point past skip if possible.
        for i in range(len(orange) - 1, from_i - 1, -1):
            px, py = float(orange[i][0]), float(orange[i][1])
            if self._point_in_keepout(px, py):
                continue
            if grid is None or not self._cell_occupied(grid, px, py, radius_m=radius):
                return i
        return len(orange) - 1

    # --- follow / recover -------------------------------------------------------------

    def _run_follow(self, ref: dict[str, Any], trigger: str, key: str) -> None:
        self._keepouts = []
        self._clearance_level = 0
        orange = [[float(p[0]), float(p[1])] for p in (ref.get("points") or [])]
        frame_id = str(ref.get("frame_id") or "map")
        t0 = time.time()
        while self._odom_xy is None and time.time() - t0 < 5.0:
            time.sleep(0.05)
        raw_n = len(orange)
        if self._odom_xy is not None:
            orange = prune_from_nearest(orange, self._odom_xy[0], self._odom_xy[1])

        if self.mode == "through_poses":
            stamp = self.get_clock().now().to_msg()
            path = points_to_path(orange, frame_id, stamp, self.step_m)
            self.path_pub.publish(path)
            self._publish_state(
                "following",
                f"sending {self.mode}",
                trigger=trigger,
                dense_poses=len(path.poses),
                key=key,
                pruned_from=raw_n,
                pruned_to=len(orange),
            )
            ok, detail = self._send_through_poses(orange, frame_id, stamp)
            with self._lock:
                self._following = False
                if not ok and trigger == "RELEASE_CMD":
                    self._followed_keys.discard(key)
            self._publish_state(
                "arrived" if ok else "failed", detail, trigger=trigger, key=key
            )
            return

        exec_points = densify_points(orange, self.step_m)
        replan_count = 0
        max_replans = 20  # fuse only; daily stuck must not exit on soft replan fails
        ok = False
        detail = ""

        self._publish_state(
            "following",
            f"sending FollowPath",
            trigger=trigger,
            dense_poses=len(exec_points),
            key=key,
            pruned_from=raw_n,
            pruned_to=len(orange),
        )
        self.get_logger().info(
            f"follow start mode={self.mode} raw={raw_n} pruned={len(orange)} "
            f"dense={len(exec_points)} path_id={ref.get('path_id')} trigger={trigger}"
        )

        soft_retries = 0
        max_soft_retries = 2
        try:
            while replan_count <= max_replans:
                if self._odom_xy is not None:
                    exec_points = prune_from_nearest(
                        exec_points, self._odom_xy[0], self._odom_xy[1]
                    )
                stamp = self.get_clock().now().to_msg()
                path = points_to_path(exec_points, frame_id, stamp, self.step_m)
                # points_to_path densifies again; use those poses as exec.
                exec_points = path_msg_to_points(path)
                if len(exec_points) < 2:
                    # Soft rebuild from orange — do not exit follow on prune emptiness.
                    self.get_logger().warn("exec path <2 poses after prune; rebuild orange")
                    if self._odom_xy is not None:
                        exec_points = densify_points(
                            prune_from_nearest(
                                orange, self._odom_xy[0], self._odom_xy[1]
                            ),
                            self.step_m,
                        )
                    else:
                        exec_points = densify_points(orange, self.step_m)
                    replan_count += 1
                    if len(exec_points) < 2:
                        detail = "exec path <2 poses after prune"
                        ok = False
                        break
                    continue
                self.path_pub.publish(path)

                status, detail, reason = self._follow_with_monitor(path, exec_points)
                if status == "succeeded":
                    ok = True
                    detail = "FollowPath succeeded"
                    self._keepouts = []
                    self._clearance_level = 0
                    break

                # Immediate abort (often "0 poses") at start: soft clear/retry
                # WITHOUT Backup/Spin — that dance kept the robot on the pad and
                # tripped sitrep STUCK while still at the start pose.
                if reason == "follow_aborted" and soft_retries < max_soft_retries:
                    soft_retries += 1
                    self.get_logger().warn(
                        f"FollowPath aborted ({detail}); soft retry "
                        f"{soft_retries}/{max_soft_retries} (clear local only)"
                    )
                    self._clear_local_only()
                    time.sleep(0.5)
                    # Rebuild from orange (not the failed detour).
                    if self._odom_xy is not None:
                        exec_points = densify_points(
                            prune_from_nearest(
                                orange, self._odom_xy[0], self._odom_xy[1]
                            ),
                            self.step_m,
                        )
                    else:
                        exec_points = densify_points(orange, self.step_m)
                    continue

                if reason in ("obstacle_on_path", "stuck", "follow_aborted"):
                    replan_count += 1
                    if replan_count > max_replans:
                        detail = f"replan budget exhausted ({max_replans})"
                        ok = False
                        break
                    recovered, new_exec, detail = self._recover_and_replan(
                        orange, exec_points, frame_id, reason
                    )
                    if recovered and new_exec is not None and len(new_exec) >= 2:
                        exec_points = new_exec
                        soft_retries = 0
                        continue
                    # Soft continue: never exit follow loop on keep-out/replan miss.
                    self.get_logger().warn(
                        f"recover soft-continue ({detail}); rebuild from orange"
                    )
                    self._restore_plan_inflation()
                    self._clear_local_only()
                    time.sleep(0.5)
                    if self._odom_xy is not None:
                        exec_points = densify_points(
                            prune_from_nearest(
                                orange, self._odom_xy[0], self._odom_xy[1]
                            ),
                            self.step_m,
                        )
                    else:
                        exec_points = densify_points(orange, self.step_m)
                    soft_retries = 0
                    continue

                ok = False
                break
        except Exception as exc:  # noqa: BLE001
            detail = f"exception: {exc}"
            self.get_logger().error(detail)
            ok = False
            try:
                self._restore_plan_inflation()
            except Exception:  # noqa: BLE001
                pass

        qr_extra: dict[str, Any] = {}
        if ok:
            qr_ok, qr_detail, qr_extra = self._run_qr_leg(frame_id)
            if not qr_ok:
                ok = False
                detail = qr_detail
            else:
                detail = f"{detail}; {qr_detail}"

        with self._lock:
            self._following = False
            if not ok and trigger == "RELEASE_CMD":
                self._followed_keys.discard(key)
        status = "arrived" if ok else "failed"
        self._publish_state(
            status,
            detail,
            trigger=trigger,
            key=key,
            replan_count=replan_count,
            **qr_extra,
        )
        self.get_logger().info(f"follow done status={status} detail={detail}")

    def _resolve_qr_xy(self, wait_s: float = 15.0) -> Optional[tuple[float, float, str]]:
        """Prefer confirmed/detected QR xy; fall back to final_target preset."""
        t0 = time.time()
        while time.time() - t0 < wait_s:
            with self._lock:
                conf = dict(self._confirmed_qr) if self._confirmed_qr else None
                ft = dict(self._final_target) if self._final_target else None
            if conf is not None:
                return conf["x"], conf["y"], str(conf.get("xy_source") or "confirmed")
            if ft is not None:
                dx, dy = ft.get("detected_x"), ft.get("detected_y")
                if dx is not None and dy is not None:
                    return float(dx), float(dy), str(ft.get("xy_source") or "final_detected")
            time.sleep(0.2)
        with self._lock:
            ft = dict(self._final_target) if self._final_target else None
        if ft is not None:
            px, py = ft.get("preset_x"), ft.get("preset_y")
            if px is not None and py is not None:
                self.get_logger().warn(
                    "QR leg using final_target preset xy (no confirmed detection yet)"
                )
                return float(px), float(py), "final_preset"
        return None

    def _synthetic_orange_to_qr(self, gx: float, gy: float) -> list[list[float]]:
        if self._odom_xy is None:
            return [[gx, gy], [gx + 0.05, gy]]
        x0, y0 = self._odom_xy
        return [[x0, y0], [gx, gy]]

    def _run_qr_leg(self, frame_id: str) -> tuple[bool, str, dict[str, Any]]:
        """After orange end: replan + FollowPath to this-run QR center (UAV final)."""
        self._publish_state("to_qr", "resolving final QR goal for second leg")
        resolved = self._resolve_qr_xy(wait_s=20.0)
        if resolved is None:
            return False, "QR leg failed: no final/confirmed QR xy", {}
        gx, gy, src = resolved
        extra = {"qr_goal": [gx, gy], "qr_xy_source": src}
        self.get_logger().info(f"QR leg goal=({gx:.3f},{gy:.3f}) source={src}")
        self._publish_state(
            "to_qr", f"planning to QR ({gx:.2f},{gy:.2f})", **extra
        )

        if self._odom_xy is not None and self._odom_yaw is not None:
            bearing = math.atan2(gy - self._odom_xy[1], gx - self._odom_xy[0])
            yaw_rel = wrap_pi(bearing - self._odom_yaw)
            if abs(yaw_rel) >= 0.08:
                self._do_spin(yaw_rel)
            self._clear_local_only()
            time.sleep(float(self._post_reverse_settle_s))

        stamp = self.get_clock().now().to_msg()
        detour, err = self._compute_path_to([gx, gy], frame_id, stamp)
        if detour is None:
            self._clear_local_only()
            time.sleep(0.3)
            stamp = self.get_clock().now().to_msg()
            detour, err = self._compute_path_to([gx, gy], frame_id, stamp)
        if detour is None:
            if self._odom_xy is not None and math.hypot(
                self._odom_xy[0] - gx, self._odom_xy[1] - gy
            ) < 0.6:
                return True, f"QR leg near QR without plan source={src}", extra
            return False, f"QR leg plan failed: {err}", extra

        exec_points = path_msg_to_points(detour)
        stamp = self.get_clock().now().to_msg()
        path = points_to_path(exec_points, frame_id, stamp, self.step_m)
        exec_points = path_msg_to_points(path)
        self.path_pub.publish(path)
        self._publish_event(
            "path_replanned",
            reason="to_qr",
            n_total=len(path.poses),
            qr_goal=[gx, gy],
            qr_xy_source=src,
        )

        orange_qr = self._synthetic_orange_to_qr(gx, gy)
        replan_count = 0
        max_replans = 12
        while replan_count <= max_replans:
            if self._odom_xy is not None:
                exec_points = prune_from_nearest(
                    exec_points, self._odom_xy[0], self._odom_xy[1]
                )
            if len(exec_points) < 2:
                if self._odom_xy is not None and math.hypot(
                    self._odom_xy[0] - gx, self._odom_xy[1] - gy
                ) < 0.6:
                    return True, f"QR leg arrived near QR source={src}", extra
                # Soft rebuild toward QR — do not exit on empty prune alone.
                exec_points = densify_points(orange_qr, self.step_m)
                replan_count += 1
                continue
            stamp = self.get_clock().now().to_msg()
            path = points_to_path(exec_points, frame_id, stamp, self.step_m)
            exec_points = path_msg_to_points(path)
            self.path_pub.publish(path)
            self._publish_state(
                "following",
                "FollowPath to QR center",
                reason="to_qr",
                **extra,
            )
            status, detail, reason = self._follow_with_monitor(path, exec_points)
            if status == "succeeded":
                return True, f"QR leg FollowPath ok source={src}", extra
            if reason in ("obstacle_on_path", "stuck", "follow_aborted"):
                replan_count += 1
                if replan_count > max_replans:
                    return False, f"QR leg replan budget exhausted ({max_replans})", extra
                recovered, new_exec, rdetail = self._recover_and_replan(
                    orange_qr, exec_points, frame_id, reason
                )
                if recovered and new_exec is not None and len(new_exec) >= 2:
                    exec_points = new_exec
                    continue
                # Soft continue: inflate-plan direct to QR.
                self.get_logger().warn(f"QR recover soft-continue ({rdetail})")
                if reason == "stuck":
                    self._do_escape_reverse()
                    time.sleep(float(self._post_reverse_settle_s))
                applied = False
                try:
                    self._apply_plan_inflation()
                    applied = True
                    stamp = self.get_clock().now().to_msg()
                    detour, err = self._compute_path_to([gx, gy], frame_id, stamp)
                finally:
                    if applied:
                        self._restore_plan_inflation()
                if detour is None:
                    self._clear_local_only()
                    time.sleep(0.2)
                    continue
                exec_points = path_msg_to_points(detour)
                yaw_rel = self._prefer_yaw_from_path(exec_points)
                if yaw_rel is not None and abs(yaw_rel) >= 0.08:
                    self._do_spin(yaw_rel)
                continue
            return False, f"QR leg failed: {detail}", extra
        return False, "QR leg failed", extra

    def _follow_with_monitor(
        self, path: Path, exec_points: list[list[float]]
    ) -> tuple[str, str, str]:
        """Send FollowPath; watch for obstacle intersection or stuck.

        Returns (status, detail, reason) where status is succeeded|failed|interrupted.
        """
        if not self._follow_client.wait_for_server(timeout_sec=30.0):
            return "failed", "follow_path action server not ready", "follow_aborted"
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = "FollowPath"
        goal.goal_checker_id = "general_goal_checker"
        send_future = self._follow_client.send_goal_async(goal)
        goal_handle = self._wait_future(send_future, 30.0)
        if goal_handle is None or not goal_handle.accepted:
            return "failed", "FollowPath goal rejected", "follow_aborted"
        self._goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        last_check = time.time()
        follow_started = time.time()
        last_move_check = time.time()
        stuck_anchor = self._odom_xy

        while not result_future.done():
            now = time.time()
            if now - last_check >= self.check_period:
                last_check = now
                # Cool-down: let MPPI run before self-cancel on path-blocked.
                if (now - follow_started) >= self._block_cancel_grace_s:
                    blocked_i = self._path_blocked(exec_points)
                    if blocked_i is not None:
                        self.get_logger().warn(
                            f"path blocked at idx={blocked_i} — cancel FollowPath for replan"
                        )
                        goal_handle.cancel_goal_async()
                        self._wait_future(result_future, 10.0)
                        return (
                            "interrupted",
                            f"obstacle at path[{blocked_i}]",
                            "obstacle_on_path",
                        )

            # Grace: MPPI needs a few seconds to start moving from the pad.
            if (now - follow_started) >= self._stuck_grace_s and (
                now - last_move_check
            ) >= self.stuck_period_s:
                last_move_check = now
                xy = self._odom_xy
                if xy is not None and stuck_anchor is not None:
                    dist = math.hypot(xy[0] - stuck_anchor[0], xy[1] - stuck_anchor[1])
                    if dist < self.stuck_min_dist_m:
                        self.get_logger().warn(
                            f"stuck: moved {dist:.3f} m in {self.stuck_period_s:.1f}s"
                        )
                        goal_handle.cancel_goal_async()
                        self._wait_future(result_future, 10.0)
                        return "interrupted", f"stuck dist={dist:.3f}", "stuck"
                    stuck_anchor = xy
                elif xy is not None:
                    stuck_anchor = xy
            time.sleep(0.05)

        result = result_future.result()
        status = int(getattr(result, "status", 0))
        if status == 4:
            return "succeeded", "FollowPath succeeded", ""
        return "failed", f"FollowPath finished status={status}", "follow_aborted"

    def _recover_and_replan(
        self,
        orange: list[list[float]],
        exec_points: list[list[float]],
        frame_id: str,
        reason: str,
    ) -> tuple[bool, Optional[list[list[float]]], str]:
        """reverse → sleep 1s → inflate 0.55 plan → restore → face new path.

        Keep-out is preference only; plan failures return False for soft-continue
        in the follow loop (must not end the mission).
        """
        del exec_points  # rebuild from orange + detour
        self._publish_state("recovering", f"replan ({reason})")
        stuck_xy = self._odom_xy
        self._clearance_level = min(int(self._clearance_level) + 1, 5)
        if stuck_xy is not None and reason in ("stuck", "obstacle_on_path"):
            self._add_keepout(stuck_xy)

        # 1) Reverse on stuck (short fallback still counts as reverse phase done).
        if reason == "stuck":
            self._do_escape_reverse()
        elif reason in ("obstacle_on_path", "follow_aborted"):
            # Light reverse optional: skip full body reverse on mere graze/abort.
            pass

        # 2) Fixed settle after reverse (or before inflate on graze).
        settle = float(self._post_reverse_settle_s)
        self.get_logger().info(f"recover settle {settle:.1f}s before inflate plan")
        time.sleep(settle)

        skip_m = self.lookahead_m * 2.0  # farther rejoin under fat inflation
        applied = False
        path: Optional[Path] = None
        path_pts: Optional[list[list[float]]] = None
        detour_pts: Optional[list[list[float]]] = None
        suffix: list[list[float]] = []
        rejoin_i = 0
        fail_detail = ""
        try:
            # 3) Temp global inflation 0.28 → 0.55 (local / robot_radius untouched).
            self._apply_plan_inflation()
            applied = True

            if self._odom_xy is not None:
                orange_now = prune_from_nearest(
                    orange, self._odom_xy[0], self._odom_xy[1]
                )
            else:
                orange_now = list(orange)
            if len(orange_now) < 1:
                fail_detail = "no orange left to rejoin"
            else:
                blocked_i = self._path_blocked(orange_now) or 0
                err = ""
                for attempt, mult in enumerate((1.0, 1.5, 2.5, 4.0), start=1):
                    rejoin_i = self._find_rejoin_index(
                        orange_now, blocked_i, min_skip_m=skip_m * mult
                    )
                    goal_xy = orange_now[rejoin_i]
                    stamp = self.get_clock().now().to_msg()
                    detour, err = self._compute_path_to(goal_xy, frame_id, stamp)
                    if detour is None:
                        self.get_logger().warn(
                            f"ComputePathToPose failed ({err}); attempt={attempt}"
                        )
                        self._clear_local_only()
                        time.sleep(0.2)
                        continue
                    detour_pts = path_msg_to_points(detour)
                    hit = self._path_hits_keepout(detour_pts)
                    if hit is not None:
                        self.get_logger().warn(
                            f"detour hits keepout at idx={hit}; farther rejoin "
                            f"(attempt={attempt}, soft preference)"
                        )
                        # Prefer farther; last attempt accepts path anyway.
                        if attempt < 4:
                            continue
                    break

                if detour_pts is None:
                    fail_detail = f"replan failed: {err}"
                else:
                    suffix = orange_now[rejoin_i:]
                    if detour_pts and suffix:
                        if math.hypot(
                            detour_pts[-1][0] - suffix[0][0],
                            detour_pts[-1][1] - suffix[0][1],
                        ) < 0.15:
                            suffix = suffix[1:]
                    while suffix and self._point_in_keepout(
                        float(suffix[0][0]), float(suffix[0][1])
                    ):
                        suffix = suffix[1:]
                    new_exec = detour_pts + suffix
                    if len(new_exec) < 2:
                        fail_detail = "replan produced <2 points"
                        detour_pts = None
                    else:
                        stamp = self.get_clock().now().to_msg()
                        path = points_to_path(new_exec, frame_id, stamp, self.step_m)
                        path_pts = path_msg_to_points(path)
        finally:
            # 5) Always restore baseline inflation before face / FollowPath.
            if applied:
                self._restore_plan_inflation()

        if path is None or path_pts is None or detour_pts is None:
            return False, None, fail_detail or "replan failed"

        # 6) Spin nose toward the *new* planned path (after restore).
        yaw_rel = self._prefer_yaw_from_path(path_pts)
        if yaw_rel is not None and abs(yaw_rel) >= 0.08:
            self.get_logger().info(
                f"recover face new path yaw_rel={yaw_rel:.2f} rad"
            )
            self._do_spin(yaw_rel)

        # 7) Ready for FollowPath resume by caller.
        self.path_pub.publish(path)
        self._publish_event(
            "path_replanned",
            reason=reason,
            lookahead_m=self.lookahead_m,
            rejoin_i=rejoin_i,
            n_detour=len(detour_pts),
            n_total=len(path.poses),
            plan_inflation=self._plan_global_inflation,
            keepouts=len(self._keepouts),
            face_yaw=yaw_rel,
        )
        self._publish_state(
            "following",
            "path_replanned",
            event="path_replanned",
            reason=reason,
            lookahead_m=self.lookahead_m,
            dense_poses=len(path.poses),
        )
        self.get_logger().info(
            f"path_replanned reason={reason} detour={len(detour_pts)} "
            f"suffix={len(suffix)} total={len(path.poses)} "
            f"skip_m={skip_m:.2f} keepouts={len(self._keepouts)} "
            f"plan_inf={self._plan_global_inflation:.2f}"
        )
        return True, path_pts, "path_replanned"

    def _compute_path_to(
        self, goal_xy: list[float], frame_id: str, stamp
    ) -> tuple[Optional[Path], str]:
        if not self._compute_client.wait_for_server(timeout_sec=5.0):
            return None, "compute_path_to_pose server not ready"
        goal = ComputePathToPose.Goal()
        goal.planner_id = "GridBased"
        goal.use_start = False
        ps = PoseStamped()
        ps.header.frame_id = frame_id
        ps.header.stamp = stamp
        ps.pose.position.x = float(goal_xy[0])
        ps.pose.position.y = float(goal_xy[1])
        ps.pose.orientation = yaw_to_quat(0.0)
        goal.goal = ps
        fut = self._compute_client.send_goal_async(goal)
        gh = self._wait_future(fut, 10.0)
        if gh is None or not gh.accepted:
            return None, "ComputePathToPose rejected"
        res_fut = gh.get_result_async()
        res = self._wait_future(res_fut, 30.0)
        if res is None:
            return None, "ComputePathToPose timeout"
        status = int(getattr(res, "status", 0))
        result = getattr(res, "result", None)
        if status != 4 or result is None:
            err = getattr(result, "error_msg", "") if result else ""
            return None, f"ComputePathToPose status={status} {err}"
        path = result.path
        if path is None or len(path.poses) < 2:
            return None, "ComputePathToPose empty path"
        return path, "ok"

    def _latest_scan(self) -> Optional[LaserScan]:
        with self._lock:
            return self._scan

    def _scan_clear_depth(self, scan: LaserScan, angle: float, half_width: float) -> float:
        """Min finite range among rays within half_width of angle (rad)."""
        depths: list[float] = []
        for i, r in enumerate(scan.ranges):
            a = scan.angle_min + i * scan.angle_increment
            if abs(wrap_pi(a - angle)) > half_width:
                continue
            if r is None:
                continue
            rf = float(r)
            if math.isfinite(rf) and rf >= scan.range_min:
                depths.append(min(rf, float(scan.range_max)))
            elif rf == float("inf"):
                depths.append(float(scan.range_max))
        if not depths:
            return 0.0
        return float(min(depths))

    def _rear_clearance_m(self, scan: Optional[LaserScan]) -> float:
        if scan is None:
            return self.body_length_m
        # Behind the robot: |yaw| > ~2.4 rad (~138 deg).
        return max(0.0, self._scan_clear_depth(scan, math.pi, 0.7) - 0.15)

    def _prefer_yaw_from_path(self, points: list[list[float]]) -> Optional[float]:
        """Relative yaw (robot frame) to face the newly planned path tangent."""
        if self._odom_xy is None or self._odom_yaw is None or len(points) < 1:
            return None
        pts = prune_from_nearest(points, self._odom_xy[0], self._odom_xy[1])
        if len(pts) < 2:
            if not pts:
                return None
            target = pts[-1]
        else:
            traveled = 0.0
            target = pts[min(1, len(pts) - 1)]
            for i in range(1, len(pts)):
                traveled += math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
                target = pts[i]
                if traveled >= max(0.5, self.lookahead_m * 0.5):
                    break
        bearing = math.atan2(target[1] - self._odom_xy[1], target[0] - self._odom_xy[0])
        return wrap_pi(bearing - self._odom_yaw)

    def _prefer_yaw_robot(self, orange: list[list[float]]) -> Optional[float]:
        """Relative yaw to remaining orange (legacy helper; prefer _prefer_yaw_from_path)."""
        return self._prefer_yaw_from_path(orange)

    def _do_escape_reverse(self) -> None:
        """Stuck reverse only. Face + inflate plan happen in _recover_and_replan."""
        self._publish_event("escape_attempt", reason="stuck")
        self._publish_state("escaping", "尝试脱困", event="escape_attempt")
        self.get_logger().warn("escape_attempt: 尝试脱困")

        scan = self._latest_scan()
        rear = self._rear_clearance_m(scan)
        reverse_m = (
            min(self.body_length_m, rear) if rear > 0.05 else min(0.4, self.body_length_m)
        )
        reverse_m = max(0.25, reverse_m)
        self.get_logger().info(
            f"escape reverse={reverse_m:.2f} m "
            f"(body={self.body_length_m:.2f} rear={rear:.2f})"
        )
        if not self._do_backup(reverse_m):
            self.get_logger().warn(
                "escape: reverse Backup failed — short fallback, continue recover"
            )
            self._do_backup(self.backup_m)
        self._publish_event(
            "escape_attempt",
            phase="reverse_done",
            reverse_m=reverse_m,
        )
        self.get_logger().info("escape reverse done — settle then inflate plan")

    def _do_backup(self, dist_m: Optional[float] = None) -> bool:
        dist = float(self.backup_m if dist_m is None else dist_m)
        if dist <= 0.0:
            return False
        if not self._backup_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().warn("backup action not ready — skip")
            return False
        goal = BackUp.Goal()
        # Nav2 BackUp treats target.x as the distance to travel in −X (robot frame).
        goal.target = Point(x=abs(dist), y=0.0, z=0.0)
        goal.speed = 0.15
        allow = max(16, int(math.ceil(abs(dist) / 0.10)) + 4)
        goal.time_allowance = DurationMsg(sec=allow, nanosec=0)
        fut = self._backup_client.send_goal_async(goal)
        gh = self._wait_future(fut, 5.0)
        if gh is None or not gh.accepted:
            self.get_logger().warn("Backup rejected")
            return False
        res_fut = gh.get_result_async()
        res = self._wait_future(res_fut, float(allow + 8))
        if res is None:
            self.get_logger().warn(f"Backup timeout dist={dist} — cancel")
            try:
                gh.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass
            self._wait_future(res_fut, 3.0)
            return False
        status = int(getattr(res, "status", 0))
        if status != 4:
            self.get_logger().warn(f"Backup failed dist={dist} status={status}")
            return False
        self.get_logger().info(f"Backup done dist={dist}")
        return True

    def _do_spin(self, yaw: float) -> bool:
        if abs(yaw) < 1e-3:
            return True
        if not self._spin_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().warn("spin action not ready — skip")
            return False
        goal = Spin.Goal()
        goal.target_yaw = float(yaw)
        goal.time_allowance = DurationMsg(sec=10, nanosec=0)
        fut = self._spin_client.send_goal_async(goal)
        gh = self._wait_future(fut, 5.0)
        if gh is None or not gh.accepted:
            self.get_logger().warn("Spin rejected")
            return False
        res = self._wait_future(gh.get_result_async(), 15.0)
        status = int(getattr(res, "status", 0)) if res is not None else 0
        if status != 4:
            self.get_logger().warn(f"Spin failed yaw={yaw:.2f} status={status}")
            return False
        self.get_logger().info(f"Spin done yaw={yaw:.2f}")
        return True

    def _wait_future(self, fut, timeout_sec: float):
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout_sec:
                return None
            time.sleep(0.05)
        return fut.result()

    def _clear_local_only(self) -> None:
        if not self._clear_local.wait_for_service(timeout_sec=2.0):
            return
        fut = self._clear_local.call_async(ClearEntireCostmap.Request())
        self._wait_future(fut, 5.0)

    def _clear_costmaps(self) -> None:
        """Drop stale lethal cells so FollowPath can resume after a block."""
        for name, client in (
            ("local", self._clear_local),
            ("global", self._clear_global),
        ):
            if not client.wait_for_service(timeout_sec=2.0):
                self.get_logger().warn(f"clear {name} costmap service not ready")
                continue
            fut = client.call_async(ClearEntireCostmap.Request())
            res = self._wait_future(fut, 5.0)
            if res is None:
                self.get_logger().warn(f"clear {name} costmap timed out")
            else:
                self.get_logger().info(f"cleared {name} costmap")

    def _send_through_poses(
        self, points: list[list[float]], frame_id: str, stamp
    ) -> tuple[bool, str]:
        if not self._through_client.wait_for_server(timeout_sec=30.0):
            return False, "navigate_through_poses action server not ready"
        goal = NavigateThroughPoses.Goal()
        goal.poses = points_to_poses(points, frame_id, stamp)
        send_future = self._through_client.send_goal_async(goal)
        goal_handle = self._wait_future(send_future, 30.0)
        if goal_handle is None or not goal_handle.accepted:
            return False, "NavigateThroughPoses goal rejected"
        self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result = self._wait_future(result_future, 600.0)
        if result is None:
            goal_handle.cancel_goal_async()
            return False, "NavigateThroughPoses timeout 600s"
        status = int(getattr(result, "status", 0))
        if status == 4:
            return True, "NavigateThroughPoses succeeded"
        return False, f"NavigateThroughPoses finished status={status}"


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mode",
        choices=("follow_path", "through_poses"),
        default="follow_path",
        help="Nav2 action to use (default: follow_path on densified ref)",
    )
    parser.add_argument(
        "--step-m",
        type=float,
        default=0.25,
        help="Densify spacing for FollowPath (meters)",
    )
    parser.add_argument(
        "--no-auto-if-released",
        action="store_true",
        help="Do not auto-start when /uc10/state already shows released",
    )
    parser.add_argument("--lookahead-m", type=float, default=4.0)
    parser.add_argument("--check-hz", type=float, default=2.0)
    parser.add_argument("--stuck-min-dist-m", type=float, default=0.05)
    parser.add_argument("--stuck-period-s", type=float, default=2.0)
    parser.add_argument(
        "--robot-radius-m",
        type=float,
        default=0.25,
        help="Must match Nav2 global robot_radius (Euclidean block check)",
    )
    parser.add_argument("--backup-m", type=float, default=0.35)
    parser.add_argument("--spin-rad", type=float, default=0.7)
    parser.add_argument(
        "--body-length-m",
        type=float,
        default=1.0,
        help="Chassis length for Tier-2 stuck escape reverse (meters)",
    )
    parser.add_argument(
        "--escape-min-clear-m",
        type=float,
        default=0.7,
        help="Min LaserScan range to count a ray as free for escape sector",
    )
    parser.add_argument("--map-topic", default="/ugv/map_fused")
    parser.add_argument("--scan-topic", default="/ugv/scan")
    parser.add_argument("--events-topic", default="/ugv/map_events")
    args = parser.parse_args(argv)

    rclpy.init(args=None)
    node = Uc02Nav2Follow(
        mode=args.mode,
        step_m=args.step_m,
        auto_if_released=not args.no_auto_if_released,
        lookahead_m=args.lookahead_m,
        check_hz=args.check_hz,
        stuck_min_dist_m=args.stuck_min_dist_m,
        stuck_period_s=args.stuck_period_s,
        robot_radius_m=args.robot_radius_m,
        backup_m=args.backup_m,
        spin_rad=args.spin_rad,
        body_length_m=args.body_length_m,
        escape_min_clear_m=args.escape_min_clear_m,
        map_topic=args.map_topic,
        scan_topic=args.scan_topic,
        events_topic=args.events_topic,
    )
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
