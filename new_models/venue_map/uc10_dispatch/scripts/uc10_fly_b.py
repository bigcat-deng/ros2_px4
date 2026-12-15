#!/usr/bin/env python3
"""P2 flight executor for UAV B.

Node: /uc10_fly_b

On START (from /uc10/cmd, published by C): arm, take off to ~5 m, fly the
already-published temporary lawnmower coverage waypoints wp_id 1–13,
then fly to the *search-detected* map pose of the locked final QR
content (from /uc07, not known_targets priors), refine-align over the
sticker, and hover. Does not execute the land waypoint (after coverage),
does not disarm, does not land, and does not start P3. After align,
WP_REACHED(last_coverage=true) triggers uc08 map fuse. Coverage WPs
still dwell SCAN_DWELL_S for hover-style per-wp scans.

On ABORT: stop following the route and hover at the current position.
Does not fly to the land pad, does not return-to-pad.
Climb/takeoff has no duration timeout: keep climbing until cruise
altitude is reached, then continue coverage hover waypoints.

Frame lock (must): waypoints are Gazebo world ENU (frame_id=map).
PX4 local ENU is zeroed at pad 1. world = px4 + frame_off; setpoints
are converted back. Never send pad-1 world coordinates as PX4 setpoints.

Yaw follows the horizontal course of the active leg (nose along the
direction of travel). Climb and the pre-arm setpoint stream face the
first coverage waypoint. A fixed east heading is not used.

Control pattern is reused from nav2_hover_scan/flight.py (offboard, arm,
20 Hz setpoints, carrot, settle, hover) without importing that mission
runner, without PNG I/O, and without running scan/gapscan/all.

Publishers (this node only): /fmu/in/offboard_control_mode,
/fmu/in/trajectory_setpoint, /fmu/in/vehicle_command, /uc10/event.
Does not publish /ugv/cmd_vel. Does not occupy bare /map.
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path
from typing import Any, Optional

import rclpy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from uc10_common import (  # noqa: E402
    CMD_ABORT,
    CMD_START,
    EVENT_ABORTED,
    EVENT_WP_REACHED,
    dumps,
    load_yaml_config,
    parse_json_msg,
    enu_yaw_to_ned,
    horizontal_yaw_enu,
    ned_heading_to_enu,
    reliable_transient_local_qos,
    reliable_volatile_qos,
    ros_stamp,
    wrap_pi,
)
from uc10_gz import GzPoseReader  # noqa: E402

NAN = float("nan")

# Proven defaults from nav2_hover_scan/config_venue_25.yaml
ALT_ENU = 5.00
CRUISE_SPEED = 0.50
LOOKAHEAD = 1.20
ACCEPT_R = 0.15
SETTLE_SPEED = 0.08
SETTLE_HOLD_S = 0.8
# Hover at each coverage WP so uc08 can accumulate /lidar_down/points
# (must match uc08_map.yaml wp_scan_s; same as hover_scan_point record_s=6).
SCAN_DWELL_S = 6.0
# Post-route: approach detected QR xy, then refine-align before fuse hover.
ALIGN_ACCEPT_R = 0.35
ALIGN_HOLD_S = 2.0
ALIGN_TIMEOUT_S = 60.0
ALIGN_CENTER_PX = 90.0  # optical-center tolerance when center_px present
DETECT_TOPICS = ("/uc07/confirmed_target", "/uc07/detection")
RATE_HZ = 20.0
PRESTREAM_S = 2.0
CLIMB_RATE = 0.6
SAFE_XY = 18.0
SAFE_Z_MAX = 6.00
SAFE_Z_MIN_AIR = 4.50
GZ_TOPIC = "/world/venue_25/pose/info"
MODEL_NAME = "x500_depth_lidar_down_0"
# Estimated coverage: pad→wp1 ≈ 32 m, then 24×6.25 m at 0.5 m/s
# + ~0.8 s settle + SCAN_DWELL_S×13 ≈ 5–7 min. Do not abandon mid-flight.


def enu_to_ned(x, y, z):
    return (y, x, -z)


def ned_to_enu(xn, ye, zd):
    return (ye, xn, -zd)


def coverage_waypoints(route: dict[str, Any]) -> list[dict[str, Any]]:
    wps = list(route.get("waypoints") or [])
    out = []
    for wp in wps:
        try:
            wid = int(wp.get("wp_id"))
        except (TypeError, ValueError):
            continue
        if 1 <= wid <= 13:
            out.append(wp)
    out.sort(key=lambda w: int(w["wp_id"]))
    return out


class FlyB(Node):
    def __init__(self, cfg: dict[str, Any]):
        super().__init__("uc10_fly_b")
        self.cfg = cfg
        self.cmd_topic = str(cfg.get("cmd_topic") or "/uc10/cmd")
        self.event_topic = str(cfg.get("event_topic") or "/uc10/event")
        self.route_topic = str(cfg.get("route_topic") or "/uc09/route")

        qos_sub = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.pub_ocm = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.pub_sp = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10)
        self.pub_vcmd = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", 10)
        self.event_pub = self.create_publisher(String, self.event_topic, reliable_volatile_qos())

        self.local = None
        self.status = None
        self.last_ack = None
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", self._on_local, qos_sub)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v4", self._on_status, qos_sub)
        self.create_subscription(VehicleCommandAck, "/fmu/out/vehicle_command_ack_v1", self._on_ack, qos_sub)
        self.create_subscription(String, self.cmd_topic, self._on_cmd, reliable_volatile_qos())
        self.create_subscription(String, self.route_topic, self._on_route, reliable_transient_local_qos())
        for topic in DETECT_TOPICS:
            self.create_subscription(String, topic, self._on_qr, reliable_volatile_qos())

        gz_topic = str(cfg.get("gz_pose_topic") or GZ_TOPIC)
        model_name = str(cfg.get("uav_model_name") or MODEL_NAME)
        self.gz = GzPoseReader(gz_topic, model_name)
        self.gz.start()

        self.route: Optional[dict[str, Any]] = None
        self.coverage: list[dict[str, Any]] = []
        self.mission_id = ""
        self.route_id = ""
        self.seq = 0

        # IDLE / WAIT_STATE / STREAM / SWITCH / ARM / CLIMB / FLY / SETTLE / ALIGN / DWELL / HOVER / ABORT_HOVER
        self.phase = "IDLE"
        self.t0 = time.monotonic()
        self.phase_t0 = self.t0
        self.wp_index = 0
        self.seg_start = None
        self.carrot_s = 0.0
        self._goal = None
        self.settle_ok_t = None
        self.frame_off = None
        self.alt_px4 = ALT_ENU
        self.mode_switch_sent = 0
        self.arm_sent = 0
        self._climb_z0 = 0.0
        self._hover_sp = None
        self._final_content: Optional[str] = None  # locked identity from START
        self._detect_xy: Optional[dict[str, Any]] = None  # latest search pose for content
        self._flying_to_final = False
        self._align_ok_t = None
        self._abort_reported = False
        self._done_reported = False
        self._pending_start: Optional[dict[str, Any]] = None
        self._pending_abort = False
        self._yaw_enu: Optional[float] = None

        self.timer = self.create_timer(1.0 / RATE_HZ, self._tick)
        self.get_logger().info(
            "uc10_fly_b ready (idle). Will arm/take off only after START. "
            "Coverage wp_id 1–13 (3-2-3-2-3); then approach+align locked QR from /uc07. "
            f"After settle: SCAN_DWELL_S={SCAN_DWELL_S:g}s (hover-style uc08 scan). "
            "last_coverage WP_REACHED triggers uc08_map_fuse. "
            f"ETA after takeoff ≈ 5–7 min at 0.5 m/s + {SCAN_DWELL_S:g}s×13 dwell."
        )

    def _on_local(self, msg):
        self.local = msg

    def _on_status(self, msg):
        self.status = msg

    def _on_ack(self, msg):
        self.last_ack = msg

    def _on_route(self, msg: String):
        data = parse_json_msg(msg.data)
        if not data or not data.get("waypoints"):
            return
        self.route = data
        self.coverage = coverage_waypoints(data)
        rid = data.get("route_id") or ""
        self.get_logger().info(
            f"latched route {rid} coverage={len(self.coverage)} "
            f"(will skip land waypoint)"
        )

    def _on_cmd(self, msg: String):
        data = parse_json_msg(msg.data)
        if not data:
            return
        cmd = data.get("cmd")
        if cmd == CMD_START:
            self._pending_start = data
        elif cmd == CMD_ABORT:
            self._pending_abort = True

    def _on_qr(self, msg: String) -> None:
        """Latch search-time map xy for the locked final content (not priors)."""
        data = parse_json_msg(msg.data)
        if not data or not self._final_content:
            return
        content = (
            data.get("target_id")
            or data.get("payload")
            or data.get("payload_hint")
            or ""
        )
        content = str(content).strip()
        if content != self._final_content:
            return
        if data.get("x") is None or data.get("y") is None:
            return
        src = str(data.get("xy_source") or "")
        if src in ("uav_placeholder", "none", "venue_map_prior"):
            return
        self._detect_xy = {
            "x": float(data["x"]),
            "y": float(data["y"]),
            "xy_source": src or "qr_center_project",
            "center_px": data.get("center_px"),
            "stamp_wall": time.monotonic(),
        }

    def stamp(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def pos_enu(self):
        p = self.local
        return ned_to_enu(float(p.x), float(p.y), float(p.z))

    def lock_frames(self, gx, gy, gz):
        px, py, pz = self.pos_enu()
        self.frame_off = (gx - px, gy - py, gz - pz)
        self.alt_px4 = ALT_ENU - self.frame_off[2]
        self.get_logger().info(
            f"Frame lock world=px4+{self.frame_off}  "
            f"command z_px4={self.alt_px4:.3f} for Gazebo z={ALT_ENU:.2f}"
        )

    def wp_px4(self, wx, wy, wz=None):
        ox, oy, oz = self.frame_off
        if wz is None:
            wz = ALT_ENU
        return (wx - ox, wy - oy, wz - oz)

    def pos_world(self):
        x, y, z = self.pos_enu()
        ox, oy, oz = self.frame_off
        return (x + ox, y + oy, z + oz)

    def vel_enu_norm(self):
        p = self.local
        return math.sqrt(float(p.vx) ** 2 + float(p.vy) ** 2 + float(p.vz) ** 2)

    def armed(self):
        return self.status is not None and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def is_offboard(self):
        return self.status is not None and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def nav_state(self):
        return int(self.status.nav_state) if self.status is not None else -1

    def is_failsafe(self):
        return self.status is not None and bool(self.status.failsafe)

    def publish_offboard_mode(self):
        m = OffboardControlMode()
        m.timestamp = self.stamp()
        m.position = True
        self.pub_ocm.publish(m)

    def _vehicle_yaw_enu(self) -> Optional[float]:
        if self.local is None:
            return None
        heading = getattr(self.local, "heading", None)
        if heading is None:
            return None
        try:
            h = float(heading)
        except (TypeError, ValueError):
            return None
        if math.isnan(h):
            return None
        return ned_heading_to_enu(h)

    def _yaw_along(self, x0: float, y0: float, x1: float, y1: float) -> Optional[float]:
        yaw = horizontal_yaw_enu(x0, y0, x1, y1)
        return self._yaw_enu if yaw is None else yaw

    def _first_leg_yaw_enu(self) -> Optional[float]:
        """Nose toward coverage wp_id 1, so climb faces the cruise entry."""
        if not self.coverage or self.local is None or self.frame_off is None:
            return self._yaw_enu
        wp = self.coverage[0]
        gx, gy, _gz = self.wp_px4(
            float(wp["x"]), float(wp["y"]), float(wp.get("z", ALT_ENU))
        )
        x0, y0, _z0 = self.pos_enu()
        return self._yaw_along(x0, y0, gx, gy)

    def _segment_yaw_enu(self) -> Optional[float]:
        if self.seg_start is None or self._goal is None:
            return self._yaw_enu
        sx, sy, _sz = self.seg_start
        gx, gy, _gz = self._goal
        return self._yaw_along(sx, sy, gx, gy)

    def _next_leg_yaw_enu(self) -> Optional[float]:
        """At a hover point, face the next coverage waypoint before moving."""
        if self._goal is None or self.frame_off is None:
            return self._segment_yaw_enu()
        if self.wp_index + 1 >= len(self.coverage):
            return self._segment_yaw_enu()
        nxt = self.coverage[self.wp_index + 1]
        gx, gy, _gz = self.wp_px4(
            float(nxt["x"]), float(nxt["y"]), float(nxt.get("z", ALT_ENU))
        )
        sx, sy, _sz = self._goal
        return self._yaw_along(sx, sy, gx, gy)

    def publish_setpoint_enu(self, x, y, z, yaw_enu=None):
        if yaw_enu is not None:
            self._yaw_enu = wrap_pi(float(yaw_enu))
        elif self._yaw_enu is None:
            vehicle = self._vehicle_yaw_enu()
            if vehicle is not None:
                self._yaw_enu = vehicle
        xn, ye, zd = enu_to_ned(x, y, z)
        sp = TrajectorySetpoint()
        sp.timestamp = self.stamp()
        sp.position[0] = float(xn)
        sp.position[1] = float(ye)
        sp.position[2] = float(zd)
        for i in range(3):
            sp.velocity[i] = NAN
            sp.acceleration[i] = NAN
            sp.jerk[i] = NAN
        sp.yaw = NAN if self._yaw_enu is None else float(enu_yaw_to_ned(self._yaw_enu))
        sp.yawspeed = NAN
        self.pub_sp.publish(sp)

    def send_command(self, command, p1=0.0, p2=0.0, p3=0.0):
        cmd = VehicleCommand()
        cmd.timestamp = self.stamp()
        cmd.command = int(command)
        cmd.param1 = float(p1)
        cmd.param2 = float(p2)
        cmd.param3 = float(p3)
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self.pub_vcmd.publish(cmd)

    def enter_offboard(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.mode_switch_sent += 1

    def enter_arm(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        self.arm_sent += 1

    def emit(self, event: str, extra: Optional[dict[str, Any]] = None):
        self.seq += 1
        payload = {
            "mission_id": self.mission_id,
            "seq": self.seq,
            "stamp": ros_stamp(),
            "source": "B",
            "event": event,
            "route_id": self.route_id,
        }
        if extra:
            payload.update(extra)
        self.event_pub.publish(String(data=dumps(payload)))
        self.get_logger().info(f"event {event} {extra or {}}")

    def start_segment_to(self, goal):
        self.seg_start = self.pos_enu()
        self.carrot_s = 0.0
        self._goal = goal

    def advance_carrot(self, dt):
        sx, sy, sz = self.seg_start
        gx, gy, gz = self._goal
        dx, dy, dz = gx - sx, gy - sy, gz - sz
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if length < 1e-6:
            return (gx, gy, gz), 0.0, True
        self.carrot_s = min(length, self.carrot_s + CRUISE_SPEED * dt)
        vx, vy, vz = self.pos_enu()
        along = ((vx - sx) * dx + (vy - sy) * dy + (vz - sz) * dz) / length
        self.carrot_s = min(length, min(self.carrot_s, max(0.0, along) + LOOKAHEAD))
        t = self.carrot_s / length
        cx, cy, cz = sx + t * dx, sy + t * dy, sz + t * dz
        remaining = math.sqrt((gx - vx) ** 2 + (gy - vy) ** 2 + (gz - vz) ** 2)
        return (cx, cy, cz), remaining, remaining <= ACCEPT_R

    def _begin_from_start(self, data: dict[str, Any]) -> None:
        if self.phase in ("WAIT_STATE", "STREAM", "SWITCH", "ARM", "CLIMB", "FLY", "SETTLE", "ALIGN", "DWELL"):
            self.get_logger().warn("ignore START: already in a flight")
            return
        # Accept START from IDLE, or from HOVER / ABORT_HOVER after a later
        # dispatch restart (implementation: the node itself may re-fly; the
        # HTTP/UI side keeps takeoff disabled after done/abort).
        if not self.route or len(self.coverage) < 13:
            # Route may still be latched shortly after a late subscribe.
            self.get_logger().warn("START received but coverage route not ready; waiting in WAIT_ROUTE")
        self.mission_id = str(data.get("mission_id") or "")
        self.route_id = str(data.get("route_id") or (self.route or {}).get("route_id") or "")
        self.wp_index = 0
        self.mode_switch_sent = 0
        self.arm_sent = 0
        self._abort_reported = False
        self._done_reported = False
        self._hover_sp = None
        self._pending_abort = False
        self._flying_to_final = False
        self._align_ok_t = None
        self._detect_xy = None
        ft = data.get("final_target")
        if isinstance(ft, dict) and (ft.get("content") or ft.get("target_id")):
            self._final_content = str(ft.get("content") or ft.get("target_id")).strip()
        else:
            self._final_content = None
        self.phase = "WAIT_STATE"
        self.t0 = time.monotonic()
        self.phase_t0 = self.t0
        self.get_logger().info(
            f"START accepted mission={self.mission_id} route_id={self.route_id} "
            f"final_content={self._final_content or 'none'} "
            "(post-route flies to /uc07 detected xy, then align; no prior fly-to)"
        )

    def _enter_abort_hover(self, reason: str) -> None:
        if self.phase in ("IDLE",):
            self.get_logger().info(f"ABORT ignored in {self.phase}: {reason}")
            return
        if self.phase in ("ABORT_HOVER",):
            return
        if self.local is None:
            self.get_logger().warn(f"ABORT with no local pose ({reason}); staying put if possible")
            self.phase = "IDLE"
            return
        # If still on the ground before arm, do not take off just to hover.
        if self.phase in ("WAIT_STATE", "STREAM", "SWITCH") and not self.armed():
            self.get_logger().info(f"ABORT before arm ({reason}); remain on pad, no takeoff")
            self.phase = "IDLE"
            self.emit(EVENT_ABORTED, {"reason": "aborted_before_arm", "hover": False})
            self._abort_reported = True
            return
        x, y, z = self.pos_enu()
        self._hover_sp = (x, y, z)
        self.phase = "ABORT_HOVER"
        self.phase_t0 = time.monotonic()
        self._abort_reported = False
        world = self.pos_world() if self.frame_off is not None else None
        self.get_logger().info(
            f"ABORT: stop following, hover in place px4={self._hover_sp} "
            f"world={world} reason={reason}. No land wp, no return-to-pad."
        )

    def safety_airborne(self):
        if self.local is None:
            return True
        if self.frame_off is None:
            x, y, z = self.pos_enu()
        else:
            x, y, z = self.pos_world()
        if abs(x) > SAFE_XY or abs(y) > SAFE_XY:
            return f"outside world XY box ({x:.2f},{y:.2f})"
        if self.phase not in ("STREAM", "SWITCH", "ARM", "CLIMB", "WAIT_STATE", "IDLE") and (
            z < SAFE_Z_MIN_AIR or z > SAFE_Z_MAX
        ):
            # During abort/hover after climb this still applies.
            if self.phase in ("ABORT_HOVER",) and z < SAFE_Z_MIN_AIR and z > 1.0:
                # abort during climb: allow hover below cruise alt
                pass
            elif self.phase in ("ABORT_HOVER", "HOVER"):
                if z > SAFE_Z_MAX or z < 0.5:
                    return f"unsafe world altitude z={z:.2f}"
            else:
                return f"unsafe world altitude z={z:.2f}"
        if self.is_failsafe():
            return "PX4 failsafe"
        if self.phase not in ("WAIT_STATE", "STREAM", "SWITCH", "ARM", "IDLE") and not self.armed():
            return "disarmed unexpectedly"
        return True

    def _tick(self):
        try:
            self._tick_inner()
        except Exception as e:
            self.get_logger().error(f"tick exception: {e!r}")

    def _tick_inner(self):
        dt = 1.0 / RATE_HZ
        now = time.monotonic()

        if self._pending_start is not None:
            data = self._pending_start
            self._pending_start = None
            self._begin_from_start(data)
        if self._pending_abort:
            self._pending_abort = False
            self._enter_abort_hover("ABORT command")

        if self.phase in ("IDLE",):
            return

        if self.phase in ("HOVER", "ABORT_HOVER"):
            self.publish_offboard_mode()
            sp = self._hover_sp
            if sp is None and self.local is not None:
                sp = self.pos_enu()
                self._hover_sp = sp
            if sp is not None:
                self.publish_setpoint_enu(*sp)
            if self.phase == "ABORT_HOVER" and not self._abort_reported:
                extra = {"reason": "hover_in_place", "return_to_pad": False}
                if self.frame_off is not None:
                    wx, wy, wz = self.pos_world()
                    extra.update({"x": wx, "y": wy, "z": wz, "frame_id": "map"})
                self.emit(EVENT_ABORTED, extra)
                self._abort_reported = True
            if self.phase == "HOVER" and not self._done_reported:
                # Already emitted WP_REACHED for last coverage; keep hovering.
                self._done_reported = True
            return

        if self.phase != "WAIT_STATE":
            self.publish_offboard_mode()

        if self.phase == "WAIT_STATE":
            if self.local is None or self.status is None:
                if now - self.t0 > 20.0:
                    self.get_logger().error("timeout waiting for local position / status")
                    self.phase = "IDLE"
                return
            pose, err = self.gz.latest(2.0)
            if not pose:
                if now - self.t0 > 15.0:
                    self.get_logger().error(f"timeout waiting for Gazebo pose ({err})")
                    self.phase = "IDLE"
                return
            if not self.coverage or len(self.coverage) < 13:
                if now - self.t0 > 8.0:
                    self.get_logger().error("START but no 13-point coverage route latched")
                    self.phase = "IDLE"
                return
            x, y, z = self.pos_enu()
            self.lock_frames(pose["x"], pose["y"], pose["z"])
            wx, wy, wz = self.pos_world()
            self.get_logger().info(
                f"Live PX4 ENU=({x:.3f},{y:.3f},{z:.3f}) world=({wx:.3f},{wy:.3f},{wz:.3f}) "
                f"nav={self.nav_state()} armed={self.armed()} "
                f"preflight={getattr(self.status, 'pre_flight_checks_pass', None)}"
            )
            if self.is_failsafe():
                self.get_logger().error("failsafe already active; not taking off")
                self.phase = "IDLE"
                return
            if (not getattr(self.status, "pre_flight_checks_pass", True)) and not self.armed():
                self.get_logger().error("pre_flight_checks_pass is false; not arming")
                self.phase = "IDLE"
                return
            if abs(wx) > SAFE_XY or abs(wy) > SAFE_XY:
                self.get_logger().error(f"spawn/world pose outside XY box ({wx:.2f},{wy:.2f})")
                self.phase = "IDLE"
                return
            self.phase = "STREAM"
            self.phase_t0 = now
            course = self._first_leg_yaw_enu()
            course_deg = None if course is None else round(math.degrees(course), 1)
            self.get_logger().info(
                "Streaming offboard setpoints at current pose before mode switch, "
                f"nose toward wp_id 1, yaw ENU={course_deg} deg"
            )
            self.publish_offboard_mode()
            self.publish_setpoint_enu(x, y, z, yaw_enu=course)
            return

        chk = self.safety_airborne()
        if chk is not True:
            self.get_logger().error(f"safety abort: {chk}")
            self._enter_abort_hover(f"safety: {chk}")
            return

        if self.phase == "STREAM":
            x, y, z = self.pos_enu()
            self.publish_setpoint_enu(x, y, max(z, 0.05), yaw_enu=self._first_leg_yaw_enu())
            if now - self.phase_t0 >= PRESTREAM_S:
                self.enter_offboard()
                self.phase = "SWITCH"
                self.phase_t0 = now
                self.get_logger().info("Sent VEHICLE_CMD_DO_SET_MODE offboard")
            return

        if self.phase == "SWITCH":
            x, y, z = self.pos_enu()
            self.publish_setpoint_enu(x, y, max(z, 0.05), yaw_enu=self._first_leg_yaw_enu())
            if self.is_offboard():
                self.get_logger().info("Offboard active")
                if self.armed():
                    self.phase = "CLIMB"
                    self.phase_t0 = now
                    self._climb_z0 = z
                    self.get_logger().info(f"Already armed, climbing from z={z:.2f} to {ALT_ENU}")
                else:
                    self.enter_arm()
                    self.phase = "ARM"
                    self.phase_t0 = now
                    self.get_logger().info("Sent ARM command")
                return
            if now - self.phase_t0 > 1.0 and self.mode_switch_sent < 8:
                self.enter_offboard()
                self.phase_t0 = now
                self.get_logger().info(f"Retry offboard ({self.mode_switch_sent})")
            if now - self.t0 > 25.0:
                self.get_logger().error(f"failed to enter offboard (nav_state={self.nav_state()})")
                self.phase = "IDLE"
            return

        if self.phase == "ARM":
            x, y, z = self.pos_enu()
            self.publish_setpoint_enu(x, y, max(z, 0.15), yaw_enu=self._first_leg_yaw_enu())
            if self.armed():
                self.get_logger().info("Armed")
                self.phase = "CLIMB"
                self.phase_t0 = now
                self._climb_z0 = z
                return
            if now - self.phase_t0 > 1.0 and self.arm_sent < 8:
                self.enter_arm()
                self.phase_t0 = now
                self.get_logger().info(f"Retry arm ({self.arm_sent})")
            if now - self.t0 > 35.0:
                self.get_logger().error("failed to arm")
                self.phase = "IDLE"
            return

        if self.phase == "CLIMB":
            x, y, z = self.pos_enu()
            elapsed = now - self.phase_t0
            # Keep commanding cruise altitude; no climb/takeoff timeout abort in P2 —
            # wait until altitude is reached, then continue the coverage route.
            z_cmd = min(self.alt_px4, self._climb_z0 + CLIMB_RATE * elapsed)
            self.publish_setpoint_enu(x, y, z_cmd, yaw_enu=self._first_leg_yaw_enu())
            wz = self.pos_world()[2]
            if abs(wz - ALT_ENU) <= 0.20 and abs(z - self.alt_px4) <= 0.20 and self.vel_enu_norm() < 0.25:
                wp = self.coverage[0]
                gx, gy, gz = float(wp["x"]), float(wp["y"]), float(wp.get("z", ALT_ENU))
                self.get_logger().info(
                    f"Reached cruise altitude world z={wz:.2f} px4 z={z:.2f}, going to wp_id={wp['wp_id']}"
                )
                self.wp_index = 0
                self.phase = "FLY"
                self.start_segment_to(self.wp_px4(gx, gy, gz))
                yaw = self._segment_yaw_enu()
                yaw_deg = None if yaw is None else round(math.degrees(yaw), 1)
                self.get_logger().info(
                    f"FLY wp_id={wp['wp_id']} world ENU=({gx:.2f},{gy:.2f},{gz:.2f}) "
                    f"px4={self.wp_px4(gx, gy, gz)} yaw_enu_deg={yaw_deg}"
                )
            elif elapsed >= 45.0 and int(elapsed) % 15 == 0 and (now - getattr(self, "_climb_warn_t", 0.0)) >= 1.0:
                # Periodic status only — never abort on climb duration.
                self._climb_warn_t = now
                self.get_logger().warn(
                    f"still climbing (no timeout) elapsed={elapsed:.0f}s "
                    f"world_z={wz:.2f} px4_z={z:.2f} target={ALT_ENU:.2f}/{self.alt_px4:.2f}"
                )
            return

        if self.phase == "FLY":
            if not self.is_offboard():
                self.get_logger().error(f"left offboard (nav_state={self.nav_state()})")
                self._enter_abort_hover("left offboard")
                return
            carrot, remaining, reached = self.advance_carrot(dt)
            leg_yaw = self._segment_yaw_enu()
            self.publish_setpoint_enu(*carrot, yaw_enu=leg_yaw)
            if reached:
                gx, gy, gz = self._goal
                self.publish_setpoint_enu(gx, gy, gz, yaw_enu=leg_yaw)
                self.phase = "SETTLE"
                self.phase_t0 = now
                self.settle_ok_t = None
                if self._flying_to_final:
                    self.get_logger().info(
                        f"Near detected QR approx content={self._final_content}, "
                        "settling then ALIGN"
                    )
                else:
                    wp = self.coverage[self.wp_index]
                    self.get_logger().info(
                        f"Near wp_id={wp['wp_id']}, settling (map fuse listens)"
                    )
            return

        if self.phase == "SETTLE":
            if not self.is_offboard():
                self.get_logger().error(f"left offboard during settle (nav={self.nav_state()})")
                self._enter_abort_hover("left offboard")
                return
            gx, gy, gz = self._goal
            self.publish_setpoint_enu(gx, gy, gz, yaw_enu=self._next_leg_yaw_enu())
            x, y, z = self.pos_enu()
            err = math.sqrt((x - gx) ** 2 + (y - gy) ** 2 + (z - gz) ** 2)
            v = self.vel_enu_norm()
            settled = False
            if err <= ACCEPT_R and v <= SETTLE_SPEED:
                if self.settle_ok_t is None:
                    self.settle_ok_t = now
                if now - self.settle_ok_t >= SETTLE_HOLD_S:
                    settled = True
            else:
                self.settle_ok_t = None
            if (not settled) and now - self.phase_t0 > 25.0:
                if err <= 0.30:
                    self.get_logger().warn(f"Settle relaxed: err={err:.3f} v={v:.3f}")
                    settled = True
                else:
                    wp = self.coverage[self.wp_index]
                    self.get_logger().error(
                        f"settle timeout at wp_id={wp['wp_id']} err={err:.3f} v={v:.3f}"
                    )
                    self._enter_abort_hover("settle timeout")
                    return
            if settled:
                if self._flying_to_final:
                    self._enter_align()
                else:
                    self._on_wp_settled()
            return

        if self.phase == "ALIGN":
            if not self.is_offboard():
                self.get_logger().error(f"left offboard during align (nav={self.nav_state()})")
                self._enter_abort_hover("left offboard")
                return
            det = self._detect_xy
            if det is not None:
                self._goal = self.wp_px4(float(det["x"]), float(det["y"]), ALT_ENU)
            if self._goal is None:
                self._enter_abort_hover("align with no goal")
                return
            gx, gy, gz = self._goal
            self.publish_setpoint_enu(gx, gy, gz, yaw_enu=self._segment_yaw_enu())
            if self.frame_off is None or det is None:
                err = 999.0
                centered = False
            else:
                wx, wy, _wz = self.pos_world()
                err = math.hypot(wx - float(det["x"]), wy - float(det["y"]))
                centered = True
                cp = det.get("center_px")
                if isinstance(cp, (list, tuple)) and len(cp) >= 2:
                    # Prefer optical centering when the sticker is in view.
                    centered = math.hypot(float(cp[0]) - 640.0, float(cp[1]) - 480.0) <= ALIGN_CENTER_PX
            if err <= ALIGN_ACCEPT_R and centered:
                if self._align_ok_t is None:
                    self._align_ok_t = now
                if now - self._align_ok_t >= ALIGN_HOLD_S:
                    self.get_logger().info(
                        f"ALIGN ok content={self._final_content} err={err:.2f}m "
                        f"xy_source={det.get('xy_source') if det else None}"
                    )
                    self._on_final_aligned()
                    return
            else:
                self._align_ok_t = None
            if now - self.phase_t0 >= ALIGN_TIMEOUT_S:
                if det is not None:
                    self.get_logger().warn(
                        f"ALIGN timeout; proceeding with best detect "
                        f"err={err:.2f}m content={self._final_content}"
                    )
                    self._on_final_aligned()
                else:
                    self._enter_abort_hover("align timeout without detection")
            return

        if self.phase == "DWELL":
            if not self.is_offboard():
                self.get_logger().error(f"left offboard during dwell (nav={self.nav_state()})")
                self._enter_abort_hover("left offboard")
                return
            gx, gy, gz = self._goal
            self.publish_setpoint_enu(gx, gy, gz, yaw_enu=self._next_leg_yaw_enu())
            if now - self.phase_t0 >= SCAN_DWELL_S:
                self._after_scan_dwell()
            return

    def _enter_align(self) -> None:
        self.phase = "ALIGN"
        self.phase_t0 = time.monotonic()
        self._align_ok_t = None
        det = self._detect_xy
        if det is not None:
            self._goal = self.wp_px4(float(det["x"]), float(det["y"]), ALT_ENU)
        self.get_logger().info(
            f"ALIGN content={self._final_content} "
            f"detect={None if not det else (round(det['x'],3), round(det['y'],3))} "
            f"xy_source={None if not det else det.get('xy_source')}"
        )

    def _on_final_aligned(self) -> None:
        """Aligned over detected QR → dwell with last_coverage to trigger fuse."""
        det = self._detect_xy
        wid = 90
        if self.frame_off is not None:
            cx, cy, cz = self.pos_world()
        elif det is not None:
            cx, cy, cz = float(det["x"]), float(det["y"]), ALT_ENU
        else:
            cx = cy = 0.0
            cz = ALT_ENU
        payload = {
            "wp_id": wid,
            "x": cx,
            "y": cy,
            "z": cz,
            "frame_id": "map",
            "scan": True,
            "scan_dwell_s": SCAN_DWELL_S,
            "last_coverage": True,
            "final_target": self._final_content,
            "xy_source": None if not det else det.get("xy_source"),
        }
        self.emit(EVENT_WP_REACHED, payload)
        if det is not None:
            self._goal = self.wp_px4(float(det["x"]), float(det["y"]), ALT_ENU)
        self.phase = "DWELL"
        self.phase_t0 = time.monotonic()
        self.get_logger().info(
            f"DWELL final content={self._final_content} "
            f"world≈({cx:.3f},{cy:.3f},{cz:.3f}) last_coverage=true (fuse handoff)"
        )

    def _on_wp_settled(self) -> None:
        wp = self.coverage[self.wp_index]
        wid = int(wp["wp_id"])
        wx, wy, wz = float(wp["x"]), float(wp["y"]), float(wp.get("z", ALT_ENU))
        # Defer last_coverage until post-route QR align when a content is locked.
        last = (self.wp_index >= len(self.coverage) - 1) and not self._final_content
        if self.frame_off is not None:
            cx, cy, cz = self.pos_world()
        else:
            cx, cy, cz = wx, wy, wz
        self.emit(
            EVENT_WP_REACHED,
            {
                "wp_id": wid,
                "x": cx,
                "y": cy,
                "z": cz,
                "frame_id": "map",
                "scan": True,
                "scan_dwell_s": SCAN_DWELL_S,
                "last_coverage": last,
            },
        )
        self.phase = "DWELL"
        self.phase_t0 = time.monotonic()
        self.get_logger().info(
            f"DWELL wp_id={wid} {SCAN_DWELL_S:g}s for hover-style scan "
            f"world≈({cx:.3f},{cy:.3f},{cz:.3f}) last_coverage={last}"
        )

    def _after_scan_dwell(self) -> None:
        if self._flying_to_final:
            self._hover_sp = self._goal
            self.phase = "HOVER"
            self.phase_t0 = time.monotonic()
            det = self._detect_xy or {}
            self.get_logger().info(
                f"Final QR hover content={self._final_content} "
                f"detect=({det.get('x')},{det.get('y')}) "
                f"xy_source={det.get('xy_source')}; map/UGV handoff may proceed. "
                "Will not fly land waypoint, will not disarm."
            )
            return

        last = self.wp_index >= len(self.coverage) - 1
        if last:
            if self._final_content and self._detect_xy is not None:
                gx = float(self._detect_xy["x"])
                gy = float(self._detect_xy["y"])
                self._flying_to_final = True
                self.phase = "FLY"
                self.start_segment_to(self.wp_px4(gx, gy, ALT_ENU))
                yaw = self._segment_yaw_enu()
                yaw_deg = None if yaw is None else round(math.degrees(yaw), 1)
                self.get_logger().info(
                    f"Coverage complete; FLY to DETECTED approx "
                    f"content={self._final_content} "
                    f"world ENU=({gx:.2f},{gy:.2f}) "
                    f"xy_source={self._detect_xy.get('xy_source')} "
                    f"yaw_enu_deg={yaw_deg} (not preset prior)"
                )
                return
            if self._final_content and self._detect_xy is None:
                self.get_logger().error(
                    f"Coverage complete but no /uc07 detect for "
                    f"content={self._final_content}; hovering at last WP "
                    "(will not use known_targets prior as fly-to)"
                )
            self._hover_sp = self._goal
            self.phase = "HOVER"
            self.phase_t0 = time.monotonic()
            wid = int(self.coverage[self.wp_index]["wp_id"])
            self.get_logger().info(
                f"Coverage complete at wp_id={wid} after dwell. "
                "Hover in place; will not fly land waypoint."
            )
            return
        self.wp_index += 1
        nxt = self.coverage[self.wp_index]
        gx, gy, gz = float(nxt["x"]), float(nxt["y"]), float(nxt.get("z", ALT_ENU))
        self.phase = "FLY"
        self.start_segment_to(self.wp_px4(gx, gy, gz))
        yaw = self._segment_yaw_enu()
        yaw_deg = None if yaw is None else round(math.degrees(yaw), 1)
        self.get_logger().info(
            f"FLY wp_id={nxt['wp_id']} world ENU=({gx:.2f},{gy:.2f},{gz:.2f}) "
            f"px4={self.wp_px4(gx, gy, gz)} yaw_enu_deg={yaw_deg}"
        )


def main() -> int:
    cfg_path = None
    argv = list(sys.argv[1:])
    if "--config" in argv:
        i = argv.index("--config")
        if i + 1 < len(argv):
            cfg_path = Path(argv[i + 1])
    if cfg_path is None:
        cfg_path = ROOT.parent / "config" / "uc10_dispatch.yaml"
    defaults = {
        "cmd_topic": "/uc10/cmd",
        "event_topic": "/uc10/event",
        "route_topic": "/uc09/route",
        "gz_pose_topic": "/world/venue_25/pose/info",
        "uav_model_name": "x500_depth_lidar_down_0",
    }
    cfg = load_yaml_config(cfg_path, defaults)

    rclpy.init(args=None)
    node = FlyB(cfg)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.gz.stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
