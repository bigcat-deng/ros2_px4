#!/usr/bin/env python3
"""UC-10 dispatch (C) for P0–P2 plus minimal P3 RELEASE_CMD gate (no QR).

Node: /uc10_dispatch
HTTP/WebSocket on a separate port from uc11_sitrep (default 8092).
Application publishers (whitelist): /uc10/cmd, /uc10/state, and (P1)
/uc09/route. The route topic path is an implementation choice, unratified.

Does not publish /ugv/cmd_vel or any flight-controller setpoint
(/fmu/in/*). P2 START/ABORT and P3 RELEASE_CMD are published only on
/uc10/cmd. Does not start or stop the simulation or the sitrep process,
and does not occupy bare /map.

The sitrep page may host a dispatch panel, but the browser must POST
here for「自检」「启动」「起飞」「中止」and「放行」. The uc11_sitrep ROS
node must never publish /uc10/cmd, /uc09/route, /ugv/cmd_vel, or /fmu/in/*.
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Optional

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from uc10_common import (  # noqa: E402
    CMD_ABORT,
    CMD_LOAD,
    CMD_RELEASE,
    CMD_SELF_CHECK,
    CMD_START,
    EVENT_ABORTED,
    EVENT_FAILED,
    EVENT_LOAD_DONE,
    EVENT_READY,
    EVENT_ROUTE_ACK,
    EVENT_WP_REACHED,
    FAIL,
    IDLE,
    P1_A_IDLE,
    P1_A_LOADING,
    P1_A_WAITING,
    P1_DONE,
    P1_IDLE,
    P1_ROUTE_IDLE,
    P1_ROUTE_PUBLISHED,
    P1_RUNNING,
    P2_ABORTED,
    P2_DONE,
    P2_FLYING,
    P2_IDLE,
    P3_IDLE,
    P3_READY,
    P3_RELEASED,
    PASS,
    RUNNING,
    TIMEOUT,
    can_abort_p2,
    can_release_p3,
    can_start,
    can_start_p1,
    can_start_p2,
    dumps,
    load_yaml_config,
    new_mission_id,
    new_p1_mission_id,
    new_p2_mission_id,
    new_p3_mission_id,
    p1_a_label,
    p1_overall_label,
    p1_route_label,
    p2_overall_label,
    p3_overall_label,
    parse_json_msg,
    recompute_overall,
    reliable_transient_local_qos,
    reliable_volatile_qos,
    ros_stamp,
    stamp_to_float,
    status_label,
)
from uc10_route import COVERAGE_COUNT, build_temp_lawnmower_route  # noqa: E402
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

DEFAULT_CONFIG = ROOT.parent / "config" / "uc10_dispatch.yaml"
DEFAULTS = {
    "http_host": "0.0.0.0",
    "http_port": 8092,
    "state_hz": 10.0,
    "freshness_s": 2.0,
    "timeout_s": 15.0,
    "cmd_topic": "/uc10/cmd",
    "event_topic": "/uc10/event",
    "state_topic": "/uc10/state",
    "qr_known_targets_file": str(Path.home() / "venue_map" / "p2b_qr" / "config" / "known_targets.yaml"),
    "route_topic": "/uc09/route",  # 实现选择，未拍板
    # Minimal P3 (no QR): gate RELEASE_CMD on frozen map + ref path.
    "map_frozen_topic": "/uc08/map_frozen",
    "ref_path_topic": "/uc09/ref_path",
}

HUB = ClientHub()
DISPATCH = None  # type: Optional["DispatchNode"]
CFG: dict[str, Any] = dict(DEFAULTS)
ROS_AVAILABLE = False



def _load_known_qr_targets(path: str) -> list[dict]:
    """Read known_targets.yaml → [{content,x,y}, ...]. Minimal parser."""
    out: list[dict] = []
    if not path:
        return out
    try:
        text = Path(path).expanduser().read_text(encoding="utf-8")
    except OSError:
        return out
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line.startswith("target_") or ":" not in line or "x:" not in line:
            continue
        tid = line.split(":", 1)[0].strip()
        try:
            xs = line.split("x:", 1)[1].split(",", 1)[0].strip()
            ys = line.split("y:", 1)[1].split(",", 1)[0].strip()
            out.append({"content": tid, "x": float(xs), "y": float(ys)})
        except (IndexError, ValueError):
            continue
    return out



class SideState:
    def __init__(self, name: str):
        self.name = name
        self.status = IDLE
        self.reason = ""
        self.event = None  # type: Optional[str]
        self.sensors_ok = None  # type: Optional[bool]
        self.event_wall = None  # type: Optional[float]
        self.degraded = False

    def reset_for_run(self) -> None:
        self.status = RUNNING
        self.reason = ""
        self.event = None
        self.sensors_ok = None
        self.event_wall = None
        self.degraded = False

    def public(self, now_wall: float, freshness_s: float) -> dict[str, Any]:
        age = None if self.event_wall is None else max(0.0, now_wall - self.event_wall)
        # Display freshness (2 s) is not the 15 s completion timeout.
        degraded = False
        freshness_note = ""
        if self.status == RUNNING:
            # No conclusion yet. If we have started and the event stream is
            # stale, mark display-degraded without inferring pass/fail.
            # (Before any event, age is None: not "stale event", just waiting.)
            if age is not None and age > freshness_s:
                degraded = True
                freshness_note = "降级"
        elif self.status in (FAIL, TIMEOUT):
            degraded = True
        self.degraded = degraded
        label = status_label(self.status)
        if degraded and self.status == RUNNING:
            label = f"{label}（降级）"
        return {
            "name": self.name,
            "status": self.status,
            "label": label,
            "reason": self.reason,
            "event": self.event,
            "sensors_ok": self.sensors_ok,
            "age_s": age,
            "degraded": degraded,
            "freshness_note": freshness_note,
        }


class DispatchNode:
    def __init__(self, cfg: dict[str, Any]):
        from rclpy.node import Node
        from std_msgs.msg import String

        self.cfg = cfg
        self.node = Node("uc10_dispatch")
        self.cmd_topic = str(cfg["cmd_topic"])
        self.event_topic = str(cfg["event_topic"])
        self.state_topic = str(cfg["state_topic"])
        self.timeout_s = float(cfg["timeout_s"])
        self.freshness_s = float(cfg["freshness_s"])
        self.state_hz = float(cfg["state_hz"])

        self.route_topic = str(cfg.get("route_topic") or "/uc09/route")
        self._known_qr_targets = _load_known_qr_targets(
            str(cfg.get("qr_known_targets_file") or "")
        )

        self._lock = threading.Lock()
        self.mission_id = ""
        self.seq = 0
        self.overall = IDLE
        self.overall_reason = ""
        self.started_wall = None  # type: Optional[float]
        self.A = SideState("A")
        self.B = SideState("B")
        self._pending_cmd = None  # type: Optional[dict]
        self._last_cmd_payload = None  # type: Optional[dict]
        self.final_target = None  # type: Optional[dict]  # random QR for this mission

        # P1 state. mission_id/seq above stay with the last P0 self-check.
        self.p1_status = P1_IDLE
        self.p1_mission_id = ""
        self.p1_seq = 0
        self.p1_started_wall = None  # type: Optional[float]
        self.p1_a_status = P1_A_IDLE
        self.p1_a_reason = ""
        self.p1_a_event = None  # type: Optional[str]
        self.p1_a_event_wall = None  # type: Optional[float]
        self.p1_route_status = P1_ROUTE_IDLE
        self.p1_route_id = ""
        self.p1_route = None  # type: Optional[dict]
        self.p1_route_ack = False
        self.p1_route_ack_reason = ""
        self.p1_route_ack_wall = None  # type: Optional[float]
        self.p1_load_cmd_wall = None  # type: Optional[float]
        self.p1_route_pub_wall = None  # type: Optional[float]
        self.p1_dual_send_dt_s = None  # type: Optional[float]
        self._pending_load_cmd = None  # type: Optional[dict]
        self._pending_route = None  # type: Optional[dict]

        # P2 state. Completeness is "coverage flown then hover", not scan-done.
        self.p2_status = P2_IDLE
        self.p2_mission_id = ""
        self.p2_seq = 0
        self.p2_started_wall = None  # type: Optional[float]
        self.p2_reason = ""
        self.p2_current_wp_id = None  # type: Optional[int]
        self.p2_reached_wp_ids = []  # type: list
        self.p2_last_wp = None  # type: Optional[dict]
        self.p2_aborted_pose = None  # type: Optional[dict]
        self.p2_start_wall = None  # type: Optional[float]

        # Minimal P3 (no QR): freeze map + ref path package → RELEASE_CMD gate.
        self.map_frozen_topic = str(cfg.get("map_frozen_topic") or "/uc08/map_frozen")
        self.ref_path_topic = str(cfg.get("ref_path_topic") or "/uc09/ref_path")
        self.p3_status = P3_IDLE
        self.p3_mission_id = ""
        self.p3_seq = 0
        self.p3_map_frozen = False
        self.p3_ref_path_ready = False
        self.p3_ref_path = None  # type: Optional[dict]
        self.p3_ref_path_wall = None  # type: Optional[float]
        self.p3_released_wall = None  # type: Optional[float]
        self.p3_reason = ""
        self._pending_release_cmd = None  # type: Optional[dict]

        qos = reliable_volatile_qos(10)
        state_qos = reliable_volatile_qos(1)
        route_qos = reliable_transient_local_qos(1)
        allowed = {self.cmd_topic, self.state_topic, self.route_topic}
        _orig = self.node.create_publisher

        def _guarded_create_publisher(msg_type, topic, *args, **kwargs):
            name = topic if topic.startswith("/") else "/" + topic
            if name in ("/ugv/cmd_vel", "/cmd_vel"):
                raise RuntimeError("uc10_dispatch must not publish cmd_vel")
            if name not in allowed:
                raise RuntimeError(
                    f"uc10_dispatch may only publish {allowed}, not {name}"
                )
            return _orig(msg_type, topic, *args, **kwargs)

        self.node.create_publisher = _guarded_create_publisher  # type: ignore
        self.cmd_pub = self.node.create_publisher(String, self.cmd_topic, qos)
        self.state_pub = self.node.create_publisher(String, self.state_topic, state_qos)
        self.route_pub = self.node.create_publisher(String, self.route_topic, route_qos)
        self.node.create_publisher = _orig  # type: ignore
        self.app_publishers = [self.cmd_topic, self.state_topic, self.route_topic]

        self.node.create_subscription(String, self.event_topic, self._on_event, qos)

        from std_msgs.msg import Bool

        frozen_qos = reliable_transient_local_qos(1)
        self.node.create_subscription(
            Bool, self.map_frozen_topic, self._on_map_frozen, frozen_qos
        )
        self.node.create_subscription(
            String, self.ref_path_topic, self._on_ref_path, route_qos
        )

        period = 1.0 / max(self.state_hz, 2.0)
        self.node.create_timer(period, self._on_timer)

        self.node.get_logger().info(
            f"C dispatch ready; cmd={self.cmd_topic} state={self.state_topic} "
            f"route={self.route_topic} ref_path={self.ref_path_topic} "
            f"map_frozen={self.map_frozen_topic} timeout={self.timeout_s}s "
            f"freshness={self.freshness_s}s "
            f"(no cmd_vel, no /fmu setpoints; START/ABORT/RELEASE on {self.cmd_topic})"
        )

    def request_self_check(self) -> dict[str, Any]:
        """Called from the HTTP thread. Returns a JSON-able dict."""
        from std_msgs.msg import String

        with self._lock:
            if self.p1_status == P1_RUNNING:
                return {
                    "ok": False,
                    "error": "P1 进行中，不发起新的自检",
                    "mission_id": self.mission_id,
                    "seq": self.seq,
                }
            if self.p2_status == P2_FLYING:
                return {
                    "ok": False,
                    "error": "P2 飞行中，不发起新的自检",
                    "mission_id": self.mission_id,
                    "seq": self.seq,
                }
            if not can_start(self.overall, self.A.status, self.B.status):
                return {
                    "ok": False,
                    "error": "自检进行中，禁止连发",
                    "mission_id": self.mission_id,
                    "seq": self.seq,
                }
            self.seq += 1
            self.mission_id = new_mission_id()
            self.overall = RUNNING
            self.overall_reason = ""
            self.started_wall = time.time()
            self.A.reset_for_run()
            self.B.reset_for_run()
            # Lock this mission's final QR *content* only (identity).
            # Flight uses search-time detected map xy later — not these priors.
            if self._known_qr_targets:
                import random as _random
                pick = _random.choice(self._known_qr_targets)
                self.final_target = {
                    "content": str(pick["content"]),
                    "frame_id": "map",
                    "mission_id": self.mission_id,
                    # Display-only reference (not a fly-to setpoint):
                    "preset_x": float(pick["x"]),
                    "preset_y": float(pick["y"]),
                    "detected_x": None,
                    "detected_y": None,
                    "xy_source": None,
                }
            else:
                self.final_target = None
            payload = {
                "mission_id": self.mission_id,
                "seq": self.seq,
                "stamp": ros_stamp(),
                "source": "C",
                "cmd": CMD_SELF_CHECK,
                "final_target": self.final_target,
            }
            self._pending_cmd = payload
            self._last_cmd_payload = payload
            mission_id = self.mission_id
            seq = self.seq

        # Publish immediately so A/B can start; timer will also retry once if needed.
        msg = String()
        msg.data = dumps(payload)
        self.cmd_pub.publish(msg)
        self.node.get_logger().info(
            f"C issued SELF_CHECK mission_id={mission_id} seq={seq} final_target={(self.final_target or {}).get('content')}"
        )
        return {"ok": True, "mission_id": mission_id, "seq": seq, "cmd": CMD_SELF_CHECK, "final_target": self.final_target}

    def request_start(self) -> dict[str, Any]:
        """P1 parallel start. HTTP thread. Dual-publish LOAD_CMD and the route.

        Implementation choices (unratified): POST /api/start, route on
        /uc09/route as String+JSON, mission_id prefix p1-, no repeat start
        after this slice completes. Does not publish START.
        """
        from std_msgs.msg import String

        with self._lock:
            overall = recompute_overall(self.A.status, self.B.status)
            if not can_start_p1(overall, self.p1_status):
                if self.p1_status == P1_RUNNING:
                    err = "启动进行中，禁止连按"
                elif self.p1_status == P1_DONE:
                    err = "本分片已完成，启动不可再按"
                elif overall != PASS:
                    err = "仅当自检总体为「通过」时才可启动"
                else:
                    err = "当前不可启动"
                return {
                    "ok": False,
                    "error": err,
                    "p1_status": self.p1_status,
                    "overall": overall,
                }
            self.p1_seq = int(self.p1_seq) + 1
            self.p1_mission_id = new_p1_mission_id()
            self.p1_status = P1_RUNNING
            self.p1_started_wall = time.time()
            self.p1_a_status = P1_A_LOADING
            self.p1_a_reason = ""
            self.p1_a_event = None
            self.p1_a_event_wall = None
            self.p1_route_ack = False
            self.p1_route_ack_reason = ""
            self.p1_route_ack_wall = None
            route_id = "p1-tmp-" + self.p1_mission_id[3:11]
            route = build_temp_lawnmower_route(
                route_id=route_id,
                mission_id=self.p1_mission_id,
                frame_id="map",
            )
            route["seq"] = self.p1_seq
            load_payload = {
                "mission_id": self.p1_mission_id,
                "seq": self.p1_seq,
                "stamp": ros_stamp(),
                "source": "C",
                "cmd": CMD_LOAD,
            }
            self._pending_load_cmd = load_payload
            self._pending_route = route
            self.p1_route = route
            self.p1_route_id = route_id
            self.p1_route_status = P1_ROUTE_IDLE  # flipped to published after both sends
            mission_id = self.p1_mission_id
            seq = self.p1_seq

        # Same-phase dual send: do not wait for one side before the other.
        # Neither publish is START; B must not take off from this slice.
        load_msg = String()
        load_msg.data = dumps(load_payload)
        route_msg = String()
        route_msg.data = dumps(route)
        t_load = time.time()
        self.cmd_pub.publish(load_msg)
        t_mid = time.time()
        self.route_pub.publish(route_msg)
        t_route = time.time()
        dt = abs(t_route - t_load)
        with self._lock:
            self.p1_load_cmd_wall = t_load
            self.p1_route_pub_wall = t_route
            self.p1_dual_send_dt_s = dt
            self.p1_route_status = P1_ROUTE_PUBLISHED
        self.node.get_logger().info(
            f"C P1 dual-send LOAD_CMD + route mission_id={mission_id} seq={seq} "
            f"route_id={route_id} waypoints={len(route.get('waypoints') or [])} "
            f"dt={dt*1000:.1f} ms (no START)"
        )
        # Silence unused mid timestamp if the two publishes are inlined.
        _ = t_mid
        return {
            "ok": True,
            "mission_id": mission_id,
            "seq": seq,
            "cmd": CMD_LOAD,
            "route_id": route_id,
            "waypoint_count": len(route.get("waypoints") or []),
            "dual_send_dt_s": dt,
            "route_topic": self.route_topic,
        }

    def request_takeoff(self) -> dict[str, Any]:
        """P2 takeoff. HTTP thread. Publishes START on /uc10/cmd only.

        Implementation choices (unratified): POST /api/takeoff; START uses
        the already-published temporary route (route_id); no lottery, no t0.
        After this slice completes or is aborted, takeoff stays disabled
        (conservative; re-press was not ratified).
        """
        from std_msgs.msg import String

        with self._lock:
            if not can_start_p2(self.p1_status, self.p2_status):
                if self.p2_status == P2_FLYING:
                    err = "起飞进行中，禁止连按"
                elif self.p2_status == P2_DONE:
                    err = "本分片已完成，起飞不可再按"
                elif self.p2_status == P2_ABORTED:
                    err = "本分片已中止，起飞不可再按"
                elif self.p1_status != P1_DONE:
                    err = "仅当 P1 本分片已完成时才可起飞"
                else:
                    err = "当前不可起飞"
                return {
                    "ok": False,
                    "error": err,
                    "p1_status": self.p1_status,
                    "p2_status": self.p2_status,
                }
            self.p2_seq = int(self.p2_seq) + 1
            self.p2_mission_id = new_p2_mission_id()
            self.p2_status = P2_FLYING
            self.p2_started_wall = time.time()
            self.p2_start_wall = self.p2_started_wall
            self.p2_reason = ""
            self.p2_current_wp_id = 1
            self.p2_reached_wp_ids = []
            self.p2_last_wp = None
            self.p2_aborted_pose = None
            payload = {
                "mission_id": self.p2_mission_id,
                "seq": self.p2_seq,
                "stamp": ros_stamp(),
                "source": "C",
                "cmd": CMD_START,
                "route_id": self.p1_route_id,
                "final_target": self.final_target,
            }
            self._pending_cmd = payload
            self._last_cmd_payload = payload
            mission_id = self.p2_mission_id
            seq = self.p2_seq
            route_id = self.p1_route_id

        msg = String()
        msg.data = dumps(payload)
        self.cmd_pub.publish(msg)
        self.node.get_logger().info(
            f"C issued START mission_id={mission_id} seq={seq} route_id={route_id} "
            f"(coverage wp_id 1–{COVERAGE_COUNT}, no land, no scan)"
        )
        return {
            "ok": True,
            "mission_id": mission_id,
            "seq": seq,
            "cmd": CMD_START,
            "route_id": route_id,
        }

    def request_abort(self) -> dict[str, Any]:
        """P2 abort. HTTP thread. Publishes ABORT on /uc10/cmd only.

        Implementation choice (unratified): POST /api/abort; after abort,
        hover in place (no return-to-pad). Design default, not ratified
        as a product decision. Takeoff stays disabled afterwards.
        """
        from std_msgs.msg import String

        with self._lock:
            if not can_abort_p2(self.p2_status):
                if self.p2_status == P2_IDLE:
                    err = "尚未起飞，不可中止"
                elif self.p2_status == P2_DONE:
                    err = "本分片已完成，不可中止"
                elif self.p2_status == P2_ABORTED:
                    err = "本分片已中止"
                else:
                    err = "当前不可中止"
                return {
                    "ok": False,
                    "error": err,
                    "p2_status": self.p2_status,
                }
            self.p2_seq = int(self.p2_seq) + 1
            payload = {
                "mission_id": self.p2_mission_id,
                "seq": self.p2_seq,
                "stamp": ros_stamp(),
                "source": "C",
                "cmd": CMD_ABORT,
                "route_id": self.p1_route_id,
            }
            self._pending_cmd = payload
            self._last_cmd_payload = payload
            # Stay FLYING until B reports ABORTED; do not infer hover.
            mission_id = self.p2_mission_id
            seq = self.p2_seq

        msg = String()
        msg.data = dumps(payload)
        self.cmd_pub.publish(msg)
        self.node.get_logger().info(
            f"C issued ABORT mission_id={mission_id} seq={seq} (hover in place, no RTL)"
        )
        return {
            "ok": True,
            "mission_id": mission_id,
            "seq": seq,
            "cmd": CMD_ABORT,
        }

    def _on_map_frozen(self, msg) -> None:
        frozen = bool(getattr(msg, "data", False))
        with self._lock:
            self.p3_map_frozen = frozen
            self._recompute_p3_locked()

    def _on_ref_path(self, msg) -> None:
        data = parse_json_msg(msg.data)
        if not data or not isinstance(data, dict):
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
        if len(clean) < 2:
            return
        with self._lock:
            self.p3_ref_path_ready = True
            self.p3_ref_path = {
                "path_id": str(data.get("path_id") or ""),
                "topic": self.ref_path_topic,
                "n_points": len(clean),
                "length_m": data.get("length_m"),
                "start": data.get("start"),
                "goal": data.get("goal"),
                "points": clean,
            }
            self.p3_ref_path_wall = time.time()
            self._recompute_p3_locked()

    def _recompute_p3_locked(self) -> None:
        if self.p3_status == P3_RELEASED:
            return
        if self.p3_map_frozen and self.p3_ref_path_ready:
            self.p3_status = P3_READY
            self.p3_reason = (
                "地图 v0 已冻结且参考路径已发布。可按「放行」下发 RELEASE_CMD；"
                "C 不发 /ugv/cmd_vel。"
            )
        else:
            self.p3_status = P3_IDLE
            missing = []
            if not self.p3_map_frozen:
                missing.append("map_frozen")
            if not self.p3_ref_path_ready:
                missing.append("ref_path")
            self.p3_reason = "等待 P3 组包：" + "、".join(missing)

    def request_release(self) -> dict[str, Any]:
        """P3 RELEASE_CMD. HTTP thread. Publishes only on /uc10/cmd.

        Never publishes /ugv/cmd_vel. Implementation choice: POST /api/release.
        """
        from std_msgs.msg import String

        with self._lock:
            ready = can_release_p3(
                map_frozen=self.p3_map_frozen,
                ref_path_ready=self.p3_ref_path_ready,
                p3_status=self.p3_status,
                p1_a_status=self.p1_a_status,
            )
            if not ready:
                if self.p3_status == P3_RELEASED:
                    err = "本分片已放行，不可再按"
                elif not self.p3_map_frozen or not self.p3_ref_path_ready:
                    err = "仅当冻结地图与参考路径均就绪时可放行"
                elif self.p1_a_status == P1_A_LOADING:
                    err = "A 仍在装载中，不可放行"
                else:
                    err = "当前不可放行"
                return {
                    "ok": False,
                    "error": err,
                    "p3_status": self.p3_status,
                    "map_frozen": self.p3_map_frozen,
                    "ref_path_ready": self.p3_ref_path_ready,
                }
            self.p3_seq = int(self.p3_seq) + 1
            self.p3_mission_id = new_p3_mission_id()
            self.p3_status = P3_RELEASED
            self.p3_released_wall = time.time()
            self.p3_reason = "已下发 RELEASE_CMD（C 不发 /ugv/cmd_vel）"
            path_id = ""
            if self.p3_ref_path:
                path_id = str(self.p3_ref_path.get("path_id") or "")
            payload = {
                "mission_id": self.p3_mission_id,
                "seq": self.p3_seq,
                "stamp": ros_stamp(),
                "source": "C",
                "cmd": CMD_RELEASE,
                "path_id": path_id,
                "map_v0": "/uc08/map_v0",
                "ref_path": self.ref_path_topic,
                "qr": False,
            }
            self._pending_release_cmd = payload
            self._last_cmd_payload = payload
            mission_id = self.p3_mission_id
            seq = self.p3_seq

        msg = String()
        msg.data = dumps(payload)
        self.cmd_pub.publish(msg)
        self.node.get_logger().info(
            f"C issued RELEASE_CMD mission_id={mission_id} seq={seq} "
            f"path_id={path_id} (no /ugv/cmd_vel)"
        )
        return {
            "ok": True,
            "mission_id": mission_id,
            "seq": seq,
            "cmd": CMD_RELEASE,
            "path_id": path_id,
            "no_cmd_vel": True,
        }

    def _on_event(self, msg) -> None:
        data = parse_json_msg(msg.data)
        if not data:
            return
        source = str(data.get("source") or "").upper()
        if source not in ("A", "B"):
            return
        event = str(data.get("event") or "")
        mission_id = str(data.get("mission_id") or "")
        try:
            seq = int(data.get("seq") or 0)
        except (TypeError, ValueError):
            seq = 0
        if event in (EVENT_LOAD_DONE, EVENT_ROUTE_ACK):
            self._on_p1_event(source, event, mission_id, seq, data)
            return
        if event in (EVENT_WP_REACHED, EVENT_ABORTED):
            self._on_p2_event(source, event, mission_id, seq, data)
            return
        with self._lock:
            if not self.mission_id or mission_id != self.mission_id or seq != self.seq:
                return
            side = self.A if source == "A" else self.B
            if side.status in (PASS, FAIL, TIMEOUT):
                return  # already has a terminal result for this mission; do not infer a new conclusion
            side.event = event
            side.reason = str(data.get("reason") or "")
            if "sensors_ok" in data:
                side.sensors_ok = bool(data.get("sensors_ok"))
            ev_stamp = stamp_to_float(data.get("stamp"))
            side.event_wall = ev_stamp if ev_stamp else time.time()
            if event == EVENT_READY:
                side.status = PASS
                if side.sensors_ok is None:
                    side.sensors_ok = True
            elif event == EVENT_FAILED:
                side.status = FAIL
                if side.sensors_ok is None:
                    side.sensors_ok = False
            else:
                # Unknown event name: do not infer pass or fail.
                return
            self._refresh_overall_locked()

    def _on_p1_event(self, source: str, event: str, mission_id: str, seq: int, data: dict) -> None:
        with self._lock:
            if self.p1_status == P1_IDLE:
                return
            if self.p1_mission_id and mission_id and mission_id != self.p1_mission_id:
                return
            if event == EVENT_LOAD_DONE and source == "A":
                if self.p1_a_status == P1_A_WAITING:
                    return
                self.p1_a_status = P1_A_WAITING
                self.p1_a_event = event
                self.p1_a_reason = str(data.get("reason") or "")
                ev_stamp = stamp_to_float(data.get("stamp"))
                self.p1_a_event_wall = ev_stamp if ev_stamp else time.time()
                self._refresh_p1_locked()
            elif event == EVENT_ROUTE_ACK and source == "B":
                route_id = str(data.get("route_id") or "")
                if self.p1_route_id and route_id and route_id != self.p1_route_id:
                    return
                # Do not infer a missing ACK; only latch once received.
                if self.p1_route_ack:
                    return
                self.p1_route_ack = True
                self.p1_route_ack_reason = str(data.get("reason") or "")
                ev_stamp = stamp_to_float(data.get("stamp"))
                self.p1_route_ack_wall = ev_stamp if ev_stamp else time.time()
            # Unknown combination: do not infer.

    def _on_p2_event(self, source: str, event: str, mission_id: str, seq: int, data: dict) -> None:
        with self._lock:
            if self.p2_status == P2_IDLE:
                return
            if self.p2_mission_id and mission_id and mission_id != self.p2_mission_id:
                return
            if event == EVENT_WP_REACHED and source == "B":
                if self.p2_status not in (P2_FLYING,):
                    return
                try:
                    wid = int(data.get("wp_id"))
                except (TypeError, ValueError):
                    return
                if wid not in self.p2_reached_wp_ids:
                    self.p2_reached_wp_ids.append(wid)
                self.p2_last_wp = {
                    "wp_id": wid,
                    "x": data.get("x"),
                    "y": data.get("y"),
                    "z": data.get("z"),
                    "frame_id": data.get("frame_id") or "map",
                    "stamp": data.get("stamp"),
                }
                last = bool(data.get("last_coverage")) or wid == COVERAGE_COUNT
                if last:
                    # Complete only on last coverage WP_REACHED; do not infer
                    # from a missing event, and do not treat this as P3.
                    self.p2_status = P2_DONE
                    self.p2_current_wp_id = COVERAGE_COUNT
                    self.p2_reason = "已飞完覆盖段并就地悬停（未执行降落航点，未扫描）"
                else:
                    self.p2_current_wp_id = wid + 1
            elif event == EVENT_ABORTED and source == "B":
                if self.p2_status != P2_FLYING:
                    return
                self.p2_status = P2_ABORTED
                self.p2_reason = str(data.get("reason") or "已中止并就地悬停")
                self.p2_aborted_pose = {
                    "x": data.get("x"),
                    "y": data.get("y"),
                    "z": data.get("z"),
                    "frame_id": data.get("frame_id") or "map",
                    "return_to_pad": bool(data.get("return_to_pad", False)),
                }
            # Unknown combination: do not infer.

    def _refresh_p1_locked(self) -> None:

        # Overall complete when the route has been published and A has LOAD_DONE.
        # A missing ROUTE_ACK is not inferred and is not required.
        if self.p1_status == P1_IDLE:
            return
        if self.p1_route_status == P1_ROUTE_PUBLISHED and self.p1_a_status == P1_A_WAITING:
            self.p1_status = P1_DONE

    def _refresh_overall_locked(self) -> None:
        self.overall = recompute_overall(self.A.status, self.B.status)
        if self.overall == FAIL:
            parts = []
            if self.A.status == FAIL:
                parts.append("A 失败" + (f"：{self.A.reason}" if self.A.reason else ""))
            if self.B.status == FAIL:
                parts.append("B 失败" + (f"：{self.B.reason}" if self.B.reason else ""))
            self.overall_reason = "；".join(parts)
        elif self.overall == TIMEOUT:
            missing = []
            if self.A.status == TIMEOUT:
                missing.append("A")
            if self.B.status == TIMEOUT:
                missing.append("B")
            self.overall_reason = (
                "等待自检结果超时（%s s），%s 无终态" % (int(self.timeout_s), "、".join(missing) or "一侧")
            )
        elif self.overall == PASS:
            self.overall_reason = "A 与 B 均 READY"
        else:
            self.overall_reason = ""

    def _check_timeout_locked(self) -> None:
        if self.overall not in (RUNNING, FAIL):
            # FAIL may still have a side running; still apply per-side timeout.
            if self.overall != FAIL:
                return
        if self.started_wall is None:
            return
        if time.time() - self.started_wall < self.timeout_s:
            return
        changed = False
        for side in (self.A, self.B):
            if side.status == RUNNING:
                side.status = TIMEOUT
                side.reason = f"等待自检结果超过 {self.timeout_s:.0f} s，仍无终态"
                changed = True
        if changed:
            self._refresh_overall_locked()

    def _on_timer(self) -> None:
        from std_msgs.msg import String

        with self._lock:
            pending = self._pending_cmd
            self._pending_cmd = None
            pending_load = self._pending_load_cmd
            pending_route = self._pending_route
            pending_release = self._pending_release_cmd
            self._pending_load_cmd = None
            self._pending_route = None
            self._pending_release_cmd = None
            self._check_timeout_locked()
            snapshot = self.snapshot_locked()
        if pending is not None:
            msg = String()
            msg.data = dumps(pending)
            self.cmd_pub.publish(msg)
        if pending_load is not None:
            msg = String()
            msg.data = dumps(pending_load)
            self.cmd_pub.publish(msg)
        if pending_route is not None:
            msg = String()
            msg.data = dumps(pending_route)
            self.route_pub.publish(msg)
        if pending_release is not None:
            msg = String()
            msg.data = dumps(pending_release)
            self.cmd_pub.publish(msg)
        state_msg = String()
        state_msg.data = dumps(snapshot)
        self.state_pub.publish(state_msg)
        try:
            HUB.broadcast_text(dumps({"type": "state", **snapshot}))
        except Exception:
            traceback.print_exc()

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return self.snapshot_locked()

    def snapshot_locked(self) -> dict[str, Any]:
        now = time.time()
        a = self.A.public(now, self.freshness_s)
        b = self.B.public(now, self.freshness_s)
        overall_status = recompute_overall(self.A.status, self.B.status)
        overall_degraded = overall_status in (FAIL, TIMEOUT) or (
            overall_status == RUNNING and (a["degraded"] or b["degraded"])
        )
        overall_label = status_label(overall_status)
        if overall_status == RUNNING and overall_degraded:
            overall_label = f"{overall_label}（降级）"
        elapsed = None if self.started_wall is None else max(0.0, now - self.started_wall)
        return {
            "stamp": ros_stamp(now),
            "source": "C",
            "mission_id": self.mission_id,
            "seq": self.seq,
            "overall": {
                "status": overall_status,
                "label": overall_label,
                "reason": self.overall_reason,
                "degraded": overall_degraded,
            },
            "A": a,
            "B": b,
            "timeout_s": self.timeout_s,
            "freshness_s": self.freshness_s,
            "can_start": can_start(overall_status, self.A.status, self.B.status)
            and self.p1_status != P1_RUNNING,
            "can_start_p1": can_start_p1(overall_status, self.p1_status),
            "can_start_p2": can_start_p2(self.p1_status, self.p2_status),
            "can_abort_p2": can_abort_p2(self.p2_status),
            "can_release_p3": can_release_p3(
                map_frozen=self.p3_map_frozen,
                ref_path_ready=self.p3_ref_path_ready,
                p3_status=self.p3_status,
                p1_a_status=self.p1_a_status,
            ),
            "started_wall": self.started_wall,
            "elapsed_s": elapsed,
            "app_publishers": list(self.app_publishers),
            "p1": self._p1_public_locked(now),
            "p2": self._p2_public_locked(now),
            "p3": self._p3_public_locked(now),
            "final_target": dict(self.final_target) if self.final_target else None,
            "notes": {
                "implementation_choices_unratified": True,
                "not_p0_full": True,
                "minimal_p3_no_qr": True,
                "cmd": CMD_SELF_CHECK,
                "fail_event": EVENT_FAILED,
                "no_cmd_vel": True,
                "no_flight_setpoint": True,
                "start_cmd_on_uc10_cmd_only": True,
                "release_cmd_on_uc10_cmd_only": True,
            },
        }

    def _p1_public_locked(self, now: float) -> dict[str, Any]:
        a_elapsed = None
        if self.p1_started_wall is not None and self.p1_a_status != P1_A_IDLE:
            end = self.p1_a_event_wall if self.p1_a_event_wall is not None else now
            a_elapsed = max(0.0, end - self.p1_started_wall)
        load_done_elapsed = None
        if self.p1_a_status == P1_A_WAITING and self.p1_started_wall and self.p1_a_event_wall:
            load_done_elapsed = max(0.0, self.p1_a_event_wall - self.p1_started_wall)
        route_ack_label = "尚无回执"
        if self.p1_route_ack:
            route_ack_label = "已收到（ROUTE_ACK）"
        n_wp = 0
        if self.p1_route and isinstance(self.p1_route.get("waypoints"), list):
            n_wp = len(self.p1_route["waypoints"])
        return {
            "status": self.p1_status,
            "label": p1_overall_label(self.p1_status),
            "mission_id": self.p1_mission_id,
            "seq": self.p1_seq,
            "started_wall": self.p1_started_wall,
            "A": {
                "status": self.p1_a_status,
                "label": p1_a_label(self.p1_a_status),
                "event": self.p1_a_event,
                "reason": self.p1_a_reason,
                "elapsed_s": a_elapsed,
            },
            "route": {
                "status": self.p1_route_status,
                "label": p1_route_label(self.p1_route_status),
                "route_id": self.p1_route_id,
                "topic": self.route_topic,
                "waypoint_count": n_wp,
                "ack": self.p1_route_ack,
                "ack_label": route_ack_label,
                "ack_reason": self.p1_route_ack_reason,
            },
            "load_cmd_wall": self.p1_load_cmd_wall,
            "route_pub_wall": self.p1_route_pub_wall,
            "dual_send_dt_s": self.p1_dual_send_dt_s,
            "load_done_elapsed_s": load_done_elapsed,
            "notes": {
                "not_auto_p2": True,
                "implementation_choices_unratified": True,
            },
        }

    def _p2_public_locked(self, now: float) -> dict[str, Any]:
        elapsed = None
        if self.p2_started_wall is not None and self.p2_status != P2_IDLE:
            elapsed = max(0.0, now - self.p2_started_wall)
        reason = self.p2_reason
        if not reason:
            if self.p2_status == P2_IDLE:
                if self.p1_status == P1_DONE:
                    reason = "P1 已完成。不自动进入 P2；按下「起飞」才会下发 START。"
                else:
                    reason = "等待 P1 本分片完成（临时航线已发布且 A 已 LOAD_DONE 等待）。"
            elif self.p2_status == P2_FLYING:
                cur = self.p2_current_wp_id
                n = len(self.p2_reached_wp_ids)
                reason = f"飞行中：已到 {n}/{COVERAGE_COUNT} 个覆盖航点" + (f"，当前目标 wp_id={cur}" if cur else "")
        return {
            "status": self.p2_status,
            "label": p2_overall_label(self.p2_status),
            "mission_id": self.p2_mission_id,
            "seq": self.p2_seq,
            "started_wall": self.p2_started_wall,
            "elapsed_s": elapsed,
            "current_wp_id": self.p2_current_wp_id,
            "reached_wp_ids": list(self.p2_reached_wp_ids),
            "reached_count": len(self.p2_reached_wp_ids),
            "coverage_count": COVERAGE_COUNT,
            "last_wp": self.p2_last_wp,
            "aborted_pose": self.p2_aborted_pose,
            "reason": reason,
            "route_id": self.p1_route_id,
            "notes": {
                "no_scan": True,
                "no_land_wp": True,
                "no_auto_p3": True,
                "abort_returns_to_pad": False,
                "implementation_choices_unratified": True,
            },
        }

    def _p3_public_locked(self, now: float) -> dict[str, Any]:
        path = None
        if self.p3_ref_path:
            path = {
                "path_id": self.p3_ref_path.get("path_id") or "",
                "topic": self.ref_path_topic,
                "n_points": self.p3_ref_path.get("n_points"),
                "length_m": self.p3_ref_path.get("length_m"),
                "start": self.p3_ref_path.get("start"),
                "goal": self.p3_ref_path.get("goal"),
            }
        age = None
        if self.p3_ref_path_wall is not None:
            age = max(0.0, now - self.p3_ref_path_wall)
        return {
            "status": self.p3_status,
            "label": p3_overall_label(self.p3_status),
            "mission_id": self.p3_mission_id,
            "seq": self.p3_seq,
            "reason": self.p3_reason,
            "map_frozen": self.p3_map_frozen,
            "map_frozen_topic": self.map_frozen_topic,
            "map_v0_topic": "/uc08/map_v0",
            "ref_path_ready": self.p3_ref_path_ready,
            "ref_path": path,
            "ref_path_age_s": age,
            "released_wall": self.p3_released_wall,
            "notes": {
                "no_qr": True,
                "no_cmd_vel_from_c": True,
                "implementation_choices_unratified": True,
            },
        }

    def destroy(self) -> None:
        try:
            self.node.destroy_node()
        except Exception:
            pass


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        sys.stderr.write("%s - %s\n" % (self.address_string(), fmt % args))

    def _cors(self) -> None:
        origin = self.headers.get("Origin", "*")
        self.send_header("Access-Control-Allow-Origin", origin or "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Allow-Credentials", "true")
        self.send_header("Vary", "Origin")

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.end_headers()

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/ws", "/ws/"):
            self._handle_ws()
            return
        if path in ("/api/state", "/api/status"):
            return self._send_json(200, self._state_payload())
        if path in ("/api/health", "/"):
            return self._send_json(
                200,
                {
                    "ok": True,
                    "service": "uc10_dispatch",
                    "ros": DISPATCH is not None,
                    "http_port": int(CFG.get("http_port", 8092)),
                    "app_publishers": (
                        ["/uc10/cmd", "/uc10/state", "/uc09/route"] if DISPATCH else []
                    ),
                },
            )
        self.send_error(404)

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        if path in (
            "/api/self_check",
            "/api/self-check",
            "/api/start",
            "/api/takeoff",
            "/api/abort",
            "/api/release",
        ):
            length = int(self.headers.get("Content-Length") or 0)
            if length:
                try:
                    self.rfile.read(length)
                except Exception:
                    pass
            if DISPATCH is None:
                return self._send_json(503, {"ok": False, "error": "调度 ROS 节点未运行"})
            try:
                if path in ("/api/start",):
                    result = DISPATCH.request_start()
                elif path in ("/api/takeoff",):
                    result = DISPATCH.request_takeoff()
                elif path in ("/api/abort",):
                    result = DISPATCH.request_abort()
                elif path in ("/api/release",):
                    result = DISPATCH.request_release()
                else:
                    result = DISPATCH.request_self_check()
            except Exception as exc:
                traceback.print_exc()
                return self._send_json(500, {"ok": False, "error": str(exc)})
            code = 200 if result.get("ok") else 409
            return self._send_json(code, result)
        self.send_error(404)

    def _state_payload(self) -> dict[str, Any]:
        if DISPATCH is None:
            now = time.time()
            empty = {
                "name": "",
                "status": IDLE,
                "label": status_label(IDLE),
                "reason": "",
                "event": None,
                "sensors_ok": None,
                "age_s": None,
                "degraded": False,
                "freshness_note": "",
            }
            a = dict(empty)
            a["name"] = "A"
            b = dict(empty)
            b["name"] = "B"
            return {
                "stamp": ros_stamp(now),
                "source": "C",
                "mission_id": "",
                "seq": 0,
                "overall": {
                    "status": IDLE,
                    "label": status_label(IDLE),
                    "reason": "调度 ROS 节点未运行",
                    "degraded": False,
                },
                "A": a,
                "B": b,
                "timeout_s": float(CFG.get("timeout_s", 15.0)),
                "freshness_s": float(CFG.get("freshness_s", 2.0)),
                "can_start": False,
                "can_start_p1": False,
                "can_start_p2": False,
                "can_abort_p2": False,
                "can_release_p3": False,
                "started_wall": None,
                "elapsed_s": None,
                "app_publishers": [],
                "p1": {
                    "status": P1_IDLE,
                    "label": p1_overall_label(P1_IDLE),
                    "mission_id": "",
                    "seq": 0,
                    "started_wall": None,
                    "A": {
                        "status": P1_A_IDLE,
                        "label": p1_a_label(P1_A_IDLE),
                        "event": None,
                        "reason": "",
                        "elapsed_s": None,
                    },
                    "route": {
                        "status": P1_ROUTE_IDLE,
                        "label": p1_route_label(P1_ROUTE_IDLE),
                        "route_id": "",
                        "topic": str(CFG.get("route_topic", "/uc09/route")),
                        "waypoint_count": 0,
                        "ack": False,
                        "ack_label": "尚无回执",
                        "ack_reason": "",
                    },
                    "load_cmd_wall": None,
                    "route_pub_wall": None,
                    "dual_send_dt_s": None,
                    "load_done_elapsed_s": None,
                    "notes": {"not_auto_p2": True, "ros_unavailable": True},
                },
                "p2": {
                    "status": P2_IDLE,
                    "label": p2_overall_label(P2_IDLE),
                    "mission_id": "",
                    "seq": 0,
                    "started_wall": None,
                    "elapsed_s": None,
                    "current_wp_id": None,
                    "reached_wp_ids": [],
                    "reached_count": 0,
                    "coverage_count": COVERAGE_COUNT,
                    "last_wp": None,
                    "aborted_pose": None,
                    "reason": "调度 ROS 节点未运行",
                    "route_id": "",
                    "notes": {"ros_unavailable": True, "no_auto_p3": True},
                },
                "p3": {
                    "status": P3_IDLE,
                    "label": p3_overall_label(P3_IDLE),
                    "mission_id": "",
                    "seq": 0,
                    "reason": "调度 ROS 节点未运行",
                    "map_frozen": False,
                    "map_frozen_topic": str(
                        CFG.get("map_frozen_topic", "/uc08/map_frozen")
                    ),
                    "map_v0_topic": "/uc08/map_v0",
                    "ref_path_ready": False,
                    "ref_path": None,
                    "ref_path_age_s": None,
                    "released_wall": None,
                    "notes": {"no_qr": True, "no_cmd_vel_from_c": True, "ros_unavailable": True},
                },
                "notes": {
                    "ros_unavailable": True,
                    "not_p0_full": True,
                    "minimal_p3_no_qr": True,
                },
            }
        return DISPATCH.snapshot()

    def _send_json(self, code: int, obj: dict[str, Any]) -> None:
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self._cors()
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
        self._cors()
        self.end_headers()
        sock = self.connection
        HUB.add(sock)
        try:
            first = dumps({"type": "state", **self._state_payload()})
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
                # Ignore client text: commands go through POST /api/self_check only.
        except Exception:
            pass
        finally:
            HUB.discard(sock)


def main():
    global DISPATCH, CFG, ROS_AVAILABLE

    parser = argparse.ArgumentParser(description="UC-10 C dispatch (P0 self-check + P1 start slice)")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument(
        "--http-only",
        action="store_true",
        help="Serve HTTP/WS without ROS (idle state only; cannot issue SELF_CHECK)",
    )
    args = parser.parse_args()
    CFG = load_yaml_config(args.config, DEFAULTS)
    host = args.host or str(CFG["http_host"])
    port = int(args.port or CFG["http_port"])

    dispatch = None
    if not args.http_only:
        try:
            import rclpy

            rclpy.init()
            dispatch = DispatchNode(CFG)
            DISPATCH = dispatch
            ROS_AVAILABLE = True
        except Exception:
            traceback.print_exc()
            print(
                "Failed to start /uc10_dispatch ROS node; HTTP will run without publishing.",
                file=sys.stderr,
            )
            dispatch = None
            DISPATCH = None

    stop = threading.Event()
    spin_thread = None
    if dispatch is not None:
        import rclpy

        def _spin():
            try:
                rclpy.spin(dispatch.node)
            except Exception:
                if not stop.is_set():
                    traceback.print_exc()

        spin_thread = threading.Thread(target=_spin, name="rclpy-spin", daemon=True)
        spin_thread.start()

    httpd = ThreadingHTTPServer((host, port), Handler)
    print(
        f"UC-10 dispatch at http://{host}:{port}/  ws://{host}:{port}/ws  "
        f"ROS={'yes' if DISPATCH else 'no'}  publishers={['/uc10/cmd','/uc10/state','/uc09/route'] if DISPATCH else []}",
        flush=True,
    )
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nshutting down uc10_dispatch", flush=True)
    finally:
        stop.set()
        httpd.shutdown()
        if dispatch is not None:
            dispatch.destroy()
        try:
            import rclpy

            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
