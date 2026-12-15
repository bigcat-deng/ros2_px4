#!/usr/bin/env python3
"""A-side P5: after /uc02 arrived, align into delivery zone then binary deliver.

Listens for:
  - latched /uc09/ref_path (fallback goal + approach yaw)
  - /uc02/state status=arrived (may include qr_goal after second leg)
  - /uc07/confirmed_target and /uc10/state final_target (prefer QR center)

Uses Nav2 NavigateToPose (+ Spin for yaw). Never publishes /ugv/cmd_vel itself
(C / sitrep / dispatch stay off that whitelist). Delivery zone is the this-run
QR center (under UAV final hover) when known. No P6 land/RTB.

Publishes /uc04/state JSON. Settled conclusions: ALIGNED / delivered / failed.
Sitrep may display those only — it does not adjudicate.
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
from typing import Any, Optional

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def yaw_to_quat(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def yaw_from_quat(q: Quaternion) -> float:
    # yaw from quaternion (ENU, z-up)
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_pi(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def footprint_corners(
    x: float, y: float, yaw: float, half_l: float, half_w: float
) -> list[tuple[float, float]]:
    c, s = math.cos(yaw), math.sin(yaw)
    local = [
        (half_l, half_w),
        (half_l, -half_w),
        (-half_l, half_w),
        (-half_l, -half_w),
    ]
    out: list[tuple[float, float]] = []
    for lx, ly in local:
        out.append((x + c * lx - s * ly, y + s * lx + c * ly))
    return out


def corners_in_zone(
    corners: list[tuple[float, float]], cx: float, cy: float, half: float
) -> bool:
    for px, py in corners:
        if abs(px - cx) > half + 1e-6 or abs(py - cy) > half + 1e-6:
            return False
    return True


class AlignDeliver(Node):
    def __init__(
        self,
        zone_half_m: float,
        half_l: float,
        half_w: float,
        yaw_tol: float,
        deliver_s: float,
        auto_deliver: bool,
    ) -> None:
        super().__init__("uc04_align_deliver")
        self._cb = ReentrantCallbackGroup()
        self.zone_half_m = float(zone_half_m)
        self.half_l = float(half_l)
        self.half_w = float(half_w)
        self.yaw_tol = float(yaw_tol)
        self.deliver_s = float(deliver_s)
        self.auto_deliver = bool(auto_deliver)

        self._lock = threading.Lock()
        self._ref: Optional[dict[str, Any]] = None
        self._odom: Optional[tuple[float, float, float]] = None  # x,y,yaw
        self._busy = False
        self._done_keys: set[str] = set()
        self._pending_arrived: Optional[dict[str, Any]] = None
        self._last_status = "idle"
        self._aligned_payload: Optional[dict[str, Any]] = None
        self._confirmed_qr: Optional[dict[str, Any]] = None
        self._final_target: Optional[dict[str, Any]] = None

        latch_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        volatile_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(
            String, "/uc09/ref_path", self._on_ref_path, latch_qos, callback_group=self._cb
        )
        self.create_subscription(
            String, "/uc02/state", self._on_uc02, volatile_qos, callback_group=self._cb
        )
        self.create_subscription(
            String, "/uc10/state", self._on_uc10_state, volatile_qos, callback_group=self._cb
        )
        self.create_subscription(
            String,
            "/uc07/confirmed_target",
            self._on_qr,
            volatile_qos,
            callback_group=self._cb,
        )
        self.create_subscription(
            String, "/uc07/detection", self._on_qr, volatile_qos, callback_group=self._cb
        )
        self.create_subscription(
            Odometry, "/ugv/odom", self._on_odom, volatile_qos, callback_group=self._cb
        )

        self.state_pub = self.create_publisher(String, "/uc04/state", volatile_qos)
        # Optional binary event for dispatch/logs; sitrep reads /uc04/state only.
        self.event_pub = self.create_publisher(String, "/uc10/event", volatile_qos)

        self._nav_client = ActionClient(
            self, NavigateToPose, "navigate_to_pose", callback_group=self._cb
        )
        self._spin_client = ActionClient(self, Spin, "spin", callback_group=self._cb)

        self.create_timer(0.5, self._tick, callback_group=self._cb)
        self._publish_state("idle", "waiting for /uc02 arrived + /uc09/ref_path", settled=False)
        self.get_logger().info(
            f"uc04_align_deliver ready zone_half={self.zone_half_m} "
            f"footprint={2*self.half_l:.2f}x{2*self.half_w:.2f} "
            f"yaw_tol={self.yaw_tol} deliver_s={self.deliver_s}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        with self._lock:
            self._odom = (float(p.x), float(p.y), float(yaw))

    def _on_ref_path(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warn(f"bad ref_path JSON: {exc}")
            return
        points = data.get("points") or []
        if len(points) < 2 and not data.get("goal"):
            return
        with self._lock:
            self._ref = data
        self.get_logger().info(
            f"latched ref_path path_id={data.get('path_id')} goal={data.get('goal')}"
        )

    def _on_qr(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(data, dict) or data.get("x") is None or data.get("y") is None:
            return
        src = str(data.get("xy_source") or "")
        if src in ("uav_placeholder", "none", "venue_map_prior"):
            return
        with self._lock:
            self._confirmed_qr = {
                "x": float(data["x"]),
                "y": float(data["y"]),
                "xy_source": src or "qr",
            }

    def _on_uc10_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        ft = data.get("final_target")
        if isinstance(ft, dict):
            with self._lock:
                self._final_target = dict(ft)

    def _on_uc02(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        status = str(data.get("status") or "").lower()
        if status != "arrived":
            return
        key = str(
            data.get("key")
            or data.get("mission_id")
            or data.get("path_id")
            or "arrived"
        )
        with self._lock:
            if key in self._done_keys or self._busy:
                return
            self._pending_arrived = {"key": key, "uc02": data}
        self.get_logger().info(f"/uc02 arrived key={key} — queue align+deliver")

    def _goal_and_yaw(
        self, ref: dict[str, Any], uc02: Optional[dict[str, Any]] = None
    ) -> tuple[float, float, float]:
        """Prefer this-run QR center (under UAV final); fall back to orange end."""
        with self._lock:
            conf = dict(self._confirmed_qr) if self._confirmed_qr else None
            ft = dict(self._final_target) if self._final_target else None
        gx = gy = None
        if isinstance(uc02, dict):
            qg = uc02.get("qr_goal")
            if isinstance(qg, (list, tuple)) and len(qg) >= 2:
                gx, gy = float(qg[0]), float(qg[1])
        if gx is None and conf is not None:
            gx, gy = float(conf["x"]), float(conf["y"])
        if gx is None and ft is not None:
            if ft.get("detected_x") is not None and ft.get("detected_y") is not None:
                gx, gy = float(ft["detected_x"]), float(ft["detected_y"])
            elif ft.get("preset_x") is not None and ft.get("preset_y") is not None:
                gx, gy = float(ft["preset_x"]), float(ft["preset_y"])
        goal = ref.get("goal")
        points = ref.get("points") or []
        if gx is None:
            if isinstance(goal, (list, tuple)) and len(goal) >= 2:
                gx, gy = float(goal[0]), float(goal[1])
            elif len(points) >= 1:
                gx, gy = float(points[-1][0]), float(points[-1][1])
            else:
                gx, gy = 2.5, -2.5
        yaw = -math.pi / 2.0  # default face south (approach from pad1)
        if self._odom is not None:
            yaw = math.atan2(gy - self._odom[1], gx - self._odom[0])
        elif len(points) >= 2:
            a, b = points[-2], points[-1]
            yaw = math.atan2(float(b[1]) - float(a[1]), float(b[0]) - float(a[0]))
        return gx, gy, yaw

    def _pose_snapshot(self) -> Optional[dict[str, float]]:
        with self._lock:
            odom = self._odom
        if not odom:
            return None
        x, y, yaw = odom
        return {"x": round(x, 4), "y": round(y, 4), "yaw": round(yaw, 4)}

    def _zone_ok(self, cx: float, cy: float, yaw_goal: float) -> tuple[bool, bool, dict[str, Any]]:
        with self._lock:
            odom = self._odom
        info: dict[str, Any] = {
            "zone": {"cx": cx, "cy": cy, "half": self.zone_half_m},
            "footprint_half_l": self.half_l,
            "footprint_half_w": self.half_w,
        }
        if not odom:
            return False, False, info
        x, y, yaw = odom
        corners = footprint_corners(x, y, yaw, self.half_l, self.half_w)
        in_zone = corners_in_zone(corners, cx, cy, self.zone_half_m)
        yaw_ok = abs(wrap_pi(yaw - yaw_goal)) <= self.yaw_tol
        info["pose"] = {"x": round(x, 4), "y": round(y, 4), "yaw": round(yaw, 4)}
        info["corners"] = [[round(a, 4), round(b, 4)] for a, b in corners]
        info["in_zone"] = in_zone
        info["yaw_ok"] = yaw_ok
        info["yaw_err"] = round(wrap_pi(yaw - yaw_goal), 4)
        return in_zone, yaw_ok, info

    def _publish_state(
        self,
        status: str,
        detail: str,
        *,
        settled: bool,
        **extra: Any,
    ) -> None:
        payload = {
            "cmd": "UC04_STATE",
            "status": status,
            "detail": detail,
            "settled": bool(settled),
            "stamp_wall": time.time(),
            **extra,
        }
        pose = self._pose_snapshot()
        if pose and "pose" not in payload:
            payload["pose"] = pose
        self._last_status = status
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.state_pub.publish(msg)

    def _publish_event(self, event: str, mission_id: str, reason: str) -> None:
        payload = {
            "event": event,
            "source": "A",
            "mission_id": mission_id,
            "reason": reason,
            "stamp_wall": time.time(),
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.event_pub.publish(msg)

    def _wait_future(self, fut, timeout_s: float):
        deadline = time.time() + timeout_s
        while rclpy.ok() and not fut.done():
            if time.time() > deadline:
                return None
            time.sleep(0.05)
        return fut.result() if fut.done() else None

    def _navigate_to(self, x: float, y: float, yaw: float) -> tuple[bool, str]:
        if not self._nav_client.wait_for_server(timeout_sec=5.0):
            return False, "navigate_to_pose server unavailable"
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.position.z = 0.0
        ps.pose.orientation = yaw_to_quat(yaw)
        goal.pose = ps
        send_fut = self._nav_client.send_goal_async(goal)
        handle = self._wait_future(send_fut, 30.0)
        if handle is None or not handle.accepted:
            return False, "NavigateToPose rejected"
        result_fut = handle.get_result_async()
        result = self._wait_future(result_fut, 180.0)
        if result is None:
            handle.cancel_goal_async()
            return False, "NavigateToPose timeout"
        # action_msgs STATUS_SUCCEEDED = 4
        status = int(getattr(result, "status", 0) or 0)
        if status == 4:
            return True, "NavigateToPose succeeded"
        return False, f"NavigateToPose status={status}"

    def _spin_yaw(self, target_yaw: float) -> tuple[bool, str]:
        with self._lock:
            odom = self._odom
        if not odom:
            return False, "no odom for spin"
        _, _, yaw = odom
        delta = wrap_pi(target_yaw - yaw)
        if abs(delta) <= self.yaw_tol:
            return True, "yaw already ok"
        if not self._spin_client.wait_for_server(timeout_sec=5.0):
            return False, "spin server unavailable"
        goal = Spin.Goal()
        goal.target_yaw = float(delta)
        goal.time_allowance.sec = 60
        goal.time_allowance.nanosec = 0
        send_fut = self._spin_client.send_goal_async(goal)
        handle = self._wait_future(send_fut, 30.0)
        if handle is None or not handle.accepted:
            return False, "Spin rejected"
        result_fut = handle.get_result_async()
        result = self._wait_future(result_fut, 90.0)
        if result is None:
            handle.cancel_goal_async()
            return False, "Spin timeout"
        status = int(getattr(result, "status", 0) or 0)
        if status == 4:
            return True, f"Spin ok delta={delta:.3f}"
        return False, f"Spin status={status}"

    def _tick(self) -> None:
        with self._lock:
            pending = self._pending_arrived
            busy = self._busy
            ref = dict(self._ref) if self._ref else None
        if busy or not pending:
            return
        if not ref:
            self._publish_state(
                "waiting_path",
                "arrived seen; waiting for /uc09/ref_path",
                settled=False,
                key=pending.get("key"),
            )
            return
        with self._lock:
            self._busy = True
            self._pending_arrived = None
        threading.Thread(
            target=self._run_mission,
            args=(pending, ref),
            daemon=True,
            name="uc04-mission",
        ).start()

    def _run_mission(self, pending: dict[str, Any], ref: dict[str, Any]) -> None:
        key = str(pending.get("key") or "arrived")
        uc02 = pending.get("uc02") if isinstance(pending.get("uc02"), dict) else {}
        mission_id = str(uc02.get("mission_id") or key)
        gx, gy, yaw_goal = self._goal_and_yaw(ref, uc02)
        try:
            self._publish_state(
                "aligning",
                f"align to zone center ({gx:.2f},{gy:.2f}) yaw={yaw_goal:.2f}",
                settled=False,
                key=key,
                mission_id=mission_id,
                path_id=ref.get("path_id"),
                zone={"cx": gx, "cy": gy, "half": self.zone_half_m},
                yaw_goal=round(yaw_goal, 4),
            )

            in_zone, yaw_ok, zinfo = self._zone_ok(gx, gy, yaw_goal)
            if not (in_zone and yaw_ok):
                ok, detail = self._navigate_to(gx, gy, yaw_goal)
                if not ok:
                    self._publish_state(
                        "failed",
                        f"align nav failed: {detail}",
                        settled=True,
                        key=key,
                        mission_id=mission_id,
                        **zinfo,
                    )
                    self._publish_event("DELIVER_FAILED", mission_id, detail)
                    return
                # RPP yaw_goal_tolerance is loose — finish heading with Spin.
                ok_s, detail_s = self._spin_yaw(yaw_goal)
                if not ok_s:
                    self.get_logger().warn(f"spin soft-fail: {detail_s}")
                time.sleep(0.4)
                in_zone, yaw_ok, zinfo = self._zone_ok(gx, gy, yaw_goal)
                # One nudge if footprint still clips the zone line.
                if not in_zone:
                    ok2, detail2 = self._navigate_to(gx, gy, yaw_goal)
                    if not ok2:
                        self._publish_state(
                            "failed",
                            f"align nudge failed: {detail2}",
                            settled=True,
                            key=key,
                            mission_id=mission_id,
                            **zinfo,
                        )
                        self._publish_event("DELIVER_FAILED", mission_id, detail2)
                        return
                    time.sleep(0.3)
                    in_zone, yaw_ok, zinfo = self._zone_ok(gx, gy, yaw_goal)

            if not in_zone:
                self._publish_state(
                    "failed",
                    "footprint not wholly inside delivery zone (would cross lines)",
                    settled=True,
                    key=key,
                    mission_id=mission_id,
                    **zinfo,
                )
                self._publish_event(
                    "DELIVER_FAILED", mission_id, "footprint outside delivery zone"
                )
                return

            aligned = {
                "key": key,
                "mission_id": mission_id,
                "path_id": ref.get("path_id"),
                "yaw_goal": round(yaw_goal, 4),
                **zinfo,
            }
            self._aligned_payload = aligned
            self._publish_state(
                "ALIGNED",
                "whole vehicle inside delivery zone; pose settled",
                settled=True,
                **aligned,
            )
            self._publish_event("ALIGNED", mission_id, "zone clear, pose settled")

            if not self.auto_deliver:
                with self._lock:
                    self._done_keys.add(key)
                return

            self._publish_state(
                "delivering",
                f"binary delivery handshake ({self.deliver_s:.1f}s mock unload)",
                settled=False,
                **aligned,
            )
            t0 = time.time()
            while time.time() - t0 < self.deliver_s:
                with self._lock:
                    if self._odom is None:
                        self._publish_state(
                            "failed",
                            "odom lost during deliver handshake",
                            settled=True,
                            **aligned,
                        )
                        self._publish_event(
                            "DELIVER_FAILED", mission_id, "odom lost during deliver"
                        )
                        return
                time.sleep(0.2)

            # Re-check zone at unload complete — still must not cross lines.
            in_zone, _, zinfo2 = self._zone_ok(gx, gy, yaw_goal)
            if not in_zone:
                self._publish_state(
                    "failed",
                    "left delivery zone during unload",
                    settled=True,
                    key=key,
                    mission_id=mission_id,
                    **zinfo2,
                )
                self._publish_event(
                    "DELIVER_FAILED", mission_id, "left zone during unload"
                )
                return

            delivered = {**aligned, **zinfo2, "deliver_s": self.deliver_s}
            self._publish_state(
                "delivered",
                "unload handshake OK (binary delivered)",
                settled=True,
                **delivered,
            )
            self._publish_event("DELIVERED", mission_id, "binary delivered")
            with self._lock:
                self._done_keys.add(key)
        except Exception as exc:  # noqa: BLE001 — surface to state topic
            self.get_logger().error(f"uc04 mission error: {exc}")
            self._publish_state(
                "failed",
                f"exception: {exc}",
                settled=True,
                key=key,
                mission_id=mission_id,
            )
            self._publish_event("DELIVER_FAILED", mission_id, str(exc))
        finally:
            with self._lock:
                self._busy = False


def main() -> None:
    parser = argparse.ArgumentParser(description="P5 align + binary deliver after P4 arrived")
    parser.add_argument(
        "--zone-half-m",
        type=float,
        default=0.90,
        help="Half-size of axis-aligned delivery square around goal (m)",
    )
    parser.add_argument(
        "--half-l",
        type=float,
        default=0.50,
        help="UGV footprint half-length (m); chassis length 1.0",
    )
    parser.add_argument(
        "--half-w",
        type=float,
        default=0.25,
        help="UGV footprint half-width (m); chassis width 0.5",
    )
    parser.add_argument(
        "--yaw-tol",
        type=float,
        default=0.35,
        help="Yaw tolerance (rad) for ALIGNED",
    )
    parser.add_argument(
        "--deliver-s",
        type=float,
        default=4.0,
        help="Mock unload handshake duration (s)",
    )
    parser.add_argument(
        "--no-auto-deliver",
        action="store_true",
        help="Stop after ALIGNED (do not run binary deliver)",
    )
    args = parser.parse_args()

    rclpy.init()
    node = AlignDeliver(
        zone_half_m=args.zone_half_m,
        half_l=args.half_l,
        half_w=args.half_w,
        yaw_tol=args.yaw_tol,
        deliver_s=args.deliver_s,
        auto_deliver=not args.no_auto_deliver,
    )
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
