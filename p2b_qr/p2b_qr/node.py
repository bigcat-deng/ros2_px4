#!/usr/bin/env python3
"""UC-07 two-step: detect QR geometry, then confirm target_* plaintext.

Topics (std_msgs/String JSON, reliable+volatile):
  pub /uc07/detection         — Step A: stable QR position (may lack target_id)
  pub /uc07/confirmed_target  — Step B: confirmed target_01…06 (business truth)
  pub /uc07/state             — heartbeat

Map x/y: project the *camera-detected QR center* (pixel) into map ENU using
UAV Gazebo pose interpolated at the image stamp + down-cam intrinsics. Not UAV nadir
alone, not venue sticker priors.
"""

from __future__ import annotations

import json
import math
import time
from typing import Any, Dict, List, Optional, Set, Tuple

import numpy as np

try:
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
except ImportError as exc:  # pragma: no cover - Mac offline
    raise SystemExit(
        "rclpy/cv_bridge required. On guest: source /opt/ros/jazzy + workspace.\n"
        f"Import error: {exc}"
    ) from exc

from p2b_qr.decode import detect_bgr, quad_iou
from p2b_qr.gz_pose import GzPoseBuffer


def _rotate(q, v):
    """Rotate vector ``v`` by unit quaternion ``q`` = (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def volatile_qos() -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )


def sensor_qos() -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
    )


class _Track:
    __slots__ = (
        "detection_id",
        "corners",
        "streak",
        "published",
        "last_payload",
        "confirm_streak",
        "last_pub_wall",
    )

    def __init__(self, detection_id: str, corners: Tuple[Tuple[float, float], ...]):
        self.detection_id = detection_id
        self.corners = corners
        self.streak = 1
        self.published = False
        self.last_payload = ""
        self.confirm_streak = 0
        self.last_pub_wall = 0.0


class GroundQrRecognize(Node):
    def __init__(self) -> None:
        super().__init__("ground_qr_recognize")
        self.declare_parameter("image_topic", "/camera/down/image")
        self.declare_parameter("camera_info_topic", "/camera/down/camera_info")
        self.declare_parameter("detection_topic", "/uc07/detection")
        self.declare_parameter("confirmed_topic", "/uc07/confirmed_target")
        self.declare_parameter("state_topic", "/uc07/state")
        self.declare_parameter("detect_frames", 2)
        self.declare_parameter("confirm_frames", 2)
        self.declare_parameter("track_iou", 0.3)
        self.declare_parameter("wp_id", -1)
        self.declare_parameter("delivery_flag_default", False)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("publish_duplicate_confirms", False)
        self.declare_parameter("republish_detections", True)
        self.declare_parameter("detection_repub_s", 1.0)
        self.declare_parameter("gz_pose_topic", "/world/venue_25/pose/info")
        self.declare_parameter("uav_model_name", "x500_lidar_down_cam_down_0")
        self.declare_parameter("ground_z", 0.0)
        self.declare_parameter("pose_max_age_s", 1.0)
        self.declare_parameter("pose_history_s", 2.0)
        # Max distance (s) from image stamp to a buffered pose sample.
        self.declare_parameter("pose_max_gap_s", 0.1)
        # Down-cam ray in body FLU: image +v (down) → body −X, image +u (right)
        # → body −Y (FLU +Y is left). Verified against venue_25 sticker truth.
        self.declare_parameter("cam_body_x_from_v", -1.0)
        self.declare_parameter("cam_body_y_from_u", -1.0)

        image_topic = str(self.get_parameter("image_topic").value)
        camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        detection_topic = str(self.get_parameter("detection_topic").value)
        confirmed_topic = str(self.get_parameter("confirmed_topic").value)
        state_topic = str(self.get_parameter("state_topic").value)
        self.detect_frames = max(1, int(self.get_parameter("detect_frames").value))
        self.confirm_frames = max(1, int(self.get_parameter("confirm_frames").value))
        self.track_iou = float(self.get_parameter("track_iou").value)
        self.wp_id = int(self.get_parameter("wp_id").value)
        self.delivery_flag_default = bool(
            self.get_parameter("delivery_flag_default").value
        )
        self.frame_id = str(self.get_parameter("frame_id").value) or "map"
        self.publish_duplicate_confirms = bool(
            self.get_parameter("publish_duplicate_confirms").value
        )
        self.republish_detections = bool(
            self.get_parameter("republish_detections").value
        )
        self.detection_repub_s = float(self.get_parameter("detection_repub_s").value)
        self.ground_z = float(self.get_parameter("ground_z").value)
        self.pose_max_age_s = float(self.get_parameter("pose_max_age_s").value)
        self.pose_max_gap_s = float(self.get_parameter("pose_max_gap_s").value)
        self.cam_body_x_from_v = float(self.get_parameter("cam_body_x_from_v").value)
        self.cam_body_y_from_u = float(self.get_parameter("cam_body_y_from_u").value)

        self._bridge = CvBridge()
        self._tracks: List[_Track] = []
        self._next_det = 1
        self._confirmed: Set[str] = set()
        self._confirm_seq = 0
        self._detect_seq = 0
        self._last_decode: Optional[str] = None
        self._last_detection_id: Optional[str] = None
        self._frames = 0
        self._camera_info: Optional[CameraInfo] = None

        gz_topic = str(self.get_parameter("gz_pose_topic").value)
        model = str(self.get_parameter("uav_model_name").value)
        self._gz = GzPoseBuffer(
            gz_topic, model, float(self.get_parameter("pose_history_s").value)
        )
        self._gz.start()
        self._pose_rejects = 0
        self._last_pose_dt: Optional[float] = None
        self._last_pose_used: Optional[Dict[str, Any]] = None

        self.pub_detection = self.create_publisher(
            String, detection_topic, volatile_qos()
        )
        self.pub_confirmed = self.create_publisher(
            String, confirmed_topic, volatile_qos()
        )
        self.pub_state = self.create_publisher(String, state_topic, volatile_qos())
        self.create_subscription(Image, image_topic, self._on_image, sensor_qos())
        self.create_subscription(
            CameraInfo, camera_info_topic, self._on_camera_info, sensor_qos()
        )
        self.create_timer(1.0, self._on_timer)

        self.get_logger().info(
            f"two-step QR: {image_topic} → {detection_topic} / {confirmed_topic}; "
            f"map xy = project(QR center_px → relative to UAV → map); "
            f"gz model={model} pose={gz_topic} interpolated at image stamp "
            f"(no sticker prior)"
        )

    def destroy_node(self) -> bool:
        try:
            self._gz.stop()
        except Exception:  # noqa: BLE001
            pass
        return super().destroy_node()

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._camera_info = msg

    def _on_timer(self) -> None:
        pose, err = self._gz.latest(self.pose_max_age_s)
        payload = {
            "node": "ground_qr_recognize",
            "mode": "detect_then_decode",
            "frames": self._frames,
            "last_decode": self._last_decode,
            "last_detection_id": self._last_detection_id,
            "active_tracks": len(self._tracks),
            "confirmed": sorted(self._confirmed),
            "detect_seq": self._detect_seq,
            "confirm_seq": self._confirm_seq,
            "pose_ok": pose is not None,
            "pose_err": err or "",
            "pose_buffer": self._gz.stats(),
            "pose_rejects": self._pose_rejects,
            "last_pose_dt_s": self._last_pose_dt,
            "camera_info_ok": self._camera_info is not None,
            "stamp_wall_s": time.time(),
        }
        self.pub_state.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _on_image(self, msg: Image) -> None:
        self._frames += 1
        cv_img = self._to_bgr(msg)
        if cv_img is None:
            return

        observations = detect_bgr(cv_img)
        matched: Set[int] = set()
        for obs in observations:
            track = self._match_track(obs.corners_px, matched)
            if track is None:
                det_id = f"d-{self._next_det}"
                self._next_det += 1
                track = _Track(det_id, obs.corners_px)
                self._tracks.append(track)
            else:
                track.corners = obs.corners_px
                track.streak += 1
            matched.add(id(track))

            if obs.payload:
                if obs.payload == track.last_payload:
                    track.confirm_streak += 1
                else:
                    track.last_payload = obs.payload
                    track.confirm_streak = 1
            else:
                track.last_payload = ""
                track.confirm_streak = 0

            now_wall = time.time()
            due_repub = (
                self.republish_detections
                and track.published
                and (now_wall - track.last_pub_wall) >= self.detection_repub_s
            )
            if track.streak >= self.detect_frames and (
                not track.published or due_repub
            ):
                self._publish_detection(track, obs.confidence, msg)
                track.published = True
                track.last_pub_wall = now_wall

            # Confirm any stable plaintext (known target_* or new decoded content).
            if (
                bool((obs.payload or "").strip())
                and track.confirm_streak >= self.confirm_frames
                and (
                    obs.payload not in self._confirmed
                    or self.publish_duplicate_confirms
                )
            ):
                self._publish_confirmed(track, obs.payload.strip(), obs.confidence, msg)

        self._tracks = [t for t in self._tracks if id(t) in matched]

    def _match_track(
        self,
        corners: Tuple[Tuple[float, float], ...],
        already: Set[int],
    ) -> Optional[_Track]:
        best: Optional[_Track] = None
        best_iou = self.track_iou
        for track in self._tracks:
            if id(track) in already:
                continue
            iou = quad_iou(corners, track.corners)
            if iou >= best_iou:
                best_iou = iou
                best = track
        return best

    def _stamp(self, img: Image) -> Dict[str, int]:
        return {
            "sec": int(img.header.stamp.sec),
            "nanosec": int(img.header.stamp.nanosec),
        }

    def _estimate_map_xy(
        self, center_px: Tuple[float, float], img: Image
    ) -> Tuple[Optional[float], Optional[float], str, str]:
        """Project detected QR image center to map via UAV pose at image stamp."""
        t_img = float(img.header.stamp.sec) + float(img.header.stamp.nanosec) * 1e-9
        pose, err = self._gz.at(t_img, self.pose_max_gap_s)
        self._last_pose_used = None
        if pose is None:
            self._pose_rejects += 1
            return None, None, "none", f"no uav pose at image stamp ({err or 'unavailable'})"
        self._last_pose_dt = float(pose.get("dt", 0.0))
        self._last_pose_used = {
            "t": float(pose["t"]),
            "x": float(pose["x"]),
            "y": float(pose["y"]),
            "z": float(pose["z"]),
            "yaw": float(pose["yaw"]),
            "q": [float(c) for c in pose["q"]],
        }

        info = self._camera_info
        if info is None or len(info.k) < 6 or info.k[0] <= 1.0 or info.k[4] <= 1.0:
            return (
                None,
                None,
                "none",
                "camera_info required to project QR center relative to UAV",
            )

        uav_x = float(pose["x"])
        uav_y = float(pose["y"])
        uav_z = float(pose["z"])
        u, v = float(center_px[0]), float(center_px[1])
        fx = float(info.k[0])
        fy = float(info.k[4])
        cx = float(info.k[2]) if info.k[2] else float(info.width) * 0.5
        cy = float(info.k[5]) if info.k[5] else float(info.height) * 0.5

        # Pixel ray in body FLU (nadir camera), rotated by full UAV attitude
        # at the image stamp, then intersected with the ground plane.
        ray_b = (
            self.cam_body_x_from_v * (v - cy) / fy,
            self.cam_body_y_from_u * (u - cx) / fx,
            -1.0,
        )
        wx, wy, wz = _rotate(pose["q"], ray_b)
        if wz > -1e-3:
            return None, None, "none", "camera ray does not hit ground (attitude)"
        t = (self.ground_z - uav_z) / wz
        if t <= 0.0:
            return None, None, "none", "UAV below ground plane"
        dx, dy = t * wx, t * wy
        return (
            uav_x + dx,
            uav_y + dy,
            "qr_center_project",
            "QR image-center projected relative to UAV pose into map (not UAV point, not prior)",
        )

    def _publish_detection(
        self, track: _Track, confidence: float, img: Image
    ) -> None:
        self._detect_seq += 1
        self._last_detection_id = track.detection_id
        cx = sum(p[0] for p in track.corners) / 4.0
        cy = sum(p[1] for p in track.corners) / 4.0
        x, y, xy_source, xy_note = self._estimate_map_xy((cx, cy), img)
        body: Dict[str, Any] = {
            "event": "QR_DETECTED",
            "detection_id": track.detection_id,
            "stamp": self._stamp(img),
            "frame_id_image": img.header.frame_id or "camera_link",
            "corners_px": [[float(a), float(b)] for a, b in track.corners],
            "center_px": [float(cx), float(cy)],
            "x": x,
            "y": y,
            "frame_id": self.frame_id,
            "xy_source": xy_source,
            "xy_note": xy_note,
            "uav_pose": self._last_pose_used,
            "confidence": float(confidence),
            "wp_id": self.wp_id,
            "seq": self._detect_seq,
            "payload_hint": track.last_payload or None,
            "image_frame_id": img.header.frame_id or "",
        }
        self.pub_detection.publish(String(data=json.dumps(body, ensure_ascii=False)))
        if x is not None and y is not None:
            self.get_logger().info(
                f"DETECTED {track.detection_id} seq={self._detect_seq} "
                f"hint={track.last_payload or '-'} xy_source={xy_source} "
                f"xy=({x:.2f},{y:.2f}) px=({cx:.0f},{cy:.0f})"
            )
        else:
            self.get_logger().info(
                f"DETECTED {track.detection_id} seq={self._detect_seq} "
                f"hint={track.last_payload or '-'} xy_source={xy_source}"
            )

    def _publish_confirmed(
        self, track: _Track, target_id: str, confidence: float, img: Image
    ) -> None:
        self._confirmed.add(target_id)
        self._confirm_seq += 1
        self._last_decode = target_id
        self._last_detection_id = track.detection_id
        cx = sum(p[0] for p in track.corners) / 4.0
        cy = sum(p[1] for p in track.corners) / 4.0
        x, y, xy_source, xy_note = self._estimate_map_xy((cx, cy), img)
        body: Dict[str, Any] = {
            "event": "TARGET_CONFIRMED",
            "target_id": target_id,
            "detection_id": track.detection_id,
            "confidence": float(confidence),
            "stamp": self._stamp(img),
            "frame_id": self.frame_id,
            "seq": self._confirm_seq,
            "wp_id": self.wp_id,
            "delivery_flag": self.delivery_flag_default,
            "image_frame_id": img.header.frame_id or "",
            "corners_px": [[float(a), float(b)] for a, b in track.corners],
            "center_px": [float(cx), float(cy)],
            "x": x,
            "y": y,
            "xy_source": xy_source,
            "xy_note": xy_note,
            "uav_pose": self._last_pose_used,
        }
        self.pub_confirmed.publish(String(data=json.dumps(body, ensure_ascii=False)))
        if x is not None and y is not None:
            self.get_logger().info(
                f"CONFIRMED {target_id} detection_id={track.detection_id} "
                f"seq={self._confirm_seq} xy_source={xy_source} "
                f"xy=({x:.2f},{y:.2f}) px=({cx:.0f},{cy:.0f})"
            )
        else:
            self.get_logger().info(
                f"CONFIRMED {target_id} detection_id={track.detection_id} "
                f"seq={self._confirm_seq} xy_source={xy_source}"
            )

    def _to_bgr(self, msg: Image) -> Optional[np.ndarray]:
        try:
            if msg.encoding in ("rgb8", "rgba8", "bgr8", "bgra8", "mono8"):
                cv_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            else:
                cv_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
                if len(getattr(cv_img, "shape", ())) == 2:
                    import cv2

                    cv_img = cv2.cvtColor(cv_img, cv2.COLOR_GRAY2BGR)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"cv_bridge failed: {exc}")
            return None
        if not isinstance(cv_img, np.ndarray):
            return None
        return cv_img


def main(argv: Optional[list[str]] = None) -> None:
    rclpy.init(args=argv)
    node = GroundQrRecognize()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
