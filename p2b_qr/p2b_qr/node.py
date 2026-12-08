#!/usr/bin/env python3
"""UC-07 two-step: detect QR geometry, then confirm target_* plaintext.

Topics (std_msgs/String JSON, reliable+volatile):
  pub /uc07/detection         — Step A: stable QR position (may lack target_id)
  pub /uc07/confirmed_target  — Step B: confirmed target_01…06 (business truth)
  pub /uc07/state             — heartbeat

Candidates/detections are for sitrep only; P3 packaging should use confirmed.
"""

from __future__ import annotations

import json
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
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
except ImportError as exc:  # pragma: no cover - Mac offline
    raise SystemExit(
        "rclpy/cv_bridge required. On guest: source /opt/ros/jazzy + workspace.\n"
        f"Import error: {exc}"
    ) from exc

from p2b_qr.decode import detect_bgr, quad_iou
from p2b_qr.known_targets import load_known_targets, prior_xy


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
        self.declare_parameter("detection_topic", "/uc07/detection")
        self.declare_parameter("confirmed_topic", "/uc07/confirmed_target")
        self.declare_parameter("state_topic", "/uc07/state")
        self.declare_parameter("known_targets_file", "")
        self.declare_parameter("detect_frames", 2)
        self.declare_parameter("confirm_frames", 2)
        self.declare_parameter("track_iou", 0.3)
        self.declare_parameter("wp_id", -1)
        self.declare_parameter("delivery_flag_default", False)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("publish_duplicate_confirms", False)
        self.declare_parameter("republish_detections", True)
        self.declare_parameter("detection_repub_s", 1.0)

        image_topic = str(self.get_parameter("image_topic").value)
        detection_topic = str(self.get_parameter("detection_topic").value)
        confirmed_topic = str(self.get_parameter("confirmed_topic").value)
        state_topic = str(self.get_parameter("state_topic").value)
        known_file = str(self.get_parameter("known_targets_file").value) or None
        self.detect_frames = max(1, int(self.get_parameter("detect_frames").value))
        self.confirm_frames = max(1, int(self.get_parameter("confirm_frames").value))
        self.track_iou = float(self.get_parameter("track_iou").value)
        self.wp_id = int(self.get_parameter("wp_id").value)
        self.delivery_flag_default = bool(
            self.get_parameter("delivery_flag_default").value
        )
        cfg_frame, self.known = load_known_targets(known_file)
        self.frame_id = str(self.get_parameter("frame_id").value) or cfg_frame
        self.publish_duplicate_confirms = bool(
            self.get_parameter("publish_duplicate_confirms").value
        )
        self.republish_detections = bool(
            self.get_parameter("republish_detections").value
        )
        self.detection_repub_s = float(self.get_parameter("detection_repub_s").value)

        self._bridge = CvBridge()
        self._tracks: List[_Track] = []
        self._next_det = 1
        self._confirmed: Set[str] = set()
        self._confirm_seq = 0
        self._detect_seq = 0
        self._last_decode: Optional[str] = None
        self._last_detection_id: Optional[str] = None
        self._frames = 0

        self.pub_detection = self.create_publisher(
            String, detection_topic, volatile_qos()
        )
        self.pub_confirmed = self.create_publisher(
            String, confirmed_topic, volatile_qos()
        )
        self.pub_state = self.create_publisher(String, state_topic, volatile_qos())
        self.create_subscription(Image, image_topic, self._on_image, sensor_qos())
        self.create_timer(1.0, self._on_timer)

        self.get_logger().info(
            f"two-step QR: {image_topic} → {detection_topic} / {confirmed_topic} "
            f"(detect_frames={self.detect_frames}, confirm_frames={self.confirm_frames})"
        )

    def _on_timer(self) -> None:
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

            if (
                obs.has_valid_target
                and track.confirm_streak >= self.confirm_frames
                and (
                    obs.payload not in self._confirmed
                    or self.publish_duplicate_confirms
                )
            ):
                self._publish_confirmed(track, obs.payload, obs.confidence, msg)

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

    def _publish_detection(
        self, track: _Track, confidence: float, img: Image
    ) -> None:
        self._detect_seq += 1
        self._last_detection_id = track.detection_id
        cx = sum(p[0] for p in track.corners) / 4.0
        cy = sum(p[1] for p in track.corners) / 4.0
        body: Dict[str, Any] = {
            "event": "QR_DETECTED",
            "detection_id": track.detection_id,
            "stamp": self._stamp(img),
            "frame_id_image": img.header.frame_id or "camera_link",
            "corners_px": [[float(u), float(v)] for u, v in track.corners],
            "center_px": [float(cx), float(cy)],
            "x": None,
            "y": None,
            "frame_id": self.frame_id,
            "xy_source": "none",
            "xy_note": "detect-only; map x/y not estimated in this slice",
            "confidence": float(confidence),
            "wp_id": self.wp_id,
            "seq": self._detect_seq,
            "payload_hint": track.last_payload or None,
            "image_frame_id": img.header.frame_id or "",
        }
        self.pub_detection.publish(String(data=json.dumps(body, ensure_ascii=False)))
        self.get_logger().info(
            f"DETECTED {track.detection_id} seq={self._detect_seq} "
            f"hint={track.last_payload or '-'}"
        )

    def _publish_confirmed(
        self, track: _Track, target_id: str, confidence: float, img: Image
    ) -> None:
        self._confirmed.add(target_id)
        self._confirm_seq += 1
        self._last_decode = target_id
        self._last_detection_id = track.detection_id
        xy = prior_xy(target_id, self.known)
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
            "corners_px": [[float(u), float(v)] for u, v in track.corners],
        }
        if xy is not None:
            body["x"] = xy[0]
            body["y"] = xy[1]
            body["xy_source"] = "venue_map_prior"
            body["xy_note"] = (
                "map-frame sticker prior from venue_25; not vision-estimated pose"
            )
        else:
            body["x"] = None
            body["y"] = None
            body["xy_source"] = "none"
            body["xy_note"] = "no prior; vision x/y not implemented in this slice"
        self.pub_confirmed.publish(String(data=json.dumps(body, ensure_ascii=False)))
        self.get_logger().info(
            f"CONFIRMED {target_id} detection_id={track.detection_id} "
            f"seq={self._confirm_seq} xy_source={body.get('xy_source')}"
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
