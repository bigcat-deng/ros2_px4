#!/usr/bin/env python3
"""UC-07 minimal: subscribe down-cam image, publish confirmed target_* JSON.

Topics (std_msgs/String JSON, reliable+volatile):
  pub /uc07/confirmed_target  — one message per newly confirmed target_id
  pub /uc07/state             — heartbeat / last hit status

Does NOT publish candidate lists. Does NOT touch lidar-only bring-up.

x/y: when known_targets.yaml has a prior for the decoded id, fill map-frame
priors and set xy_source=venue_map_prior. Vision pose from image is NOT
estimated in this slice (needs calibrated camera_info + height/TF).
"""

from __future__ import annotations

import json
import time
from typing import Any, Dict, Optional, Set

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

from p2b_qr.decode import decode_bgr
from p2b_qr.known_targets import load_known_targets, prior_xy


def volatile_qos() -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )


def sensor_qos() -> QoSProfile:
    # Match typical ros_gz_bridge Image (best-effort).
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
    )


class GroundQrRecognize(Node):
    def __init__(self) -> None:
        super().__init__("ground_qr_recognize")
        self.declare_parameter("image_topic", "/camera/down/image")
        self.declare_parameter("confirmed_topic", "/uc07/confirmed_target")
        self.declare_parameter("state_topic", "/uc07/state")
        self.declare_parameter("known_targets_file", "")
        self.declare_parameter("confirm_frames", 2)
        self.declare_parameter("wp_id", -1)
        self.declare_parameter("delivery_flag_default", False)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("publish_duplicates", False)

        image_topic = str(self.get_parameter("image_topic").value)
        confirmed_topic = str(self.get_parameter("confirmed_topic").value)
        state_topic = str(self.get_parameter("state_topic").value)
        known_file = str(self.get_parameter("known_targets_file").value) or None
        self.confirm_frames = max(1, int(self.get_parameter("confirm_frames").value))
        self.wp_id = int(self.get_parameter("wp_id").value)
        self.delivery_flag_default = bool(
            self.get_parameter("delivery_flag_default").value
        )
        cfg_frame, self.known = load_known_targets(known_file)
        self.frame_id = str(self.get_parameter("frame_id").value) or cfg_frame
        self.publish_duplicates = bool(self.get_parameter("publish_duplicates").value)

        self._bridge = CvBridge()
        self._streak_id: Optional[str] = None
        self._streak_n = 0
        self._confirmed: Set[str] = set()
        self._seq = 0
        self._last_decode: Optional[str] = None
        self._frames = 0

        self.pub_confirmed = self.create_publisher(
            String, confirmed_topic, volatile_qos()
        )
        self.pub_state = self.create_publisher(String, state_topic, volatile_qos())
        self.create_subscription(
            Image, image_topic, self._on_image, sensor_qos()
        )
        self.create_timer(1.0, self._on_timer)

        self.get_logger().info(
            f"listening {image_topic} → {confirmed_topic} "
            f"(confirm_frames={self.confirm_frames}, known={len(self.known)})"
        )

    def _on_timer(self) -> None:
        payload = {
            "node": "ground_qr_recognize",
            "frames": self._frames,
            "last_decode": self._last_decode,
            "confirmed": sorted(self._confirmed),
            "seq": self._seq,
            "stamp_wall_s": time.time(),
        }
        self.pub_state.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _on_image(self, msg: Image) -> None:
        self._frames += 1
        try:
            if msg.encoding in ("rgb8", "rgba8"):
                cv_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            elif msg.encoding in ("bgr8", "bgra8", "mono8"):
                cv_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            else:
                cv_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
                if len(cv_img.shape) == 2:
                    import cv2

                    cv_img = cv2.cvtColor(cv_img, cv2.COLOR_GRAY2BGR)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"cv_bridge failed: {exc}")
            return

        if not isinstance(cv_img, np.ndarray):
            return

        hit = decode_bgr(cv_img)
        if hit is None:
            self._streak_id = None
            self._streak_n = 0
            return

        self._last_decode = hit.payload
        if hit.payload == self._streak_id:
            self._streak_n += 1
        else:
            self._streak_id = hit.payload
            self._streak_n = 1

        if self._streak_n < self.confirm_frames:
            return
        if hit.payload in self._confirmed and not self.publish_duplicates:
            return

        self._confirmed.add(hit.payload)
        self._seq += 1
        body = self._make_confirmed(hit.payload, hit.confidence, msg)
        self.pub_confirmed.publish(String(data=json.dumps(body, ensure_ascii=False)))
        self.get_logger().info(
            f"CONFIRMED {hit.payload} seq={self._seq} xy_source={body.get('xy_source')}"
        )

    def _make_confirmed(
        self, target_id: str, confidence: float, img: Image
    ) -> Dict[str, Any]:
        xy = prior_xy(target_id, self.known)
        stamp = {
            "sec": int(img.header.stamp.sec),
            "nanosec": int(img.header.stamp.nanosec),
        }
        body: Dict[str, Any] = {
            "event": "TARGET_CONFIRMED",
            "target_id": target_id,
            "confidence": float(confidence),
            "stamp": stamp,
            "frame_id": self.frame_id,
            "seq": self._seq,
            "wp_id": self.wp_id,
            "delivery_flag": self.delivery_flag_default,
            "image_frame_id": img.header.frame_id or "",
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
        return body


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
