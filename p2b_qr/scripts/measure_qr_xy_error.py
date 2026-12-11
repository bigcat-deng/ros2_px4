#!/usr/bin/env python3
"""Log /uc07 QR map x/y vs Gazebo ground-truth sticker poses (read-only).

Usage (guest, ROS sourced):
  python3 measure_qr_xy_error.py [--world venue_25] [--seconds 600] [--out errs.jsonl]
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time

import rclpy
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="venue_25")
    ap.add_argument("--seconds", type=float, default=600.0)
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    truth: dict[str, tuple[float, float]] = {}
    lock = threading.Lock()

    def on_pose(msg) -> None:
        with lock:
            for p in msg.pose:
                # venue_25 includes ground_qr_target_0N as models named marker_0N.
                if p.name.startswith("marker_"):
                    truth["target_" + p.name.rsplit("_", 1)[-1]] = (p.position.x, p.position.y)

    gz = GzNode()
    gz.subscribe(Pose_V, f"/world/{args.world}/pose/info", on_pose)

    rclpy.init()
    node = Node("qr_xy_error_probe")
    qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=50,
    )
    out = open(args.out, "a", encoding="utf-8") if args.out else None
    errs: dict[str, list[float]] = {}

    def handle(kind: str, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        tid = d.get("target_id") or d.get("payload_hint")
        if not tid or d.get("x") is None or d.get("y") is None:
            return
        with lock:
            gt = truth.get(tid)
        if gt is None:
            return
        ex, ey = float(d["x"]) - gt[0], float(d["y"]) - gt[1]
        e = math.hypot(ex, ey)
        errs.setdefault(tid, []).append(e)
        rec = {
            "kind": kind,
            "target": tid,
            "x": d["x"],
            "y": d["y"],
            "gt": gt,
            "ex": ex,
            "ey": ey,
            "err": e,
            "center_px": d.get("center_px"),
            "xy_source": d.get("xy_source"),
            "stamp": d.get("stamp"),
            "uav_pose": d.get("uav_pose"),
        }
        print(json.dumps(rec), flush=True)
        if out:
            out.write(json.dumps(rec) + "\n")
            out.flush()

    node.create_subscription(String, "/uc07/detection", lambda m: handle("det", m), qos)
    node.create_subscription(String, "/uc07/confirmed_target", lambda m: handle("cfm", m), qos)

    t_end = time.time() + args.seconds
    try:
        while rclpy.ok() and time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    summary = {
        tid: {"n": len(v), "mean": sum(v) / len(v), "max": max(v)}
        for tid, v in sorted(errs.items())
    }
    print("SUMMARY " + json.dumps(summary), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
