"""Read-only Gazebo model pose buffer (world ENU, sim-time stamped).

Subscribes in-process to a gz ``Pose_V`` topic and keeps a short history so a
camera frame can be paired with the UAV pose at the *image* stamp (same Gazebo
sim clock as ros_gz_bridge image headers). No ROS publishers.
"""

from __future__ import annotations

import bisect
import math
import threading
import time
from collections import deque
from typing import Any, Deque, Dict, Optional, Tuple

try:
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
except ImportError:  # pragma: no cover - Mac offline
    Pose_V = None
    GzNode = None

Quat = Tuple[float, float, float, float]


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _slerp(a: Quat, b: Quat, f: float) -> Quat:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    dot = ax * bx + ay * by + az * bz + aw * bw
    if dot < 0.0:
        bx, by, bz, bw, dot = -bx, -by, -bz, -bw, -dot
    if dot > 0.9995:
        x, y, z, w = (ax + f * (bx - ax), ay + f * (by - ay),
                      az + f * (bz - az), aw + f * (bw - aw))
    else:
        th = math.acos(dot)
        s = math.sin(th)
        ka = math.sin((1.0 - f) * th) / s
        kb = math.sin(f * th) / s
        x, y, z, w = (ka * ax + kb * bx, ka * ay + kb * by,
                      ka * az + kb * bz, ka * aw + kb * bw)
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    return x / n, y / n, z / n, w / n


class GzPoseBuffer:
    def __init__(self, topic: str, model_name: str, history_s: float = 2.0):
        self.topic = topic
        self.model_name = model_name
        self.history_s = max(0.5, float(history_s))
        self._lock = threading.Lock()
        self._t: Deque[float] = deque()
        self._p: Deque[Tuple[float, float, float, Quat]] = deque()
        self._last_wall = 0.0
        self._msgs = 0
        self.err = ""
        self._node = None

    def start(self) -> None:
        if GzNode is None or Pose_V is None:
            self.err = "gz.transport13 / gz.msgs10 python bindings unavailable"
            return
        self._node = GzNode()
        if not self._node.subscribe(Pose_V, self.topic, self._on_pose_v):
            self.err = f"gz subscribe failed: {self.topic}"

    def stop(self) -> None:
        if self._node is not None:
            try:
                self._node.unsubscribe(self.topic)
            except Exception:  # noqa: BLE001
                pass

    def _on_pose_v(self, msg) -> None:
        for p in msg.pose:
            if p.name != self.model_name:
                continue
            t = float(msg.header.stamp.sec) + float(msg.header.stamp.nsec) * 1e-9
            q = (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
            sample = (p.position.x, p.position.y, p.position.z, q)
            with self._lock:
                if self._t and t <= self._t[-1]:
                    if t < self._t[-1] - 1.0:
                        # Sim reset / clock jump backwards.
                        self._t.clear()
                        self._p.clear()
                    else:
                        return
                self._t.append(t)
                self._p.append(sample)
                while self._t and self._t[-1] - self._t[0] > self.history_s:
                    self._t.popleft()
                    self._p.popleft()
                self._last_wall = time.time()
                self._msgs += 1
                self.err = ""
            return
        self.err = f"model {self.model_name} missing in {self.topic}"

    @staticmethod
    def _pack(t: float, s: Tuple[float, float, float, Quat], **extra: Any) -> Dict[str, Any]:
        x, y, z, q = s
        out = {
            "t": t,
            "x": float(x),
            "y": float(y),
            "z": float(z),
            "q": q,
            "yaw": yaw_from_quat(*q),
            "frame_id": "map",
        }
        out.update(extra)
        return out

    def stats(self) -> Dict[str, Any]:
        with self._lock:
            n = len(self._t)
            span = (self._t[-1] - self._t[0]) if n > 1 else 0.0
            return {
                "samples": n,
                "rate_hz": (n - 1) / span if span > 0 else 0.0,
                "newest_t": self._t[-1] if n else None,
                "msgs": self._msgs,
            }

    def latest(self, max_age_s: float = 1.0) -> Tuple[Optional[Dict[str, Any]], str]:
        with self._lock:
            if not self._t:
                return None, self.err or "no gz pose yet"
            if time.time() - self._last_wall > max_age_s:
                return None, self.err or "gz pose stale"
            return self._pack(self._t[-1], self._p[-1]), self.err

    def at(self, t: float, max_gap_s: float = 0.1) -> Tuple[Optional[Dict[str, Any]], str]:
        """Pose at sim time ``t`` (linear position + slerp attitude)."""
        with self._lock:
            if not self._t:
                return None, self.err or "no gz pose yet"
            ts = self._t
            if t <= ts[0]:
                if ts[0] - t > max_gap_s:
                    return None, f"image stamp {ts[0] - t:.3f}s older than pose buffer"
                return self._pack(ts[0], self._p[0], dt=t - ts[0]), ""
            if t >= ts[-1]:
                if t - ts[-1] > max_gap_s:
                    return None, f"image stamp {t - ts[-1]:.3f}s ahead of newest pose"
                return self._pack(ts[-1], self._p[-1], dt=t - ts[-1]), ""
            i = bisect.bisect_left(ts, t)
            t0, t1 = ts[i - 1], ts[i]
            s0, s1 = self._p[i - 1], self._p[i]
        if t1 - t0 > max_gap_s:
            return None, f"pose gap {t1 - t0:.3f}s around image stamp"
        f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        x = s0[0] + f * (s1[0] - s0[0])
        y = s0[1] + f * (s1[1] - s0[1])
        z = s0[2] + f * (s1[2] - s0[2])
        q = _slerp(s0[3], s1[3], f)
        return self._pack(t, (x, y, z, q), dt=0.0, bracket=(t0, t1)), ""
