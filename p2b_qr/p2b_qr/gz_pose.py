"""Read-only Gazebo model pose (map/world ENU). No ROS publishers."""

from __future__ import annotations

import math
import re
import subprocess
import threading
import time
from typing import Any, Dict, Optional, Tuple


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class GzPoseReader:
    def __init__(self, topic: str, model_name: str, period_s: float = 0.15):
        self.topic = topic
        self.model_name = model_name
        self.period_s = max(0.05, float(period_s))
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.pose: Optional[Dict[str, Any]] = None
        self.err = ""
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="p2b-gz-pose", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def latest(self, max_age_s: float = 1.0) -> Tuple[Optional[Dict[str, Any]], str]:
        with self._lock:
            if not self.pose:
                return None, self.err
            if time.time() - float(self.pose["recv_wall"]) > max_age_s:
                return None, self.err or "gz pose stale"
            return dict(self.pose), self.err

    def _run(self) -> None:
        cmd = ["gz", "topic", "-e", "-t", self.topic, "-n", "1"]
        while not self._stop.is_set():
            try:
                proc = subprocess.run(cmd, capture_output=True, text=True, timeout=2.0)
            except FileNotFoundError:
                self.err = "gz not available"
                self._stop.wait(1.0)
                continue
            except subprocess.TimeoutExpired:
                self.err = "gz pose timeout"
                self._stop.wait(0.5)
                continue
            except Exception:  # noqa: BLE001
                self.err = "gz pose read failed"
                self._stop.wait(0.5)
                continue
            if proc.returncode == 0 and proc.stdout:
                parsed = self._extract(proc.stdout, self.model_name)
                if parsed:
                    pos, ori = parsed
                    yaw = yaw_from_quat(
                        float(ori.get("x", 0.0)),
                        float(ori.get("y", 0.0)),
                        float(ori.get("z", 0.0)),
                        float(ori.get("w", 1.0)),
                    )
                    with self._lock:
                        self.pose = {
                            "x": float(pos["x"]),
                            "y": float(pos["y"]),
                            "z": float(pos["z"]),
                            "yaw": float(yaw),
                            "frame_id": "map",
                            "recv_wall": time.time(),
                        }
                        self.err = ""
                else:
                    self.err = f"model {self.model_name} missing in gz pose"
            else:
                self.err = "gz pose unavailable"
            self._stop.wait(self.period_s)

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
        body = m.group(1)
        out = {}
        for axis in ("x", "y", "z", "w"):
            mm = re.search(rf"\b{axis}:\s*([-+0-9.eE]+)", body)
            if mm:
                out[axis] = float(mm.group(1))
        if "x" not in out or "y" not in out or "z" not in out:
            return None
        return out
