#!/usr/bin/env python3
"""Shared helpers for the P0 self-check and P1 parallel-start slices.

Implementation choices in this module are not ratified.

This module does not create ROS publishers. Dispatch and sitrep helpers
must still not talk to /ugv/cmd_vel or any flight / vehicle command topic.
"""

from __future__ import annotations

import json
import math
import re
import time
import uuid
from typing import Any, Optional

# Status values used internally. Display labels are in Chinese.
IDLE = "idle"
RUNNING = "running"
PASS = "pass"
FAIL = "fail"
TIMEOUT = "timeout"

STATUS_LABEL = {
    IDLE: "未开始",
    RUNNING: "自检中",
    PASS: "通过",
    FAIL: "失败",
    TIMEOUT: "超时或降级",
}

TERMINAL = {PASS, FAIL, TIMEOUT}

CMD_SELF_CHECK = "SELF_CHECK"
EVENT_READY = "READY"
EVENT_FAILED = "SELF_CHECK_FAILED"  # 实现选择，未拍板

# P1: LOAD_CMD / LOAD_DONE / ROUTE_ACK are names already in the contract.
# Topic paths, node names and the HTTP path remain implementation choices.
CMD_LOAD = "LOAD_CMD"
EVENT_LOAD_DONE = "LOAD_DONE"
EVENT_ROUTE_ACK = "ROUTE_ACK"

# P2: START / ABORT / WP_REACHED are names already in the contract.
# Topic paths, node names and the HTTP path remain implementation choices.
CMD_START = "START"
CMD_ABORT = "ABORT"
EVENT_WP_REACHED = "WP_REACHED"
EVENT_ABORTED = "ABORTED"  # 实现选择，未拍板；用于报告中止后已就地悬停

# P3 minimal: RELEASE_CMD after frozen map v0 + reference path. No QR.
# Implementation choices (HTTP path / gate), unratified.
CMD_RELEASE = "RELEASE_CMD"

P2_IDLE = "idle"
P2_FLYING = "flying"
P2_DONE = "done"
P2_ABORTED = "aborted"

P2_OVERALL_LABEL = {
    P2_IDLE: "未开始",
    P2_FLYING: "飞行中",
    P2_DONE: "本分片完成",
    P2_ABORTED: "已中止",
}

P3_IDLE = "idle"
P3_READY = "ready"
P3_RELEASED = "released"

P3_OVERALL_LABEL = {
    P3_IDLE: "未就绪",
    P3_READY: "可放行",
    P3_RELEASED: "已放行",
}

# P1 overall / A / route status tokens used internally. Display labels are Chinese.
P1_IDLE = "idle"
P1_RUNNING = "running"
P1_DONE = "done"
P1_A_IDLE = "idle"
P1_A_LOADING = "loading"
P1_A_WAITING = "waiting"
P1_ROUTE_IDLE = "idle"
P1_ROUTE_PUBLISHED = "published"

P1_OVERALL_LABEL = {
    P1_IDLE: "未开始",
    P1_RUNNING: "进行中",
    P1_DONE: "本分片完成",
}

P1_A_LABEL = {
    P1_A_IDLE: "未开始",
    P1_A_LOADING: "装载中",
    P1_A_WAITING: "等待（LOAD_DONE 后）",
}

P1_ROUTE_LABEL = {
    P1_ROUTE_IDLE: "未发布",
    P1_ROUTE_PUBLISHED: "已发布",
}

# C may publish SELF_CHECK / LOAD_CMD / START / ABORT / RELEASE_CMD.
# It must never publish /ugv/cmd_vel or flight setpoints.
ALLOWED_CMDS = {CMD_SELF_CHECK, CMD_LOAD, CMD_START, CMD_ABORT, CMD_RELEASE}


def status_label(status: str) -> str:
    return STATUS_LABEL.get(status, status)


def recompute_overall(a: str, b: str) -> str:
    """Overall state from A and B. Never infers a missing side's result."""
    if a == IDLE and b == IDLE:
        return IDLE
    if a == FAIL or b == FAIL:
        return FAIL
    if a == PASS and b == PASS:
        return PASS
    if a == TIMEOUT or b == TIMEOUT:
        return TIMEOUT
    return RUNNING


def can_start(overall: str, a: str, b: str) -> bool:
    """Retry is allowed after fail, timeout, or both sides terminal; not while running without fail/timeout.

    实现选择，未拍板。
    """
    if overall == IDLE:
        return True
    if overall in (FAIL, TIMEOUT):
        return True
    if a in TERMINAL and b in TERMINAL:
        return True
    if overall == RUNNING:
        return False
    return True


def new_mission_id() -> str:
    return "sc-" + uuid.uuid4().hex

def p1_overall_label(status: str) -> str:
    return P1_OVERALL_LABEL.get(status, status)


def p1_a_label(status: str) -> str:
    return P1_A_LABEL.get(status, status)


def p1_route_label(status: str) -> str:
    return P1_ROUTE_LABEL.get(status, status)


def can_start_p1(overall_p0: str, p1_status: str) -> bool:
    """「启动」only when P0 overall is PASS and P1 has not been started.

    After this slice is running or complete, the button stays disabled.
    Whether a later re-press is allowed was not ratified; this slice does
    not invent a repeat-start rule. 实现选择，未拍板。
    """
    if p1_status != P1_IDLE:
        return False
    return overall_p0 == PASS


def new_p1_mission_id() -> str:
    return "p1-" + uuid.uuid4().hex

def p2_overall_label(status: str) -> str:
    return P2_OVERALL_LABEL.get(status, status)


def can_start_p2(p1_status: str, p2_status: str) -> bool:
    """「起飞」only when P1 is complete and P2 has not been started.

    After this slice is flying, complete, or aborted, the button stays
    disabled. Whether a later re-press is allowed was not ratified; this
    slice does not invent a repeat-takeoff rule. 实现选择，未拍板。
    """
    if p2_status != P2_IDLE:
        return False
    return p1_status == P1_DONE


def can_abort_p2(p2_status: str) -> bool:
    """「中止」only while this slice is in flight and not yet complete."""
    return p2_status == P2_FLYING


def new_p2_mission_id() -> str:
    return "p2-" + uuid.uuid4().hex


def p3_overall_label(status: str) -> str:
    return P3_OVERALL_LABEL.get(status, status)


def can_release_p3(
    *,
    map_frozen: bool,
    ref_path_ready: bool,
    p3_status: str,
    p1_a_status: str,
) -> bool:
    """「放行」only when P3 package (frozen map + ref path) is ready.

    Minimal P3 (no QR): does not require SCAN_DONE. A should still be waiting
    after LOAD_DONE when that state is known; if P1 never ran this session,
    still allow release when the map/path package is ready (sitrep-only gate).
    Implementation choice, unratified.
    """
    if p3_status == P3_RELEASED:
        return False
    if not (map_frozen and ref_path_ready):
        return False
    if p1_a_status not in (P1_A_WAITING, P1_A_IDLE):
        return False
    return True


def new_p3_mission_id() -> str:
    return "p3-" + uuid.uuid4().hex


def ros_stamp(now: Optional[float] = None) -> dict[str, int]:
    t = time.time() if now is None else now
    sec = int(t)
    nsec = int(round((t - sec) * 1e9))
    if nsec >= 1_000_000_000:
        sec += 1
        nsec -= 1_000_000_000
    return {"sec": sec, "nanosec": nsec}


def stamp_to_float(stamp: Any) -> Optional[float]:
    if stamp is None:
        return None
    if isinstance(stamp, (int, float)):
        return float(stamp)
    if isinstance(stamp, dict):
        try:
            return int(stamp.get("sec", 0)) + int(stamp.get("nanosec", 0)) * 1e-9
        except (TypeError, ValueError):
            return None
    return None


def parse_json_msg(text: str) -> Optional[dict[str, Any]]:
    try:
        data = json.loads(text)
    except (json.JSONDecodeError, TypeError):
        return None
    return data if isinstance(data, dict) else None


def dumps(obj: Any) -> str:
    return json.dumps(obj, ensure_ascii=False, separators=(",", ":"))


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def enu_yaw_to_ned(yaw_enu: float) -> float:
    """ENU yaw (0 = east, counterclockwise) to PX4 NED yaw (0 = north, clockwise)."""
    return wrap_pi(math.pi / 2.0 - float(yaw_enu))


def ned_heading_to_enu(heading_ned: float) -> float:
    return wrap_pi(math.pi / 2.0 - float(heading_ned))


def horizontal_yaw_enu(x0: float, y0: float, x1: float, y1: float) -> Optional[float]:
    """ENU heading of the horizontal leg from (x0, y0) to (x1, y1). None if too short."""
    dx = float(x1) - float(x0)
    dy = float(y1) - float(y0)
    if dx * dx + dy * dy < 1e-8:
        return None
    return math.atan2(dy, dx)


def _parse_scalar(text: str):
    if text.startswith("#"):
        return None
    if " #" in text:
        text = text[: text.index(" #")].strip()
    if text.startswith("[") and text.endswith("]"):
        inner = text[1:-1].strip()
        if not inner:
            return []
        return [_parse_scalar(p.strip()) for p in inner.split(",")]
    if text.lower() in ("true", "false"):
        return text.lower() == "true"
    try:
        if "." in text or "e" in text.lower():
            return float(text)
        return int(text)
    except ValueError:
        return text.strip().strip("'\"")


def load_yaml_config(path, defaults: dict[str, Any]) -> dict[str, Any]:
    cfg = dict(defaults)
    path = path  # pathlib or str
    from pathlib import Path

    path = Path(path)
    if not path.is_file():
        return cfg
    try:
        import yaml  # type: ignore

        with path.open("r", encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
        if isinstance(raw, dict):
            cfg.update(raw)
        return cfg
    except Exception:
        with path.open("r", encoding="utf-8") as f:
            lines = f.readlines()
        i = 0
        current_list: Optional[str] = None
        while i < len(lines):
            line = lines[i]
            if not line.strip() or line.lstrip().startswith("#"):
                i += 1
                continue
            if re.match(r"^[\-\s]", line) and current_list and line.lstrip().startswith("- "):
                cfg.setdefault(current_list, [])
                if not isinstance(cfg[current_list], list):
                    cfg[current_list] = []
                cfg[current_list].append(_parse_scalar(line.lstrip()[2:].strip()))
                i += 1
                continue
            current_list = None
            if ":" not in line:
                i += 1
                continue
            key, rest = line.split(":", 1)
            key = key.strip()
            rest = rest.strip()
            if rest == "":
                current_list = key
                cfg[key] = []
                i += 1
                continue
            cfg[key] = _parse_scalar(rest)
            i += 1
        return cfg


# QoS: reliable + volatile. 实现选择（提案如此），未拍板。
def reliable_volatile_qos(depth: int = 10):
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def reliable_transient_local_qos(depth: int = 1):
    """For a latched one-shot route so late subscribers can still draw it.

    实现选择，未拍板。
    """
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


def px4_best_effort_qos(depth: int = 5):
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
