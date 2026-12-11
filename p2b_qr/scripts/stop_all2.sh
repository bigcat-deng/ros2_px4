#!/usr/bin/env bash
# One-shot cleanup for the start_all2.sh stack (cam_down + QR).
# Mirrors stop_all.sh, but labels/logs target start_all2 and always tear down
# the extras that start_all2 starts:
#   bridge_down_cam, ground_qr_recognize / p2b_qr.node,
#   gz_x500_lidar_down_cam_down_venue_25 (+ shared venue stack pieces).
# Idempotent — safe to run twice. Also stops a mixed leftover start_all stack
# if the same ports/pids are still up (shared PID_FILE stack.pids).

set +e
set +u

VENUE_ROOT="${VENUE_ROOT:-$HOME/venue_map}"
LOG_DIR="${VENUE_ROOT}/logs"
PID_FILE="${LOG_DIR}/stack.pids"

ts() { date '+%Y-%m-%d %H:%M:%S%z'; }
log() { echo "[$(ts)] $*"; }

kill_pattern() {
  local pat="$1"
  if pgrep -f "${pat}" >/dev/null 2>&1; then
    log "pkill -f '${pat}'"
    pkill -f "${pat}" 2>/dev/null
    sleep 0.3
    if pgrep -f "${pat}" >/dev/null 2>&1; then
      pkill -9 -f "${pat}" 2>/dev/null
    fi
  fi
}

kill_pid_file_entries() {
  [[ -f "${PID_FILE}" ]] || return 0
  log "Stopping pids from ${PID_FILE}..."
  while IFS='=' read -r name pid; do
    [[ -z "${pid}" ]] && continue
    [[ "${pid}" =~ ^[0-9]+$ ]] || continue
    if kill -0 "${pid}" 2>/dev/null; then
      log "kill ${name}=${pid}"
      kill "${pid}" 2>/dev/null
      sleep 0.2
      kill -0 "${pid}" 2>/dev/null && kill -9 "${pid}" 2>/dev/null
    fi
  done < "${PID_FILE}"
}

log "=== venue_map stop_all2 (start_all2 teardown) ==="

# Prefer freeing HTTP ports first (sitrep / dispatch).
if command -v fuser >/dev/null 2>&1; then
  log "fuser -k 8091/tcp 8092/tcp"
  fuser -k 8091/tcp 8092/tcp 2>/dev/null
fi

kill_pid_file_entries

# Application / ROS layer (order: apps → bridges → sim)
# start_all2-specific first, then shared stack.
kill_pattern 'start_all2.sh'
kill_pattern 'bridge_down_cam.sh'
kill_pattern 'start_qr_recognize.sh'
kill_pattern 'p2b_qr.node'
kill_pattern 'ground_qr_recognize'
kill_pattern 'python3 -m p2b_qr.node'

kill_pattern 'uc11_sitrep_server.py'
kill_pattern 'uc10_dispatch_server.py'
kill_pattern 'uc10_self_check_a.py'
kill_pattern 'uc10_self_check_b.py'
kill_pattern 'uc10_load_a.py'
kill_pattern 'uc10_route_b.py'
kill_pattern 'uc10_fly_b.py'
kill_pattern 'uc08_p3_ref_path.py'
kill_pattern 'start_uc08_p3.sh'
kill_pattern 'uc08_map_fuse.py'
kill_pattern 'p2b_synthetic_fuse.py'
kill_pattern '[u]c04_align_deliver.py'
kill_pattern '[u]c02_nav2_follow.py'
kill_pattern '[u]gv_nav2.launch.py'
kill_pattern '[l]ifecycle_manager_navigation'
kill_pattern '/opt/ros/jazzy/lib/nav2_controller/[c]ontroller_server'
kill_pattern '/opt/ros/jazzy/lib/nav2_planner/[p]lanner_server'
kill_pattern '/opt/ros/jazzy/lib/nav2_bt_navigator/[b]t_navigator'
kill_pattern '/opt/ros/jazzy/lib/nav2_behaviors/[b]ehavior_server'
kill_pattern '/opt/ros/jazzy/lib/nav2_velocity_smoother/[v]elocity_smoother'
kill_pattern 'venue_ugv_tf.py'
kill_pattern 'venue_ugv_bridge'
kill_pattern 'ros2 launch rtabmap_drone_example ros2_bridge.launch.py'
kill_pattern 'rtabmap_drone_example'
kill_pattern 'lidar_down_occupancy_grid'
kill_pattern 'odom_to_tf'
kill_pattern 'MicroXRCEAgent udp4 -p 8888'
kill_pattern 'MicroXRCEAgent'

# PX4 + Gazebo (cam_down primary; also clear lidar-only leftovers)
kill_pattern 'make px4_sitl'
kill_pattern 'gz_x500_lidar_down_cam_down_venue_25'
kill_pattern 'gz_x500_depth_lidar_down_venue_25'
kill_pattern 'build/px4_sitl_default/bin/px4'
kill_pattern 'gz sim'
if pgrep -x px4 >/dev/null 2>&1; then
  log "pkill -x px4"
  pkill -x px4 2>/dev/null
  sleep 0.3
  pkill -9 -x px4 2>/dev/null
fi

# ros_gz hand-bridge leftovers from bridge_down_cam / ros2_bridge
kill_pattern 'ros_gz_bridge/parameter_bridge'
kill_pattern 'teleop_twist_joy'
kill_pattern 'rviz2 -d .*rtabmap_drone_example'

# Clear PX4 lock/socket leftovers
for f in /tmp/px4_lock-* /tmp/px4-sock-* /tmp/px4-* ; do
  if [[ -e "$f" ]]; then
    log "rm -f $f"
    rm -f "$f" 2>/dev/null
  fi
done

if [[ -f "${PID_FILE}" ]]; then
  rm -f "${PID_FILE}"
  log "removed ${PID_FILE}"
fi

sleep 0.5

echo
log "Port check (expect empty for 8091/8092):"
if command -v ss >/dev/null 2>&1; then
  ss -ltn 2>/dev/null | grep -E ':8091|:8092' || echo "  (clear) no listeners on 8091/8092"
else
  echo "  ss not available"
fi

log "Remaining start_all2-ish processes (best-effort):"
leftover="$(pgrep -af 'px4|gz sim|MicroXRCE|ros2_bridge|bridge_down_cam|p2b_qr|ground_qr_recognize|start_qr_recognize|uc11_sitrep|uc10_dispatch|uc08_map_fuse|uc08_p3_ref_path|start_uc08_p3|uc02_nav2_follow|uc04_align_deliver|ugv_nav2|venue_ugv|lifecycle_manager_navigation|lidar_down_cam_down' 2>/dev/null | grep -v "stop_all\|pgrep" || true)"
if [[ -z "${leftover}" ]]; then
  echo "  (none)"
else
  echo "${leftover}"
fi

log "=== stop_all2 done ==="
exit 0
