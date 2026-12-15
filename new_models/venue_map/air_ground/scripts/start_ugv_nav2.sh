#!/usr/bin/env bash
# Start UGV map fuse + Nav2 + P4 FollowPath + P5 align/deliver (A-side).
# Safe to re-run: stops prior ugv fuse/nav2/uc02/uc04 only (does NOT kill PX4).
# Requires: venue_ugv spawned, /uc08/map available (after P3 freeze) for fuse+costmaps.
# Fuse publishes /ugv/map_fused (aircraft + lidar). Follow starts on RELEASE_CMD
# (or auto if /uc10/state already released). On path block/stuck: Backup/Spin +
# short replan then re-FollowPath. P5 starts on /uc02/state arrived.

set +e
set +u

VENUE_ROOT="${VENUE_ROOT:-$HOME/venue_map}"
AG_ROOT="${VENUE_ROOT}/air_ground"
LOG_DIR="${AG_ROOT}/logs"
PARAMS="${AG_ROOT}/config/ugv_nav2_params.yaml"
LAUNCH="${AG_ROOT}/scripts/ugv_nav2.launch.py"
FUSE="${AG_ROOT}/scripts/ugv_map_fuse.py"
FOLLOW="${AG_ROOT}/scripts/uc02_nav2_follow.py"
ALIGN="${AG_ROOT}/scripts/uc04_align_deliver.py"
MODE="${UGV_NAV2_MODE:-follow_path}"

mkdir -p "${LOG_DIR}"

ts() { date '+%Y-%m-%d %H:%M:%S%z'; }
log() { echo "[$(ts)] $*"; }

source_ros() {
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash || { echo "missing /opt/ros/jazzy/setup.bash" >&2; exit 1; }
  if [[ -f "${HOME}/rde_ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${HOME}/rde_ws/install/setup.bash"
  fi
  unset ROS_DOMAIN_ID
  set +u
}

log "=== start_ugv_nav2 ==="

# Stop previous P4/P5 nav pieces only (bracket trick so we do not kill this script).
pkill -f '[u]gv_map_fuse.py' 2>/dev/null || true
pkill -f '[u]gv_nav2.launch.py' 2>/dev/null || true
pkill -f '[u]c02_nav2_follow.py' 2>/dev/null || true
pkill -f '[u]c04_align_deliver.py' 2>/dev/null || true
pkill -f '[l]ifecycle_manager_navigation' 2>/dev/null || true
pkill -f '/opt/ros/jazzy/lib/nav2_controller/[c]ontroller_server' 2>/dev/null || true
pkill -f '/opt/ros/jazzy/lib/nav2_planner/[p]lanner_server' 2>/dev/null || true
pkill -f '/opt/ros/jazzy/lib/nav2_bt_navigator/[b]t_navigator' 2>/dev/null || true
pkill -f '/opt/ros/jazzy/lib/nav2_behaviors/[b]ehavior_server' 2>/dev/null || true
pkill -f '/opt/ros/jazzy/lib/nav2_velocity_smoother/[v]elocity_smoother' 2>/dev/null || true
sleep 0.5

source_ros

if [[ ! -f "${PARAMS}" ]]; then
  echo "missing params: ${PARAMS}" >&2
  exit 1
fi
if [[ ! -f "${LAUNCH}" ]]; then
  echo "missing launch: ${LAUNCH}" >&2
  exit 1
fi
if [[ ! -f "${FUSE}" ]]; then
  echo "missing fuse: ${FUSE}" >&2
  exit 1
fi

FUSE_LOG="${LOG_DIR}/ugv_map_fuse.log"
NAV_LOG="${LOG_DIR}/ugv_nav2.log"
FOLLOW_LOG="${LOG_DIR}/uc02_nav2_follow.log"
ALIGN_LOG="${LOG_DIR}/uc04_align_deliver.log"

log "Starting ugv_map_fuse (/uc08/map + /ugv/scan → /ugv/map_fused)..."
nohup python3 "${FUSE}" \
  >"${FUSE_LOG}" 2>&1 &
FUSE_PID=$!
echo "${FUSE_PID}" > "${LOG_DIR}/ugv_map_fuse.pid"
log "ugv_map_fuse pid=${FUSE_PID} log=${FUSE_LOG}"

# Give fuse a moment to latch /uc08/map before Nav2 static layers ask for it.
sleep 2

log "Launching ugv_nav2 (use_sim_time:=true, static=/ugv/map_fused)..."
nohup ros2 launch "${LAUNCH}" \
  use_sim_time:=true \
  params_file:="${PARAMS}" \
  >"${NAV_LOG}" 2>&1 &
NAV_PID=$!
echo "${NAV_PID}" > "${LOG_DIR}/ugv_nav2.pid"
log "ugv_nav2 pid=${NAV_PID} log=${NAV_LOG}"

# Wait briefly for lifecycle bringup before follow client.
sleep 4

log "Starting uc02_nav2_follow mode=${MODE}..."
nohup python3 "${FOLLOW}" --mode "${MODE}" \
  >"${FOLLOW_LOG}" 2>&1 &
FOLLOW_PID=$!
echo "${FOLLOW_PID}" > "${LOG_DIR}/uc02_nav2_follow.pid"
log "uc02_nav2_follow pid=${FOLLOW_PID} log=${FOLLOW_LOG}"

if [[ "${SKIP_UC04:-0}" == "1" ]]; then
  log "SKIP_UC04=1 — skip P5 align/deliver"
elif [[ -f "${ALIGN}" ]]; then
  log "Starting uc04_align_deliver (P5)..."
  nohup python3 "${ALIGN}" \
    >"${ALIGN_LOG}" 2>&1 &
  ALIGN_PID=$!
  echo "${ALIGN_PID}" > "${LOG_DIR}/uc04_align_deliver.pid"
  log "uc04_align_deliver pid=${ALIGN_PID} log=${ALIGN_LOG}"
else
  log "uc04_align_deliver.py missing — skip P5"
fi

echo
log "P4 Nav2 up. Fuse → /ugv/map_fused; FollowPath along /uc09/ref_path → /ugv/cmd_vel"
log "Replan: obstacle∩path or stuck → Backup/Spin → ComputePathToPose → FollowPath"
log "Events: /ugv/map_events (map_fused / path_replanned / escape_attempt); path: /uc02/follow_path"
log "P5: /uc02 arrived → align (Nav2) → binary delivered on /uc04/state"
log "State: ros2 topic echo /uc02/state ; ros2 topic echo /uc04/state"
log "If already released: follow auto-starts from /uc10/state (or re-pub RELEASE_CMD)"
exit 0
