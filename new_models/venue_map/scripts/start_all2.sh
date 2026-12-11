#!/usr/bin/env bash
# venue_25 stack with downward mono_cam + QR (P2b) — parallel to start_all.sh.
# Diff vs start_all.sh:
#   1) PX4 make target: gz_x500_lidar_down_cam_down_venue_25 (radar + down cam)
#   2) After ros2_bridge: bridge_down_cam.sh → /camera/down/image
#   3) Start p2b_qr recognizer → /uc07/detection + /uc07/confirmed_target
# Does NOT replace start_all.sh (lidar-only path stays intact).
# Stop with: ~/venue_map/scripts/stop_all2.sh  (or stop_all.sh)
#
# Order: PX4+Gazebo(cam) → MicroXRCEAgent → ros2_bridge → down-cam bridge →
#        QR recognize → UGV → sitrep → dispatch → UC-08 P3 → UGV Nav2/P4/P5.

set +e
set +u

VENUE_ROOT="${VENUE_ROOT:-$HOME/venue_map}"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
LOG_DIR="${VENUE_ROOT}/logs"
PID_FILE="${LOG_DIR}/stack.pids"
POSE="${PX4_GZ_MODEL_POSE:--0.1668,15.9527,0.20,0,0,-1.5708}"
WORLD_NAME="venue_25"
PX4_TARGET="${PX4_TARGET:-gz_x500_lidar_down_cam_down_venue_25}"
PX4_READY_TIMEOUT_SEC="${PX4_READY_TIMEOUT_SEC:-180}"
CAM_READY_TIMEOUT_SEC="${CAM_READY_TIMEOUT_SEC:-60}"
SITREP_URL="${SITREP_URL:-http://10.63.29.147:8091/}"
# Monitor / self-check / fuse must track the cam_down instance name, not lidar-only.
SITREP_CONFIG="${SITREP_CONFIG:-${VENUE_ROOT}/uc11_sitrep/config/uc11_sitrep_cam_down.yaml}"
UC10_CONFIG="${UC10_CONFIG:-${VENUE_ROOT}/uc10_dispatch/config/uc10_dispatch_cam_down.yaml}"
UC08_CONFIG="${UC08_CONFIG:-${VENUE_ROOT}/uc08_map/config/uc08_map_cam_down.yaml}"
UAV_MODEL_NAME="${UAV_MODEL_NAME:-x500_lidar_down_cam_down_0}"
# Where p2b_qr scripts live (bridge + recognize). Override with P2B_QR_ROOT.
P2B_QR_ROOT="${P2B_QR_ROOT:-}"

mkdir -p "${LOG_DIR}"

ts() { date '+%Y-%m-%d %H:%M:%S%z'; }
log() { echo "[$(ts)] $*"; }
fail() { echo "[$(ts)] ERROR: $*" >&2; exit 1; }

record_pid() {
  local name="$1" pid="$2"
  if [[ -n "${pid}" && "${pid}" =~ ^[0-9]+$ ]]; then
    echo "${name}=${pid}" >> "${PID_FILE}"
  fi
}

is_running_pattern() {
  pgrep -f "$1" >/dev/null 2>&1
}

px4_or_gz_running() {
  pgrep -x px4 >/dev/null 2>&1 && return 0
  pgrep -f 'bin/px4' >/dev/null 2>&1 && return 0
  pgrep -f 'gz sim' >/dev/null 2>&1 && return 0
  pgrep -f 'make px4_sitl' >/dev/null 2>&1 && return 0
  [[ -e /tmp/px4_lock-0 ]] && return 0
  return 1
}

world_ready() {
  timeout 5 gz service -l 2>/dev/null | grep -q "/world/${WORLD_NAME}/"
}

aircraft_ready() {
  # Prefer cam_down airframe; also accept any x500 in the world list.
  timeout 8 gz model --list 2>/dev/null | grep -Eqi 'lidar_down_cam_down|x500'
}

camera_topic_ready() {
  gz topic -l 2>/dev/null | grep -q 'sensor/camera/image$'
}

wait_px4_ready() {
  local deadline=$((SECONDS + PX4_READY_TIMEOUT_SEC))
  log "Waiting up to ${PX4_READY_TIMEOUT_SEC}s for Gazebo world '${WORLD_NAME}' and aircraft..."
  while (( SECONDS < deadline )); do
    if world_ready && aircraft_ready; then
      log "World and aircraft ready."
      return 0
    fi
    if grep -q 'PX4 server already running' "${LOG_DIR}/px4_sitl.log" 2>/dev/null; then
      echo
      echo "PX4 reported: server already running (lock conflict)."
      echo "Run stop first, then retry:"
      echo "  ${VENUE_ROOT}/scripts/stop_all2.sh"
      echo "  ${VENUE_ROOT}/scripts/start_all2.sh"
      return 1
    fi
    sleep 2
  done
  echo
  echo "Timeout: Gazebo world '${WORLD_NAME}' / aircraft not ready after ${PX4_READY_TIMEOUT_SEC}s."
  echo "See log: ${LOG_DIR}/px4_sitl.log"
  echo "If a previous sim is stuck: ${VENUE_ROOT}/scripts/stop_all.sh"
  return 1
}

wait_camera_ready() {
  local deadline=$((SECONDS + CAM_READY_TIMEOUT_SEC))
  log "Waiting up to ${CAM_READY_TIMEOUT_SEC}s for Gazebo sensor/camera/image..."
  while (( SECONDS < deadline )); do
    if camera_topic_ready; then
      log "Down-cam Gazebo topic present."
      return 0
    fi
    sleep 2
  done
  echo "WARN: no sensor/camera/image after ${CAM_READY_TIMEOUT_SEC}s — is ${PX4_TARGET} installed?" >&2
  echo "      bridge_down_cam will likely fail; lidar-only airframe has no mono_cam." >&2
  return 1
}

resolve_p2b_qr_root() {
  if [[ -n "${P2B_QR_ROOT}" && -d "${P2B_QR_ROOT}" ]]; then
    echo "${P2B_QR_ROOT}"
    return 0
  fi
  local cand
  for cand in \
    "${VENUE_ROOT}/p2b_qr" \
    "${HOME}/ros2_px4/p2b_qr" \
    "${HOME}/Documents/workspaces/ros2_px4/p2b_qr" \
    "$(cd "$(dirname "${BASH_SOURCE[0]}")/../../ros2_px4/p2b_qr" 2>/dev/null && pwd)" \
    "$(cd "$(dirname "${BASH_SOURCE[0]}")/../p2b_qr" 2>/dev/null && pwd)"
  do
    if [[ -n "${cand}" && -x "${cand}/scripts/bridge_down_cam.sh" ]]; then
      echo "${cand}"
      return 0
    fi
  done
  return 1
}

source_ros() {
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash || fail "missing /opt/ros/jazzy/setup.bash"
  if [[ -f "${HOME}/rde_ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${HOME}/rde_ws/install/setup.bash"
  else
    fail "missing ~/rde_ws/install/setup.bash"
  fi
  unset ROS_DOMAIN_ID
  set +u
}

# ---------------------------------------------------------------------------
log "=== venue_map start_all2 (cam_down + QR) ==="
log "logs: ${LOG_DIR}"
log "pids: ${PID_FILE}"
log "PX4 target: ${PX4_TARGET}"

P2B_QR="$(resolve_p2b_qr_root)" || fail "p2b_qr not found (set P2B_QR_ROOT). Need scripts/bridge_down_cam.sh"
log "p2b_qr: ${P2B_QR}"

# 1) PX4 SITL + Gazebo (radar + down mono_cam)
if px4_or_gz_running; then
  echo
  echo "PX4 / Gazebo already running (or /tmp/px4_lock-0 present)."
  echo "Refuse to start a second SITL. Run stop first:"
  echo "  ${VENUE_ROOT}/scripts/stop_all2.sh"
  echo "Then:"
  echo "  ${VENUE_ROOT}/scripts/start_all2.sh"
  exit 2
fi

: > "${PID_FILE}"

[[ -d "${PX4_DIR}" ]] || fail "PX4 dir not found: ${PX4_DIR}"

log "Starting PX4 SITL ${PX4_TARGET} (pose=${POSE})..."
(
  cd "${PX4_DIR}" || exit 1
  export PX4_GZ_MODEL_POSE="${POSE}"
  make px4_sitl "${PX4_TARGET}"
) >"${LOG_DIR}/px4_sitl.log" 2>&1 &
PX4_PGID=$!
record_pid "px4_make" "${PX4_PGID}"
log "PX4 make pid=${PX4_PGID}  log=${LOG_DIR}/px4_sitl.log"

if ! wait_px4_ready; then
  exit 3
fi

px4_bin_pid="$(pgrep -n -f 'build/px4_sitl_default/bin/px4' 2>/dev/null | head -1)"
gz_pid="$(pgrep -n -f 'gz sim' 2>/dev/null | head -1)"
record_pid "px4" "${px4_bin_pid}"
record_pid "gz_sim" "${gz_pid}"

# 2) MicroXRCEAgent
if is_running_pattern 'MicroXRCEAgent udp4 -p 8888'; then
  log "MicroXRCEAgent already running — skip."
else
  log "Starting MicroXRCEAgent udp4 -p 8888..."
  nohup MicroXRCEAgent udp4 -p 8888 >"${LOG_DIR}/microxrce.log" 2>&1 &
  record_pid "microxrce" "$!"
  sleep 1
fi

# 3) ros2_bridge (lidar points etc.; camera still off in auto — hand-bridge next)
if is_running_pattern 'ros2 launch rtabmap_drone_example ros2_bridge.launch.py'; then
  log "ros2_bridge already running — skip."
else
  log "Starting ros2_bridge..."
  (
    source_ros
    exec ros2 launch rtabmap_drone_example ros2_bridge.launch.py
  ) >"${LOG_DIR}/ros2_bridge.log" 2>&1 &
  record_pid "ros2_bridge" "$!"
  sleep 3
fi

# 3b) Down-cam hand bridge → /camera/down/image
wait_camera_ready || true
if is_running_pattern 'bridge_down_cam.sh'; then
  log "bridge_down_cam already running — skip."
elif is_running_pattern 'parameter_bridge .*camera/down/image' \
  || is_running_pattern 'parameter_bridge.*/camera/down/image'; then
  log "down-cam parameter_bridge already running — skip."
else
  log "Starting bridge_down_cam → /camera/down/image..."
  (
    source_ros
    exec bash "${P2B_QR}/scripts/bridge_down_cam.sh"
  ) >"${LOG_DIR}/bridge_down_cam.log" 2>&1 &
  record_pid "bridge_down_cam" "$!"
  sleep 2
fi

# 3c) QR two-step recognizer
if is_running_pattern 'p2b_qr.node' || is_running_pattern 'ground_qr_recognize'; then
  log "ground_qr_recognize already running — skip."
else
  log "Starting ground_qr_recognize (/uc07/detection + /uc07/confirmed_target)..."
  (
    source_ros
    export PYTHONPATH="${P2B_QR}:${PYTHONPATH:-}"
    exec bash "${P2B_QR}/scripts/start_qr_recognize.sh"
  ) >"${LOG_DIR}/ground_qr_recognize.log" 2>&1 &
  record_pid "ground_qr_recognize" "$!"
  sleep 1
fi

# 4) Spawn UGV
log "Spawning UGV..."
(
  source_ros
  exec "${VENUE_ROOT}/air_ground/scripts/spawn_ugv.sh"
) >"${LOG_DIR}/spawn_ugv.log" 2>&1
SPAWN_RC=$?
if [[ ${SPAWN_RC} -ne 0 ]]; then
  echo "WARN: spawn_ugv.sh exited ${SPAWN_RC} — see ${LOG_DIR}/spawn_ugv.log" >&2
else
  log "UGV spawn/bridge OK."
fi
if [[ -f "${VENUE_ROOT}/air_ground/logs/venue_ugv_bridge.pid" ]]; then
  record_pid "venue_ugv_bridge" "$(cat "${VENUE_ROOT}/air_ground/logs/venue_ugv_bridge.pid" 2>/dev/null)"
fi
if [[ -f "${VENUE_ROOT}/air_ground/logs/venue_ugv_tf.pid" ]]; then
  record_pid "venue_ugv_tf" "$(cat "${VENUE_ROOT}/air_ground/logs/venue_ugv_tf.pid" 2>/dev/null)"
fi

# 5) UC-11 sitrep (always cam_down model so monitor matches PX4_TARGET)
if [[ ! -f "${SITREP_CONFIG}" ]]; then
  fail "missing sitrep config: ${SITREP_CONFIG}"
fi
if is_running_pattern 'uc11_sitrep_server.py'; then
  log "Restarting uc11_sitrep with cam_down model (${UAV_MODEL_NAME})..."
  pkill -f 'uc11_sitrep_server.py' 2>/dev/null || true
  sleep 0.5
fi
log "Starting uc11_sitrep (--config ${SITREP_CONFIG})..."
(
  source_ros
  exec "${VENUE_ROOT}/uc11_sitrep/scripts/start_uc11_sitrep.sh" --config "${SITREP_CONFIG}"
) >"${LOG_DIR}/uc11_sitrep.log" 2>&1 &
record_pid "uc11_sitrep" "$!"
sleep 1

# 6) UC-10 dispatch (self_check_b + fly_b read uav_model_name from this config)
if [[ ! -f "${UC10_CONFIG}" ]]; then
  fail "missing dispatch config: ${UC10_CONFIG}"
fi
if is_running_pattern 'uc10_dispatch_server.py' \
  || is_running_pattern 'uc10_self_check_b.py' \
  || is_running_pattern 'uc10_fly_b.py'; then
  log "Restarting uc10_dispatch stack with cam_down model (${UAV_MODEL_NAME})..."
  pkill -f 'uc10_dispatch_server.py' 2>/dev/null || true
  pkill -f 'uc10_self_check_a.py' 2>/dev/null || true
  pkill -f 'uc10_self_check_b.py' 2>/dev/null || true
  pkill -f 'uc10_load_a.py' 2>/dev/null || true
  pkill -f 'uc10_route_b.py' 2>/dev/null || true
  pkill -f 'uc10_fly_b.py' 2>/dev/null || true
  sleep 0.5
fi
log "Starting uc10_dispatch (--config ${UC10_CONFIG})..."
(
  source_ros
  export UC10_CONFIG
  exec "${VENUE_ROOT}/uc10_dispatch/scripts/start_uc10_dispatch.sh" --config "${UC10_CONFIG}"
) >"${LOG_DIR}/uc10_dispatch.log" 2>&1 &
record_pid "uc10_dispatch" "$!"
sleep 1

# 7) UC-08 P3 helpers (pose reader also needs cam_down model name)
UC08_P3_START="${VENUE_ROOT}/uc08_map/scripts/start_uc08_p3.sh"
UC08_PLAIN_START="${VENUE_ROOT}/uc08_map/scripts/start_uc08_map.sh"
export UC08_CONFIG
if [[ ! -f "${UC08_CONFIG}" ]]; then
  log "WARN: missing uc08 config ${UC08_CONFIG} — P3 may use lidar-only model name."
fi
if is_running_pattern 'uc08_map_fuse.py' || is_running_pattern 'uc08_p3_ref_path.py'; then
  log "Restarting uc08 P3 with cam_down model (${UAV_MODEL_NAME})..."
  pkill -f 'uc08_map_fuse.py' 2>/dev/null || true
  pkill -f 'uc08_p3_ref_path.py' 2>/dev/null || true
  sleep 0.5
fi
if [[ -x "${UC08_P3_START}" ]]; then
  log "Starting uc08 P3 (clear latest; await new fuse; ref_path after freeze; config=${UC08_CONFIG})..."
  (
    export UC08_CONFIG
    exec "${UC08_P3_START}"
  ) >"${LOG_DIR}/uc08_p3.log" 2>&1 &
  record_pid "uc08_p3" "$!"
  sleep 2
  if is_running_pattern 'uc08_map_fuse.py'; then
    record_pid "uc08_map" "$(pgrep -n -f 'uc08_map_fuse.py' 2>/dev/null | head -1)"
  fi
  if is_running_pattern 'uc08_p3_ref_path.py'; then
    record_pid "uc08_p3_ref_path" "$(pgrep -n -f 'uc08_p3_ref_path.py' 2>/dev/null | head -1)"
  fi
elif [[ -x "${UC08_PLAIN_START}" ]]; then
  log "start_uc08_p3.sh missing — fallback plain uc08_map (no ref_path)..."
  (
    source_ros
    export UC08_CONFIG
    exec "${UC08_PLAIN_START}" --clear-latest
  ) >"${LOG_DIR}/uc08_map.log" 2>&1 &
  record_pid "uc08_map" "$!"
else
  log "uc08 P3 / map start scripts not present — skip."
fi

# 8) UGV Nav2 + P4/P5
UGV_NAV2_START="${VENUE_ROOT}/air_ground/scripts/start_ugv_nav2.sh"
if is_running_pattern 'uc02_nav2_follow.py' && is_running_pattern 'ugv_nav2.launch.py'; then
  log "UGV Nav2 + uc02_nav2_follow already running — skip."
  if ! is_running_pattern 'uc04_align_deliver.py' && [[ -x "${UGV_NAV2_START}" ]]; then
    log "P5 uc04_align_deliver missing — restarting nav stack to include it..."
    (
      exec "${UGV_NAV2_START}"
    ) >"${LOG_DIR}/ugv_nav2_start.log" 2>&1
  fi
elif [[ -x "${UGV_NAV2_START}" ]]; then
  log "Starting UGV Nav2 + uc02 FollowPath (P4) + uc04 align/deliver (P5)..."
  (
    exec "${UGV_NAV2_START}"
  ) >"${LOG_DIR}/ugv_nav2_start.log" 2>&1
  if is_running_pattern 'ugv_nav2.launch.py'; then
    record_pid "ugv_nav2" "$(pgrep -n -f 'ugv_nav2.launch.py' 2>/dev/null | head -1)"
  fi
  if is_running_pattern 'uc02_nav2_follow.py'; then
    record_pid "uc02_nav2_follow" "$(pgrep -n -f 'uc02_nav2_follow.py' 2>/dev/null | head -1)"
  fi
  if is_running_pattern 'uc04_align_deliver.py'; then
    record_pid "uc04_align_deliver" "$(pgrep -n -f 'uc04_align_deliver.py' 2>/dev/null | head -1)"
  fi
elif [[ -f "${UGV_NAV2_START}" ]]; then
  log "start_ugv_nav2.sh not executable — chmod +x and retry, or run manually."
else
  log "start_ugv_nav2.sh missing — skip P4/P5 Nav2."
fi

echo
log "=== stack up (start_all2) ==="
log "pid file: ${PID_FILE}"
log "airframe: ${PX4_TARGET}  (not lidar-only)"
log "gz model: ${UAV_MODEL_NAME}  (sitrep/self_check_b/fly_b/uc08)"
log "sitrep cfg: ${SITREP_CONFIG}"
log "dispatch cfg: ${UC10_CONFIG}"
log "uc08 cfg: ${UC08_CONFIG}"
log "down cam: bridge_down_cam → /camera/down/image  log=${LOG_DIR}/bridge_down_cam.log"
log "QR:       /uc07/detection + /uc07/confirmed_target  log=${LOG_DIR}/ground_qr_recognize.log"
log "sitrep:   ${SITREP_URL}"
log "stop with: ${VENUE_ROOT}/scripts/stop_all2.sh"
echo "${SITREP_URL}"
exit 0
