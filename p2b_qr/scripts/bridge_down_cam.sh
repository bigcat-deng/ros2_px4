#!/usr/bin/env bash
# Solidify hand-bridge: Gazebo mono_cam image → /camera/down/image
# Additive only — does NOT replace ros2_bridge lidar path; safe alongside
# x500_depth_lidar_down (this script no-ops if no sensor/camera/image exists).
#
# Usage (guest, after PX4 SITL with x500_lidar_down_cam_down):
#   bash ~/ros2_px4/p2b_qr/scripts/bridge_down_cam.sh
#   # or from a checkout path:
#   bash ./p2b_qr/scripts/bridge_down_cam.sh

set +e
set +u

ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
RDE_SETUP="${RDE_SETUP:-$HOME/rde_ws/install/setup.bash}"
ROS_IMAGE_TOPIC="${ROS_IMAGE_TOPIC:-/camera/down/image}"
ROS_INFO_TOPIC="${ROS_INFO_TOPIC:-/camera/down/camera_info}"
BRIDGE_INFO="${BRIDGE_INFO:-1}"
WORLD_HINT="${WORLD_HINT:-venue_25}"

ts() { date '+%Y-%m-%d %H:%M:%S%z'; }
log() { echo "[$(ts)] $*"; }
fail() { echo "[$(ts)] ERROR: $*" >&2; exit 1; }

source_ros() {
  set +u
  # shellcheck disable=SC1090
  source "${ROS_SETUP}" || fail "missing ${ROS_SETUP}"
  if [[ -f "${RDE_SETUP}" ]]; then
    # shellcheck disable=SC1090
    source "${RDE_SETUP}"
  fi
  unset ROS_DOMAIN_ID
  set +u
}

find_gz_image() {
  # Prefer camera sensor under cam_down model; else any sensor/camera/image.
  local list
  list="$(gz topic -l 2>/dev/null)" || return 1
  local hit
  hit="$(echo "${list}" | grep -E "x500_lidar_down_cam_down.*/sensor/camera/image$" | head -1)"
  if [[ -z "${hit}" ]]; then
    hit="$(echo "${list}" | grep -E "sensor/camera/image$" | head -1)"
  fi
  if [[ -z "${hit}" ]]; then
    return 1
  fi
  echo "${hit}"
}

find_gz_info() {
  local img="$1"
  local info="${img%/image}/camera_info"
  if gz topic -l 2>/dev/null | grep -qx "${info}"; then
    echo "${info}"
  fi
}

source_ros

if ! command -v gz >/dev/null 2>&1; then
  fail "gz CLI not found"
fi
if ! command -v ros2 >/dev/null 2>&1; then
  fail "ros2 not found after sourcing ROS"
fi

GZ_IMG="$(find_gz_image)" || fail "no Gazebo sensor/camera/image topic (is x500_lidar_down_cam_down running? lidar-only models have no mono_cam)"
log "GZ image: ${GZ_IMG}"
log "ROS image: ${ROS_IMAGE_TOPIC}"

ARGS=(
  "${GZ_IMG}@sensor_msgs/msg/Image[gz.msgs.Image"
)
REMAPS=(
  -r "${GZ_IMG}:=${ROS_IMAGE_TOPIC}"
)

if [[ "${BRIDGE_INFO}" == "1" ]]; then
  GZ_INFO="$(find_gz_info "${GZ_IMG}")"
  if [[ -n "${GZ_INFO}" ]]; then
    log "GZ camera_info: ${GZ_INFO} -> ${ROS_INFO_TOPIC}"
    ARGS+=("${GZ_INFO}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo")
    REMAPS+=(-r "${GZ_INFO}:=${ROS_INFO_TOPIC}")
  else
    log "camera_info topic not found; bridging image only"
  fi
fi

log "starting ros_gz_bridge parameter_bridge (world hint=${WORLD_HINT})"
exec ros2 run ros_gz_bridge parameter_bridge "${ARGS[@]}" --ros-args "${REMAPS[@]}"
