#!/usr/bin/env bash
# Start P2b UC-08 map fuse. Does not start/stop Gazebo, PX4, sitrep, or dispatch.
# Expects /lidar_down/points (+ Gazebo pose) for hover-style per-wp scans,
# /uc10/event WP_REACHED from fly_b (with SCAN_DWELL), and optionally
# /lidar_down/occupancy_grid for legacy fuse fallback. No QR.

set +e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [ -f "${HOME}/rde_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${HOME}/rde_ws/install/setup.bash"
fi

cd "${ROOT_DIR}"
mkdir -p "${ROOT_DIR}/output" "${ROOT_DIR}/verify"
# UC08_CONFIG overrides default (start_all2 sets uc08_map_cam_down.yaml).
UC08_CONFIG="${UC08_CONFIG:-${ROOT_DIR}/config/uc08_map.yaml}"
echo "uc08 config: ${UC08_CONFIG}"
exec python3 "${SCRIPT_DIR}/uc08_map_fuse.py" --config "${UC08_CONFIG}" "$@"
