#!/usr/bin/env bash
# Minimal P3 helpers for a fresh cruise: UC-08 fuse (wait for NEW fuse) +
# UGV ref path (only after map_frozen).
# Does NOT republish last run's merged.npz. Archives/clears output/latest so
# sitrep starts empty until /uc08/wp_scan then a new fuse.
# Does not start/stop Gazebo, PX4, sitrep, or dispatch.

set +e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
LOG_DIR="${ROOT_DIR}/../logs"
OUT_DIR="${ROOT_DIR}/output"
LATEST_DIR="${OUT_DIR}/latest"
mkdir -p "${LOG_DIR}" "${OUT_DIR}"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [ -f "${HOME}/rde_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${HOME}/rde_ws/install/setup.bash"
fi
unset ROS_DOMAIN_ID

cd "${ROOT_DIR}"

# Stop previous P3-related uc08 fuse / ref_path only (not PX4).
pkill -f 'uc08_map_fuse.py' 2>/dev/null || true
pkill -f 'uc08_p3_ref_path.py' 2>/dev/null || true
sleep 0.5

# Archive + clear previous fused product so we do not boot-publish stale map_v0.
if [[ -d "${LATEST_DIR}" ]] && compgen -G "${LATEST_DIR}/*" >/dev/null 2>&1; then
  stamp="$(date +%Y%m%d_%H%M%S)"
  arch="${OUT_DIR}/archive_${stamp}"
  mkdir -p "${arch}"
  mv "${LATEST_DIR}"/* "${arch}/" 2>/dev/null || true
  echo "archived previous fused product → ${arch}"
fi
mkdir -p "${LATEST_DIR}"
# Leave a marker so operators know latest is intentionally empty until fuse.
cat >"${LATEST_DIR}/WAITING_FOR_FUSE.txt" <<EOF
Cleared at $(date '+%Y-%m-%d %H:%M:%S%z').
Awaiting this-run fuse (last_coverage / FUSE_NOW / PUBLISH_LATEST).
Sitrep must show wp_scan during cruise, not a prior fused map.
EOF

MAP_LOG="${LOG_DIR}/uc08_map.log"
PATH_LOG="${LOG_DIR}/uc08_p3_ref_path.log"

# Fuse without --publish-latest: map_frozen stays false until a new fuse.
# UC08_CONFIG overrides default (start_all2 sets uc08_map_cam_down.yaml).
UC08_CONFIG="${UC08_CONFIG:-${ROOT_DIR}/config/uc08_map.yaml}"
echo "uc08 config: ${UC08_CONFIG}"
python3 "${SCRIPT_DIR}/uc08_map_fuse.py" \
  --config "${UC08_CONFIG}" \
  --clear-latest \
  >>"${MAP_LOG}" 2>&1 &
MAP_PID=$!

# Ref path waits for THIS run's map_frozen, then plans on fresh merged.npz.
sleep 1
python3 "${SCRIPT_DIR}/uc08_p3_ref_path.py" \
  --wait-map-frozen \
  --robot-diameter-m 0.5 \
  >>"${PATH_LOG}" 2>&1 &
PATH_PID=$!

cleanup() {
  kill "${MAP_PID}" "${PATH_PID}" 2>/dev/null
  wait "${MAP_PID}" "${PATH_PID}" 2>/dev/null
}
trap cleanup EXIT INT TERM

echo "uc08_map_fuse (no publish-latest; await new fuse) pid=${MAP_PID} log=${MAP_LOG}"
echo "uc08_p3_ref_path (--wait-map-frozen) pid=${PATH_PID} log=${PATH_LOG}"
echo "topics after fuse: /uc08/map /uc08/map_v0 /uc08/map_frozen; during cruise: /uc08/wp_scan"
echo "ref path publishes /uc09/ref_path only after map_frozen=true"
echo "foreground wait (Ctrl+C stops P3 map+path only)"
wait "${MAP_PID}" "${PATH_PID}"
