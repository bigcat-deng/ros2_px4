#!/usr/bin/env bash
# Start UC-07 ground QR recognizer (expects /camera/down/image already bridged).
set +e
set +u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
RDE_SETUP="${RDE_SETUP:-$HOME/rde_ws/install/setup.bash}"
WS_SETUP="${WS_SETUP:-}"

ts() { date '+%Y-%m-%d %H:%M:%S%z'; }
log() { echo "[$(ts)] $*"; }
fail() { echo "[$(ts)] ERROR: $*" >&2; exit 1; }

set +u
# shellcheck disable=SC1090
source "${ROS_SETUP}" || fail "missing ${ROS_SETUP}"
if [[ -f "${RDE_SETUP}" ]]; then
  # shellcheck disable=SC1090
  source "${RDE_SETUP}"
fi
if [[ -n "${WS_SETUP}" && -f "${WS_SETUP}" ]]; then
  # shellcheck disable=SC1090
  source "${WS_SETUP}"
fi
unset ROS_DOMAIN_ID
set +u

export PYTHONPATH="${PKG_DIR}:${PYTHONPATH:-}"
KNOWN="${PKG_DIR}/config/known_targets.yaml"

log "starting ground_qr_recognize (known=${KNOWN})"
exec python3 -m p2b_qr.node \
  --ros-args \
  -p "known_targets_file:=${KNOWN}" \
  "$@"
