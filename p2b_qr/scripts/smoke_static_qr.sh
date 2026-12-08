#!/usr/bin/env bash
# Offline static PNG smoke (no ROS / no Gazebo required).
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
export PYTHONPATH="${PKG_DIR}:${PYTHONPATH:-}"
exec python3 -m p2b_qr.smoke_static "$@"
