#!/usr/bin/env bash
# Launch the pink + oak trees world in Gazebo Sim (preferred) or Classic.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=setup_gazebo_paths.sh
source "${SCRIPT_DIR}/setup_gazebo_paths.sh"

REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORLD_GZ="${REPO_ROOT}/worlds/pink_oak_trees.sdf"
WORLD_CLASSIC="${REPO_ROOT}/worlds/pink_oak_trees_classic.world"

if command -v gz >/dev/null 2>&1; then
  echo "Starting gz sim with ${WORLD_GZ}"
  exec gz sim -r "${WORLD_GZ}"
fi

if command -v gazebo >/dev/null 2>&1; then
  echo "gz not found; starting Gazebo Classic with ${WORLD_CLASSIC}"
  exec gazebo --verbose "${WORLD_CLASSIC}"
fi

cat <<'MSG' >&2
Neither 'gz' (Gazebo Sim) nor 'gazebo' (Classic) is on PATH.
Install Gazebo Sim Harmonic (recommended for current PX4 + ROS 2) or Gazebo Classic,
then re-run this script. See README.md.
MSG
exit 1
