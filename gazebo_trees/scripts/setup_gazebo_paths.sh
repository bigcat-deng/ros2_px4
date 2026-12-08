#!/usr/bin/env bash
# Source this file to make local tree models visible to Gazebo.
#   source scripts/setup_gazebo_paths.sh
#
# Default stack: Gazebo Sim (gz-sim / Ignition), which PX4 SITL commonly uses
# with ROS 2 (Humble/Jazzy + Harmonic). Also sets Classic paths when present.

_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_REPO_ROOT="$(cd "${_SCRIPT_DIR}/.." && pwd)"
_MODELS_DIR="${_REPO_ROOT}/models"

export GZ_SIM_RESOURCE_PATH="${_MODELS_DIR}${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"
export IGN_GAZEBO_RESOURCE_PATH="${_MODELS_DIR}${IGN_GAZEBO_RESOURCE_PATH:+:${IGN_GAZEBO_RESOURCE_PATH}}"
export GAZEBO_MODEL_PATH="${_MODELS_DIR}${GAZEBO_MODEL_PATH:+:${GAZEBO_MODEL_PATH}}"

echo "Gazebo model path ready: ${_MODELS_DIR}"
echo "  GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH}"
echo "  GAZEBO_MODEL_PATH=${GAZEBO_MODEL_PATH}"
