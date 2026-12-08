#!/usr/bin/env bash
# 启动 P0/P1/P2 调度栈：
#   C  /uc10_dispatch
#   A  /uc10_self_check_a + /uc10_load_a（仅 A 侧 mock 可短时发 /ugv/cmd_vel）
#   B  /uc10_self_check_b + /uc10_route_b（收航线并回执）
#      /uc10_fly_b（仅在收到 START 后解锁起飞；中止后/完成后就地悬停）
# 不会启动或关闭 Gazebo / PX4、uc11_sitrep，或 UGV bridge。
# 调度 C 不会发 /ugv/cmd_vel 或 /fmu 飞控 setpoint；START/ABORT 只走 /uc10/cmd。
# source ROS 时使用 set +u，不要用 set -u。ROS domain 用默认值（不要设成 42）。
# Ctrl+C 只停本脚本拉起的这组节点。飞行中不要 Ctrl+C，否则会停掉飞控 setpoint 流。
#
# Config: UC10_CONFIG env, or --config PATH (applied to C and all child nodes).
# start_all2 uses uc10_dispatch_cam_down.yaml (x500_lidar_down_cam_down_0).

set +e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
LOG_DIR="${ROOT_DIR}/verify"
mkdir -p "${LOG_DIR}"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [ -f "${HOME}/rde_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${HOME}/rde_ws/install/setup.bash"
fi

cd "${ROOT_DIR}"

# Resolve shared --config for C + A/B helpers.
UC10_CONFIG="${UC10_CONFIG:-${ROOT_DIR}/config/uc10_dispatch.yaml}"
FORWARD_ARGS=()
ARGS=("$@")
i=0
while [[ $i -lt ${#ARGS[@]} ]]; do
  if [[ "${ARGS[$i]}" == "--config" && $((i + 1)) -lt ${#ARGS[@]} ]]; then
    UC10_CONFIG="${ARGS[$((i + 1))]}"
    i=$((i + 2))
    continue
  fi
  FORWARD_ARGS+=("${ARGS[$i]}")
  i=$((i + 1))
done
CFG_ARGS=(--config "${UC10_CONFIG}")
echo "uc10 config: ${UC10_CONFIG}"

A_LOG="${LOG_DIR}/self_check_a.log"
B_LOG="${LOG_DIR}/self_check_b.log"
LOAD_LOG="${LOG_DIR}/load_a.log"
ROUTE_LOG="${LOG_DIR}/route_b.log"
FLY_LOG="${LOG_DIR}/fly_b.log"
C_LOG="${LOG_DIR}/dispatch.log"

# Child nodes only accept --config; HTTP flags go to C only.
python3 "${SCRIPT_DIR}/uc10_self_check_a.py" "${CFG_ARGS[@]}" >>"${A_LOG}" 2>&1 &
A_PID=$!
python3 "${SCRIPT_DIR}/uc10_self_check_b.py" "${CFG_ARGS[@]}" >>"${B_LOG}" 2>&1 &
B_PID=$!
python3 "${SCRIPT_DIR}/uc10_load_a.py" "${CFG_ARGS[@]}" >>"${LOAD_LOG}" 2>&1 &
LOAD_PID=$!
python3 "${SCRIPT_DIR}/uc10_route_b.py" "${CFG_ARGS[@]}" >>"${ROUTE_LOG}" 2>&1 &
ROUTE_PID=$!
python3 "${SCRIPT_DIR}/uc10_fly_b.py" "${CFG_ARGS[@]}" >>"${FLY_LOG}" 2>&1 &
FLY_PID=$!

cleanup() {
  # Only stop nodes that this script started. Never touch sitrep, UGV bridge, or the sim.
  kill "${A_PID}" "${B_PID}" "${LOAD_PID}" "${ROUTE_PID}" "${FLY_PID}" 2>/dev/null
  wait "${A_PID}" "${B_PID}" "${LOAD_PID}" "${ROUTE_PID}" "${FLY_PID}" 2>/dev/null
}
trap cleanup EXIT INT TERM

echo "uc10_self_check_a pid=${A_PID}  log=${A_LOG}"
echo "uc10_self_check_b pid=${B_PID}  log=${B_LOG}"
echo "uc10_load_a pid=${LOAD_PID}  log=${LOAD_LOG}"
echo "uc10_route_b pid=${ROUTE_PID}  log=${ROUTE_LOG}"
echo "uc10_fly_b pid=${FLY_PID}  log=${FLY_LOG}"
echo "starting /uc10_dispatch (foreground). HTTP default http://0.0.0.0:8092/"

# Keep C in the foreground so Ctrl+C stops the stack together.
python3 "${SCRIPT_DIR}/uc10_dispatch_server.py" "${CFG_ARGS[@]}" "${FORWARD_ARGS[@]}"
