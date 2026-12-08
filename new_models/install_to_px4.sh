#!/usr/bin/env bash
# Install venue_25 + lidar(-cam) overlays into a PX4-Autopilot tree.
# Does NOT start simulation. Usage:
#   ./install_to_px4.sh /path/to/PX4-Autopilot
set -euo pipefail

PKG_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OVERLAY="${PKG_ROOT}/overlay"
PX4_DIR="${1:-${PX4_DIR:-}}"

AIRFRAME_NAMES=(
  "22000_gz_x500_depth_lidar_down"
  "22001_gz_x500_lidar_down_cam_down"
)

if [[ -z "${PX4_DIR}" ]]; then
  echo "用法: $0 /path/to/PX4-Autopilot" >&2
  echo "或:   PX4_DIR=/path/to/PX4-Autopilot $0" >&2
  exit 1
fi

if [[ ! -d "${PX4_DIR}/Tools/simulation/gz" ]]; then
  echo "错误: 不像 PX4 根目录（缺少 Tools/simulation/gz）: ${PX4_DIR}" >&2
  exit 1
fi

if [[ ! -d "${OVERLAY}" ]]; then
  echo "错误: 缺少 overlay: ${OVERLAY}" >&2
  exit 1
fi

AIRFRAMES_CMAKE="${PX4_DIR}/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt"

echo "==> 安装 overlay → ${PX4_DIR}"
rsync -a "${OVERLAY}/" "${PX4_DIR}/"

for name in "${AIRFRAME_NAMES[@]}"; do
  f="${PX4_DIR}/ROMFS/px4fmu_common/init.d-posix/airframes/${name}"
  if [[ -f "${f}" ]]; then
    chmod +x "${f}"
  else
    echo "警告: overlay 未包含 ${name}" >&2
  fi
done

if [[ ! -f "${AIRFRAMES_CMAKE}" ]]; then
  echo "错误: 找不到 ${AIRFRAMES_CMAKE}" >&2
  exit 1
fi

if ! grep -q 'px4_add_romfs_files' "${AIRFRAMES_CMAKE}"; then
  echo "错误: ${AIRFRAMES_CMAKE} 中没有 px4_add_romfs_files，请手工按 patches/ 添加" >&2
  exit 1
fi

append_airframe_if_missing() {
  local name="$1"
  if grep -qE "^[[:space:]]*${name}[[:space:]]*$" "${AIRFRAMES_CMAKE}"; then
    echo "==> CMakeLists 已包含 ${name}，跳过追加"
    return 0
  fi
  echo "==> 向 CMakeLists 追加 ${name}"
  local tmp
  tmp="$(mktemp)"
  awk -v name="${name}" '
    BEGIN { done=0 }
    {
      if (!done && $0 ~ /^[[:space:]]*\)[[:space:]]*$/) {
        print "\t" name
        done=1
      }
      print
    }
    END {
      if (!done) {
        print "ERROR: could not find closing ) for px4_add_romfs_files" > "/dev/stderr"
        exit 1
      }
    }
  ' "${AIRFRAMES_CMAKE}" >"${tmp}"
  mv "${tmp}" "${AIRFRAMES_CMAKE}"
}

# Ensure a single custom-section comment exists once (best-effort).
if ! grep -q '\[22000, 22999\] Reserve for custom models' "${AIRFRAMES_CMAKE}"; then
  tmp="$(mktemp)"
  awk '
    BEGIN { done=0 }
    {
      if (!done && $0 ~ /^[[:space:]]*\)[[:space:]]*$/) {
        print "\t# [22000, 22999] Reserve for custom models"
        done=1
      }
      print
    }
  ' "${AIRFRAMES_CMAKE}" >"${tmp}"
  mv "${tmp}" "${AIRFRAMES_CMAKE}"
fi

for name in "${AIRFRAME_NAMES[@]}"; do
  append_airframe_if_missing "${name}"
done

if [[ ! -f "${PX4_DIR}/ROMFS/px4fmu_common/init.d-posix/airframes/4002_gz_x500_depth" ]]; then
  echo "警告: 未找到 4002_gz_x500_depth。自定义 airframe 会 source 它。" >&2
fi

if [[ ! -d "${PX4_DIR}/Tools/simulation/gz/models/x500" ]]; then
  echo "警告: 未找到 gz 模型 x500。" >&2
fi

if [[ ! -d "${PX4_DIR}/Tools/simulation/gz/models/mono_cam" ]]; then
  echo "警告: 未找到 mono_cam（下视相机依赖）。" >&2
fi

echo "==> 重新 cmake（注册 make 目标，不启动仿真）"
cmake -S "${PX4_DIR}" -B "${PX4_DIR}/build/px4_sitl_default"

help_out="$(cmake --build "${PX4_DIR}/build/px4_sitl_default" --target help 2>/dev/null || true)"
for tgt in gz_x500_depth_lidar_down_venue_25 gz_x500_lidar_down_cam_down_venue_25; do
  if echo "${help_out}" | grep -q "${tgt}"; then
    echo "==> 已找到目标: ${tgt}"
  else
    echo "警告: help 列表里暂未看到 ${tgt}；仍可试 make，或用 PX4_SIM_MODEL/PX4_GZ_WORLD。" >&2
  fi
done

cat <<EOF

=== 安装完成（未启动仿真）===
扫图机型（仅雷达）:
  cd ${PX4_DIR}
  PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \\
    make px4_sitl gz_x500_depth_lidar_down_venue_25

雷达 + 下视单目（QR）:
  cd ${PX4_DIR}
  PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \\
    make px4_sitl gz_x500_lidar_down_cam_down_venue_25
EOF
