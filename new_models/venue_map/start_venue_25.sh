#!/usr/bin/env bash
# 启动 venue_25 世界，并在 1 号位中心生成 x500_depth_lidar_down（机头朝南 / 朝向任务区）。
# 本脚本不会被自动执行；请由用户手动运行。
set -euo pipefail
PX4="${PX4_DIR:-$HOME/PX4-Autopilot}"
export PX4_GZ_MODEL_POSE="-0.1668,15.9526,0.20,0,0,-1.5708"
echo "PX4_GZ_MODEL_POSE=$PX4_GZ_MODEL_POSE"
echo "世界: venue_25   模型: x500_depth_lidar_down"
cd "$PX4"
# 若 cmake 目标尚不存在，先重新配置（不会启动仿真）：
if ! cmake --build build/px4_sitl_default --target help 2>/dev/null | grep -q "gz_x500_depth_lidar_down_venue_25"; then
  echo "未找到 make 目标，正在重新 cmake 以注册新世界（不会启动仿真）…"
  cmake -S . -B build/px4_sitl_default
fi
exec make px4_sitl gz_x500_depth_lidar_down_venue_25 "$@"
