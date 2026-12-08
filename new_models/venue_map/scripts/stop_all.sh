#!/usr/bin/env bash
# ==============================================================================
# stop_all.sh — 停止本项目 PX4 SITL + Gazebo 仿真进程（venue_25 世界）
# ------------------------------------------------------------------------------
# 用途：RUNBOOK §2 启动仿真前，先清理上一次遗留的 px4 / gz sim 进程。
# 安全策略：默认 dry-run（只列出将终止的进程，不真的杀）；加 --force 才执行。
#           匹配范围仅限本项目进程特征（PX4-Autopilot 下的 px4、带 venue_25 的 gz），
#           不使用 pkill -9 全局匹配，避免误伤其它 ROS / 仿真工作。
# 用法：
#   bash stop_all.sh            # 预览：列出匹配到的进程
#   bash stop_all.sh --force    # 执行：先 TERM，必要时 KILL
# ==============================================================================
set -u

FORCE=0
[ "${1:-}" = "--force" ] || [ "${1:-}" = "-f" ] && FORCE=1

echo "==> 扫描本项目相关进程（模式：bin/px4 · gz sim venue_25）"

# 仅匹配本项目的二进制路径 / 世界名；不匹配纯 'ros2'、其它仿真。
PAT_PX4='PX4-Autopilot/build/.*/bin/px4|/bin/px4 '
PAT_GZ='gz sim.*venue_25|venue_25.*gz sim'

PIDS_PX4=$(pgrep -af "$PAT_PX4" 2>/dev/null | awk '{print $1}' || true)
PIDS_GZ=$(pgrep -af "$PAT_GZ" 2>/dev/null | awk '{print $1}' || true)
PIDS=$(printf '%s\n%s\n' "$PIDS_PX4" "$PIDS_GZ" | sort -u | sed '/^$/d' || true)

if [ -z "$PIDS" ]; then
  echo "    未发现遗留仿真进程，无需清理。"
  exit 0
fi

echo "    匹配到 PID: $(echo "$PIDS" | tr '\n' ' ')"
pgrep -af "$PAT_PX4" 2>/dev/null || true
pgrep -af "$PAT_GZ" 2>/dev/null || true

if [ "$FORCE" -ne 1 ]; then
  echo
  echo "==> dry-run：以上进程【未】终止。确认无误后执行："
  echo "    bash $0 --force"
  exit 0
fi

echo "==> 发送 SIGTERM ..."
for pid in $PIDS; do kill -TERM "$pid" 2>/dev/null || true; done

# 最多等 3 秒，仍未退出才 KILL（只对本项目匹配到的 PID）。
for _ in 1 2 3; do
  ALIVE=""
  for pid in $PIDS; do kill -0 "$pid" 2>/dev/null && ALIVE="$ALIVE $pid"; done
  [ -z "$ALIVE" ] && break
  sleep 1
done
for pid in $PIDS; do
  if kill -0 "$pid" 2>/dev/null; then
    echo "    PID $pid 未响应 TERM，发送 SIGKILL"
    kill -KILL "$pid" 2>/dev/null || true
  fi
done

echo "==> 完成。可用 'gz sim --list' 或 'ps aux | grep px4' 复核。"
