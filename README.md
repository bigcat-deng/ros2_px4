# ros2_px4

PX4 / Gazebo（gz-sim）仿真扩展：竞赛场地 `venue_25`、下视扫描雷达机型，以及「雷达 + 下视单目」机型（便于地面二维码识别）。

## 主要内容

| 路径 | 说明 |
|------|------|
| `new_models/` | 可移植安装包（`install_to_px4.sh` + `overlay/`） |
| `p2b_qr/` | P2b 下视相机手桥 + 地面 QR 识码（UC-07 最小片） |
| `docs/PX4仿真机型安装指引.md` | 教学用安装指引（zip / WSL / UTM） |
| `gazebo_trees/` | 早期粉樱/橡树 Gazebo 模型与演示世界 |

## 快速安装到本机 PX4

前提：已有可编译的 `PX4-Autopilot`（含官方 `x500` 与 `4002_gz_x500_depth`）。

```bash
bash new_models/install_to_px4.sh ~/PX4-Autopilot
cd ~/PX4-Autopilot
PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  make px4_sitl gz_x500_lidar_down_cam_down_venue_25
```

仅雷达扫图：

```bash
make px4_sitl gz_x500_depth_lidar_down_venue_25
```

更细说明见 `new_models/INSTALL.md`、`new_models/RUNBOOK_x500_lidar_down_cam_down.md`、`p2b_qr/README.md`。

离线识码冒烟（解 `target_01…06` PNG，无需仿真）：

```bash
bash p2b_qr/scripts/smoke_static_qr.sh
```

## 许可与来源

- 自定义机型 / `venue_25`：本仓库课程与工程产物
- `gazebo_trees` 中橡树资源来自 OpenRobotics Fuel，见该目录 `MODEL_SOURCES.md`
- `mono_cam` 为 PX4 官方仿真模型副本，便于离线移植
