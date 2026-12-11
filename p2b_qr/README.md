# p2b_qr — 下视单目地面 QR（先检出，再识码）

机型：`x500_lidar_down_cam_down`  
码文：`target_01` … `target_06`

| 步 | 话题 | 含义 |
|----|------|------|
| A 检出 | `/uc07/detection` | QR 几何位置（可无明文）；供 sitrep 标注 |
| B 识码 | `/uc07/confirmed_target` | 已确认 `target_0N`（业务真值） |
| 状态 | `/uc07/state` | 心跳 |

订图：`/camera/down/image`

## 组件

| 路径 | 作用 |
|------|------|
| `scripts/bridge_down_cam.sh` | GZ `sensor/camera/image` → `/camera/down/image`（加性） |
| `scripts/start_qr_recognize.sh` | 起两步识码节点 |
| `scripts/smoke_static_qr.sh` | 离线 PNG：检出+解码 6/6 |
| `p2b_qr/node.py` | 步 A + 步 B |
| `patches/ros2_bridge_cam_down.md` | 可选改 guest `ros2_bridge` |

## 快速冒烟（本机）

```bash
bash p2b_qr/scripts/smoke_static_qr.sh
# → smoke_static_qr: 6/6
```

## Guest 一键栈（推荐）

相对 `start_all.sh`（仅雷达）另有 **`start_all2.sh`**：换 `gz_x500_lidar_down_cam_down_venue_25`，并拉起 `bridge_down_cam` + 识码节点；sitrep / dispatch / uc08 使用 `*_cam_down.yaml`（`uav_model_name: x500_lidar_down_cam_down_0`），监控与自检 B 跟踪新飞机。

```bash
# 需已 install_to_px4（含 22001 / cam_down 机型）
# p2b_qr 可在 ~/venue_map/p2b_qr 或 ~/ros2_px4/p2b_qr（或 export P2B_QR_ROOT=…）
~/venue_map/scripts/stop_all2.sh
~/venue_map/scripts/start_all2.sh
```

仓内副本：`p2b_qr/scripts/{start_all2,stop_all2}.sh`、`new_models/venue_map/scripts/`。

手动两终端仍可用：

```bash
bash …/p2b_qr/scripts/bridge_down_cam.sh
bash …/p2b_qr/scripts/start_qr_recognize.sh
ros2 topic echo /uc07/detection --once
ros2 topic echo /uc07/confirmed_target --once
```

sitrep（`~/venue_map/uc11_sitrep`）已订上述两话题：地图画检出圈（空心红）→ 确认后升格 `target_0N`（实心红 + 黑字 id）。圆直径固定 **1 m**。圆心是识别瞬间二维码图像中心相对无人机位姿投影到 map，不是机位点，也不是场地 prior。

## 字段要点

- 检出 / 确认：`detection_id`、`corners_px`、`center_px`、`uav_pose`；`x/y` 由 `qr_center_project` 算出：像素射线（机体 FLU：图像右 → −Y，图像下 → −X）经无人机完整姿态旋转后与地面求交
- 无人机位姿：进程内订阅 gz `/world/venue_25/pose/info`（约 70 Hz，sim time），保留 2 s 环形缓冲，按**图像 header 时间戳**插值（位置线性、姿态 slerp）；时间戳落在缓冲外超过 `pose_max_gap_s`（0.1 s）则拒绝
- 缺 `camera_info` 或该时刻无位姿时 `xy_source=none`（sitrep 才可能短暂用机位占位）
- 误差核对：`python3 scripts/measure_qr_xy_error.py --out errs.jsonl`（对比 gz 中 `marker_0N` 真值）
- **P3 / 业务只认确认**；检出仅监控

## colcon（可选）

```bash
ln -s /path/to/ros2_px4/p2b_qr ~/rde_ws/src/p2b_qr
colcon build --packages-select p2b_qr && source install/setup.bash
ros2 launch p2b_qr qr_recognize.launch.py
```
