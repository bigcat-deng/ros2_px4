# p2b_qr — 下视单目地面 QR 识码（P2b 最小片）

机型：`x500_lidar_down_cam_down`  
码文：`target_01` … `target_06`  
订图：`/camera/down/image`  
已确认目标：`/uc07/confirmed_target`（`std_msgs/String` JSON）

## 组件

| 路径 | 作用 |
|------|------|
| `scripts/bridge_down_cam.sh` | 固化手桥：GZ `sensor/camera/image` → `/camera/down/image`（加性，不改仅雷达栈） |
| `scripts/start_qr_recognize.sh` | 起识码节点 |
| `scripts/smoke_static_qr.sh` | 离线解 PNG 冒烟（无需 ROS/GZ） |
| `p2b_qr/node.py` | UC-07 最小节点 |
| `patches/ros2_bridge_cam_down.md` | 可选：如何改 guest `ros2_bridge` 而不破坏 lidar-only |

## 快速冒烟（本机，无仿真）

```bash
bash p2b_qr/scripts/smoke_static_qr.sh
# 期望：smoke_static_qr: 6/6
```

## Guest 联调（仿真）

1. 起带相机机型（见 `new_models/RUNBOOK_x500_lidar_down_cam_down.md`）。
2. 另开终端桥图像：

```bash
bash /path/to/ros2_px4/p2b_qr/scripts/bridge_down_cam.sh
ros2 topic hz /camera/down/image
```

3. 起识码：

```bash
bash /path/to/ros2_px4/p2b_qr/scripts/start_qr_recognize.sh
ros2 topic echo /uc07/confirmed_target
```

4. 悬停在 `ground_qr_target_*` 上方，应陆续出现 `target_0N`。

## 已确认目标 JSON 字段

对齐 UC-07 工作默认值（实现选择，未升格规约）：

| 字段 | 说明 |
|------|------|
| `target_id` | `target_0N` |
| `confidence` | 有效明文命中 ≈ 0.95（OpenCV 无原生分数） |
| `stamp` | 图像 header stamp |
| `frame_id` | 默认 `map` |
| `seq` | 本节点确认序号 |
| `wp_id` | 参数，默认 `-1`（自由搜索未绑航点） |
| `delivery_flag` | 参数默认 `false`（抽签未注入） |
| `x` / `y` | **场地先验**（`known_targets.yaml`），`xy_source=venue_map_prior` |
| `xy_note` | 标明非视觉测姿 |

**限制：** 本片不做像素→map 视觉测姿（需 `camera_info` + 高度/TF）；先验仅在明文解出后回填。

## colcon（可选）

```bash
cd ~/rde_ws   # 或任意 ws
ln -s /path/to/ros2_px4/p2b_qr src/p2b_qr
colcon build --packages-select p2b_qr
source install/setup.bash
ros2 launch p2b_qr qr_recognize.launch.py
```
