# 完整方案：`gz_x500_lidar_down_cam_down_venue_25` + RViz2 看下视相机

Asia/Shanghai · 2026-12-07  
适用：UTM guest / 其他已装 PX4 SITL + Gazebo Harmonic 的机器  
安装包：`~/new_models`（本机源：`/Users/deng/Documents/workspaces/px4_ros2/new_models/`）

---

## 0. 方案是什么

| 项 | 内容 |
|----|------|
| 机型 | `x500_lidar_down_cam_down` |
| 传感器 | 下视扫描雷达 `lidar_down` + 下视单目 `mono_cam`（认地面 QR） |
| 世界 | `venue_25`（25 m 场地 + 挡板 + `ground_qr_target_*`） |
| Make 目标 | `gz_x500_lidar_down_cam_down_venue_25` |
| Airframe | `22001_gz_x500_lidar_down_cam_down` |
| 起飞位 | `PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708"`（1 号垫，机头朝南） |

与扫图机型 `x500_depth_lidar_down`（`22000`）**并存**，互不覆盖。

---

## 1. 安装（目标机只需做一次）

### 1.1 准备安装包

把本机目录整包拷到目标机，例如：

```bash
# 在 Mac 上（示例：UTM 192.168.3.13）
rsync -az /Users/deng/Documents/workspaces/px4_ros2/new_models/ \
  deng@192.168.3.13:~/new_models/
```

### 1.2 装进 PX4 并注册 make 目标

在目标机：

```bash
bash ~/new_models/install_to_px4.sh ~/PX4-Autopilot
```

会拷贝：机型、`mono_cam`、`venue_25.sdf`、地面 QR、airframe `22000`/`22001`，向 airframes `CMakeLists.txt` 追加注册，并 `cmake` 一次（**不启动仿真**）。

### 1.3 确认目标存在

```bash
cd ~/PX4-Autopilot
cmake --build build/px4_sitl_default --target help 2>/dev/null \
  | grep gz_x500_lidar_down_cam_down_venue_25
```

应打印出该行。若为空，检查：

```bash
ls Tools/simulation/gz/models/x500_lidar_down_cam_down/model.sdf
ls Tools/simulation/gz/worlds/venue_25.sdf
ls ROMFS/px4fmu_common/init.d-posix/airframes/22001_gz_x500_lidar_down_cam_down
grep 22001_gz_x500_lidar_down_cam_down \
  ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt
cmake -S . -B build/px4_sitl_default
```

仅 `cmake`、没有拷文件 / 没有 `22001` 行 → **不会**出现 make 目标。

---

## 2. 启动仿真

先停掉旧的 PX4/Gazebo（如有）：

```bash
bash ~/new_models/venue_map/scripts/stop_all.sh          # dry-run：只列出将终止的进程
bash ~/new_models/venue_map/scripts/stop_all.sh --force  # 确认后真正终止（先 TERM 后 KILL）
# 或手动结束 px4 / gz sim
```

> `stop_all.sh` 随本安装包提供（路径 `venue_map/scripts/stop_all.sh`），默认 dry-run，
> 匹配范围仅限本项目的 `bin/px4` 与带 `venue_25` 的 gz 进程，避免误伤其它仿真。

启动：

```bash
cd ~/PX4-Autopilot
PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  make px4_sitl gz_x500_lidar_down_cam_down_venue_25
```

备用（不依赖 make 目标名）：

```bash
cd ~/PX4-Autopilot/build/px4_sitl_default
PX4_SIM_MODEL=gz_x500_lidar_down_cam_down PX4_GZ_WORLD=venue_25 \
  PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  ./bin/px4
```

验收世界：

```bash
gz service -l | grep venue_25
gz model --list | grep -i lidar
```

---

## 3. 确认相机在 Gazebo 里出图

另开终端：

```bash
gz topic -l | grep -i camera
```

典型话题（实例名以实际为准，常带 `_0`）：

```text
/world/venue_25/model/x500_lidar_down_cam_down_0/link/camera_link/sensor/camera/image
```

听一帧：

```bash
IMG=$(gz topic -l | grep 'sensor/camera/image$' | head -1)
echo "topic=$IMG"
gz topic -e -t "$IMG" -n 1
```

有输出 ⇒ Gazebo 侧相机正常。

雷达可同步查：

```bash
gz topic -l | grep lidar_down
```

---

## 4. 桥到 ROS 2，用 RViz2 显示

### 4.1 重要说明（现有 `ros2_bridge` 不够用）

`rtabmap_drone_example` 的 `ros2_bridge.launch.py`：

- `enable_camera:=auto` 时，模型名含 `lidar_down` 会**关掉相机**
- 相机桥配置按 Oak-D：`…/sensor/IMX214/image`
- 本机型是单目：`…/sensor/camera/image`

因此认 QR / 看下视画面时，**用手桥**（下面），不要指望默认 `start_all.sh` 里的 bridge 直接出图。

### 4.2 启动图像桥

```bash
set +u
source /opt/ros/jazzy/setup.bash
# 若有：source ~/rde_ws/install/setup.bash
set +u

# 自动取第一个 camera/image 话题（也可手写）
GZ_IMG=$(gz topic -l | grep 'sensor/camera/image$' | head -1)
echo "bridging: $GZ_IMG -> /camera/down/image"

ros2 run ros_gz_bridge parameter_bridge \
  "${GZ_IMG}@sensor_msgs/msg/Image[gz.msgs.Image" \
  --ros-args -r "${GZ_IMG}:=/camera/down/image"
```

另开终端确认 ROS 话题：

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list | grep camera
ros2 topic hz /camera/down/image
# 或看一帧元数据：
ros2 topic echo /camera/down/image --once --field header
```

### 4.3 RViz2 显示

```bash
source /opt/ros/jazzy/setup.bash
rviz2
```

操作：

1. **Fixed Frame**：先试 `camera_link`；若已有机体 TF，可用 `base_link` / `odom`
2. 左下 **Add** → **By display type** → **Image**
3. 展开 Image，**Image Topic** 选 `/camera/down/image`
4. 若提示 QoS，SensorData 兼容；必要时把 Reliability 设为 Best Effort

画面里应看到场地地面；飞到 / 悬停在 `ground_qr_target_*` 上方时，应能看见地面二维码图案。

### 4.4（可选）同时桥 camera_info

```bash
GZ_INFO=$(gz topic -l | grep 'sensor/camera/camera_info$' | head -1)
ros2 run ros_gz_bridge parameter_bridge \
  "${GZ_INFO}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
  --ros-args -r "${GZ_INFO}:=/camera/down/camera_info"
```

RViz 里可再加 **Camera** 显示（需 TF）；纯看图用 **Image** 即可。

### 4.5（可选）静态 TF，方便用 `base_link` 当 Fixed Frame

与官方下视单目挂法一致时，可临时：

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0.10 --roll 0 --pitch 1.5707 --yaw 0 \
  --frame-id base_link --child-frame-id camera_link
```

（姿态以模型 SDF 为准；仅便于 RViz，不替代飞控 TF。）

---

## 5. 推荐终端布局

| 终端 | 命令 |
|------|------|
| 1 | `make px4_sitl gz_x500_lidar_down_cam_down_venue_25`（带 POSE） |
| 2 | `ros_gz_bridge` → `/camera/down/image` |
| 3 | `rviz2`（Image 订 `/camera/down/image`） |
| 4 | 调试：`gz topic -l` / `ros2 topic hz` |

---

## 6. 故障速查

| 现象 | 处理 |
|------|------|
| `ninja: unknown target 'gz_…_venue_25'` | 未装文件或未 cmake；重跑 `install_to_px4.sh`，确认 `22001` 在 CMakeLists |
| `help \| grep` 为空但文件已有 | 再 `cmake -S . -B build/px4_sitl_default`；或用 `find build -name '*lidar_down_cam_down_venue_25*'` |
| `gz topic` 无 camera | 是否启动了**带相机**的机型（不是旧的仅雷达 `x500_depth_lidar_down`） |
| ROS 无 `/camera/down/image` | bridge 未起，或 GZ 话题名与 remap 不一致 |
| RViz 黑屏 / 无图 | Topic 选错；QoS 改 Best Effort；先 `ros2 topic hz` 确认有流量 |
| 默认 `ros2_bridge` 无相机 | 预期行为；用本文手桥，或日后改 bridge 支持 `sensor/camera` |

---

## 7. 相关文件索引

```text
new_models/
  INSTALL.md                                    # 安装总览（含两机型）
  GENERATION_x500_lidar_down_cam_down.md        # 机型是怎么生成的
  RUNBOOK_x500_lidar_down_cam_down.md           # 本文：跑通 + RViz
  install_to_px4.sh
  overlay/Tools/simulation/gz/models/x500_lidar_down_cam_down/
  overlay/Tools/simulation/gz/models/mono_cam/
  overlay/Tools/simulation/gz/worlds/venue_25.sdf
  overlay/ROMFS/.../airframes/22001_gz_x500_lidar_down_cam_down
  venue_map/field.yaml                          # 预定义 map 系 / 场地几何 / 挡板 / QR 坐标
  venue_map/mission.yaml                        # 本轮抽签（valid_targets / delivery_target）
  venue_map/scripts/stop_all.sh                 # 清理遗留仿真进程（默认 dry-run）
```

### 7.1 业务配置（供第一课脚手架读取）

- `venue_map/field.yaml`：预定义场地坐标系（UC-07 方案 A）。含 `reference_frame`（map/ENU/原点在黄框中心）、`field` 边界、4 个出发号位、`spawn`、28 块挡板、6 个 QR 坐标、弓形航线参数（5 m / 每边 5 点 / 单边 25 m）。这是 UC-07「B 直接投影得 map 坐标」的基准源，C 建图只填占据格、不重定义原点。
- `venue_map/mission.yaml`：本轮抽签（教学示例值）。`draw.valid_targets`（3 个有效）、`draw.delivery_target`（1 个配送）、`draw.distractors`（干扰）。供 `judge_qr()` 做有效性校验；真实抽签随 START 注入，注入路径 O-Q4 待拍板——**教学示例不是结论**。
- 两者均为 `field.yaml / mission.yaml 只读不改` 的脚手架输入，学生只填 TODO 函数体；待确认项在文件末尾 `open_items` 中标为 `null`，不得猜值。

### 7.2 P2b 识码（另接）

图像桥与 UC-07 最小识码已落在仓库 `p2b_qr/`（加性手桥，不改仅雷达 `ros2_bridge` 默认路径）：

```bash
# 终端 A：固化手桥 → /camera/down/image
bash ../p2b_qr/scripts/bridge_down_cam.sh

# 终端 B：识码节点 → /uc07/confirmed_target
bash ../p2b_qr/scripts/start_qr_recognize.sh

# 离线静态图冒烟（无需仿真）
bash ../p2b_qr/scripts/smoke_static_qr.sh
```

详见 `p2b_qr/README.md` 与 Project 文档 `docs/p2b-qr-recognition.md`。  
抽签注入、mission 有效目标过滤仍属后续接线；本片只发**已确认** `target_0N`。
