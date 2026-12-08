# PX4 仿真机型安装指引

适用对象：在已具备 PX4 SITL + Gazebo Harmonic（gz-sim）的 Linux 环境中，安装本课程提供的竞赛场地世界与无人机模型（含下视雷达、下视单目相机）。  
配套压缩包：同目录下的 `new_models.zip`（亦可从 Mac 源目录打包得到）。  
文档日期：2026-12-08（Asia/Shanghai）

---

## 1. 安装后能得到什么

| Make 目标 | 机型 | 能力 |
|-----------|------|------|
| `gz_x500_depth_lidar_down_venue_25` | `x500_depth_lidar_down` | 下视扫描雷达，用于悬停扫图 |
| `gz_x500_lidar_down_cam_down_venue_25` | `x500_lidar_down_cam_down` | 下视扫描雷达 + **下视单目相机**（便于识别地面二维码） |

共用世界：`venue_25`（约 25 m×25 m 任务区、挡板、地面 QR 贴纸）。

推荐起飞位姿（1 号垫中心，机头朝南）：

```bash
PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708"
```

---

## 2. 目标机前提条件

安装脚本**不会**安装整个 PX4，只把自定义模型叠进已有树。目标机需要：

1. 已克隆并可编译的 **PX4-Autopilot**（常见路径 `~/PX4-Autopilot`）
2. 已能运行 Gazebo SITL（例如官方 `make px4_sitl gz_x500` 一类目标可用）
3. 官方树中已有：
   - 模型 `Tools/simulation/gz/models/x500`
   - airframe `ROMFS/px4fmu_common/init.d-posix/airframes/4002_gz_x500_depth`
4. 命令行工具：`bash`、`cmake`、`rsync`  
   - Ubuntu/WSL 若无 rsync：`sudo apt update && sudo apt install -y rsync`
5. 操作系统：Linux 或 **Windows WSL2**（Ubuntu）。不要按 Windows 原生路径安装。

可选（仅“用 RViz 看相机图”时需要）：ROS 2（如 Jazzy）+ `ros_gz_bridge` + `rviz2`。

---

## 3. 压缩包从哪里来

### 方式 A：使用本目录已有 zip

本文件夹中的：

`new_models.zip`

### 方式 B：在 Mac 上重新打包

```bash
cd /Users/deng/Documents/workspaces/px4_ros2
zip -r new_models.zip new_models
```

将 `new_models.zip` 拷到目标机（U 盘、scp、网盘等均可）。

Mac 源目录结构（安装真正依赖的是 `overlay/` + 脚本）：

```text
new_models/
  install_to_px4.sh          # 一键安装脚本
  overlay/                   # 叠进 PX4 的文件（必装）
  INSTALL.md / RUNBOOK_*.md  # 说明文档
  venue_map/                 # 改场地用的源文件（仿真安装可不拷进 PX4）
  ...
```

---

## 4. 安装步骤（目标机）

### 4.1 解压

```bash
# 示例：解压到用户主目录
cd ~
unzip /path/to/new_models.zip
# 得到 ~/new_models/
```

若 zip 在本教学目录且已拷进 WSL，按实际路径调整，例如：

```bash
unzip "/mnt/c/Users/.../仿真系统实现/new_models.zip" -d ~
```

### 4.2 执行安装脚本

```bash
bash ~/new_models/install_to_px4.sh ~/PX4-Autopilot
```

脚本会：

1. 将 `new_models/overlay/` **rsync** 到 PX4 根目录  
2. 注册 airframe `22000`（仅雷达）、`22001`（雷达+下视相机）到  
   `ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt`（已有则跳过）  
3. 执行 `cmake -S . -B build/px4_sitl_default`（**不自动启动仿真**）

### 4.3 确认 make 目标已生成

```bash
cd ~/PX4-Autopilot
cmake --build build/px4_sitl_default --target help 2>/dev/null \
  | grep gz_x500_lidar_down_cam_down_venue_25
```

应能看到该目标名。若为空，检查：

```bash
ls Tools/simulation/gz/models/x500_lidar_down_cam_down/model.sdf
ls Tools/simulation/gz/worlds/venue_25.sdf
ls ROMFS/px4fmu_common/init.d-posix/airframes/22001_gz_x500_lidar_down_cam_down
grep 22001_gz_x500_lidar_down_cam_down \
  ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt
```

缺文件则重新解压并再跑安装脚本；仅有文件但无 CMakeLists 条目时，再跑一次脚本或手工追加一行后重新 cmake。

---

## 5. 安装脚本会拷贝哪些文件

全部来自 `new_models/overlay/`，对应到 PX4 内路径：

| 相对 overlay 的路径 | 作用 |
|---------------------|------|
| `Tools/simulation/gz/models/x500_lidar_down_cam_down/` | 雷达 + 下视单目机型 |
| `Tools/simulation/gz/models/x500_depth_lidar_down/` | 仅雷达扫图机型 |
| `Tools/simulation/gz/models/mono_cam/` | 单目相机模型依赖 |
| `Tools/simulation/gz/models/ground_qr_target_0{1..6}/` | 地面二维码模型 |
| `Tools/simulation/gz/worlds/venue_25.sdf` | 竞赛场地世界 |
| `ROMFS/.../airframes/22000_gz_x500_depth_lidar_down` | 扫图 airframe |
| `ROMFS/.../airframes/22001_gz_x500_lidar_down_cam_down` | 雷达+相机 airframe |

**不会**自动装进 PX4 的：`venue_map/`、`generation/`、说明 Markdown（改场地/教学用）。

目标机必须自备、包内不提供：官方 `x500` 机体、`4002_gz_x500_depth` airframe、整套 PX4/Gazebo 工具链。

---

## 6. 启动仿真

先确保没有残留的 `px4` / `gz sim` 进程。

### 6.1 雷达 + 下视相机（认 QR / 看图像）

```bash
cd ~/PX4-Autopilot
PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  make px4_sitl gz_x500_lidar_down_cam_down_venue_25
```

### 6.2 仅雷达扫图

```bash
cd ~/PX4-Autopilot
PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  make px4_sitl gz_x500_depth_lidar_down_venue_25
```

### 6.3 不依赖 make 目标名时

```bash
cd ~/PX4-Autopilot/build/px4_sitl_default
PX4_SIM_MODEL=gz_x500_lidar_down_cam_down PX4_GZ_WORLD=venue_25 \
  PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  ./bin/px4
```

---

## 7. 检查相机并用 RViz2 显示（可选）

默认的 `ros2_bridge`（若课程栈里有）对「名称含 lidar_down」的机型往往会自动关相机，且相机话题按 Oak-D/`IMX214` 配置；本机型单目话题为 `…/sensor/camera/image`。看图请用手桥。

### 7.1 确认 Gazebo 有图像话题

```bash
gz topic -l | grep 'sensor/camera/image'
```

### 7.2 桥到 ROS 2

推荐用仓库固化脚本（自动找 `sensor/camera/image`，加性、不碰仅雷达栈）：

```bash
bash p2b_qr/scripts/bridge_down_cam.sh
```

或手写：

```bash
source /opt/ros/jazzy/setup.bash   # 按本机 ROS 发行版调整
GZ_IMG=$(gz topic -l | grep 'sensor/camera/image$' | head -1)

ros2 run ros_gz_bridge parameter_bridge \
  "${GZ_IMG}@sensor_msgs/msg/Image[gz.msgs.Image" \
  --ros-args -r "${GZ_IMG}:=/camera/down/image"
```

识码节点（订 `/camera/down/image`，发 `/uc07/confirmed_target`）：

```bash
bash p2b_qr/scripts/start_qr_recognize.sh
```

### 7.3 RViz2

```bash
rviz2
```

- Fixed Frame：可先用 `camera_link`
- Add → **Image** → Topic 选 `/camera/down/image`
- 若无画面：将 Reliability 设为 Best Effort，并用 `ros2 topic hz /camera/down/image` 确认有数据

---

## 8. 名词说明（便于对照文件）

- **模型（SDF）**：Gazebo 里飞机长什么样、挂哪些传感器。例如  
  `Tools/simulation/gz/models/x500_lidar_down_cam_down/model.sdf`
- **世界（world）**：场地。例如 `Tools/simulation/gz/worlds/venue_25.sdf`
- **airframe**：PX4 启动脚本，指定 `PX4_SIM_MODEL` 与默认飞控参数。例如  
  `22001_gz_x500_lidar_down_cam_down`  
  Make 目标由「已注册 airframe × worlds 目录下的 sdf」在 cmake 时生成。

---

## 9. 常见问题

| 现象 | 处理 |
|------|------|
| `ninja: unknown target 'gz_…_venue_25'` | 未装 overlay 或未 cmake；重跑 `install_to_px4.sh` |
| `help \| grep` 为空 | 确认 `22001` 已写入 airframes `CMakeLists.txt`，再 cmake |
| `rsync: command not found` | `sudo apt install rsync` |
| WSL 里 Gazebo 很慢/无显示 | 检查 WSLg / 显卡与 `DISPLAY`；可先 headless 验证话题 |
| 只有 zip、没有 `overlay` | 解压后目录应含 `install_to_px4.sh` 与 `overlay/`；不要只拷单个 sdf |

---

## 10. 推荐验收清单

- [ ] `install_to_px4.sh` 执行成功，无报错退出  
- [ ] `grep` 能看到 `gz_x500_lidar_down_cam_down_venue_25`  
- [ ] `make px4_sitl gz_x500_lidar_down_cam_down_venue_25` 能进入仿真  
- [ ] `gz model --list` / 世界中可见飞机与场地  
- [ ]（可选）`gz topic` 有 `camera/image`，RViz Image 能显示下视画面  

更细的生成过程与运行手册见解压后的：

- `new_models/INSTALL.md`
- `new_models/GENERATION_x500_lidar_down_cam_down.md`
- `new_models/RUNBOOK_x500_lidar_down_cam_down.md`
