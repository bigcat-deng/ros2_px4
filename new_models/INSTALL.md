# 在其他机器的 PX4 上实现 `gz_x500_depth_lidar_down_venue_25`

包来源：UTM guest `deng@192.168.3.13` 已有实现的离线拷贝。  
本目录：`/Users/deng/Documents/workspaces/px4_ros2/new_models/`  
Asia/Shanghai · 2026-12-07

## 相关机型（本包现含两套）

| Make 目标 | 机型 | 说明 |
|-----------|------|------|
| `gz_x500_depth_lidar_down_venue_25` | `x500_depth_lidar_down` | 仅下视扫描雷达（扫图） |
| `gz_x500_lidar_down_cam_down_venue_25` | `x500_lidar_down_cam_down` | 雷达 + **下视单目**（认地面 QR） |

新机型生成过程见：`GENERATION_x500_lidar_down_cam_down.md`。

---

## 你要得到什么

在目标机上能跑：

```bash
cd ~/PX4-Autopilot   # 或你的 PX4 根目录
PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  make px4_sitl gz_x500_depth_lidar_down_venue_25
```

即：**下视扫描雷达机型** `x500_depth_lidar_down` + **竞赛场地世界** `venue_25`。

前提：目标机已有可编译的 PX4（Gazebo Harmonic / gz-sim SITL），且官方模型里已有 `x500`、`4002_gz_x500_depth`（几乎都有）。

---

## 目录说明

```text
new_models/
  overlay/          # 直接叠进 PX4 树的相对路径文件（必装）
  patches/          # CMakeLists 追加片段（install 脚本会自动处理）
  venue_map/        # 世界源文件与 QR 生成脚本（可选；改场地时用）
  history/          # 迭代备份，仅供对照，不必安装
  install_to_px4.sh # 一键安装到指定 PX4 根目录
  INSTALL.md        # 本文
```

`overlay/` 对应 PX4 内路径：

| 本包路径 | 装到目标机 |
|----------|------------|
| `overlay/Tools/simulation/gz/models/x500_depth_lidar_down/` | `$PX4/Tools/simulation/gz/models/x500_depth_lidar_down/` |
| `overlay/Tools/simulation/gz/models/ground_qr_target_0{1..6}/` | 同相对路径 |
| `overlay/Tools/simulation/gz/worlds/venue_25.sdf` | `$PX4/Tools/simulation/gz/worlds/venue_25.sdf` |
| `overlay/ROMFS/.../airframes/22000_gz_x500_depth_lidar_down` | 同相对路径 |

另需在 `$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt` 的 `px4_add_romfs_files(...)` 列表中加入一行：`22000_gz_x500_depth_lidar_down`（脚本自动追加）。

---

## 推荐步骤（一键）

在**目标机**上，把整个 `new_models` 拷过去后：

```bash
# PX4_DIR 换成目标机真实路径
export PX4_DIR="$HOME/PX4-Autopilot"
bash /path/to/new_models/install_to_px4.sh "$PX4_DIR"
```

脚本会：

1. 拷贝机型、世界、6 个地面 QR 模型、airframe
2. 若 CMakeLists 还没有 `22000_gz_x500_depth_lidar_down`，则追加
3. 执行 `cmake -S . -B build/px4_sitl_default` 注册 make 目标
4. 打印启动命令（**不会自动开仿真**）

然后手动：

```bash
cd "$PX4_DIR"
PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  make px4_sitl gz_x500_depth_lidar_down_venue_25
```

---

## 手动步骤（不用脚本时）

### 1. 拷贝 overlay

```bash
PX4_DIR=~/PX4-Autopilot
PKG=/path/to/new_models
rsync -a "$PKG/overlay/" "$PX4_DIR/"
chmod +x "$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/22000_gz_x500_depth_lidar_down"
```

### 2. 注册 airframe

编辑 `$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt`，在列表末尾、`)` 前加入（见 `patches/airframes_CMakeLists_snippet.txt`）：

```cmake
	# [22000, 22999] Reserve for custom models
	22000_gz_x500_depth_lidar_down
```

### 3. 重新 cmake

```bash
cd "$PX4_DIR"
cmake -S . -B build/px4_sitl_default
# 确认目标存在：
cmake --build build/px4_sitl_default --target help 2>/dev/null | grep gz_x500_depth_lidar_down_venue_25
```

### 4. 启动

```bash
PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  make px4_sitl gz_x500_depth_lidar_down_venue_25
```

不依赖 make 目标时：

```bash
cd "$PX4_DIR/build/px4_sitl_default"
PX4_SIM_MODEL=gz_x500_depth_lidar_down PX4_GZ_WORLD=venue_25 \
  PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  ./bin/px4
```

起飞位：1 号垫中心，机头朝南（ENU yaw = −π/2）。

---

## 实现原理（对照 UTM 上已做的事）

1. **机型 SDF** `x500_depth_lidar_down`：`include` 官方 `x500`，机腹下挂 `gpu_lidar`（水平 360°×72，垂直 −90°～0×16，话题 `lidar_down`）。当前版本已去掉 Oak-D，专做下视扫图。
2. **Airframe** `22000_…`：设 `PX4_SIM_MODEL=x500_depth_lidar_down`，继承 `4002_gz_x500_depth`，再把 `EKF2_MAG_TYPE` 改回 `0`（扫图时常无视觉航向，不能关磁罗盘）。
3. **世界** `venue_25.sdf`：25 m×25 m 黄框 + 挡板 + 地面 QR；PX4 用 glob 扫 `worlds/*.sdf`，**不必改世界相关 CMake**。
4. **Make 目标名** = `gz_` + 机型名 + `_` + 世界名 → `gz_x500_depth_lidar_down_venue_25`。

---

## 可选：保留 venue_map 源

若还要改挡板/QR，把 `venue_map/` 放到目标机 `~/venue_map/`，改完后把新的 `venue_25.sdf` 和 `gz_models/` 再同步进 `$PX4/Tools/simulation/gz/`。  
仅跑仿真时，**只装 `overlay/` 即可**，不必装 `venue_map/`。

---

## 验收清单

- [ ] `gz model --list`（世界起来后）能看到 `x500` / `depth_lidar` 一类机名
- [ ] Gazebo 有话题 `lidar_down`（或桥接后的 ROS 点云）
- [ ] 世界名 `venue_25`，能看到挡板与 `ground_qr_target_*`
- [ ] 飞机出现在约 `(-0.17, 15.95, 0.2)`，机头朝南

---

## 注意

- **不要**用本包里的完整 UTM `CMakeLists.txt` 覆盖目标机 airframes 列表（版本可能不同）；只用追加一行。
- 官方已有 `x500_lidar_down`（单点测距）≠ 本机型（扫描雷达），勿混用。
- 本包不含 `uc08/uc10/uc11`、ROS bridge、UGV；那些是业务栈，与机型/世界安装无关。
