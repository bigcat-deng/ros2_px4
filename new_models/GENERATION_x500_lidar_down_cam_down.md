# 生成过程：`x500_lidar_down_cam_down`（雷达 + 下视单目 QR）

Asia/Shanghai · 2026-12-07  
产物目录：`/Users/deng/Documents/workspaces/px4_ros2/new_models/`

## 目标

在已有 **`x500_depth_lidar_down` + `venue_25`** 能力上，再做一个**并存**的新机型：

| 能力 | 来源 |
|------|------|
| 下视扫描雷达 `lidar_down` | 沿用 UTM 定稿的 `x500_depth_lidar_down` |
| 下视单目相机（认地面 QR） | 沿用官方 `x500_mono_cam_down` 对 `mono_cam` 的挂法 |
| 世界 | 仍用已有 `venue_25`（含 `ground_qr_target_*`） |

Make 目标名：

```text
gz_x500_lidar_down_cam_down_venue_25
```

不改动原机型 `x500_depth_lidar_down` / `22000_…`。

---

## 步骤 0 — 参考材料（已拷入本包）

从 UTM `deng@192.168.3.13` 与本机既有包取得：

1. **雷达母版**（本包已有）  
   `overlay/Tools/simulation/gz/models/x500_depth_lidar_down/model.sdf`
2. **官方下视单目**（快照）  
   `generation/refs/x500_mono_cam_down/`  
   相机 include：`model://mono_cam`，pose `0 0 0.10 0 1.5707 0`（pitch≈90° 朝下）
3. **传感器模型依赖**  
   `overlay/Tools/simulation/gz/models/mono_cam/`（自 UTM/官方树拉来，方便移植）
4. **世界与 QR**（上一包已装）  
   `overlay/.../worlds/venue_25.sdf` + `ground_qr_target_0{1..6}`

---

## 步骤 1 — 新建 Gazebo 模型目录

路径：

```text
overlay/Tools/simulation/gz/models/x500_lidar_down_cam_down/
  model.config
  model.sdf
```

`model.sdf` 结构：

```text
x500_lidar_down_cam_down
├── include x500
├── include mono_cam (下视挂载 + CameraJoint → camera_link)
└── lidar_down_link + gpu_lidar + lidar_down_joint   # 与扫图机型相同
```

要点：

- 相机挂载**原样复制**官方 `x500_mono_cam_down`，保证光学轴朝地，便于拍 `ground_qr_target_*`。
- 雷达几何**原样复制**当前 `x500_depth_lidar_down`（机腹 z=−0.05，H360×72，V −90°…0×16，topic `lidar_down`）。
- 相机在机身上方/中心附近（z≈0.10），雷达在机腹下，二者不抢同一 link。

---

## 步骤 2 — 新建 PX4 airframe

文件：

```text
overlay/ROMFS/px4fmu_common/init.d-posix/airframes/22001_gz_x500_lidar_down_cam_down
```

内容逻辑（与 `22000` 同策略）：

```sh
PX4_SIM_MODEL=${PX4_SIM_MODEL:=x500_lidar_down_cam_down}
. ${R}etc/init.d-posix/airframes/4002_gz_x500_depth
param set-default EKF2_MAG_TYPE 0
```

编号 `22001`：落在自定义段 `[22000, 22999]`，紧挨扫图机型 `22000`。

---

## 步骤 3 — CMakeLists 注册

在目标机 `airframes/CMakeLists.txt` 的 `px4_add_romfs_files` 列表中追加：

```cmake
	22000_gz_x500_depth_lidar_down
	22001_gz_x500_lidar_down_cam_down
```

本包 `install_to_px4.sh` 会自动检测并追加**两个**编号（缺哪个补哪个）。  
片段说明见 `patches/airframes_CMakeLists_snippet.txt`。

---

## 步骤 4 — cmake 与启动

```bash
bash new_models/install_to_px4.sh /path/to/PX4-Autopilot

cd /path/to/PX4-Autopilot
PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  make px4_sitl gz_x500_lidar_down_cam_down_venue_25
```

或：

```bash
cd build/px4_sitl_default
PX4_SIM_MODEL=gz_x500_lidar_down_cam_down PX4_GZ_WORLD=venue_25 \
  PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  ./bin/px4
```

起飞位仍建议 1 号垫、机头朝南（与 `venue_25` 一致）。

---

## 步骤 5 — 移植时要带走的文件

最少集合（已在 `overlay/`）：

| 相对 PX4 根 | 说明 |
|-------------|------|
| `Tools/simulation/gz/models/x500_lidar_down_cam_down/` | 新机型 |
| `Tools/simulation/gz/models/mono_cam/` | 依赖（官方树通常已有；本包仍带上） |
| `Tools/simulation/gz/models/x500_depth_lidar_down/` | 并存扫图机型（可选） |
| `Tools/simulation/gz/models/ground_qr_target_0{1..6}/` | 地面 QR |
| `Tools/simulation/gz/worlds/venue_25.sdf` | 世界 |
| `ROMFS/.../airframes/22001_gz_x500_lidar_down_cam_down` | 新 airframe |
| `ROMFS/.../airframes/22000_…` | 扫图 airframe（可选并存） |

外加：CMakeLists 追加两行 + 一次 cmake。

---

## 验收（仿真起来后）

- [ ] `gz model --list` 能看到新机型名 / x500
- [ ] 存在雷达话题 `lidar_down`
- [ ] 存在下视相机图像话题（Gazebo `camera` / 经 ros_gz 桥接后的 image）
- [ ] 飞到某个 `ground_qr_target_*` 上空时，图像里能看到二维码图案（识别算法另接）

---

## 刻意没做的事

- 未改 UTM 上正在用的 `x500_depth_lidar_down`
- 未接 OpenCV/ZBar 等 QR 解码节点（本任务只到**仿真传感器模型**）
- 未改 `start_all.sh`（仍默认旧扫图机型；要用新机需改 make 目标名）
