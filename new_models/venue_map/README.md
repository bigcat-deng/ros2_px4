# venue_25 竞赛场地仿真世界

Gazebo Harmonic / PX4 SITL 新世界，按场地俯视示意图数字化。
**不会自动启动仿真。** 请自行执行下方命令。

## 世界文件

- 虚拟机：`/home/deng/PX4-Autopilot/Tools/simulation/gz/worlds/venue_25.sdf`
- 副本：`/home/deng/venue_map/`、Mac `/Users/deng/venue_map/`

未改动现有世界 `nav_course_2d`、官方 `x500_depth` 模型或 `~/.ssh/config`。
PX4 用 glob 扫描 `worlds/*.sdf`，因此不必改 CMakeLists 或现有 airframe；
第一次使用前若没有 `gz_x500_depth_lidar_down_venue_25` 目标，重新 cmake 一次即可。

## 启动（在虚拟机上，用户手动执行）

```bash
# 方式 A：与现有 nav_course_2d 相同的 make 工作流
cd ~/PX4-Autopilot
# 若目标尚不存在：
cmake -S . -B build/px4_sitl_default
PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  make px4_sitl gz_x500_depth_lidar_down_venue_25
```

```bash
# 方式 B：不依赖新 make 目标
cd ~/PX4-Autopilot/build/px4_sitl_default
PX4_SIM_MODEL=gz_x500_depth_lidar_down PX4_GZ_WORLD=venue_25 \
  PX4_GZ_MODEL_POSE="-0.1668,15.9527,0.20,0,0,-1.5708" \
  ./bin/px4
```

或运行 `~/venue_map/start_venue_25.sh`（同样会启动仿真，请手动执行）。

起飞点为 **1 号位中心** `(-0.167, 15.953, 0.20)` m，ENU yaw = `-π/2`（机头朝南，进入任务区）。
`nav_course_2d` 的注释写「PX4 SITL 不支持自定义 spawn」已过时；当前 `px4-rc.gzsim` 支持 `PX4_GZ_MODEL_POSE`。

## 坐标与尺寸

- 黄框任务区锁定 **25 m × 25 m**，中心为原点，+X 东、+Y 北，示意图朝上 = +Y。
- 图上「10 米」标注量的是红框到黄框的左侧间距，按黄框=25 m 实量为 **8.20 m**（差 1.80 m）。若改用该标尺=10 m，黄框会变成约 30.5 m，此处按用户要求锁定 25 m。
- 图上出发号位外框约 **3.37 m**（不是字面 4 m），与任务区净距约 1.8–3.2 m（不是字面 ≥5 m）。标识按图纸位置和比例绘制，以便俯视与原图一致。
- 红色安全区按图纸不是正方形，约 **41.3 m × 37.2 m**。
- 候赛区、操纵区按同一比例放在红框左侧，为地面标识。

## 挡板

28 块，黄框内黑线拟合为细长旋转盒，有视觉和碰撞。高度 1.0–3.0 m、厚度 0.10–0.20 m，各块不同，见 `baffle_table.csv`。

黄框内 6 个带方框的圆圈按地面标志处理（仅视觉，无碰撞），不是挡板。图上「10 米」尺寸线、标题和说明文字未做进场地。

## 业务配置文件（2026-12-08 补，供第一课脚手架读取）

| 文件 | 作用 | 对应规约 |
|------|------|----------|
| `field.yaml` | 预定义 map 坐标系（ENU，原点在黄框中心）、场地边界、4 号位、起飞位姿、28 块挡板、6 个 QR 坐标、弓形航线参数（5 m / 每边 5 点 / 单边 25 m） | UC-07 §4 方案 A；解开「地图依赖识别、识别依赖地图」循环 |
| `mission.yaml` | 本轮抽签示例：`valid_targets`(3) / `delivery_target`(1) / `distractors`(3) | UC-07 §1.3 前置 3；真实抽签随 START 注入，注入路径 O-Q4 待拍板 |
| `scripts/stop_all.sh` | 清理遗留 PX4/Gazebo 进程，默认 dry-run，`--force` 才终止 | RUNBOOK §2 |

> 两份 yaml 由 `baffle_table.json` 生成，坐标数值与世界一致；均为**只读**脚手架输入，待确认项在文件末尾 `open_items` 中标为 `null`，不得猜值。抽签值是教学示例，不是组委会结论。
