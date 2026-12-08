# 修补 guest `ros2_bridge.launch.py`（可选）

本仓已提供**加性**手桥 `p2b_qr/scripts/bridge_down_cam.sh`，**不必改**  
`rtabmap_drone_example` 的默认 `ros2_bridge` 也能跑 P2b 识码。  
若要把下视单目并进 `start_all`，按下面改 guest 上的 launch，且**不得关掉**仅雷达机型路径。

## 问题

1. `enable_camera:=auto`：模型名含 `lidar_down` → **关相机**。  
   `x500_lidar_down_cam_down` 仍命中。
2. 相机 YAML 按 Oak-D：`…/sensor/IMX214/image`；本机型是 `…/sensor/camera/image`。

## 推荐逻辑（伪代码）

```text
model = gz_model  # e.g. x500_lidar_down_cam_down_0
if enable_camera == "auto":
  if "cam_down" in model or "mono_cam" in model:
      enable_camera = true   # 例外：雷达+下视单目
      camera_sensor = "camera"   # 非 IMX214
  elif "lidar_down" in model:
      enable_camera = false  # 仅雷达扫图机型保持关闭
  else:
      enable_camera = true
```

桥 YAML 相机行示例：

```yaml
- ros_topic_name: "/camera/down/image"
  gz_topic_name: "/world/<world>/model/<model>/link/camera_link/sensor/camera/image"
  ros_type_name: "sensor_msgs/msg/Image"
  gz_type_name: "gz.msgs.Image"
  direction: GZ_TO_ROS
```

## 安全约束

| 机型 | 期望 |
|------|------|
| `x500_depth_lidar_down` | 仍 `camera off (auto)`；点云桥不变 |
| `x500_lidar_down_cam_down` | 额外出 `/camera/down/image`（或继续用手桥） |

未改 guest 文件前：`start_all` 后另开终端跑 `bridge_down_cam.sh`。
