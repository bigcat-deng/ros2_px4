"""Launch additive Gazebo→ROS bridge for downward mono_cam.

Does not modify ros2_bridge lidar-only path. Discover GZ topic at runtime via
bridge_down_cam.sh, or pass gz_image_topic explicitly.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import subprocess


def _resolve_and_bridge(context, *args, **kwargs):
    gz_topic = LaunchConfiguration("gz_image_topic").perform(context).strip()
    ros_topic = LaunchConfiguration("ros_image_topic").perform(context).strip()
    if not gz_topic:
        try:
            listed = subprocess.check_output(["gz", "topic", "-l"], text=True)
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(f"gz topic -l failed: {exc}") from exc
        for line in listed.splitlines():
            line = line.strip()
            if line.endswith("sensor/camera/image"):
                if "x500_lidar_down_cam_down" in line or not gz_topic:
                    gz_topic = line
                if "x500_lidar_down_cam_down" in line:
                    break
        if not gz_topic:
            raise RuntimeError(
                "No Gazebo …/sensor/camera/image topic. "
                "Start x500_lidar_down_cam_down first (lidar-only has no mono_cam)."
            )
    mapping = f"{gz_topic}@sensor_msgs/msg/Image[gz.msgs.Image"
    return [
        ExecuteProcess(
            cmd=[
                "ros2",
                "run",
                "ros_gz_bridge",
                "parameter_bridge",
                mapping,
                "--ros-args",
                "-r",
                f"{gz_topic}:={ros_topic}",
            ],
            output="screen",
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gz_image_topic",
                default_value="",
                description="Full Gazebo image topic; empty = auto-discover",
            ),
            DeclareLaunchArgument(
                "ros_image_topic",
                default_value="/camera/down/image",
            ),
            OpaqueFunction(function=_resolve_and_bridge),
        ]
    )
