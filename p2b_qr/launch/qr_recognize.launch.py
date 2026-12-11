"""Launch ground QR recognizer (expects /camera/down/image)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("p2b_qr")
    default_known = os.path.join(share, "config", "known_targets.yaml")
    return LaunchDescription(
        [
            DeclareLaunchArgument("image_topic", default_value="/camera/down/image"),
            DeclareLaunchArgument(
                "detection_topic", default_value="/uc07/detection"
            ),
            DeclareLaunchArgument(
                "confirmed_topic", default_value="/uc07/confirmed_target"
            ),
            DeclareLaunchArgument("state_topic", default_value="/uc07/state"),
            DeclareLaunchArgument("known_targets_file", default_value=default_known),
            DeclareLaunchArgument("detect_frames", default_value="2"),
            DeclareLaunchArgument("confirm_frames", default_value="2"),
            DeclareLaunchArgument("wp_id", default_value="-1"),
            Node(
                package="p2b_qr",
                executable="ground_qr_recognize",
                name="ground_qr_recognize",
                output="screen",
                parameters=[
                    {
                        "image_topic": LaunchConfiguration("image_topic"),
                        "detection_topic": LaunchConfiguration("detection_topic"),
                        "confirmed_topic": LaunchConfiguration("confirmed_topic"),
                        "state_topic": LaunchConfiguration("state_topic"),
                        "known_targets_file": LaunchConfiguration(
                            "known_targets_file"
                        ),
                        "detect_frames": ParameterValue(
                            LaunchConfiguration("detect_frames"), value_type=int
                        ),
                        "confirm_frames": ParameterValue(
                            LaunchConfiguration("confirm_frames"), value_type=int
                        ),
                        "wp_id": ParameterValue(
                            LaunchConfiguration("wp_id"), value_type=int
                        ),
                    }
                ],
            ),
        ]
    )
