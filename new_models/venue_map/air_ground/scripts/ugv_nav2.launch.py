#!/usr/bin/env python3
"""Minimal Nav2 bringup for venue_ugv.

Uses /uc08/map (not bare /map), /ugv/odom, ugv/base_link, and remaps
controller + behavior_server + velocity_smoother onto /ugv/cmd_vel.
Does not start map_server, AMCL, or aircraft nav.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description() -> LaunchDescription:
    default_params = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "config",
        "ugv_nav2_params.yaml",
    )

    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")

    lifecycle_nodes = [
        "controller_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "velocity_smoother",
    ]

    remappings = [
        ("/tf", "tf"),
        ("/tf_static", "tf_static"),
    ]

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key="",
            param_rewrites={"use_sim_time": use_sim_time, "autostart": autostart},
            convert_types=True,
        ),
        allow_substs=True,
    )

    # Controller + behavior_server publish cmd_vel → cmd_vel_nav; smoother
    # consumes that and publishes /ugv/cmd_vel so DiffDrive never sees bare
    # /cmd_vel (aircraft teleop). Without this, Backup/Spin "run" but the
    # chassis never moves — the root cause of invisible escape reverse.
    nav_cmd_remaps = remappings + [("cmd_vel", "cmd_vel_nav")]
    smoother_remaps = remappings + [
        ("cmd_vel", "cmd_vel_nav"),
        ("cmd_vel_smoothed", "/ugv/cmd_vel"),
    ]

    return LaunchDescription(
        [
            SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="UGV Nav2 parameter YAML",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("autostart", default_value="true"),
            Node(
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                respawn=True,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=nav_cmd_remaps,
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                respawn=True,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings,
            ),
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                respawn=True,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=nav_cmd_remaps,
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                respawn=True,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings,
            ),
            Node(
                package="nav2_velocity_smoother",
                executable="velocity_smoother",
                name="velocity_smoother",
                output="screen",
                respawn=True,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=smoother_remaps,
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "autostart": autostart,
                        "node_names": lifecycle_nodes,
                        "bond_timeout": 4.0,
                    }
                ],
            ),
        ]
    )
