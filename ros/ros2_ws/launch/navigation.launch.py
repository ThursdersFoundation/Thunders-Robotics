#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Top-level launch for NAVIGATION: full robot stack + the Nav2 lifecycle
# nodes (map_server, AMCL, planner, controller, smoother, behaviors,
# BT navigator, waypoint follower, velocity smoother).
# The map defaults to the packaged test map; Nav2 parameters come from
# thunders_navigation/config/nav2_params.yaml.
#
# Usage:
#   ros2 launch launch/navigation.launch.py
#   ros2 launch launch/navigation.launch.py use_sim:=true   # sim + Nav2
"""Navigation bring-up: robot stack + Nav2 for the Thunders omni robot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim = LaunchConfiguration("use_sim")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_bringup"),
            "launch", "bringup.launch.py"])),
        launch_arguments={
            "use_sim": use_sim,
            "use_sim_time": use_sim_time,
            "start_navigation": "true",
            "use_rviz": use_rviz,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim", default_value="false",
            description="Run against the mock firmware instead of hardware"),
        DeclareLaunchArgument(
            "use_sim_time", default_value=use_sim,
            description="Defaults to the use_sim argument"),
        DeclareLaunchArgument(
            "use_rviz", default_value="true",
            description="Start RViz (model, costmaps, /scan, goal tools)"),

        bringup,
    ])
