#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Top-level launch for the REAL robot: description publisher + hardware
# bridges + sensors + robot orchestration (and optionally navigation).
# Thin wrapper around thunders_bringup/launch/bringup.launch.py so the
# workspace has a single stable entry point per scenario.
#
# Usage:
#   ros2 launch launch/robot.launch.py                     # drive + sensors
#   ros2 launch launch/robot.launch.py start_navigation:=true
#   ros2 launch launch/robot.launch.py use_rviz:=false     # headless boot
"""Robot bring-up: full real-hardware stack of the Thunders omni robot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    start_navigation = LaunchConfiguration("start_navigation")
    use_rviz = LaunchConfiguration("use_rviz")

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_bringup"),
            "launch", "bringup.launch.py"])),
        launch_arguments={
            "use_sim": "false",
            "use_sim_time": use_sim_time,
            "start_navigation": start_navigation,
            "use_rviz": use_rviz,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="Use the /clock topic instead of wall time"),
        DeclareLaunchArgument(
            "start_navigation", default_value="false",
            description="Also start the Nav2 stack (map_server, AMCL, ...)"),
        DeclareLaunchArgument(
            "use_rviz", default_value="true",
            description="Start RViz with the robot model display"),

        bringup,
    ])
