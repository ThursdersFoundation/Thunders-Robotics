#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Top-level launch for the SIMULATION: everything from the robot stack, but
# the serial bridge runs against the built-in mock firmware (synthetic
# odometry / IMU / battery telemetry), so no hardware is required.
#
# Usage:
#   ros2 launch launch/simulation.launch.py
#   ros2 launch launch/simulation.launch.py start_navigation:=true
"""Simulation bring-up: mock-firmware stack of the Thunders omni robot."""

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
            "use_sim": "true",
            "use_sim_time": use_sim_time,
            "start_navigation": start_navigation,
            "use_rviz": use_rviz,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="true",
            description="Simulation defaults to the /clock topic"),
        DeclareLaunchArgument(
            "start_navigation", default_value="false",
            description="Also start the Nav2 stack"),
        DeclareLaunchArgument(
            "use_rviz", default_value="true",
            description="Start RViz with the robot model display"),

        bringup,
    ])
