#!/usr/bin/env python3
"""Simulation bring-up: the serial bridge with the built-in mock firmware
(synthetic odometry/IMU/battery telemetry) + the control stack, so the whole
robot can be exercised without hardware."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")

    # Mock-firmware serial bridge (allow_mock: true overrides the yaml value).
    mock_bridge = Node(
        package="thunders_hardware",
        executable="serial_bridge",
        name="serial_bridge",
        output="screen",
        parameters=[
            params_file,
            {"use_sim_time": use_sim_time,
             "allow_mock": True,
             "serial_port": "/dev/null"},
        ],
    )

    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_control"),
            "launch", "control.launch.py"])),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="true"),
        DeclareLaunchArgument(
            "params_file", default_value=PathJoinSubstitution([
                FindPackageShare("thunders_hardware"),
                "config", "hardware.yaml"])),
        mock_bridge,
        control,
    ])
