#!/usr/bin/env python3
"""Launch the hardware bridge stack: serial bridge, optional CAN bridge and
the hardware manager supervisor."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    use_can = LaunchConfiguration("use_can")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file", default_value=PathJoinSubstitution(
                [FindPackageShare("thunders_hardware"), "config", "hardware.yaml"]),
            description="Hardware bridge parameter file"),
        DeclareLaunchArgument(
            "use_can", default_value="false",
            description="Also start the SocketCAN bridge (needs can0 @ 500 kbit/s)"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false"),

        Node(
            package="thunders_hardware",
            executable="serial_bridge",
            name="serial_bridge",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="thunders_hardware",
            executable="hardware_manager",
            name="hardware_manager",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="thunders_hardware",
            executable="can_bridge",
            name="can_bridge",
            output="screen",
            condition=IfCondition(use_can),
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
    ])
