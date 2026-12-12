#!/usr/bin/env python3
"""Launch the Thunders robot orchestration nodes (robot_node + robot_manager)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="Use the /clock topic instead of wall time"),
        DeclareLaunchArgument(
            "params_file", default_value=PathJoinSubstitution(
                [FindPackageShare("thunders_robot"), "config", "robot_params.yaml"]),
            description="Full path to the robot parameters file"),

        Node(
            package="thunders_robot",
            executable="robot_node",
            name="robot_node",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="thunders_robot",
            executable="robot_manager",
            name="robot_manager",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
    ])
