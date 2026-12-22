#!/usr/bin/env python3
"""Launch the Thunders control stack: velocity controller + odometry controller."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file", default_value=PathJoinSubstitution(
                [FindPackageShare("thunders_control"), "config", "controllers.yaml"]),
            description="Control node parameter file"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false"),

        Node(
            package="thunders_control",
            executable="velocity_controller",
            name="velocity_controller",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="thunders_control",
            executable="odometry_controller",
            name="odometry_controller",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
    ])
