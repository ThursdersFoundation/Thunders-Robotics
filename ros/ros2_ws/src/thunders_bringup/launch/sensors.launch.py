#!/usr/bin/env python3
"""Sensor bring-up: description publisher + the thunders_sensors stack."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    with_camera = LaunchConfiguration("with_camera")
    with_gps = LaunchConfiguration("with_gps")

    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"),
            " ",
            PathJoinSubstitution([
                FindPackageShare("thunders_description"),
                "urdf", "robot.urdf.xacro"]),
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": use_sim_time,
        }],
    )

    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_sensors"),
            "launch", "sensors.launch.py"])),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "with_camera": with_camera,
            "with_gps": with_gps,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "with_camera", default_value="true"),
        DeclareLaunchArgument(
            "with_gps", default_value="false"),
        robot_state_publisher,
        sensors,
    ])
