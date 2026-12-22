#!/usr/bin/env python3
"""Launch the Thunders sensor stack: IMU, lidar, camera, GPS and fusion."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    with_camera = LaunchConfiguration("with_camera")
    with_gps = LaunchConfiguration("with_gps")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file", default_value=PathJoinSubstitution(
                [FindPackageShare("thunders_sensors"), "config", "sensors.yaml"]),
            description="Sensor node parameter file"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "with_camera", default_value="true",
            description="Start the USB camera node"),
        DeclareLaunchArgument(
            "with_gps", default_value="false",
            description="Start the NMEA GPS node (indoor robots usually skip it)"),

        Node(
            package="thunders_sensors",
            executable="imu_node",
            name="imu_node",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="thunders_sensors",
            executable="lidar_node",
            name="lidar_node",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="thunders_sensors",
            executable="camera_node",
            name="camera_node",
            output="screen",
            condition=IfCondition(with_camera),
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="thunders_sensors",
            executable="gps_node",
            name="gps_node",
            output="screen",
            condition=IfCondition(with_gps),
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="thunders_sensors",
            executable="sensor_fusion_node",
            name="sensor_fusion_node",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
    ])
