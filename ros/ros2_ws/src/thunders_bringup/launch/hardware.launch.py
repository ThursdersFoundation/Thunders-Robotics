#!/usr/bin/env python3
"""Hardware bring-up: hardware bridges (serial + optional CAN) and the
control stack (velocity + odometry controllers)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_can = LaunchConfiguration("use_can")

    hardware_bridges = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_hardware"),
            "launch", "hardware.launch.py"])),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_can": use_can,
        }.items(),
    )

    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_control"),
            "launch", "control.launch.py"])),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "use_can", default_value="false",
            description="Also start the SocketCAN bridge (can0 @ 500 kbit/s)"),
        hardware_bridges,
        control,
    ])
