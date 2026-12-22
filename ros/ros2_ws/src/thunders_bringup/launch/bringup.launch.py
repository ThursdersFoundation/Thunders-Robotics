#!/usr/bin/env python3
"""Full robot bring-up: description + hardware (or simulation) + sensors +
control + robot orchestration, optionally navigation.

  ros2 launch thunders_bringup bringup.launch.py                     # real robot
  ros2 launch thunders_bringup bringup.launch.py start_navigation:=true
  ros2 launch thunders_bringup bringup.launch.py use_sim:=true       # simulated
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim = LaunchConfiguration("use_sim")
    start_navigation = LaunchConfiguration("start_navigation")
    use_rviz = LaunchConfiguration("use_rviz")

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_description"),
            "launch", "display.launch.py"])),
        launch_arguments={"use_sim_time": use_sim}.items(),
    )

    robot_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_robot"),
            "launch", "robot.launch.py"])),
        launch_arguments={"use_sim_time": use_sim}.items(),
    )

    # Hardware path: bridges + control nodes (skipped in simulation).
    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_bringup"),
            "launch", "hardware.launch.py"])),
        launch_arguments={"use_sim_time": use_sim}.items(),
        condition=UnlessCondition(use_sim),
    )

    # Simulation path: mock-firmware serial bridge + control nodes.
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_bringup"),
            "launch", "simulation.launch.py"])),
        launch_arguments={"use_sim_time": use_sim}.items(),
        condition=IfCondition(use_sim),
    )

    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_bringup"),
            "launch", "sensors.launch.py"])),
        launch_arguments={"use_sim_time": use_sim}.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("thunders_navigation"),
            "launch", "navigation.launch.py"])),
        launch_arguments={"use_sim_time": use_sim}.items(),
        condition=IfCondition(start_navigation),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim", default_value="false",
            description="Run the mock-firmware simulation instead of hardware"),
        DeclareLaunchArgument(
            "start_navigation", default_value="false",
            description="Also start the Nav2 stack"),
        DeclareLaunchArgument(
            "use_rviz", default_value="true",
            description="Start RViz with the model display"),
        DeclareLaunchArgument(
            "use_sim_time", default_value=use_sim,
            description="Defaults to the use_sim argument"),

        description,
        robot_stack,
        hardware,
        simulation,
        sensors,
        navigation,
    ])
