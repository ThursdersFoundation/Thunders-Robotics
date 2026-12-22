#!/usr/bin/env python3
"""Launch the Nav2 navigation stack (map_server + amcl + planner/controller +
smoother/behaviors/BT navigator/waypoint follower/velocity smoother)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_composition = LaunchConfiguration("use_composition")
    params_file = LaunchConfiguration("params_file")
    map_yaml = LaunchConfiguration("map")

    # The lifecycle managers are launched as plain nodes (not composed).
    lifecycle_nodes = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        arguments=["--autostart", "--bond-timeout", "4.0"],
        parameters=[
            params_file,
            {"use_sim_time": use_sim_time,
             "node_names": ["map_server", "amcl", "planner_server",
                            "controller_server", "smoother_server",
                            "behavior_server", "bt_navigator",
                            "waypoint_follower", "velocity_smoother"]},
        ],
    )

    nodes = GroupAction([
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time,
                                      "yaml_filename": map_yaml}],
        ),
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        ),
        lifecycle_nodes,
    ])

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("thunders_bringup"), "launch", "bringup.launch.py"])),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "start_navigation": "false",
        }.items(),
        condition=IfCondition(LaunchConfiguration("with_rviz")),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "map", default_value=PathJoinSubstitution(
                [FindPackageShare("thunders_navigation"), "maps", "test_map.yaml"]),
            description="Map YAML file"),
        DeclareLaunchArgument(
            "params_file", default_value=PathJoinSubstitution(
                [FindPackageShare("thunders_navigation"),
                 "config", "nav2_params.yaml"]),
            description="Nav2 parameter file"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "use_composition", default_value="false",
            description="Reserved: run Nav2 nodes inside a single container"),
        DeclareLaunchArgument(
            "with_rviz", default_value="false",
            description="Also bring up the robot stack for visualization"),
        nodes,
        rviz,
    ])
