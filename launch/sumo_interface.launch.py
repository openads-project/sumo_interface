#!/usr/bin/env python3

import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    remappable_topics = [
        DeclareLaunchArgument("ego_data_topic", default_value="~/ego_vehicle/ego_data", description="topic name for published ego data"),
        DeclareLaunchArgument("gnss_topic", default_value="~/ego_vehicle/gnss", description="topic name for published GNSS fix"),
        DeclareLaunchArgument("object_list_topic", default_value="~/ego_vehicle/object_list", description="topic name for published object list"),
        DeclareLaunchArgument("global_object_list_topic", default_value="~/global_object_list", description="topic name for published global object list"),
        DeclareLaunchArgument("target_frame_fov_object_list_topic", default_value="~/target_frame_fov_object_list", description="topic name for published target-frame FoV object list"),
        DeclareLaunchArgument("controls_automated_topic", default_value="/control/ackermann_trajectory_control/controls", description="topic name for automated ego control commands"),
        DeclareLaunchArgument("controls_manual_topic", default_value="/sumo/manual_control/controls_manual", description="topic name for manual ego control commands"),
        DeclareLaunchArgument("manual_control_override_topic", default_value="/sumo/manual_control_override", description="topic name for manual control override"),
        DeclareLaunchArgument("map_info_topic", default_value="~/map_info", description="topic name for map information"),
        DeclareLaunchArgument("cpm_topic", default_value="~/ego_vehicle/cpm", description="topic name for published CPM of the object list"),
        DeclareLaunchArgument("cam_topic", default_value="~/ego_vehicle/cam", description="topic name for published CAM of the ego data"),
    ]

    args = [
        DeclareLaunchArgument("namespace", default_value="", description="node namespace"),
        DeclareLaunchArgument("name", default_value="sumo_interface", description="node name"),
        DeclareLaunchArgument("params", default_value=os.path.join(get_package_share_directory("sumo_interface"), "config", "params.yml"), description="path to parameter file"),
        DeclareLaunchArgument("manual_control_enabled", default_value="false", description="enable SUMO manual control GUI"),
        DeclareLaunchArgument("manual_control_name", default_value="manual_control", description="manual control node name"),
        DeclareLaunchArgument("manual_control_params", default_value=os.path.join(get_package_share_directory("sumo_interface"), "config", "params_manual_control.yml"), description="path to manual control parameter file"),
        DeclareLaunchArgument("log_level", default_value="info", description="ROS logging level (debug, info, warn, error, fatal)"),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="use simulation clock"),
        DeclareLaunchArgument("map", default_value="campus", description="SUMO map name (e.g. 'campus')"),
        DeclareLaunchArgument("ego_spawn_pose", default_value="50.787510,6.045938,90.0,wgs84", description="ego spawn pose"),
        DeclareLaunchArgument("enable_traci_server", default_value="false", description="true when TraCI clients connect to SUMO"),
        *remappable_topics,
    ]

    remappings = [
        ("~/ego_vehicle/ego_data", LaunchConfiguration("ego_data_topic")),
        ("~/ego_vehicle/gnss", LaunchConfiguration("gnss_topic")),
        ("~/ego_vehicle/object_list", LaunchConfiguration("object_list_topic")),
        ("~/global_object_list", LaunchConfiguration("global_object_list_topic")),
        ("~/target_frame_fov_object_list", LaunchConfiguration("target_frame_fov_object_list_topic")),
        ("~/ego_vehicle/controls_automated", LaunchConfiguration("controls_automated_topic")),
        ("~/ego_vehicle/controls_manual", LaunchConfiguration("controls_manual_topic")),
        ("~/ego_vehicle/manual_control_override", LaunchConfiguration("manual_control_override_topic")),
        ("~/map_info", LaunchConfiguration("map_info_topic")),
        ("~/ego_vehicle/cpm", LaunchConfiguration("cpm_topic")),
        ("~/ego_vehicle/cam", LaunchConfiguration("cam_topic")),
    ]

    nodes = [
        Node(
            package="sumo_interface",
            executable="sumo_interface",
            namespace=LaunchConfiguration("namespace"),
            name=LaunchConfiguration("name"),
            parameters=[LaunchConfiguration("params"), {"enable_traci_server": LaunchConfiguration("enable_traci_server")}],
            arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
            remappings=remappings,
            output="screen",
            emulate_tty=True,
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("sumo_interface"),
                "launch",
                "sumo_manual_control.launch.py",
            )),
            launch_arguments={
                "namespace": LaunchConfiguration("namespace"),
                "name": LaunchConfiguration("manual_control_name"),
                "params": LaunchConfiguration("manual_control_params"),
                "controls_manual_topic": LaunchConfiguration("controls_manual_topic"),
                "manual_control_override_topic": LaunchConfiguration("manual_control_override_topic"),
                "log_level": LaunchConfiguration("log_level"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }.items(),
            condition=IfCondition(LaunchConfiguration("manual_control_enabled")),
        ),
    ]

    return LaunchDescription([
        *args,
        SetParameter("use_sim_time", LaunchConfiguration("use_sim_time")),
        SetParameter("map", LaunchConfiguration("map")),
        SetParameter("ego_spawn_pose", LaunchConfiguration("ego_spawn_pose")),
        *nodes,
    ])
