#!/usr/bin/env python3

import os
import yaml

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    remappable_topics = [
        DeclareLaunchArgument("object_list_topic", default_value="~/object_list", description="topic name for published object list"),
        DeclareLaunchArgument("global_object_list_topic", default_value="~/global_object_list", description="topic name for published global object list"),
        DeclareLaunchArgument("ego_data_topic", default_value="~/ego_data", description="topic name for published ego data"),
        DeclareLaunchArgument("ego_control_topic", default_value="~/ego_control", description="topic name for ego control commands"),
        DeclareLaunchArgument("map_info_topic", default_value="~/map_info", description="topic name for map information"),
    ]

    args = [
        DeclareLaunchArgument("name", default_value="its_interface", description="node name"),
        DeclareLaunchArgument("manual_control_name", default_value="manual_control", description="manual control node name"),
        DeclareLaunchArgument("namespace", default_value="", description="node namespace"),
        DeclareLaunchArgument("params", default_value=os.path.join(get_package_share_directory("sumo_its_interface"), "config", "params.yml"), description="path to parameter file"),
        DeclareLaunchArgument("manual_control_params", default_value=os.path.join(get_package_share_directory("sumo_its_interface"), "config", "params_manual_control.yml"), description="path to manual control parameter file"),
        DeclareLaunchArgument("log_level", default_value="info", description="ROS logging level (debug, info, warn, error, fatal)"),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="use simulation clock"),
        DeclareLaunchArgument("map", default_value="campus", description="SUMO map name (e.g. 'campus')"),
        DeclareLaunchArgument("ego_spawn_pose", default_value="50.787554,6.045926,2.0,wgs84", description="Ego spawn pose: 'x,y,(z),yaw' (SUMO coords) or 'lat,lon,(alt),yaw,wgs84' (WGS84)"),
        *remappable_topics,
    ]

    def launch_setup(context):
        params_path = LaunchConfiguration("params").perform(context)
        manual_control_enabled = False
        try:
            with open(params_path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            for node_cfg in data.values():
                if isinstance(node_cfg, dict) and "ros__parameters" in node_cfg:
                    manual_control_enabled = bool(node_cfg["ros__parameters"].get("manual_control_enabled", manual_control_enabled))
                    break
        except Exception as e:
            print(f"[launch] Could not read manual_control_enabled from {params_path}: {e}. Falling back to true.")
            manual_control_enabled = True

        its_interface_node = Node(
            package="sumo_its_interface",
            executable="sumo_its_interface",
            namespace=LaunchConfiguration("namespace"),
            name=LaunchConfiguration("name"),
            parameters=[LaunchConfiguration("params"), {"map": LaunchConfiguration("map")}],
            arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
            remappings=[(la.default_value[0].text, LaunchConfiguration(la.name)) for la in remappable_topics],
            output="screen",
            emulate_tty=True,
        )

        manual_control_node = Node(
            package="sumo_its_interface",
            executable="sumo_manual_control",
            namespace=LaunchConfiguration("namespace"),
            name=LaunchConfiguration("manual_control_name"),
            parameters=[LaunchConfiguration("manual_control_params")],
            condition=IfCondition(str(manual_control_enabled).lower()),
            output="screen",
            emulate_tty=True,
        )

        return [
            SetParameter("use_sim_time", LaunchConfiguration("use_sim_time")),
            its_interface_node,
            manual_control_node,
        ]

    return LaunchDescription([
        *args,
        OpaqueFunction(function=launch_setup),
    ])
