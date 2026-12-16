#!/usr/bin/env python3

# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: Apache-2.0

import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    """Generate the launch description for the sumo_interface node and the optional manual control GUI."""

    remappable_topics = [
        DeclareLaunchArgument("clock_topic", default_value="/clock", description="topic name for published simulation clock"),
        DeclareLaunchArgument(
            "global_object_list_topic",
            default_value="~/global_object_list",
            description="topic name for published global object list",
        ),
        DeclareLaunchArgument(
            "target_frame_fov_object_list_topic",
            default_value="~/target_frame_fov_object_list",
            description="topic name for published target-frame FoV object list",
        ),
        DeclareLaunchArgument("map_info_topic", default_value="~/map_info", description="topic name for map information"),
        DeclareLaunchArgument(
            "object_list_topic", default_value="~/ego_vehicle/object_list", description="topic name for published object list"
        ),
        DeclareLaunchArgument(
            "ego_data_topic", default_value="~/ego_vehicle/ego_data", description="topic name for published ego data"
        ),
        DeclareLaunchArgument("gnss_topic", default_value="~/ego_vehicle/gnss", description="topic name for published GNSS fix"),
        DeclareLaunchArgument(
            "cpm_topic", default_value="~/ego_vehicle/cpm", description="topic name for published CPM of the object list"
        ),
        DeclareLaunchArgument(
            "cam_topic", default_value="~/ego_vehicle/cam", description="topic name for published CAM of the ego data"
        ),
        DeclareLaunchArgument(
            "controls_automated_topic",
            default_value="~/ego_vehicle/controls_automated",
            description="topic name for automated ego control commands",
        ),
        DeclareLaunchArgument(
            "controls_manual_topic",
            default_value="~/ego_vehicle/controls_manual",
            description="topic name for manual ego control commands",
        ),
        DeclareLaunchArgument(
            "manual_control_override_topic",
            default_value="~/ego_vehicle/manual_control_override",
            description="topic name for manual control override",
        ),
    ]

    args = [
        DeclareLaunchArgument("name", default_value="sumo_interface", description="node name"),
        DeclareLaunchArgument("namespace", default_value="", description="node namespace"),
        DeclareLaunchArgument(
            "params",
            default_value=os.path.join(get_package_share_directory("sumo_interface"), "config", "params.yml"),
            description="path to parameter file",
        ),
        DeclareLaunchArgument(
            "log_level", default_value="info", description="ROS logging level (debug, info, warn, error, fatal)"
        ),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="use simulation clock"),
        DeclareLaunchArgument("map", default_value="campus", description="SUMO map name (e.g. 'campus')"),
        DeclareLaunchArgument(
            "map_directory",
            default_value=os.path.join(get_package_share_directory("sumo_interface"), "maps"),
            description="directory of the SUMO configs <map>.sumocfg",
        ),
        DeclareLaunchArgument("ego_spawn_pose", default_value="50.787510,6.045938,90.0,wgs84", description="ego spawn pose"),
        DeclareLaunchArgument(
            "enable_traci_server", default_value="false", description="true when TraCI clients connect to SUMO"
        ),
        DeclareLaunchArgument("manual_control_enabled", default_value="false", description="enable SUMO manual control GUI"),
        DeclareLaunchArgument("manual_control_name", default_value="manual_control", description="manual control node name"),
        DeclareLaunchArgument(
            "manual_control_params",
            default_value=os.path.join(get_package_share_directory("sumo_interface"), "config", "params_manual_control.yml"),
            description="path to manual control parameter file",
        ),
        *remappable_topics,
    ]

    def sumo_interface_topic(topic_arg):
        """Resolve a topic of the sumo_interface node for a node in its namespace: ~/<topic> becomes <name>/<topic>."""
        name = LaunchConfiguration("sumo_interface_name")
        topic = ["'", LaunchConfiguration(topic_arg), "'"]
        return PythonExpression(["'", name, "/' + ", *topic, "[2:] if ", *topic, ".startswith('~/') else ", *topic])

    nodes = [
        Node(
            package="sumo_interface",
            executable="sumo_interface",
            namespace=LaunchConfiguration("namespace"),
            name=LaunchConfiguration("name"),
            parameters=[
                LaunchConfiguration("params"),
                {  # launch arguments override the parameter file
                    "map": LaunchConfiguration("map"),
                    "map_directory": LaunchConfiguration("map_directory"),
                    "ego_spawn_pose": LaunchConfiguration("ego_spawn_pose"),
                    "enable_traci_server": LaunchConfiguration("enable_traci_server"),
                },
            ],
            arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
            remappings=[(la.default_value[0].text, LaunchConfiguration(la.name)) for la in remappable_topics],
            output="screen",
            emulate_tty=True,
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory("sumo_interface"), "launch", "sumo_manual_control_launch.py")
            ),
            launch_arguments={
                "namespace": LaunchConfiguration("namespace"),
                "name": LaunchConfiguration("manual_control_name"),
                "params": LaunchConfiguration("manual_control_params"),
                "controls_manual_topic": sumo_interface_topic("controls_manual_topic"),
                "manual_control_override_topic": sumo_interface_topic("manual_control_override_topic"),
                "log_level": LaunchConfiguration("log_level"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }.items(),
            condition=IfCondition(LaunchConfiguration("manual_control_enabled")),
        ),
    ]

    return LaunchDescription(
        [
            *args,
            SetParameter("use_sim_time", LaunchConfiguration("use_sim_time")),
            # keep the node name for sumo_interface_topic(), as including the manual control launch file overwrites "name"
            SetLaunchConfiguration("sumo_interface_name", LaunchConfiguration("name")),
            *nodes,
        ]
    )
