#!/usr/bin/env python3

# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: Apache-2.0

import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    """Generate the launch description for the manual control GUI of the sumo_interface ego vehicle."""

    remappable_topics = [
        DeclareLaunchArgument(
            "controls_manual_topic", default_value="~/controls_manual", description="topic name for manual ego control commands"
        ),
        DeclareLaunchArgument(
            "manual_control_override_topic",
            default_value="~/manual_control_override",
            description="topic name for manual control override",
        ),
    ]

    args = [
        DeclareLaunchArgument("name", default_value="manual_control", description="manual control node name"),
        DeclareLaunchArgument("namespace", default_value="sumo", description="manual control node namespace"),
        DeclareLaunchArgument(
            "params",
            default_value=os.path.join(get_package_share_directory("sumo_interface"), "config", "params_manual_control.yml"),
            description="path to manual control parameter file",
        ),
        DeclareLaunchArgument(
            "log_level", default_value="info", description="ROS logging level (debug, info, warn, error, fatal)"
        ),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="use simulation clock"),
        *remappable_topics,
    ]

    nodes = [
        Node(
            package="sumo_interface",
            executable="sumo_manual_control",
            namespace=LaunchConfiguration("namespace"),
            name=LaunchConfiguration("name"),
            parameters=[LaunchConfiguration("params")],
            arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
            remappings=[(la.default_value[0].text, LaunchConfiguration(la.name)) for la in remappable_topics],
            output="screen",
            emulate_tty=True,
        ),
    ]

    return LaunchDescription(
        [
            *args,
            SetParameter("use_sim_time", LaunchConfiguration("use_sim_time")),
            *nodes,
        ]
    )
