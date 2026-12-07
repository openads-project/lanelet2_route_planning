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
    """Generate a launch description for plan_route_action_client."""

    remappable_topics = [
        DeclareLaunchArgument(
            "global_route_topic", default_value="/planning/lanelet2_route_planning/global_route", description="global route topic"
        ),
        DeclareLaunchArgument(
            "plan_route_action", default_value="/planning/lanelet2_route_planning/plan_route", description="route planning action"
        ),
        DeclareLaunchArgument("request_route_service", default_value="~/request_route", description="route request service"),
        DeclareLaunchArgument("cancel_route_service", default_value="~/cancel_route", description="route cancellation service"),
    ]

    args = [
        DeclareLaunchArgument("name", default_value="plan_route_action_client", description="node name"),
        DeclareLaunchArgument("namespace", default_value="", description="node namespace"),
        DeclareLaunchArgument(
            "params",
            default_value=os.path.join(get_package_share_directory("plan_route_action_client"), "config", "params.yml"),
            description="path to parameter file",
        ),
        DeclareLaunchArgument(
            "log_level", default_value="info", description="ROS logging level (debug, info, warn, error, fatal)"
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="use simulation clock"),
        *remappable_topics,
    ]

    nodes = [
        Node(
            package="plan_route_action_client",
            executable="plan_route_action_client",
            namespace=LaunchConfiguration("namespace"),
            name=LaunchConfiguration("name"),
            parameters=[LaunchConfiguration("params")],
            arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
            remappings=[(la.default_value[0].text, LaunchConfiguration(la.name)) for la in remappable_topics],
            output="screen",
            emulate_tty=True,
        )
    ]

    return LaunchDescription(
        [
            *args,
            SetParameter("use_sim_time", LaunchConfiguration("use_sim_time")),
            *nodes,
        ]
    )
