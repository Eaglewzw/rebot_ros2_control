#!/usr/bin/env python3
# Copyright 2026 Eaglewzw
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Bring up reBot and run the sequential seven-motor self-test."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    can_interface = LaunchConfiguration("can_interface")
    serial_port = LaunchConfiguration("serial_port")
    move_duration = LaunchConfiguration("move_duration")
    self_test_config = PathJoinSubstitution([
        FindPackageShare("rebot_bringup"), "config", "arm_self_test.yaml",
    ])

    arguments = [
        DeclareLaunchArgument("use_mock_hardware", default_value="true"),
        DeclareLaunchArgument("can_interface", default_value=""),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("move_duration", default_value="3.0"),
    ]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("rebot_bringup"), "launch", "bringup.launch.py",
        ])),
        launch_arguments={
            "use_mock_hardware": use_mock_hardware,
            "can_interface": can_interface,
            "serial_port": serial_port,
            "use_rviz": "false",
        }.items(),
    )

    self_test = Node(
        package="rebot_bringup",
        executable="arm_self_test.py",
        name="arm_self_test",
        output="both",
        parameters=[
            self_test_config,
            {
                "move_duration": ParameterValue(
                    move_duration, value_type=float),
            },
        ],
    )

    shutdown_when_done = RegisterEventHandler(
        OnProcessExit(
            target_action=self_test,
            on_exit=[EmitEvent(event=Shutdown(reason="Self-test finished"))],
        )
    )

    return LaunchDescription(
        arguments + [shutdown_when_done, bringup, self_test])
