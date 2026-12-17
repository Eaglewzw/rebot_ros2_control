#!/usr/bin/env python3
# Copyright 2026 Eaglewzw
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# ==============================================================================
# reBot B601-DM bringup (mock or real hardware)
#
# Launches the full ros2_control pipeline: controller_manager with the
# rebot hardware plugin (or mock components), joint state broadcasting,
# MIT trajectory + gripper controllers, and RViz visualisation.
#
# Usage:
#   Mock (default):  ros2 launch rebot_bringup bringup.launch.py
#   Real hardware:   ros2 launch rebot_bringup bringup.launch.py \
#                        use_mock_hardware:=false serial_port:=/dev/ttyACM0
# ==============================================================================

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # ---- Launch arguments ----
    use_rviz = LaunchConfiguration("use_rviz")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    can_interface = LaunchConfiguration("can_interface")
    serial_port = LaunchConfiguration("serial_port")
    prefix = LaunchConfiguration("prefix")

    declared_arguments = [
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Launch RViz2 for visualisation",
        ),
        DeclareLaunchArgument(
            "use_mock_hardware",
            default_value="true",
            description="true: mock_components simulation; "
            "false: real arm via SocketCAN or Damiao USB-CAN bridge",
        ),
        DeclareLaunchArgument(
            "can_interface",
            default_value="",
            description="Linux SocketCAN interface (e.g. can0 for PCAN-USB); "
            "when non-empty, SocketCAN is used instead of serial_port",
        ),
        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/ttyACM0",
            description="Damiao USB-CAN serial bridge device (when can_interface is empty)",
        ),
        DeclareLaunchArgument(
            "prefix",
            default_value="",
            description="Optional prefix for joint and link names",
        ),
    ]

    # ---- Package paths ----
    pkg_bringup = FindPackageShare("rebot_bringup")
    pkg_description = FindPackageShare("rebot_description")

    xacro_path = PathJoinSubstitution(
        [pkg_description, "urdf", "rebot_b601_dm.urdf.xacro"]
    )
    rviz_config_path = PathJoinSubstitution([pkg_description, "rviz", "rebot.rviz"])
    controllers_path = PathJoinSubstitution(
        [pkg_bringup, "config", "ros2_control_controllers.yaml"]
    )

    # ---- Robot description ----
    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            xacro_path,
            " prefix:=",
            prefix,
            " use_mock_hardware:=",
            use_mock_hardware,
            " can_interface:=",
            can_interface,
            " serial_port:=",
            serial_port,
        ]
    )
    robot_description_param = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # ==========================================================================
    # 1. ros2_control_node
    # ==========================================================================
    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[controllers_path],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output="both",
    )

    # ==========================================================================
    # 2. robot_state_publisher
    # ==========================================================================
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description_param],
        output="both",
    )

    # ==========================================================================
    # 3. Controller spawners (event-driven sequencing per ros2_control_demos)
    # ==========================================================================
    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager-timeout", "30"],
        output="both",
    )

    # MIT trajectory control is the default arm controller. It supplies the
    # full Damiao MIT tuple and gravity feed-forward; MoveIt integration is
    # handled by rebot_moveit_config.
    mit_trajectory_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["mit_trajectory_controller", "--controller-manager-timeout", "30"],
        output="both",
    )

    gripper_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "--controller-manager-timeout", "30"],
        output="both",
    )

    # Other MIT-mode controllers are loaded inactive. Activate exactly one arm
    # controller at a time, e.g.:
    #   ros2 control switch_controllers \
    #       --deactivate mit_trajectory_controller \
    #       --activate gravity_compensation_controller
    custom_controllers_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "mit_joint_controller",
            "gravity_compensation_controller",
            "joint_impedance_controller",
            "teleop_stream_controller",
            "--inactive",
            "--controller-manager-timeout",
            "30",
        ],
        output="both",
    )

    # ==========================================================================
    # 4. RViz2
    # ==========================================================================
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config_path, "-f", "world"],
        condition=IfCondition(use_rviz),
        output="both",
    )

    delay_controllers_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_spawner,
            on_exit=[
                mit_trajectory_spawner,
                gripper_spawner,
                custom_controllers_spawner,
                rviz_node,
            ],
        )
    )

    return LaunchDescription(
        declared_arguments
        + [
            controller_manager_node,
            robot_state_publisher_node,
            joint_state_spawner,
            delay_controllers_after_jsb,
        ]
    )
