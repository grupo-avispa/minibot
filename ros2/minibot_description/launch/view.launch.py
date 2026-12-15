# Copyright (c) 2026 Guillermo J. Martos Aguilera
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
#
# This file is part of Minibot and is distributed under the Creative Commons
# Attribution-NonCommercial-ShareAlike 4.0 International license.
# See the LICENSE file at the root of the repository.
#
# SPDX-License-Identifier: CC-BY-NC-SA-4.0

"""Shows the model in RViz2 without the robot."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_dir = FindPackageShare('minibot_description')

    # Publish the robot model
    start_state_publisher_cmd = IncludeLaunchDescription(
        PathJoinSubstitution([description_dir, 'launch', 'state_publisher.launch.py'])
    )

    # Sliders to move the wheel joints
    start_joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui'
    )

    start_rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', PathJoinSubstitution([description_dir, 'rviz', 'minibot.rviz'])],
        output='screen'
    )

    return LaunchDescription([
        start_state_publisher_cmd,
        start_joint_state_publisher_gui_node,
        start_rviz_node
    ])
