# Copyright (c) 2026 Guillermo J. Martos Aguilera
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
#
# This file is part of Minibot and is distributed under the Creative Commons
# Attribution-NonCommercial-ShareAlike 4.0 International license.
# See the LICENSE file at the root of the repository.
#
# SPDX-License-Identifier: CC-BY-NC-SA-4.0

"""
Launches map server, AMCL and navigation on a saved map.

Requires the micro-ROS agent and `state_publisher.launch.py` to be running.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_dir = FindPackageShare('minibot_nav')

    namespace = LaunchConfiguration('namespace')
    map_file = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    log_level = LaunchConfiguration('log_level')

    declare_namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace'
    )

    declare_map_arg = DeclareLaunchArgument(
        'map',
        description='Full path to the map yaml file'
    )

    declare_use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([nav_dir, 'params', 'nav2.yaml']),
        description='Full path to the ROS2 parameters file to use for all launched nodes'
    )

    declare_log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='log level'
    )

    start_navigation_cmd = IncludeLaunchDescription(
        PathJoinSubstitution([nav_dir, 'launch', 'navigation.launch.py']),
        launch_arguments={
            'namespace': namespace,
            'map': map_file,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'log_level': log_level
        }.items()
    )

    start_ekf_cmd = IncludeLaunchDescription(
        PathJoinSubstitution([nav_dir, 'launch', 'ekf.launch.py']),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': use_sim_time,
        }.items()
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_arg)
    ld.add_action(declare_map_arg)
    ld.add_action(declare_use_sim_time_arg)
    ld.add_action(declare_params_file_arg)
    ld.add_action(declare_log_level_arg)

    # Add the EKF that publishes odom/corrected, used by the navigation stack
    ld.add_action(start_ekf_cmd)

    # Add the navigation stack
    ld.add_action(start_navigation_cmd)

    return ld
