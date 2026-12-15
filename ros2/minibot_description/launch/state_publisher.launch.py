# Copyright (c) 2026 Guillermo J. Martos Aguilera
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
#
# This file is part of Minibot and is distributed under the Creative Commons
# Attribution-NonCommercial-ShareAlike 4.0 International license.
# See the LICENSE file at the root of the repository.
#
# SPDX-License-Identifier: CC-BY-NC-SA-4.0

"""Creates robot state publisher topic."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Create the launch configuration variables
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    model = LaunchConfiguration('model')

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # Map these variables to arguments: can be set from the command line or a default will be used
    declare_namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace'
    )

    declare_use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_model_arg = DeclareLaunchArgument(
        'model',
        default_value=PathJoinSubstitution(
            [FindPackageShare('minibot_description'), 'urdf', 'minibot.xacro']),
        description='Full path to the xacro file of the robot (it can include the default one)'
    )

    # Create state publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        namespace=namespace,
        executable='robot_state_publisher',
        name='state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': ParameterValue(Command(['xacro ', model]), value_type=str)
        }],
        remappings=remappings
    )

    return LaunchDescription([
        declare_namespace_arg,
        declare_use_sim_time_arg,
        declare_model_arg,
        robot_state_publisher_node
    ])
