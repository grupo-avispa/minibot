# Copyright (c) 2026 Guillermo J. Martos Aguilera
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
#
# This file is part of Minibot and is distributed under the Creative Commons
# Attribution-NonCommercial-ShareAlike 4.0 International license.
# See the LICENSE file at the root of the repository.
#
# SPDX-License-Identifier: CC-BY-NC-SA-4.0

"""
Launches the Nav2 servers used by Minibot with their lifecycle manager.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def launch_setup(context):
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    map_file = LaunchConfiguration('map').perform(context)

    # Startup order: first the map and the localization (if there is a map), then navigation
    lifecycle_nodes = ['map_server', 'amcl'] if map_file else []
    lifecycle_nodes += [
        'controller_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'bt_navigator'
    ]

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    cmd_vel_remappings = remappings + [('cmd_vel', 'cmd_vel_nav')]

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {'autostart': autostart}
    if map_file:
        param_substitutions['yaml_filename'] = map_file

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True),
        allow_substs=True
    )

    def server(package, executable, remaps=remappings):
        return Node(
            package=package,
            executable=executable,
            name=executable,
            output='screen',
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_params, {'use_sim_time': use_sim_time}],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remaps
        )

    nodes = []
    if map_file:
        nodes += [
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                # The map is given here too: the rewritten yaml does not add it in this Nav2
                parameters=[configured_params,
                            {'use_sim_time': use_sim_time, 'yaml_filename': map_file}],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings
            ),
            server('nav2_amcl', 'amcl')
        ]
    nodes += [
        server('nav2_controller', 'controller_server', cmd_vel_remappings),
        server('nav2_planner', 'planner_server'),
        server('nav2_behaviors', 'behavior_server', cmd_vel_remappings),
        server('nav2_velocity_smoother', 'velocity_smoother', cmd_vel_remappings),
        server('nav2_collision_monitor', 'collision_monitor'),
        server('nav2_bt_navigator', 'bt_navigator'),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            arguments=['--ros-args', '--log-level', log_level],
            # bond_timeout and friends are in nav2.yaml (lifecycle_manager_navigation)
            parameters=[
                configured_params,
                {
                    'autostart': autostart,
                    'node_names': lifecycle_nodes,
                    'use_sim_time': use_sim_time
                }
            ]
        )
    ]
    return nodes


def generate_launch_description():
    nav_dir = FindPackageShare('minibot_nav')

    stdout_linebuf_envvar = SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1')

    declare_namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace'
    )

    declare_map_arg = DeclareLaunchArgument(
        'map',
        default_value='',
        description='Full path to the map yaml file for map_server and AMCL. '
                    'If empty, the pose comes from SLAM'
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

    declare_autostart_arg = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the nav2 stack'
    )

    declare_use_respawn_arg = DeclareLaunchArgument(
        'use_respawn',
        default_value='False',
        description='Whether to respawn if a node crashes'
    )

    declare_log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='log level'
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_arg)
    ld.add_action(declare_map_arg)
    ld.add_action(declare_use_sim_time_arg)
    ld.add_action(declare_params_file_arg)
    ld.add_action(declare_autostart_arg)
    ld.add_action(declare_use_respawn_arg)
    ld.add_action(declare_log_level_arg)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(OpaqueFunction(function=launch_setup))

    return ld
