# Copyright (c) 2026 Guillermo J. Martos Aguilera
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
#
# This file is part of Minibot and is distributed under the Creative Commons
# Attribution-NonCommercial-ShareAlike 4.0 International license.
# See the LICENSE file at the root of the repository.
#
# SPDX-License-Identifier: CC-BY-NC-SA-4.0

"""
Launches SLAM Toolbox (online async) with the Minibot configuration.

Requires the micro-ROS agent and `state_publisher.launch.py` to be running.
Since Jazzy, slam_toolbox is a lifecycle node: it is configured and activated here.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    slam = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            PathJoinSubstitution([FindPackageShare('minibot_nav'), 'params', 'slam.yaml']),
            {'use_lifecycle_manager': False, 'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    def transition(t):
        return EmitEvent(
            event=ChangeState(lifecycle_node_matcher=matches_action(slam), transition_id=t)
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                description='Use simulation (Gazebo) clock if true'
            ),
            slam,
            transition(Transition.TRANSITION_CONFIGURE),
            RegisterEventHandler(
                OnStateTransition(
                    target_lifecycle_node=slam,
                    start_state='configuring',
                    goal_state='inactive',
                    entities=[transition(Transition.TRANSITION_ACTIVATE)],
                )
            ),
        ]
    )
