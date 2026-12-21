# Copyright (c) 2026 Alberto J. Tudela Roldán
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
#
# This file is part of Minibot and is distributed under the Creative Commons
# Attribution-NonCommercial-ShareAlike 4.0 International license.
# See the LICENSE file at the root of the repository.
#
# SPDX-License-Identifier: CC-BY-NC-SA-4.0

"""
Launches the EKF that corrects the wheel odometry (odom) with the IMU (imu/data_raw).

The result is published on odom/corrected. The odom -> base_link transform still comes from the
firmware.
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
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    # Not called params_file: bringup.launch.py has one for Nav2 and the launch arguments are
    # global, so the EKF would have read nav2.yaml
    params_file = LaunchConfiguration('ekf_params_file')

    remappings = [
        ('/tf', 'tf'),
        ('/tf_static', 'tf_static'),
        ('odometry/filtered', 'odom/corrected'),
    ]

    # ekf_node is a lifecycle node: it does nothing until it is configured and activated
    ekf = LifecycleNode(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        namespace=namespace,
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=remappings,
    )

    def transition(t):
        return EmitEvent(
            event=ChangeState(lifecycle_node_matcher=matches_action(ekf), transition_id=t)
        )

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='', description='Top-level namespace'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'ekf_params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('minibot_nav'), 'params', 'ekf.yaml']),
            description='Full path to the parameters file of the EKF'
        ),
        ekf,
        transition(Transition.TRANSITION_CONFIGURE),
        RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=ekf,
                start_state='configuring',
                goal_state='inactive',
                entities=[transition(Transition.TRANSITION_ACTIVATE)],
            )
        ),
    ])
