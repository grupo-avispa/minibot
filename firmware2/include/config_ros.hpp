// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/**
 * @file config_ros.hpp
 * @brief ROS 2 configuration of the micro-ROS node: domain, names, frames and periods.
 */

#ifndef CONFIG_ROS_HPP
#define CONFIG_ROS_HPP

#include <cstddef>
#include <cstdint>

/**
 * @defgroup RosConfig ROS 2 configuration
 * @{
 */

/// ROS 2 Domain ID for network isolation (0-232).
inline constexpr uint32_t ROS_DOMAIN_ID = 11;

/// ROS 2 node name.
inline constexpr char ROS_NODE_NAME[] = "minibot";

/// Topic where the LaserScan is published.
inline constexpr char SCAN_TOPIC[] = "/scan";

/// Topic where the wheel odometry is published.
inline constexpr char ODOM_TOPIC[] = "/odom";

/// Topic where the raw IMU data is published.
inline constexpr char IMU_TOPIC[] = "/imu/data_raw";

/// Topic where the odom to base_link transform is published.
inline constexpr char TF_TOPIC[] = "/tf";

/// Topic where the velocity commands are received.
inline constexpr char CMD_VEL_TOPIC[] = "/cmd_vel";

/// Bytes reserved for the frame_id of the geometry_msgs/TwistStamped received on `/cmd_vel`.
/// A command with a longer frame_id cannot be deserialized and is dropped.
inline constexpr size_t CMD_VEL_FRAME_CAPACITY = 64;

/// Odometry frame, parent of the base frame.
inline constexpr char ODOM_FRAME[] = "odom";

/// Base frame of the robot.
inline constexpr char BASE_FRAME[] = "base_link";

/// Frame of the LIDAR measurements. It must match the URDF.
inline constexpr char LASER_FRAME[] = "laser_link";

/// Frame of the IMU measurements. It must match the URDF.
inline constexpr char IMU_FRAME[] = "imu_link";

/// Period of the odometry and TF publication in milliseconds.
inline constexpr uint32_t ODOM_PERIOD_MS = 50;

/// Period of the IMU publication in milliseconds.
inline constexpr uint32_t IMU_PERIOD_MS = 20;

/// Time added to the stamp of the TF in milliseconds.
///
/// The transform is stamped slightly in the future so consumers can interpolate it despite the
/// latency of the WiFi link.
inline constexpr int64_t TF_STAMP_OFFSET_MS = 140;

/// Period between two time synchronizations with the Agent in milliseconds.
inline constexpr int64_t TIME_SYNC_PERIOD_MS = 60000;

/// Period between two pings to the Agent in milliseconds.
inline constexpr int64_t AGENT_PING_PERIOD_MS = 1000;

/// Number of consecutive failed pings after which the Agent is considered lost.
inline constexpr int AGENT_MAX_FAILED_PINGS = 3;

/// Stack size in bytes of the micro-ROS task. micro-ROS needs a large stack.
inline constexpr uint32_t MICRO_ROS_TASK_STACK = 16384;

/// FreeRTOS priority of the micro-ROS task.
inline constexpr uint32_t MICRO_ROS_TASK_PRIORITY = 5;

/// CPU core of the micro-ROS task. The other core handles the WiFi.
inline constexpr int MICRO_ROS_TASK_CORE = 1;

/// Variance of the x and y position of the odometry in m^2.
inline constexpr double ODOM_POSE_XY_VARIANCE = 1e-3;

/// Variance of the yaw of the odometry in rad^2.
inline constexpr double ODOM_POSE_YAW_VARIANCE = 1e-2;

/// Variance of the linear velocity of the odometry in (m/s)^2.
inline constexpr double ODOM_TWIST_LINEAR_VARIANCE = 1e-3;

/// Variance of the angular velocity of the odometry in (rad/s)^2.
inline constexpr double ODOM_TWIST_ANGULAR_VARIANCE = 1e-2;

/// Variance used for the quantities the odometry does not measure.
inline constexpr double ODOM_UNMEASURED_VARIANCE = 1e6;

/** @} */

#endif  // CONFIG_ROS_HPP
