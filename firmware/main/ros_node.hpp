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
 * @file ros_node.hpp
 * @brief micro-ROS node of the Minibot: publishes the sensors and receives velocity commands.
 */

#ifndef ROS_NODE_HPP
#define ROS_NODE_HPP

#include <geometry_msgs/msg/transform_stamped.h>
#include <geometry_msgs/msg/twist_stamped.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <tf2_msgs/msg/tf_message.h>

#include "bmi160.hpp"
#include "config_ros.hpp"
#include "diff_base.hpp"
#include "scan_assembler.hpp"
#include "xiaomi_lidar.hpp"

/**
 * @brief Publishes /scan, /odom, /tf and /imu/data_raw and subscribes to /cmd_vel.
 *
 * run() keeps the connection with the micro-ROS Agent: it creates the ROS entities when the
 * Agent answers and destroys them, stopping the robot, when it is lost.
 */
class RosNode
{
public:
  /**
   * @brief Stores the devices of the robot.
   *
   * @param base Differential base. It must outlive the node.
   * @param lidar LIDAR. It must outlive the node.
   * @param imu IMU, or nullptr if it is not available. It must outlive the node.
   */
  RosNode(DiffBase & base, XiaomiLidar & lidar, Bmi160 * imu);

  RosNode(const RosNode &) = delete;
  RosNode & operator=(const RosNode &) = delete;
  RosNode(RosNode &&) = delete;
  RosNode & operator=(RosNode &&) = delete;

  /**
   * @brief Entry point of the FreeRTOS task of the node. It never returns.
   *
   * @param arg The RosNode that owns the task.
   */
  static void taskEntry(void * arg);

private:
  /**
   * @brief Connection state with the Agent.
   */
  enum class State
  {
    /** @brief Waiting for the Agent to answer. */
    WAITING_AGENT,
    /** @brief The Agent answered and the entities must be created. */
    AGENT_AVAILABLE,
    /** @brief The entities exist and the Agent is reachable. */
    CONNECTED,
    /** @brief The Agent was lost and the entities must be destroyed. */
    DISCONNECTED,
  };

  /**
   * @brief Runs the connection state machine forever.
   */
  void run();

  /**
   * @brief Creates the micro-ROS context, the node, the publishers, the subscription, the
   *        timers and the executor.
   *
   * @return True if everything was created.
   */
  bool createEntities();

  /**
   * @brief Destroys everything createEntities() created.
   */
  void destroyEntities();

  /**
   * @brief One iteration of the connected state: LIDAR scan, callbacks and Agent check.
   *
   * @return False if the Agent was lost.
   */
  bool spinConnected();

  /**
   * @brief Drops the pending LIDAR revolution while there is no connection.
   */
  void discardLidarData();

  /**
   * @brief Synchronizes the clock with the Agent.
   */
  void syncTime();

  /**
   * @brief Stops the robot if the last velocity command is older than `CMD_VEL_TIMEOUT_MS`.
   */
  void stopIfCommandIsStale();

  /**
   * @brief Logs a warning if a call to micro-ROS took too long, as it blocks the whole loop.
   *
   * @param what Name of the call.
   * @param start_us Time the call started, in the esp_timer clock.
   */
  void logIfSlow(const char * what, int64_t start_us);

  /**
   * @brief Fills and publishes the LaserScan from a complete revolution.
   */
  void publishScan();

  /**
   * @brief Updates the odometry and publishes /odom and /tf.
   */
  void publishOdometry();

  /**
   * @brief Reads the IMU and publishes /imu/data_raw.
   */
  void publishImu();

  /**
   * @brief Fills the constant fields of the messages.
   */
  void initMessages();

  /**
   * @brief Callback of the odometry timer.
   *
   * @param timer Timer that triggered the callback.
   * @param last_call_time Time of the previous call (unused).
   * @param user_data Opaque user data (unused).
   */
  static void odometryTimerCallback(rcl_timer_t * timer, int64_t last_call_time,
                                    uintptr_t user_data);

  /**
   * @brief Callback of the IMU timer.
   *
   * @param timer Timer that triggered the callback.
   * @param last_call_time Time of the previous call (unused).
   * @param user_data Opaque user data (unused).
   */
  static void imuTimerCallback(rcl_timer_t * timer, int64_t last_call_time, uintptr_t user_data);

  /**
   * @brief Callback of the /cmd_vel subscription.
   *
   * @param message Received geometry_msgs/TwistStamped.
   */
  static void cmdVelCallback(const void * message);

  /**
   * @brief Current time of the Agent in nanoseconds.
   *
   * @return The epoch time, valid after a time synchronization.
   */
  static int64_t nowNs();

  /**
   * @brief Writes a time in nanoseconds into a message stamp.
   *
   * @param time_ns Time in nanoseconds.
   * @param stamp Stamp to fill.
   */
  static void setStamp(int64_t time_ns, builtin_interfaces__msg__Time & stamp);

  /** @brief The only node of the firmware, used by the C callbacks. */
  static RosNode * instance_;

  /** @brief Differential base. */
  DiffBase & base_;
  /** @brief LIDAR. */
  XiaomiLidar & lidar_;
  /** @brief IMU, or nullptr. */
  Bmi160 * imu_;
  /** @brief Number of consecutive failed IMU reads. */
  int imu_failed_reads_ = 0;
  /** @brief Time of the last non-zero velocity command, in the esp_timer clock (microseconds). */
  int64_t last_cmd_vel_us_ = 0;
  /** @brief True while the robot runs a non-zero velocity command. */
  bool command_active_ = false;
  /** @brief Last revolution received from the LIDAR, until it is published. */
  XiaomiLidar::CompletedScan completed_scan_;

  /** @brief Connection state. */
  State state_ = State::WAITING_AGENT;
  /** @brief Time of the last Agent ping in microseconds. */
  int64_t last_ping_us_ = 0;
  /** @brief Time of the last time synchronization in microseconds. */
  int64_t last_sync_us_ = 0;
  /** @brief Number of consecutive failed pings. */
  int failed_pings_ = 0;

  /** @brief Allocator of the micro-ROS objects. */
  rcl_allocator_t allocator_;
  /** @brief Initialization options, with the Agent address. */
  rcl_init_options_t init_options_;
  /** @brief Support structure (context and clock). */
  rclc_support_t support_;
  /** @brief ROS node. */
  rcl_node_t node_;
  /** @brief Executor of the timers and the subscription. */
  rclc_executor_t executor_;
  /** @brief Publisher of the LaserScan. */
  rcl_publisher_t scan_publisher_;
  /** @brief Publisher of the odometry. */
  rcl_publisher_t odom_publisher_;
  /** @brief Publisher of the transforms. */
  rcl_publisher_t tf_publisher_;
  /** @brief Publisher of the IMU data. */
  rcl_publisher_t imu_publisher_;
  /** @brief Subscription to the velocity commands. */
  rcl_subscription_t cmd_vel_subscription_;
  /** @brief Timer of the odometry publication. */
  rcl_timer_t odom_timer_;
  /** @brief Timer of the IMU publication. */
  rcl_timer_t imu_timer_;

  /** @brief LaserScan message, reused on every publication. */
  sensor_msgs__msg__LaserScan scan_msg_;
  /** @brief Ranges of the LaserScan message. */
  float scan_ranges_[ScanAssembler::SAMPLES_PER_REVOLUTION];
  /** @brief Odometry message, reused on every publication. */
  nav_msgs__msg__Odometry odom_msg_;
  /** @brief TF message with a single transform. */
  tf2_msgs__msg__TFMessage tf_msg_;
  /** @brief The transform of the TF message. */
  geometry_msgs__msg__TransformStamped tf_transform_;
  /** @brief IMU message, reused on every publication. */
  sensor_msgs__msg__Imu imu_msg_;
  /** @brief Received velocity command. */
  geometry_msgs__msg__TwistStamped cmd_vel_msg_;
  /** @brief Storage of the frame_id of the received command, which the message only points to. */
  char cmd_vel_frame_[CMD_VEL_FRAME_CAPACITY];
};

#endif  // ROS_NODE_HPP
