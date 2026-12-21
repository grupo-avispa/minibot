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
 * @file ros_node.cpp
 * @brief Implementation of the micro-ROS node of the Minibot.
 */

#include "ros_node.hpp"

#include <cmath>
#include <cstring>

#include <rmw_microros/rmw_microros.h>

#include "config_imu.hpp"
#include "config_lidar.hpp"
#include "config_ros.hpp"
#include "config_transport.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace
{

/// Log tag of the node.
constexpr char TAG[] = "ros_node";

/// Timeout of each ping to the Agent in milliseconds.
constexpr int PING_TIMEOUT_MS = 100;

/// Timeout of the time synchronization in milliseconds.
constexpr int SYNC_TIMEOUT_MS = 1000;

/// A call to micro-ROS that takes longer than this is logged (microseconds).
constexpr int64_t SLOW_CALL_US = 50000;

/// Time to wait for a LIDAR chunk before spinning the executor.
constexpr TickType_t LIDAR_WAIT_TICKS = pdMS_TO_TICKS(10);

/// Time between two attempts to find the Agent.
constexpr TickType_t RECONNECT_DELAY_TICKS = pdMS_TO_TICKS(500);

/// Number of handles of the executor: two timers and one subscription.
constexpr size_t EXECUTOR_HANDLES = 3;

/// Minimum range of the LIDAR in meters.
constexpr float LIDAR_RANGE_MIN_M = 0.1f;

/// Samples the scan is turned by, so the front of the robot is at 0 degrees.
constexpr size_t LIDAR_FRONT_OFFSET_SAMPLES = static_cast<size_t>(
    LIDAR_FRONT_ANGLE_DEG * ScanAssembler::SAMPLES_PER_REVOLUTION / 360.0f + 0.5f);

/// Maximum range of the LIDAR in meters (8 m in the datasheet of the Delta-2A). The distances
/// beyond it are noise and are published as invalid.
constexpr float LIDAR_RANGE_MAX_M = 8.0f;

/// Number of consecutive failed IMU reads between two warnings.
constexpr int IMU_READ_FAILURES_BETWEEN_WARNINGS = 250;

/// Value of pi.
constexpr float PI = 3.14159265358979f;

/// Index of the x variance in the diagonal of a 6x6 covariance matrix.
constexpr size_t COVARIANCE_STRIDE = 7;

/**
 * @brief Discards the result of a call that cannot be handled, such as a publication or a cleanup.
 *
 * A cast to void does not silence the unused result warning of the rcl functions.
 *
 * @param result Return code of the call.
 */
void ignoreResult(rcl_ret_t result)
{
  (void)result;
}

/**
 * @brief Checks the result of a call that must succeed to keep the node alive.
 *
 * @param result Return code of the call.
 * @param what Description of the call, for the log.
 * @return True if the call succeeded.
 */
bool succeeded(rcl_ret_t result, const char * what)
{
  if (result != RCL_RET_OK)
  {
    ESP_LOGE(TAG, "%s failed (%d)", what, static_cast<int>(result));
    return false;
  }
  return true;
}

}  // namespace

RosNode * RosNode::instance_ = nullptr;

RosNode::RosNode(DiffBase & base, XiaomiLidar & lidar, Bmi160 * imu)
    : base_(base), lidar_(lidar), imu_(imu)
{
  instance_ = this;
  initMessages();
}

void RosNode::taskEntry(void * arg)
{
  static_cast<RosNode *>(arg)->run();
}

void RosNode::initMessages()
{
  std::memset(&scan_msg_, 0, sizeof(scan_msg_));
  scan_msg_.header.frame_id.data = const_cast<char *>(LASER_FRAME);
  scan_msg_.header.frame_id.size = std::strlen(LASER_FRAME);
  scan_msg_.header.frame_id.capacity = scan_msg_.header.frame_id.size + 1;
  scan_msg_.angle_min = 0.0f;
  scan_msg_.angle_increment = 2.0f * PI / ScanAssembler::SAMPLES_PER_REVOLUTION;
  scan_msg_.angle_max = scan_msg_.angle_increment * (ScanAssembler::SAMPLES_PER_REVOLUTION - 1);
  scan_msg_.range_min = LIDAR_RANGE_MIN_M;
  scan_msg_.range_max = LIDAR_RANGE_MAX_M;
  scan_msg_.ranges.data = scan_ranges_;
  scan_msg_.ranges.size = ScanAssembler::SAMPLES_PER_REVOLUTION;
  scan_msg_.ranges.capacity = ScanAssembler::SAMPLES_PER_REVOLUTION;

  std::memset(&odom_msg_, 0, sizeof(odom_msg_));
  odom_msg_.header.frame_id.data = const_cast<char *>(ODOM_FRAME);
  odom_msg_.header.frame_id.size = std::strlen(ODOM_FRAME);
  odom_msg_.header.frame_id.capacity = odom_msg_.header.frame_id.size + 1;
  odom_msg_.child_frame_id.data = const_cast<char *>(BASE_FRAME);
  odom_msg_.child_frame_id.size = std::strlen(BASE_FRAME);
  odom_msg_.child_frame_id.capacity = odom_msg_.child_frame_id.size + 1;
  // The odometry measures x, y and yaw, and the forward and angular speeds.
  for (size_t i = 0; i < 6; ++i)
  {
    odom_msg_.pose.covariance[i * COVARIANCE_STRIDE] = ODOM_UNMEASURED_VARIANCE;
    odom_msg_.twist.covariance[i * COVARIANCE_STRIDE] = ODOM_UNMEASURED_VARIANCE;
  }
  odom_msg_.pose.covariance[0] = ODOM_POSE_XY_VARIANCE;
  odom_msg_.pose.covariance[COVARIANCE_STRIDE] = ODOM_POSE_XY_VARIANCE;
  odom_msg_.pose.covariance[5 * COVARIANCE_STRIDE] = ODOM_POSE_YAW_VARIANCE;
  odom_msg_.twist.covariance[0] = ODOM_TWIST_LINEAR_VARIANCE;
  odom_msg_.twist.covariance[5 * COVARIANCE_STRIDE] = ODOM_TWIST_ANGULAR_VARIANCE;

  std::memset(&tf_transform_, 0, sizeof(tf_transform_));
  tf_transform_.header.frame_id.data = const_cast<char *>(ODOM_FRAME);
  tf_transform_.header.frame_id.size = std::strlen(ODOM_FRAME);
  tf_transform_.header.frame_id.capacity = tf_transform_.header.frame_id.size + 1;
  tf_transform_.child_frame_id.data = const_cast<char *>(BASE_FRAME);
  tf_transform_.child_frame_id.size = std::strlen(BASE_FRAME);
  tf_transform_.child_frame_id.capacity = tf_transform_.child_frame_id.size + 1;
  tf_msg_.transforms.data = &tf_transform_;
  tf_msg_.transforms.size = 1;
  tf_msg_.transforms.capacity = 1;

  std::memset(&imu_msg_, 0, sizeof(imu_msg_));
  imu_msg_.header.frame_id.data = const_cast<char *>(IMU_FRAME);
  imu_msg_.header.frame_id.size = std::strlen(IMU_FRAME);
  imu_msg_.header.frame_id.capacity = imu_msg_.header.frame_id.size + 1;
  // The sensor does not estimate the orientation (REP 145).
  imu_msg_.orientation_covariance[0] = -1.0;
  for (size_t i = 0; i < 3; ++i)
  {
    imu_msg_.angular_velocity_covariance[i * 4] = IMU_GYRO_VARIANCE;
    imu_msg_.linear_acceleration_covariance[i * 4] = IMU_ACCEL_VARIANCE;
  }

  // The micro-ROS deserializer writes the frame_id into this buffer: a longer one is rejected.
  std::memset(&cmd_vel_msg_, 0, sizeof(cmd_vel_msg_));
  std::memset(cmd_vel_frame_, 0, sizeof(cmd_vel_frame_));
  cmd_vel_msg_.header.frame_id.data = cmd_vel_frame_;
  cmd_vel_msg_.header.frame_id.capacity = sizeof(cmd_vel_frame_);
}

int64_t RosNode::nowNs()
{
  return rmw_uros_epoch_nanos();
}

void RosNode::setStamp(int64_t time_ns, builtin_interfaces__msg__Time & stamp)
{
  stamp.sec = static_cast<int32_t>(time_ns / 1000000000LL);
  stamp.nanosec = static_cast<uint32_t>(time_ns % 1000000000LL);
}

void RosNode::run()
{
  allocator_ = rcl_get_default_allocator();
  init_options_ = rcl_get_zero_initialized_init_options();
  if (!succeeded(rcl_init_options_init(&init_options_, allocator_), "rcl_init_options_init") ||
      !succeeded(rcl_init_options_set_domain_id(&init_options_, ROS_DOMAIN_ID), "set_domain_id"))
  {
    vTaskDelete(nullptr);
  }

  rmw_init_options_t * rmw_options = rcl_init_options_get_rmw_init_options(&init_options_);
  if (AGENT_DISCOVERY && rmw_uros_discover_agent(rmw_options) == RMW_RET_OK)
  {
    ESP_LOGI(TAG, "micro-ROS Agent found by discovery");
  }
  else
  {
    ESP_LOGW(TAG, "Using the Agent at %s:%s", AGENT_IP, AGENT_PORT);
    if (rmw_uros_options_set_udp_address(AGENT_IP, AGENT_PORT, rmw_options) != RMW_RET_OK)
    {
      ESP_LOGE(TAG, "Cannot set the Agent address");
      vTaskDelete(nullptr);
    }
  }

  while (true)
  {
    switch (state_)
    {
      case State::WAITING_AGENT:
        discardLidarData();
        if (rmw_uros_ping_agent_options(PING_TIMEOUT_MS, 1, rmw_options) == RMW_RET_OK)
        {
          state_ = State::AGENT_AVAILABLE;
        }
        else
        {
          // The Agent may start later or change its address: look for it again.
          if (AGENT_DISCOVERY && rmw_uros_discover_agent(rmw_options) == RMW_RET_OK)
          {
            ESP_LOGI(TAG, "micro-ROS Agent found by discovery");
          }
          vTaskDelay(RECONNECT_DELAY_TICKS);
        }
        break;
      case State::AGENT_AVAILABLE:
        if (createEntities())
        {
          ESP_LOGI(TAG, "Connected to the micro-ROS Agent");
          state_ = State::CONNECTED;
        }
        else
        {
          destroyEntities();
          state_ = State::WAITING_AGENT;
        }
        break;
      case State::CONNECTED:
        if (!spinConnected())
        {
          state_ = State::DISCONNECTED;
        }
        break;
      case State::DISCONNECTED:
        ESP_LOGW(TAG, "Agent lost: stopping the robot and recreating the entities");
        base_.stop();
        destroyEntities();
        state_ = State::WAITING_AGENT;
        break;
    }
  }
}

bool RosNode::createEntities()
{
  const int64_t now_us = esp_timer_get_time();
  last_ping_us_ = now_us;
  last_sync_us_ = now_us;
  failed_pings_ = 0;

  const bool created =
      succeeded(rclc_support_init_with_options(&support_, 0, nullptr, &init_options_, &allocator_),
                "support init") &&
      succeeded(rclc_node_init_default(&node_, ROS_NODE_NAME, "", &support_), "node init") &&
      // The scan does not fit in the single buffer of a best effort stream: it is sent reliably.
      succeeded(rclc_publisher_init_default(
                    &scan_publisher_, &node_,
                    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), SCAN_TOPIC),
                "scan publisher") &&
      succeeded(rclc_publisher_init_default(&odom_publisher_, &node_,
                                            ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
                                            ODOM_TOPIC),
                "odom publisher") &&
      succeeded(rclc_publisher_init_default(&tf_publisher_, &node_,
                                            ROSIDL_GET_MSG_TYPE_SUPPORT(tf2_msgs, msg, TFMessage),
                                            TF_TOPIC),
                "tf publisher") &&
      succeeded(rclc_publisher_init_default(&imu_publisher_, &node_,
                                            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
                                            IMU_TOPIC),
                "imu publisher") &&
      succeeded(rclc_subscription_init_default(
                    &cmd_vel_subscription_, &node_,
                    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, TwistStamped), CMD_VEL_TOPIC),
                "cmd_vel subscription") &&
      succeeded(rclc_timer_init_default2(&odom_timer_, &support_, RCL_MS_TO_NS(ODOM_PERIOD_MS),
                                         &RosNode::odometryTimerCallback, true),
                "odometry timer") &&
      succeeded(rclc_timer_init_default2(&imu_timer_, &support_, RCL_MS_TO_NS(IMU_PERIOD_MS),
                                         &RosNode::imuTimerCallback, true),
                "imu timer") &&
      succeeded(rclc_executor_init(&executor_, &support_.context, EXECUTOR_HANDLES, &allocator_),
                "executor init") &&
      succeeded(rclc_executor_add_subscription(&executor_, &cmd_vel_subscription_, &cmd_vel_msg_,
                                               &RosNode::cmdVelCallback, ON_NEW_DATA),
                "executor subscription") &&
      succeeded(rclc_executor_add_timer(&executor_, &odom_timer_), "executor odom timer") &&
      succeeded(rclc_executor_add_timer(&executor_, &imu_timer_), "executor imu timer");
  if (created)
  {
    syncTime();
  }
  return created;
}

void RosNode::destroyEntities()
{
  // Without waiting for the Agent, which may not be there.
  rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support_.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  ignoreResult(rclc_executor_fini(&executor_));
  ignoreResult(rcl_timer_fini(&imu_timer_));
  ignoreResult(rcl_timer_fini(&odom_timer_));
  ignoreResult(rcl_subscription_fini(&cmd_vel_subscription_, &node_));
  ignoreResult(rcl_publisher_fini(&imu_publisher_, &node_));
  ignoreResult(rcl_publisher_fini(&tf_publisher_, &node_));
  ignoreResult(rcl_publisher_fini(&odom_publisher_, &node_));
  ignoreResult(rcl_publisher_fini(&scan_publisher_, &node_));
  ignoreResult(rcl_node_fini(&node_));
  ignoreResult(rclc_support_fini(&support_));
}

void RosNode::discardLidarData()
{
  XiaomiLidar::CompletedScan stale;
  lidar_.receiveScan(stale, 0);
}

void RosNode::syncTime()
{
  if (rmw_uros_sync_session(SYNC_TIMEOUT_MS) != RMW_RET_OK)
  {
    ESP_LOGW(TAG, "Time synchronization with the Agent failed");
  }
  last_sync_us_ = esp_timer_get_time();
}

bool RosNode::spinConnected()
{
  if (lidar_.receiveScan(completed_scan_, LIDAR_WAIT_TICKS))
  {
    publishScan();
  }
  const int64_t spin_start_us = esp_timer_get_time();
  ignoreResult(rclc_executor_spin_some(&executor_, 1));
  logIfSlow("spin_some", spin_start_us);
  stopIfCommandIsStale();

  const int64_t now_us = esp_timer_get_time();
  if (now_us - last_sync_us_ > TIME_SYNC_PERIOD_MS * 1000)
  {
    syncTime();
  }
  if (now_us - last_ping_us_ > AGENT_PING_PERIOD_MS * 1000)
  {
    last_ping_us_ = now_us;
    failed_pings_ = (rmw_uros_ping_agent(PING_TIMEOUT_MS, 1) == RMW_RET_OK) ? 0 : failed_pings_ + 1;
    if (failed_pings_ >= AGENT_MAX_FAILED_PINGS)
    {
      return false;
    }
  }
  return true;
}

void RosNode::publishScan()
{
  // The revolution may have waited for the network, so the stamp comes from the time it was
  // completed. By convention the stamp of a scan is the instant of its first measurement. It is
  // also the safest one: the TF of that instant has already arrived (the TF crosses the WiFi
  // with up to 100 ms of jitter), while the one of the middle of the revolution was missing for
  // 4% of the scans.
  const int64_t age_us = esp_timer_get_time() - completed_scan_.completed_us;
  const int64_t revolution_us = static_cast<int64_t>(completed_scan_.seconds * 1e6f);
  setStamp(nowNs() - (age_us + revolution_us) * 1000, scan_msg_.header.stamp);
  scan_msg_.scan_time = completed_scan_.seconds;
  scan_msg_.time_increment = scan_msg_.scan_time / ScanAssembler::SAMPLES_PER_REVOLUTION;

  // The LIDAR turns clockwise while ROS angles grow counter-clockwise: the samples are mirrored.
  // The sensor does not look to the front of the robot at its zero: the scan is turned so that
  // sample 0 points to the front.
  const ScanAssembler::Scan & scan = completed_scan_.distances;
  constexpr size_t SAMPLES = ScanAssembler::SAMPLES_PER_REVOLUTION;
  for (size_t i = 0; i < SAMPLES; ++i)
  {
    const size_t source = (SAMPLES - (i + LIDAR_FRONT_OFFSET_SAMPLES) % SAMPLES) % SAMPLES;
    const float range = static_cast<float>(scan[source]) * xiaomi::METERS_PER_DISTANCE_UNIT;
    scan_ranges_[i] = (range <= LIDAR_RANGE_MAX_M) ? range : 0.0f;
  }
  const int64_t publish_start_us = esp_timer_get_time();
  // A confirmation that does not arrive in time is reported as an error, but the scan was sent.
  ignoreResult(rcl_publish(&scan_publisher_, &scan_msg_, nullptr));
  logIfSlow("scan publication", publish_start_us);
}

void RosNode::stopIfCommandIsStale()
{
  if (command_active_ && esp_timer_get_time() - last_cmd_vel_us_ > CMD_VEL_TIMEOUT_MS * 1000)
  {
    base_.setVelocity(0.0f, 0.0f);
    command_active_ = false;
    ESP_LOGW(TAG, "No /cmd_vel for %lld ms: the robot stops",
             static_cast<long long>(CMD_VEL_TIMEOUT_MS));
  }
}

void RosNode::logIfSlow(const char * what, int64_t start_us)
{
  const int64_t elapsed_us = esp_timer_get_time() - start_us;
  if (elapsed_us > SLOW_CALL_US)
  {
    ESP_LOGW(TAG, "Slow %s: %lld ms", what, static_cast<long long>(elapsed_us / 1000));
  }
}

void RosNode::publishOdometry()
{
  base_.updateOdometry();
  const Pose2D pose = base_.pose();
  const Velocity2D velocity = base_.velocity();
  const int64_t now_ns = nowNs();
  const float sin_half_yaw = std::sin(pose.theta / 2.0f);
  const float cos_half_yaw = std::cos(pose.theta / 2.0f);

  setStamp(now_ns, odom_msg_.header.stamp);
  odom_msg_.pose.pose.position.x = pose.x;
  odom_msg_.pose.pose.position.y = pose.y;
  odom_msg_.pose.pose.orientation.z = sin_half_yaw;
  odom_msg_.pose.pose.orientation.w = cos_half_yaw;
  odom_msg_.twist.twist.linear.x = velocity.linear;
  odom_msg_.twist.twist.angular.z = velocity.angular;
  ignoreResult(rcl_publish(&odom_publisher_, &odom_msg_, nullptr));

  setStamp(now_ns, tf_transform_.header.stamp);
  tf_transform_.transform.translation.x = pose.x;
  tf_transform_.transform.translation.y = pose.y;
  tf_transform_.transform.rotation.z = sin_half_yaw;
  tf_transform_.transform.rotation.w = cos_half_yaw;
  ignoreResult(rcl_publish(&tf_publisher_, &tf_msg_, nullptr));
}

void RosNode::publishImu()
{
  Bmi160::Sample sample;
  if (imu_ == nullptr)
  {
    return;
  }
  if (!imu_->read(sample))
  {
    if (++imu_failed_reads_ % IMU_READ_FAILURES_BETWEEN_WARNINGS == 1)
    {
      ESP_LOGW(TAG, "Cannot read the IMU (%d consecutive failures)", imu_failed_reads_);
    }
    return;
  }
  imu_failed_reads_ = 0;
  setStamp(nowNs(), imu_msg_.header.stamp);
  imu_msg_.linear_acceleration.x = sample.acceleration[0];
  imu_msg_.linear_acceleration.y = sample.acceleration[1];
  imu_msg_.linear_acceleration.z = sample.acceleration[2];
  imu_msg_.angular_velocity.x = sample.angular_velocity[0];
  imu_msg_.angular_velocity.y = sample.angular_velocity[1];
  imu_msg_.angular_velocity.z = sample.angular_velocity[2];
  ignoreResult(rcl_publish(&imu_publisher_, &imu_msg_, nullptr));
}

void RosNode::odometryTimerCallback(rcl_timer_t * timer, int64_t last_call_time,
                                    uintptr_t user_data)
{
  (void)last_call_time;
  (void)user_data;
  if (timer != nullptr)
  {
    instance_->publishOdometry();
  }
}

void RosNode::imuTimerCallback(rcl_timer_t * timer, int64_t last_call_time, uintptr_t user_data)
{
  (void)last_call_time;
  (void)user_data;
  if (timer != nullptr)
  {
    instance_->publishImu();
  }
}

void RosNode::cmdVelCallback(const void * message)
{
  const auto * command = static_cast<const geometry_msgs__msg__TwistStamped *>(message);
  const float linear = static_cast<float>(command->twist.linear.x);
  const float angular = static_cast<float>(command->twist.angular.z);
  instance_->base_.setVelocity(linear, angular);
  instance_->last_cmd_vel_us_ = esp_timer_get_time();
  instance_->command_active_ = (linear != 0.0f || angular != 0.0f);
}
