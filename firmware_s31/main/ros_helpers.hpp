// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

/**
 * @file ros_helpers.hpp
 * @brief The small conversions between micronav's types and ROS messages that the two robot
 *        modules of the micro-ROS app need.
 *
 * Two things about micro-ROS that the rest of the code relies on:
 *   - It does not reserve the strings and sequences of a message: each one is given a buffer, with
 *     its capacity, before the message is used.
 *   - `size` greater than `capacity` corrupts memory with no error, so set_string() cuts the text.
 * The Nav2 module of micronav (microros/src/nav2_microros_module.cpp) does the same inside its own
 * file; these are the ones that the robot's side needs.
 */

#ifndef ROS_HELPERS_HPP
#define ROS_HELPERS_HPP

#include <algorithm>
#include <cstdint>
#include <cstring>

#include "esp_log.h"

#include <builtin_interfaces/msg/time.h>
#include <geometry_msgs/msg/pose.h>
#include <geometry_msgs/msg/quaternion.h>
#include <geometry_msgs/msg/transform.h>
#include <rcl/rcl.h>
#include <rosidl_runtime_c/string.h>

#include <micronav/nav/pose.hpp>
#include <micronav/protocol/protocol.hpp>

namespace minibot {

/// Gives a string the buffer it will live in.
inline void bind_string(rosidl_runtime_c__String& s, char* storage, std::size_t capacity) {
  s.data = storage;
  s.capacity = capacity;
  s.size = 0;
  storage[0] = '\0';
}

/// Copies text into a bound string, cutting it if it does not fit.
inline void set_string(rosidl_runtime_c__String& s, const char* text) {
  const std::size_t n = std::min(std::strlen(text), s.capacity - 1);
  std::memcpy(s.data, text, n);
  s.data[n] = '\0';
  s.size = n;
}

inline void set_stamp(builtin_interfaces__msg__Time& t, std::int64_t ns) {
  t.sec = static_cast<std::int32_t>(ns / 1000000000LL);
  t.nanosec = static_cast<std::uint32_t>(ns % 1000000000LL);
}

/// The time of a message in ns. A stamp that is 0 means "no stamp": the caller decides.
inline std::int64_t stamp_ns(const builtin_interfaces__msg__Time& t) {
  return static_cast<std::int64_t>(t.sec) * 1000000000LL + static_cast<std::int64_t>(t.nanosec);
}

/// A planar rotation as the quaternion of a ROS message (float64 there, float here).
inline void set_yaw(geometry_msgs__msg__Quaternion& q, float yaw) {
  const micronav::protocol::Quaternion r = micronav::protocol::yaw_to_quaternion(yaw);
  q.x = static_cast<double>(r.x);
  q.y = static_cast<double>(r.y);
  q.z = static_cast<double>(r.z);
  q.w = static_cast<double>(r.w);
}

inline void set_pose(geometry_msgs__msg__Pose& p, const micronav::nav::Pose2D& pose) {
  p.position.x = static_cast<double>(pose.x);
  p.position.y = static_cast<double>(pose.y);
  p.position.z = 0.0;
  set_yaw(p.orientation, pose.theta);
}

inline void set_transform(geometry_msgs__msg__Transform& t, const micronav::nav::Pose2D& pose) {
  t.translation.x = static_cast<double>(pose.x);
  t.translation.y = static_cast<double>(pose.y);
  t.translation.z = 0.0;
  set_yaw(t.rotation, pose.theta);
}

inline float yaw_of(const geometry_msgs__msg__Quaternion& q) {
  const micronav::protocol::Quaternion r{static_cast<float>(q.x), static_cast<float>(q.y),
                                         static_cast<float>(q.z), static_cast<float>(q.w)};
  return micronav::protocol::quaternion_to_yaw(r);
}

/// The fini functions of rcl must be called but their failure cannot be acted on: the session is
/// being closed. They are declared warn_unused_result, which a cast to void does not silence.
inline void ignore(rcl_ret_t /*result*/) {}

/// Logs a call of rcl that failed and says so; the loop of the app carries on.
inline bool succeeded(rcl_ret_t result, const char* tag, const char* what) {
  if (result != RCL_RET_OK) {
    ESP_LOGW(tag, "%s failed: %d", what, static_cast<int>(result));
    return false;
  }
  return true;
}

}  // namespace minibot

#endif  // ROS_HELPERS_HPP
