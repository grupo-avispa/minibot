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
 * @file diff_base.cpp
 * @brief Implementation of the differential drive base.
 */

#include "diff_base.hpp"

#include <cmath>

#include "esp_timer.h"

namespace
{

/// Speeds below this value in rad/s are considered zero.
constexpr float ZERO_SPEED_EPSILON = 1e-6f;

/// Value of pi.
constexpr float PI = 3.14159265358979f;

/**
 * @brief Wraps an angle to the range [-pi, pi].
 *
 * @param angle Angle in radians.
 * @return The wrapped angle.
 */
float wrapAngle(float angle)
{
  while (angle > PI)
  {
    angle -= 2.0f * PI;
  }
  while (angle < -PI)
  {
    angle += 2.0f * PI;
  }
  return angle;
}

}  // namespace

DiffBase::DiffBase(const Config & config)
    : config_(config), left_motor_(config.left), right_motor_(config.right)
{
}

void DiffBase::start()
{
  left_motor_.start();
  right_motor_.start();
  last_left_count_ = left_motor_.pulseCount();
  last_right_count_ = right_motor_.pulseCount();
}

float DiffBase::limitWheelSpeed(float wheel_speed_rad_s) const
{
  const float magnitude = std::fabs(wheel_speed_rad_s);
  if (magnitude < ZERO_SPEED_EPSILON)
  {
    return 0.0f;
  }
  const float max_speed = config_.max_speed_mps / config_.wheel_radius_m;
  const float min_speed = config_.min_speed_mps / config_.wheel_radius_m;
  const float limited = std::fmin(std::fmax(magnitude, min_speed), max_speed);
  return std::copysign(limited, wheel_speed_rad_s);
}

int DiffBase::toTicksPerPeriod(float wheel_speed_rad_s) const
{
  const float period_s = static_cast<float>(config_.left.pid_period_ms) / 1000.0f;
  const float revolutions = wheel_speed_rad_s * period_s / (2.0f * PI);
  return static_cast<int>(
      std::lround(revolutions * static_cast<float>(config_.ticks_per_revolution)));
}

void DiffBase::setVelocity(float linear, float angular)
{
  // Wheel angular speeds: w_left = (v - w * L / 2) / R, w_right = (v + w * L / 2) / R.
  const float half_axis = config_.axis_length_m / 2.0f;
  const float left_speed = limitWheelSpeed((linear - angular * half_axis) / config_.wheel_radius_m);
  const float right_speed =
      limitWheelSpeed((linear + angular * half_axis) / config_.wheel_radius_m);

  const int left_ticks = toTicksPerPeriod(left_speed);
  const int right_ticks = toTicksPerPeriod(right_speed);
  left_motor_.setTarget(config_.left_inverted ? -left_ticks : left_ticks);
  right_motor_.setTarget(config_.right_inverted ? -right_ticks : right_ticks);
}

void DiffBase::stop()
{
  left_motor_.stop();
  right_motor_.stop();
}

void DiffBase::updateOdometry()
{
  const int left_count = left_motor_.pulseCount();
  const int right_count = right_motor_.pulseCount();
  const int64_t now_us = esp_timer_get_time();

  // Counts are in the electrical frame of each motor: bring them to the robot frame.
  const int left_delta = left_count - last_left_count_;
  const int right_delta = right_count - last_right_count_;
  last_left_count_ = left_count;
  last_right_count_ = right_count;
  const float left_ticks = static_cast<float>(config_.left_inverted ? -left_delta : left_delta);
  const float right_ticks = static_cast<float>(config_.right_inverted ? -right_delta : right_delta);

  const float meters_per_tick =
      2.0f * PI * config_.wheel_radius_m / static_cast<float>(config_.ticks_per_revolution);
  const float left_distance = left_ticks * meters_per_tick;
  const float right_distance = right_ticks * meters_per_tick;
  const float distance = (left_distance + right_distance) / 2.0f;
  const float rotation = (right_distance - left_distance) / config_.axis_length_m;

  // The movement is integrated along the mean heading of the interval.
  pose_.x += distance * std::cos(pose_.theta + rotation / 2.0f);
  pose_.y += distance * std::sin(pose_.theta + rotation / 2.0f);
  pose_.theta = wrapAngle(pose_.theta + rotation);

  if (last_update_us_ != 0)
  {
    const float elapsed_s = static_cast<float>(now_us - last_update_us_) / 1e6f;
    if (elapsed_s > 0.0f)
    {
      velocity_.linear = distance / elapsed_s;
      velocity_.angular = rotation / elapsed_s;
    }
  }
  last_update_us_ = now_us;
}
