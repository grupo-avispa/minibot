// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

// The speed control of the wheels. See wheel_controller.hpp.

#include "minibot/wheel_controller.hpp"

#include <algorithm>
#include <cmath>

namespace minibot {

void WheelController::reset() noexcept {
  left_ = Wheel{};
  right_ = Wheel{};
}

float WheelController::wheel_duty(Wheel& wheel, float commanded, float measured,
                                  float dt) const noexcept {
  // The target follows the command no faster than the robot can accelerate without slipping.
  const float step = config_.max_acceleration * dt;
  wheel.target += std::clamp(commanded - wheel.target, -step, step);

  // A command of zero with the wheel nearly stopped is a brake: no duty, and no memory.
  if (commanded == 0.0f && std::fabs(wheel.target) < config_.stop_speed &&
      std::fabs(measured) < config_.stop_speed) {
    wheel.target = 0.0f;
    wheel.integral = 0.0f;
    return 0.0f;
  }

  const float error = wheel.target - measured;
  wheel.integral = std::clamp(wheel.integral + config_.ki * error * dt, -config_.max_integral,
                              config_.max_integral);
  float duty = wheel.target / config_.max_wheel_speed + config_.kp * error + wheel.integral;
  if (std::fabs(wheel.target) > config_.stop_speed && std::fabs(duty) < config_.min_duty) {
    duty = std::copysign(config_.min_duty, wheel.target);  // the motor would not turn below it
  }
  return std::clamp(duty, -1.0f, 1.0f);
}

WheelDuty WheelController::update(float v, float w, float left_speed, float right_speed,
                                  float dt) noexcept {
  const float half_track = 0.5f * config_.track_width;
  return WheelDuty{wheel_duty(left_, v - w * half_track, left_speed, dt),
                   wheel_duty(right_, v + w * half_track, right_speed, dt)};
}

}  // namespace minibot
