// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

// Wheel odometry of a differential robot. See wheel_odometry.hpp.

#include "minibot/wheel_odometry.hpp"

#include <cmath>

#include "micronav/nav/angles.hpp"

namespace minibot {

namespace nav = micronav::nav;

namespace {
constexpr float kTwoPi = 6.28318530717958647692f;
}  // namespace

void WheelOdometry::reset(const nav::Pose2D& pose) noexcept {
  pose_ = pose;
  v_ = 0.0f;
  w_ = 0.0f;
  started_ = false;
}

float WheelOdometry::wheel_distance(std::int32_t counts, float sign) const noexcept {
  return sign * static_cast<float>(counts) / geometry_.ticks_per_rev * kTwoPi *
         geometry_.wheel_radius;
}

nav::OdomSample WheelOdometry::update(std::int32_t left_count, std::int32_t right_count,
                                      std::uint64_t stamp_us) noexcept {
  if (started_ && stamp_us > last_stamp_us_) {
    // The difference of two absolute counters, in unsigned arithmetic: a wrap is not a jump.
    const auto d_left = static_cast<std::int32_t>(static_cast<std::uint32_t>(left_count) -
                                                  static_cast<std::uint32_t>(last_left_));
    const auto d_right = static_cast<std::int32_t>(static_cast<std::uint32_t>(right_count) -
                                                   static_cast<std::uint32_t>(last_right_));
    const float left = wheel_distance(d_left, geometry_.left_sign);
    const float right = wheel_distance(d_right, geometry_.right_sign);
    const float distance = 0.5f * (left + right);
    const float turn = (right - left) / geometry_.track_width;
    const float middle = pose_.theta + 0.5f * turn;
    pose_.x += distance * std::cos(middle);
    pose_.y += distance * std::sin(middle);
    pose_.theta = nav::normalize_angle(pose_.theta + turn);

    const float dt = static_cast<float>(stamp_us - last_stamp_us_) * 1.0e-6f;
    const float alpha = geometry_.velocity_smoothing;
    v_ += alpha * (distance / dt - v_);
    w_ += alpha * (turn / dt - w_);
  }
  started_ = true;
  last_left_ = left_count;
  last_right_ = right_count;
  last_stamp_us_ = stamp_us;
  return nav::OdomSample{stamp_us, pose_, v_, w_};
}

}  // namespace minibot
