// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

// Wheel odometry of a differential robot: from the counters of its two encoders to the pose in
// the odom frame and the measured velocities.
//
// Pure logic: the driver reads the counters (the pulse counter of the chip) and calls update()
// with them and the time of the reading. The counters are absolute and may wrap: only their
// difference is used, in 32-bit arithmetic, so a wrap is not a jump.
//
// The pose is integrated along the arc that the two wheels drew (the midpoint of the heading), the
// formula of every differential robot (Siegwart and Nourbakhsh, Introduction to Autonomous Mobile
// Robots, section 3.2.4).

#ifndef MICRONAV_ROBOT_WHEEL_ODOMETRY_HPP
#define MICRONAV_ROBOT_WHEEL_ODOMETRY_HPP

#include <cstdint>

#include "micronav/nav/sensor_sync.hpp"

namespace minibot {

struct WheelGeometry {
  float wheel_radius{0.0427f};   ///< m
  float track_width{0.2195f};    ///< m, distance between the two wheels' contact points
  float ticks_per_rev{1980.0f};  ///< counts of one encoder per turn of the wheel (after the gears)
  /// +1 or -1: whether the counter of that wheel goes up when the robot moves forward. The
  /// motors of a differential robot face opposite ways, and so do their encoders.
  float left_sign{1.0f};
  float right_sign{1.0f};
  /// Weight of the newest reading in the velocity that is reported (1 = no smoothing). A counter
  /// has quantization noise in its velocity: 1 count is 0.14 mm of wheel, and over the 40 ms of
  /// the Minibot's loop at 0.1 m/s that is 3 % of what is being measured.
  float velocity_smoothing{0.4f};
};

class WheelOdometry {
 public:
  explicit WheelOdometry(const WheelGeometry& geometry = {}) noexcept : geometry_(geometry) {}

  /// Puts the pose at `pose` and forgets the counters: the next update() only reads them.
  void reset(const micronav::nav::Pose2D& pose = {}) noexcept;

  /**
   * @brief Integrates the movement since the last call.
   * @param left_count The absolute counter of the left encoder.
   * @param right_count The absolute counter of the right encoder.
   * @param stamp_us The time of the reading, from a monotonic clock.
   * @return the pose and the velocities. The first call returns the starting pose with zero
   *         velocity, and so does one with a time that has not advanced.
   */
  [[nodiscard]] micronav::nav::OdomSample update(std::int32_t left_count, std::int32_t right_count,
                                                 std::uint64_t stamp_us) noexcept;

  /// Distance that one wheel has moved for `counts` counts, in m (signed, forward positive).
  [[nodiscard]] float wheel_distance(std::int32_t counts, float sign) const noexcept;

  [[nodiscard]] const WheelGeometry& geometry() const noexcept { return geometry_; }

 private:
  WheelGeometry geometry_;
  micronav::nav::Pose2D pose_{};
  float v_{0.0f};
  float w_{0.0f};
  std::int32_t last_left_{0};
  std::int32_t last_right_{0};
  std::uint64_t last_stamp_us_{0};
  bool started_{false};
};

}  // namespace minibot

#endif  // MICRONAV_ROBOT_WHEEL_ODOMETRY_HPP
