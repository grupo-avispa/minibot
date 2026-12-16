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
 * @file diff_base.hpp
 * @brief Differential drive base: velocity commands and wheel odometry.
 */

#ifndef DIFF_BASE_HPP
#define DIFF_BASE_HPP

#include <cstdint>

#include "bdc_motor.hpp"

/**
 * @brief Pose of the robot in the odometry frame.
 */
struct Pose2D
{
  /** @brief Position along the x axis in meters. */
  float x = 0.0f;
  /** @brief Position along the y axis in meters. */
  float y = 0.0f;
  /** @brief Heading in radians, in the range [-pi, pi]. */
  float theta = 0.0f;
};

/**
 * @brief Velocity of the robot in its own frame.
 */
struct Velocity2D
{
  /** @brief Forward speed in m/s. */
  float linear = 0.0f;
  /** @brief Rotation speed in rad/s, positive counter-clockwise. */
  float angular = 0.0f;
};

/**
 * @brief Differential drive base made of two motors with encoders.
 *
 * Converts velocity commands into wheel speeds and integrates the encoders into a pose.
 * setVelocity() can be called from any task; updateOdometry() and the getters must be called
 * from a single task.
 */
class DiffBase
{
public:
  /**
   * @brief Mechanical and motor parameters of the base.
   */
  struct Config
  {
    /** @brief Left motor. */
    BdcMotor::Config left;
    /** @brief Right motor. */
    BdcMotor::Config right;
    /** @brief True if the left motor turns electrically backward when the robot moves forward. */
    bool left_inverted;
    /** @brief True if the right motor turns electrically backward when the robot moves forward. */
    bool right_inverted;
    /** @brief Wheel radius in meters. */
    float wheel_radius_m;
    /** @brief Distance between the wheels in meters. */
    float axis_length_m;
    /** @brief Encoder ticks per wheel revolution. */
    uint32_t ticks_per_revolution;
    /** @brief Minimum wheel linear speed in m/s. */
    float min_speed_mps;
    /** @brief Maximum wheel linear speed in m/s. */
    float max_speed_mps;
  };

  /**
   * @brief Creates the two motors.
   *
   * @param config Mechanical and motor parameters.
   */
  explicit DiffBase(const Config & config);

  /**
   * @brief Starts the control loops of both motors.
   */
  void start();

  /**
   * @brief Moves the robot.
   *
   * Wheel speeds below the minimum are raised to it and the ones above the maximum are limited.
   *
   * @param linear Forward speed in m/s.
   * @param angular Rotation speed in rad/s, positive counter-clockwise.
   */
  void setVelocity(float linear, float angular);

  /**
   * @brief Stops both wheels.
   */
  void stop();

  /**
   * @brief Integrates the encoder ticks since the previous call into the pose.
   */
  void updateOdometry();

  /**
   * @brief Pose estimated by the last call to updateOdometry().
   *
   * @return The pose in the odometry frame.
   */
  Pose2D pose() const
  {
    return pose_;
  }

  /**
   * @brief Velocity measured by the last call to updateOdometry().
   *
   * @return The velocity in the robot frame.
   */
  Velocity2D velocity() const
  {
    return velocity_;
  }

private:
  /**
   * @brief Converts a wheel angular speed into encoder ticks per PID period.
   *
   * @param wheel_speed_rad_s Wheel angular speed in rad/s.
   * @return The speed in ticks per PID period.
   */
  int toTicksPerPeriod(float wheel_speed_rad_s) const;

  /**
   * @brief Limits a wheel angular speed to the allowed range, keeping its sign.
   *
   * @param wheel_speed_rad_s Wheel angular speed in rad/s.
   * @return The limited speed in rad/s.
   */
  float limitWheelSpeed(float wheel_speed_rad_s) const;

  /** @brief Configuration of the base. */
  Config config_;
  /** @brief Left motor. */
  BdcMotor left_motor_;
  /** @brief Right motor. */
  BdcMotor right_motor_;
  /** @brief Current pose. */
  Pose2D pose_;
  /** @brief Current velocity. */
  Velocity2D velocity_;
  /** @brief Left encoder count at the previous odometry update. */
  int last_left_count_ = 0;
  /** @brief Right encoder count at the previous odometry update. */
  int last_right_count_ = 0;
  /** @brief Time of the previous odometry update in microseconds, 0 before the first one. */
  int64_t last_update_us_ = 0;
};

#endif  // DIFF_BASE_HPP
