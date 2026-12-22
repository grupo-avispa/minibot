// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

// The speed control of the two wheels of a differential robot: from the (v, w) that the control
// cycle commands to the duty of each motor's PWM.
//
// Pure logic: the driver measures the speed of each wheel (WheelOdometry gives it), calls update()
// every period, and writes the duties it returns to the H-bridge. Per wheel:
//
//   target  = v -/+ w * track / 2, with its change limited to `max_acceleration`
//   duty    = target / max_wheel_speed          the feed-forward: where a motor with no load goes
//           + kp * error + integral of ki * error   what the encoder says is missing
//   |duty| >= min_duty while the wheel has to move  a DC motor does not turn below a dead band
//
// The integral is clamped (anti-windup) and is emptied when the command stops, so the robot does
// not start the next movement with the memory of the last one. The gains are a first guess for the
// Minibot's JGA25-371 motors: tune them on the robot (README.md says how).

#ifndef MICRONAV_ROBOT_WHEEL_CONTROLLER_HPP
#define MICRONAV_ROBOT_WHEEL_CONTROLLER_HPP

namespace minibot {

struct WheelControllerConfig {
  float track_width{0.2195f};    ///< m
  float max_wheel_speed{0.35f};  ///< m/s at full duty: the feed-forward's slope
  float max_acceleration{1.0f};  ///< m/s^2 of change of a wheel's target
  float kp{0.8f};                ///< duty per m/s of error
  float ki{2.0f};                ///< duty per m of accumulated error
  float max_integral{0.3f};      ///< duty, bound of the integral term
  float min_duty{0.16f};         ///< dead band of the motors (40 of 255 on the Minibot)
  float stop_speed{0.01f};       ///< m/s: below it, a stopped command means "brake"
};

/// The duty of the PWM of each motor, from -1 (full reverse) to +1 (full forward).
struct WheelDuty {
  float left{0.0f};
  float right{0.0f};
};

class WheelController {
 public:
  explicit WheelController(const WheelControllerConfig& config = {}) noexcept : config_(config) {}

  /**
   * @param v Commanded linear velocity, m/s.
   * @param w Commanded angular velocity, rad/s (positive turns left).
   * @param left_speed Measured speed of the left wheel, m/s (forward positive).
   * @param right_speed Measured speed of the right wheel, m/s.
   * @param dt Time since the last call, s.
   */
  [[nodiscard]] WheelDuty update(float v, float w, float left_speed, float right_speed,
                                 float dt) noexcept;

  /// Forgets the integrals and the ramps (when the motors were off).
  void reset() noexcept;

  [[nodiscard]] const WheelControllerConfig& config() const noexcept { return config_; }

 private:
  struct Wheel {
    float target{0.0f};    ///< m/s, after the ramp
    float integral{0.0f};  ///< duty
  };
  [[nodiscard]] float wheel_duty(Wheel& wheel, float commanded, float measured,
                                 float dt) const noexcept;

  WheelControllerConfig config_;
  Wheel left_;
  Wheel right_;
};

}  // namespace minibot

#endif  // MICRONAV_ROBOT_WHEEL_CONTROLLER_HPP
