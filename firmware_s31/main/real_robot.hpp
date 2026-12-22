// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

/**
 * @file real_robot.hpp
 * @brief The Minibot's own laser, encoders and motors, fed to the micronav library.
 *
 * Two tasks on core 1 move bytes and numbers between the hardware and the pure logic of
 * minibot_drivers (components/minibot_drivers, tested on the PC):
 *
 *   laser task:  UART  ->  Delta2AParser  ->  one scan per revolution  ->  NavigationSystem
 *   drive task:  pulse counters -> WheelOdometry -> NavigationSystem
 *                the velocity of the control cycle -> WheelController -> PWM of the two H-bridges
 *
 * The scan and the odometry that it feeds are also left in a SensorTap, for RobotStateModule to
 * publish to the PC. As a VelocitySink it is what the runner's control cycle drives: only the
 * velocity of a mission moves the robot (a stop, no mission, or a control cycle that stopped giving
 * commands for MINIBOT_COMMAND_TIMEOUT_MS all mean "brake").
 *
 * What is NOT here: the IMU of the Minibot (the odometry is the wheels' alone), and the pins, which
 * are the integrator's (MINIBOT_PINS in config_minibot.hpp). start() refuses a pin that is not
 * assigned. This code compiles for the ESP32-S31 but has not been run on a robot.
 */

#ifndef REAL_ROBOT_HPP
#define REAL_ROBOT_HPP

#include <atomic>
#include <cstdint>

#include "driver/pulse_cnt.h"

#include <micronav/idf/runner.hpp>
#include <micronav/system/navigation_system.hpp>
#include <minibot/delta2a.hpp>
#include <minibot/wheel_controller.hpp>
#include <minibot/wheel_odometry.hpp>

#include "sensor_tap.hpp"

namespace minibot {

/// Everything the hardware needs, filled by main from config_minibot.hpp.
struct RealRobotConfig {
  int left_in1{-1};
  int left_in2{-1};
  int left_enc_a{-1};
  int left_enc_b{-1};
  int right_in1{-1};
  int right_in2{-1};
  int right_enc_a{-1};
  int right_enc_b{-1};
  int lidar_rx{-1};
  int lidar_motor_enable{-1};
  bool lidar_enable_active_high{true};
  int lidar_uart{1};
  std::uint32_t lidar_baud{115200};
  Delta2AConfig lidar{};

  WheelGeometry geometry{};
  WheelControllerConfig controller{};
  float left_motor_sign{1.0f};
  float right_motor_sign{1.0f};
  std::uint32_t encoder_filter_ns{1000};
  std::uint32_t drive_period_ms{40};
  std::uint32_t pwm_hz{20000};
  float max_linear_speed{0.3f};
  float max_angular_speed{2.0f};
  std::uint32_t command_timeout_ms{500};

  std::uint32_t lidar_task_priority{5};
  std::uint32_t lidar_task_stack{4096};
  std::uint32_t drive_task_priority{5};
  std::uint32_t drive_task_stack{4096};
};

class RealRobot final : public micronav::idf::VelocitySink {
 public:
  /// `system`, `runner` and `tap` must outlive the robot.
  RealRobot(micronav::system::NavigationSystem& system, micronav::idf::Runner& runner,
            SensorTap& tap, const RealRobotConfig& config);

  /// Sets up the pins, the UART, the pulse counters and the PWM, and starts the two tasks.
  /// Returns false, and logs why, if a pin is not assigned or a driver refuses.
  [[nodiscard]] bool start();

  // VelocitySink: called by the control cycle, on core 0.
  void on_velocity(const micronav::system::VelocityCommand& command) noexcept override;

  /// For the log of the app: what the hardware has done since start().
  struct Stats {
    std::uint32_t frames_ok{0};
    std::uint32_t frames_bad{0};
    std::uint32_t revolutions{0};
    std::int32_t left_count{0};
    std::int32_t right_count{0};
  };
  [[nodiscard]] Stats stats() const noexcept;

 private:
  static void lidar_task(void* self);
  static void drive_task(void* self);
  [[nodiscard]] bool pins_assigned() const;
  [[nodiscard]] bool init_lidar();
  [[nodiscard]] bool init_encoder(int pin_a, int pin_b, pcnt_unit_handle_t& unit);
  [[nodiscard]] bool init_motors();
  void write_motor(int channel_in1, float duty);
  void run_lidar();
  void run_drive();

  micronav::system::NavigationSystem& system_;
  micronav::idf::Runner& runner_;
  SensorTap& tap_;
  RealRobotConfig config_;

  Delta2AParser parser_;
  WheelOdometry odometry_;
  WheelController controller_;
  pcnt_unit_handle_t left_unit_{nullptr};
  pcnt_unit_handle_t right_unit_{nullptr};

  // Written by the control cycle, read by the drive task.
  std::atomic<float> v_{0.0f};
  std::atomic<float> w_{0.0f};
  std::atomic<std::uint64_t> command_us_{0};

  // Written by the tasks, read by stats().
  std::atomic<std::uint32_t> frames_ok_{0};
  std::atomic<std::uint32_t> frames_bad_{0};
  std::atomic<std::uint32_t> revolutions_{0};
  std::atomic<std::int32_t> left_count_{0};
  std::atomic<std::int32_t> right_count_{0};
};

}  // namespace minibot

#endif  // REAL_ROBOT_HPP
