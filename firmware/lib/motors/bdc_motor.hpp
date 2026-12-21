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
 * @file bdc_motor.hpp
 * @brief Brushed DC motor with quadrature encoder and closed loop speed control.
 */

#ifndef BDC_MOTOR_HPP
#define BDC_MOTOR_HPP

#include <atomic>
#include <cstdint>

#include "bdc_motor.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_timer.h"
#include "pid_ctrl.h"

/**
 * @brief Brushed DC motor driven by an H-bridge through MCPWM, with its encoder read by PCNT.
 *
 * A periodic timer runs a PID that keeps the speed, measured in encoder ticks per period, equal
 * to the target. The direction and the encoder sign are expressed in the electrical frame of the
 * motor: positive means that the H-bridge drives the motor forward and the encoder counts up.
 */
class BdcMotor
{
public:
  /**
   * @brief Hardware and control parameters of a motor.
   */
  struct Config
  {
    /** @brief GPIO of the MCPWM signal A. */
    gpio_num_t pwm_gpio_a;
    /** @brief GPIO of the MCPWM signal B. */
    gpio_num_t pwm_gpio_b;
    /** @brief MCPWM group. Each motor needs a different one, starting from 0. */
    int mcpwm_group;
    /** @brief MCPWM output frequency in Hz. */
    uint32_t pwm_frequency_hz;
    /** @brief MCPWM timer resolution in Hz. */
    uint32_t pwm_resolution_hz;
    /** @brief GPIO of the encoder signal A. */
    gpio_num_t encoder_gpio_a;
    /** @brief GPIO of the encoder signal B. */
    gpio_num_t encoder_gpio_b;
    /** @brief Upper limit of the pulse counter. */
    int pcnt_high_limit;
    /** @brief Lower limit of the pulse counter. */
    int pcnt_low_limit;
    /** @brief Proportional gain of the PID. */
    float pid_kp;
    /** @brief Integral gain of the PID. */
    float pid_ki;
    /** @brief Derivative gain of the PID. */
    float pid_kd;
    /** @brief Period of the PID loop in milliseconds. */
    uint32_t pid_period_ms;
    /** @brief Direction at start: true if the motor starts driven in reverse. */
    bool start_reverse;
  };

  /**
   * @brief Creates the motor, its encoder and its PID. Aborts if the hardware cannot be set up.
   *
   * @param config Hardware and control parameters.
   */
  explicit BdcMotor(const Config & config);

  /**
   * @brief Stops the control loop and releases the hardware.
   */
  ~BdcMotor();

  BdcMotor(const BdcMotor &) = delete;
  BdcMotor & operator=(const BdcMotor &) = delete;
  BdcMotor(BdcMotor &&) = delete;
  BdcMotor & operator=(BdcMotor &&) = delete;

  /**
   * @brief Enables the motor and starts the periodic PID loop.
   */
  void start();

  /**
   * @brief Sets the target speed. It can be called from any task.
   *
   * The direction of the motor is changed if the sign of the target changes. A target of zero
   * keeps the current direction.
   *
   * @param ticks_per_period Target in encoder ticks per PID period, positive for electrical
   *        forward and negative for electrical reverse.
   */
  void setTarget(int ticks_per_period);

  /**
   * @brief Sets the target to zero and brakes the motor.
   */
  void stop();

  /**
   * @brief Accumulated encoder count since the motor was created.
   *
   * @return The count, positive when the motor turned electrically forward.
   */
  int pulseCount() const;

private:
  /**
   * @brief Creates the MCPWM device.
   *
   * @param config Hardware parameters.
   */
  void createMotor(const Config & config);

  /**
   * @brief Creates the PCNT unit that decodes the quadrature encoder.
   *
   * @param config Hardware parameters.
   */
  void createEncoder(const Config & config);

  /**
   * @brief Creates the PID block and the periodic timer that runs it.
   *
   * @param config Control parameters.
   */
  void createController(const Config & config);

  /**
   * @brief Drives the H-bridge in the given direction.
   *
   * @param reverse True to drive the motor in reverse.
   */
  void setDirection(bool reverse);

  /**
   * @brief Timer callback of the PID loop.
   *
   * @param arg The motor that owns the timer.
   */
  static void pidLoopCallback(void * arg);

  /**
   * @brief One iteration of the speed control: reads the encoder and updates the PWM.
   */
  void runPidLoop();

  /** @brief MCPWM motor handle. */
  bdc_motor_handle_t motor_ = nullptr;
  /** @brief PCNT unit that counts the encoder pulses. */
  pcnt_unit_handle_t encoder_ = nullptr;
  /** @brief PCNT channel for the encoder signal A. */
  pcnt_channel_handle_t channel_a_ = nullptr;
  /** @brief PCNT channel for the encoder signal B. */
  pcnt_channel_handle_t channel_b_ = nullptr;
  /** @brief PID block handle. */
  pid_ctrl_block_handle_t pid_ = nullptr;
  /** @brief Periodic timer of the PID loop. */
  esp_timer_handle_t timer_ = nullptr;
  /** @brief Period of the PID loop in milliseconds. */
  uint32_t period_ms_ = 0;
  /** @brief Encoder count read in the previous iteration of the loop. */
  int last_count_ = 0;
  /** @brief Magnitude of the target speed in ticks per period. */
  std::atomic<int> target_magnitude_{0};
  /** @brief True while the motor is driven in reverse. */
  std::atomic<bool> reverse_{false};
};

#endif  // BDC_MOTOR_HPP
