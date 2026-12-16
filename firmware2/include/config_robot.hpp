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
 * @file config_robot.hpp
 * @brief Hardware and control configuration of the differential base.
 *
 * Pins, MCPWM/PCNT settings, PID gains and mechanical parameters of the two brushed DC motors
 * with quadrature encoders (JGA25-371 with DRV8871 H-bridges).
 */

#ifndef CONFIG_ROBOT_HPP
#define CONFIG_ROBOT_HPP

#include <cstdint>

/**
 * @defgroup RobotConfig Differential base configuration
 * @{
 */

/// MCPWM timer resolution in Hz. 10 MHz means that one tick lasts 0.1 us.
inline constexpr uint32_t MOTOR_MCPWM_RESOLUTION_HZ = 10000000;

/// MCPWM output frequency in Hz.
inline constexpr uint32_t MOTOR_MCPWM_FREQUENCY_HZ = 25000;

/// Upper limit of the pulse counters of the rotary encoders.
inline constexpr int MOTOR_ENCODER_PCNT_HIGH_LIMIT = 1000;

/// Lower limit of the pulse counters of the rotary encoders.
inline constexpr int MOTOR_ENCODER_PCNT_LOW_LIMIT = -1000;

/// Left wheel: GPIO of the MCPWM signal A.
inline constexpr int LEFT_MOTOR_PWM_GPIO_A = 6;

/// Left wheel: GPIO of the MCPWM signal B.
inline constexpr int LEFT_MOTOR_PWM_GPIO_B = 7;

/// Left wheel: GPIO of the encoder signal A.
inline constexpr int LEFT_MOTOR_ENCODER_GPIO_A = 15;

/// Left wheel: GPIO of the encoder signal B.
inline constexpr int LEFT_MOTOR_ENCODER_GPIO_B = 16;

/// Left wheel: the motor is mounted mirrored, so its electrical forward is the robot backward.
inline constexpr bool LEFT_MOTOR_INVERTED = true;

/// Right wheel: GPIO of the MCPWM signal A.
inline constexpr int RIGHT_MOTOR_PWM_GPIO_A = 11;

/// Right wheel: GPIO of the MCPWM signal B.
inline constexpr int RIGHT_MOTOR_PWM_GPIO_B = 12;

/// Right wheel: GPIO of the encoder signal A.
inline constexpr int RIGHT_MOTOR_ENCODER_GPIO_A = 13;

/// Right wheel: GPIO of the encoder signal B.
inline constexpr int RIGHT_MOTOR_ENCODER_GPIO_B = 14;

/// Right wheel: the motor is mounted in the natural orientation.
inline constexpr bool RIGHT_MOTOR_INVERTED = false;

/// Period of the speed control loop of each motor in milliseconds.
///
/// The desired speed of the loop is expressed in encoder ticks per period. With 12000 ticks per
/// revolution, one revolution every 4 s needs 30 ticks per 10 ms period.
inline constexpr uint32_t MOTOR_PID_PERIOD_MS = 10;

/// Proportional gain of the speed PID.
inline constexpr float MOTOR_PID_KP = 0.8f;

/// Integral gain of the speed PID.
inline constexpr float MOTOR_PID_KI = 0.4f;

/// Derivative gain of the speed PID.
inline constexpr float MOTOR_PID_KD = 0.1f;

/// Encoder ticks per wheel revolution. Check it with your motors.
inline constexpr uint32_t ENCODER_TICKS_PER_REVOLUTION = 12000;

/// Wheel radius in meters.
inline constexpr float WHEEL_RADIUS_M = 0.043f;

/// Distance between the two wheels in meters.
inline constexpr float AXIS_LENGTH_M = 0.220f;

/// Minimum wheel linear speed in m/s. Slower non-zero commands are raised to this value.
inline constexpr float MIN_LINEAR_SPEED_MPS = 0.010f;

/// Maximum wheel linear speed in m/s. Faster commands are limited to this value.
inline constexpr float MAX_LINEAR_SPEED_MPS = 0.300f;

/** @} */

#endif  // CONFIG_ROBOT_HPP
