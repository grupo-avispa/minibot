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
 * @file config_lidar.hpp
 * @brief Hardware configuration of the 3irobotix Delta-2A LIDAR.
 */

#ifndef CONFIG_LIDAR_HPP
#define CONFIG_LIDAR_HPP

#include <cstdint>

/**
 * @defgroup LidarConfig LIDAR configuration
 * @{
 */

/// UART port connected to the LIDAR.
inline constexpr int LIDAR_UART_PORT = 2;

/// GPIO of the UART RX pin. The LIDAR only transmits, so there is no TX pin.
inline constexpr int LIDAR_UART_RX_GPIO = 18;

/// Baud rate of the LIDAR UART.
inline constexpr int LIDAR_UART_BAUD_RATE = 115200;

/// GPIO of the PWM output that drives the LIDAR motor.
inline constexpr int LIDAR_PWM_GPIO = 17;

/// Frequency of the motor PWM in Hz.
inline constexpr uint32_t LIDAR_PWM_FREQUENCY_HZ = 8500;

/// Initial duty cycle of the motor PWM, in percent.
inline constexpr uint32_t LIDAR_PWM_INITIAL_DUTY_PERCENT = 87;

/// Desired rotation speed of the LIDAR in RPM.
inline constexpr float LIDAR_DESIRED_RPM = 315.0f;

/// Angle of the front of the robot (the direction in which it drives forward) in the frame of
/// the sensor, in degrees, counter-clockwise as in ROS. It is the angle at which the front of the
/// robot appears in the raw measurements of the LIDAR. Measured by moving the robot forward and
/// backward and computing the displacement from the scans: 106 degrees (104 to 107 in four legs).
/// The scan is published turned by this angle, so its 0 degrees point to the front of the robot
/// and the frame of the scan has the same orientation as base_link.
inline constexpr float LIDAR_FRONT_ANGLE_DEG = 106.0f;

/// Stack size in bytes of the serial reading task.
inline constexpr uint32_t LIDAR_TASK_STACK_SIZE = 6144;

/// Priority of the serial reading task.
inline constexpr uint32_t LIDAR_TASK_PRIORITY = 1;

/// CPU core where the serial reading task runs.
inline constexpr int LIDAR_TASK_CORE = 0;

/** @} */

#endif  // CONFIG_LIDAR_HPP
