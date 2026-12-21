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
 * @file config_imu.hpp
 * @brief Hardware configuration of the BMI160 IMU.
 */

#ifndef CONFIG_IMU_HPP
#define CONFIG_IMU_HPP

#include <cstdint>

/**
 * @defgroup ImuConfig IMU configuration
 * @{
 */

/// I2C port connected to the IMU.
inline constexpr int IMU_I2C_PORT = 0;

/// GPIO of the I2C SDA line.
///
/// @warning The Arduino firmware used GPIO 13 and 14, which here are the right wheel encoder.
///          Check these pins against the wiring of the board.
inline constexpr int IMU_I2C_SDA_GPIO = 8;

/// GPIO of the I2C SCL line.
inline constexpr int IMU_I2C_SCL_GPIO = 9;

/// I2C clock frequency in Hz.
inline constexpr uint32_t IMU_I2C_FREQUENCY_HZ = 400000;

/// I2C address of the BMI160 (0x69 with SDO connected to VDDIO).
inline constexpr uint8_t IMU_I2C_ADDRESS = 0x69;

/// Full scale range of the accelerometer in g (2, 4, 8 or 16).
inline constexpr int IMU_ACCEL_RANGE_G = 16;

/// Full scale range of the gyroscope in degrees per second (125, 250, 500, 1000 or 2000).
inline constexpr int IMU_GYRO_RANGE_DPS = 2000;

/// Number of samples averaged at start to estimate the gyroscope bias (0 disables it).
///
/// The samples are taken every 5 ms, so 200 of them last one second. The robot must be still.
inline constexpr int IMU_CALIBRATION_SAMPLES = 200;

/// Largest peak-to-peak gyroscope noise in rad/s accepted by the calibration.
///
/// If the robot moves while it runs, the noise is larger and the calibration is discarded.
inline constexpr float IMU_CALIBRATION_MAX_NOISE_RADS = 0.05f;

/// Variance of the angular velocity in (rad/s)^2, used by the EKF to weight the gyroscope.
inline constexpr double IMU_GYRO_VARIANCE = 1e-4;

/// Variance of the linear acceleration in (m/s^2)^2.
inline constexpr double IMU_ACCEL_VARIANCE = 1e-2;

/** @} */

#endif  // CONFIG_IMU_HPP
