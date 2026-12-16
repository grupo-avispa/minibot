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

/** @} */

#endif  // CONFIG_IMU_HPP
