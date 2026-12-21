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
 * @file bmi160.hpp
 * @brief Driver of the Bosch BMI160 accelerometer and gyroscope over I2C.
 */

#ifndef BMI160_HPP
#define BMI160_HPP

#include <array>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/i2c_master.h"

/**
 * @brief Reads the acceleration and the angular velocity of a BMI160.
 */
class Bmi160
{
public:
  /**
   * @brief Bus and measurement parameters.
   */
  struct Config
  {
    /** @brief I2C port. */
    i2c_port_num_t port;
    /** @brief GPIO of the SDA line. */
    gpio_num_t sda_gpio;
    /** @brief GPIO of the SCL line. */
    gpio_num_t scl_gpio;
    /** @brief I2C clock frequency in Hz. */
    uint32_t frequency_hz;
    /** @brief I2C address of the sensor. */
    uint8_t address;
    /** @brief Full scale range of the accelerometer in g (2, 4, 8 or 16). */
    int accel_range_g;
    /** @brief Full scale range of the gyroscope in degrees per second. */
    int gyro_range_dps;
    /** @brief Number of samples averaged to estimate the gyroscope bias at start (0 disables). */
    int calibration_samples;
    /** @brief Largest peak-to-peak gyroscope noise accepted during the calibration in rad/s. */
    float calibration_max_noise_rads;
  };

  /**
   * @brief One measurement in SI units.
   */
  struct Sample
  {
    /** @brief Acceleration in m/s^2 along x, y and z, including gravity. */
    std::array<float, 3> acceleration;
    /** @brief Angular velocity in rad/s around x, y and z. */
    std::array<float, 3> angular_velocity;
  };

  /**
   * @brief Stores the configuration. The bus is not touched until begin().
   *
   * @param config Bus and measurement parameters.
   */
  explicit Bmi160(const Config & config);

  /**
   * @brief Releases the I2C bus.
   */
  ~Bmi160();

  Bmi160(const Bmi160 &) = delete;
  Bmi160 & operator=(const Bmi160 &) = delete;
  Bmi160(Bmi160 &&) = delete;
  Bmi160 & operator=(Bmi160 &&) = delete;

  /**
   * @brief Opens the bus, resets the sensor, starts the measurements and estimates the gyroscope
   *        bias.
   *
   * The robot must be still while this function runs. If it moves, the bias is not applied and
   * the gyroscope is published as measured.
   *
   * @return True if the sensor answered and was configured.
   */
  bool begin();

  /**
   * @brief Reads the last measurement, with the gyroscope bias removed.
   *
   * @param sample Receives the measurement.
   * @return True if the read succeeded.
   */
  bool read(Sample & sample);

private:
  /**
   * @brief Reads the last measurement as it comes from the sensor.
   *
   * @param sample Receives the measurement.
   * @return True if the read succeeded.
   */
  bool readRaw(Sample & sample);

  /**
   * @brief Estimates the gyroscope bias averaging samples taken while the robot is still.
   *
   * The bias is left at zero if the sensor cannot be read or if the noise is too large.
   */
  void calibrateGyroscope();

  /**
   * @brief Checks that both sensors are in normal mode and that the sensor reports no error.
   *
   * @return True if the sensor is running.
   */
  bool checkStatus();

  /**
   * @brief Writes one register.
   *
   * @param reg Register address.
   * @param value Value to write.
   * @return True if the write succeeded.
   */
  bool writeRegister(uint8_t reg, uint8_t value);

  /**
   * @brief Reads consecutive registers.
   *
   * @param reg Address of the first register.
   * @param data Receives the bytes.
   * @param length Number of bytes to read.
   * @return True if the read succeeded.
   */
  bool readRegisters(uint8_t reg, uint8_t * data, size_t length);

  /** @brief Bus and measurement parameters. */
  Config config_;
  /** @brief I2C bus handle. */
  i2c_master_bus_handle_t bus_ = nullptr;
  /** @brief I2C device handle of the sensor. */
  i2c_master_dev_handle_t device_ = nullptr;
  /** @brief Conversion from accelerometer counts to m/s^2. */
  float accel_scale_ = 0.0f;
  /** @brief Conversion from gyroscope counts to rad/s. */
  float gyro_scale_ = 0.0f;
  /** @brief Gyroscope bias in rad/s around x, y and z, subtracted from every measurement. */
  std::array<float, 3> gyro_bias_ = {0.0f, 0.0f, 0.0f};
};

#endif  // BMI160_HPP
