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
 * @file bmi160.cpp
 * @brief Implementation of the BMI160 driver.
 */

#include "bmi160.hpp"

#include <algorithm>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace
{

/// Log tag of the driver.
constexpr char TAG[] = "bmi160";

/// Register with the chip identifier.
constexpr uint8_t REG_CHIP_ID = 0x00;
/// First register of the gyroscope data. The accelerometer data follows it.
constexpr uint8_t REG_DATA_GYRO = 0x0C;
/// Error register.
constexpr uint8_t REG_ERR = 0x02;
/// Power mode status register.
constexpr uint8_t REG_PMU_STATUS = 0x03;
/// Accelerometer configuration register (output data rate and bandwidth).
constexpr uint8_t REG_ACC_CONF = 0x40;
/// Accelerometer range register.
constexpr uint8_t REG_ACC_RANGE = 0x41;
/// Gyroscope configuration register (output data rate and bandwidth).
constexpr uint8_t REG_GYR_CONF = 0x42;
/// Gyroscope range register.
constexpr uint8_t REG_GYR_RANGE = 0x43;
/// Command register.
constexpr uint8_t REG_CMD = 0x7E;

/// Value of the chip identifier register.
constexpr uint8_t CHIP_ID = 0xD1;
/// Command that resets the sensor.
constexpr uint8_t CMD_SOFT_RESET = 0xB6;
/// Value of the power mode status with both sensors in normal mode.
constexpr uint8_t PMU_STATUS_NORMAL = 0x14;
/// Command that sets the accelerometer in normal mode.
constexpr uint8_t CMD_ACCEL_NORMAL = 0x11;
/// Command that sets the gyroscope in normal mode.
constexpr uint8_t CMD_GYRO_NORMAL = 0x15;
/// Output data rate of 400 Hz with the normal bandwidth, for both sensors.
constexpr uint8_t CONF_400HZ_NORMAL = 0x2A;

/// Time the sensor needs after a reset in milliseconds.
constexpr uint32_t RESET_DELAY_MS = 100;
/// Time the accelerometer needs to start in milliseconds (3.8 ms typical).
constexpr uint32_t ACCEL_START_DELAY_MS = 10;
/// Time the gyroscope needs to start in milliseconds (55 ms typical).
constexpr uint32_t GYRO_START_DELAY_MS = 100;
/// Time between two writes of the configuration in milliseconds.
constexpr uint32_t WRITE_DELAY_MS = 2;
/// Time between two samples of the calibration in milliseconds.
constexpr uint32_t CALIBRATION_PERIOD_MS = 5;
/// Timeout of the I2C transfers in milliseconds.
constexpr int TRANSFER_TIMEOUT_MS = 50;

/// Number of bytes of a measurement: three gyroscope and three accelerometer axes of 16 bits.
constexpr size_t DATA_BYTES = 12;

/// Standard gravity in m/s^2.
constexpr float GRAVITY = 9.80665f;
/// Value of pi.
constexpr float PI = 3.14159265358979f;

/**
 * @brief Register value that selects an accelerometer range.
 *
 * @param range_g Range in g.
 * @return The register value, or 0 if the range is not supported.
 */
uint8_t accelRangeRegister(int range_g)
{
  switch (range_g)
  {
    case 2:
      return 0x03;
    case 4:
      return 0x05;
    case 8:
      return 0x08;
    case 16:
      return 0x0C;
    default:
      return 0;
  }
}

/**
 * @brief Register value that selects a gyroscope range.
 *
 * @param range_dps Range in degrees per second.
 * @return The register value, or 0xFF if the range is not supported.
 */
uint8_t gyroRangeRegister(int range_dps)
{
  switch (range_dps)
  {
    case 2000:
      return 0x00;
    case 1000:
      return 0x01;
    case 500:
      return 0x02;
    case 250:
      return 0x03;
    case 125:
      return 0x04;
    default:
      return 0xFF;
  }
}

}  // namespace

Bmi160::Bmi160(const Config & config) : config_(config)
{
}

Bmi160::~Bmi160()
{
  if (device_ != nullptr)
  {
    i2c_master_bus_rm_device(device_);
  }
  if (bus_ != nullptr)
  {
    i2c_del_master_bus(bus_);
  }
}

bool Bmi160::begin()
{
  const uint8_t accel_range = accelRangeRegister(config_.accel_range_g);
  const uint8_t gyro_range = gyroRangeRegister(config_.gyro_range_dps);
  if (accel_range == 0 || gyro_range == 0xFF)
  {
    ESP_LOGE(TAG, "Unsupported measurement range");
    return false;
  }
  accel_scale_ = static_cast<float>(config_.accel_range_g) * GRAVITY / 32768.0f;
  gyro_scale_ = static_cast<float>(config_.gyro_range_dps) * PI / 180.0f / 32768.0f;

  i2c_master_bus_config_t bus_config = {};
  bus_config.i2c_port = config_.port;
  bus_config.sda_io_num = config_.sda_gpio;
  bus_config.scl_io_num = config_.scl_gpio;
  bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
  bus_config.glitch_ignore_cnt = 7;
  bus_config.flags.enable_internal_pullup = true;
  if (i2c_new_master_bus(&bus_config, &bus_) != ESP_OK)
  {
    ESP_LOGE(TAG, "Cannot create the I2C bus");
    return false;
  }

  i2c_device_config_t device_config = {};
  device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  device_config.device_address = config_.address;
  device_config.scl_speed_hz = config_.frequency_hz;
  if (i2c_master_bus_add_device(bus_, &device_config, &device_) != ESP_OK)
  {
    ESP_LOGE(TAG, "Cannot add the I2C device");
    return false;
  }

  if (!writeRegister(REG_CMD, CMD_SOFT_RESET))
  {
    ESP_LOGE(TAG, "IMU not detected at address 0x%02X", config_.address);
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(RESET_DELAY_MS));

  uint8_t chip_id = 0;
  if (!readRegisters(REG_CHIP_ID, &chip_id, 1) || chip_id != CHIP_ID)
  {
    ESP_LOGE(TAG, "Unexpected chip identifier 0x%02X", chip_id);
    return false;
  }

  // After a reset both sensors are suspended and the configuration registers must not be written
  // in that mode: start them first, then configure them.
  if (!writeRegister(REG_CMD, CMD_ACCEL_NORMAL))
  {
    ESP_LOGE(TAG, "Cannot start the accelerometer");
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(ACCEL_START_DELAY_MS));
  if (!writeRegister(REG_CMD, CMD_GYRO_NORMAL))
  {
    ESP_LOGE(TAG, "Cannot start the gyroscope");
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(GYRO_START_DELAY_MS));

  const std::array<std::array<uint8_t, 2>, 4> configuration = {{
      {REG_ACC_CONF, CONF_400HZ_NORMAL},
      {REG_ACC_RANGE, accel_range},
      {REG_GYR_CONF, CONF_400HZ_NORMAL},
      {REG_GYR_RANGE, gyro_range},
  }};
  for (const auto & entry : configuration)
  {
    uint8_t stored = 0;
    if (!writeRegister(entry[0], entry[1]))
    {
      ESP_LOGE(TAG, "Cannot configure the IMU (register 0x%02X)", entry[0]);
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(WRITE_DELAY_MS));
    if (!readRegisters(entry[0], &stored, 1) || stored != entry[1])
    {
      ESP_LOGE(TAG, "Register 0x%02X reads 0x%02X, expected 0x%02X", entry[0], stored, entry[1]);
      return false;
    }
  }
  if (!checkStatus())
  {
    return false;
  }

  calibrateGyroscope();
  ESP_LOGI(TAG, "IMU ready");
  return true;
}

bool Bmi160::checkStatus()
{
  uint8_t status = 0;
  uint8_t error = 0;
  if (!readRegisters(REG_PMU_STATUS, &status, 1) || !readRegisters(REG_ERR, &error, 1))
  {
    ESP_LOGE(TAG, "Cannot read the status of the IMU");
    return false;
  }
  if (status != PMU_STATUS_NORMAL || error != 0)
  {
    ESP_LOGE(TAG, "IMU not running: power status 0x%02X, error 0x%02X", status, error);
    return false;
  }
  return true;
}

void Bmi160::calibrateGyroscope()
{
  if (config_.calibration_samples <= 0)
  {
    return;
  }
  std::array<float, 3> sum = {0.0f, 0.0f, 0.0f};
  std::array<float, 3> minimum = {1e9f, 1e9f, 1e9f};
  std::array<float, 3> maximum = {-1e9f, -1e9f, -1e9f};
  Sample sample;
  for (int count = 0; count < config_.calibration_samples; ++count)
  {
    if (!readRaw(sample))
    {
      ESP_LOGW(TAG, "Gyroscope calibration skipped: cannot read the IMU");
      return;
    }
    for (size_t i = 0; i < 3; ++i)
    {
      sum[i] += sample.angular_velocity[i];
      minimum[i] = std::min(minimum[i], sample.angular_velocity[i]);
      maximum[i] = std::max(maximum[i], sample.angular_velocity[i]);
    }
    vTaskDelay(pdMS_TO_TICKS(CALIBRATION_PERIOD_MS));
  }
  for (size_t i = 0; i < 3; ++i)
  {
    if (maximum[i] - minimum[i] > config_.calibration_max_noise_rads)
    {
      ESP_LOGW(TAG, "Gyroscope calibration skipped: the robot is moving");
      return;
    }
  }
  for (size_t i = 0; i < 3; ++i)
  {
    gyro_bias_[i] = sum[i] / static_cast<float>(config_.calibration_samples);
  }
  ESP_LOGI(TAG, "Gyroscope bias: %.5f %.5f %.5f rad/s", gyro_bias_[0], gyro_bias_[1],
           gyro_bias_[2]);
}

bool Bmi160::read(Sample & sample)
{
  if (!readRaw(sample))
  {
    return false;
  }
  for (size_t i = 0; i < 3; ++i)
  {
    sample.angular_velocity[i] -= gyro_bias_[i];
  }
  return true;
}

bool Bmi160::readRaw(Sample & sample)
{
  std::array<uint8_t, DATA_BYTES> data;
  if (!readRegisters(REG_DATA_GYRO, data.data(), data.size()))
  {
    return false;
  }
  // Each axis is a signed 16 bit value, least significant byte first.
  auto axis = [&data](size_t index)
  {
    return static_cast<int16_t>(data[2 * index] | (data[2 * index + 1] << 8));
  };
  for (size_t i = 0; i < 3; ++i)
  {
    sample.angular_velocity[i] = static_cast<float>(axis(i)) * gyro_scale_;
    sample.acceleration[i] = static_cast<float>(axis(i + 3)) * accel_scale_;
  }
  return true;
}

bool Bmi160::writeRegister(uint8_t reg, uint8_t value)
{
  const std::array<uint8_t, 2> buffer = {reg, value};
  return i2c_master_transmit(device_, buffer.data(), buffer.size(), TRANSFER_TIMEOUT_MS) == ESP_OK;
}

bool Bmi160::readRegisters(uint8_t reg, uint8_t * data, size_t length)
{
  return i2c_master_transmit_receive(device_, &reg, 1, data, length, TRANSFER_TIMEOUT_MS) == ESP_OK;
}
