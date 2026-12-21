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
 * @file xiaomi_lidar.cpp
 * @brief Implementation of the Xiaomi LIDAR driver.
 */

#include "xiaomi_lidar.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace
{

/// Log tag of the driver.
constexpr char TAG[] = "xiaomi_lidar";

/// A revolution that takes longer than this (below 150 RPM) is discarded: it happens while the
/// motor speeds up and publishing it with a duration of seconds breaks the consumers.
constexpr float MAX_REVOLUTION_SECONDS = 0.4f;

/// Size of the UART receive buffer in bytes.
constexpr int UART_BUFFER_SIZE = 4096;

/// Number of bytes read from the UART at once.
constexpr size_t READ_BLOCK_SIZE = 256;

/// Maximum time to wait for serial data in milliseconds.
constexpr uint32_t READ_TIMEOUT_MS = 20;

/// Resolution of the motor PWM.
constexpr ledc_timer_bit_t PWM_RESOLUTION = LEDC_TIMER_13_BIT;

/// Maximum duty of the motor PWM in LEDC counts.
constexpr uint32_t PWM_MAX_DUTY = (1U << PWM_RESOLUTION) - 1;

/// Period between two speed control updates in microseconds.
constexpr int64_t CONTROL_PERIOD_US = 100000;

/// Maximum duty change per speed control update in LEDC counts.
constexpr float CONTROL_MAX_STEP = 20.0f;

/// Duty counts added per RPM of error and update.
constexpr float CONTROL_GAIN = 0.5f;

/// The LIDAR reports the speed in steps of 3 RPM: errors up to this value are ignored.
constexpr float CONTROL_DEADBAND_RPM = 3.0f;

/// The controller starts once the LIDAR reaches this fraction of the desired speed, so the
/// spin-up does not wind the duty cycle up.
constexpr float CONTROL_MIN_SPEED_FRACTION = 0.85f;

/// The speed is logged once every this number of control updates (2 s).
constexpr uint32_t CONTROL_LOG_EVERY = 20;

}  // namespace

XiaomiLidar::XiaomiLidar(const Config & config) : config_(config)
{
}

void XiaomiLidar::begin()
{
  queue_ = xQueueCreate(1, sizeof(CompletedScan));
  configASSERT(queue_ != nullptr);

  const uart_config_t uart_config = {
      .baud_rate = config_.baud_rate,
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .rx_flow_ctrl_thresh = 0,
      .source_clk = UART_SCLK_DEFAULT,
      .flags = {},
  };
  ESP_ERROR_CHECK(uart_driver_install(config_.uart_port, UART_BUFFER_SIZE, 0, 0, nullptr, 0));
  ESP_ERROR_CHECK(uart_param_config(config_.uart_port, &uart_config));
  ESP_ERROR_CHECK(uart_set_pin(config_.uart_port, UART_PIN_NO_CHANGE, config_.rx_gpio,
                               UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

  current_duty_ = config_.pwm_initial_duty_percent * PWM_MAX_DUTY / 100;
  ledc_timer_config_t timer_config = {};
  timer_config.speed_mode = LEDC_LOW_SPEED_MODE;
  timer_config.duty_resolution = PWM_RESOLUTION;
  timer_config.timer_num = LEDC_TIMER_0;
  timer_config.freq_hz = config_.pwm_frequency_hz;
  timer_config.clk_cfg = LEDC_AUTO_CLK;
  ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

  ledc_channel_config_t channel_config = {};
  channel_config.gpio_num = config_.pwm_gpio;
  channel_config.speed_mode = LEDC_LOW_SPEED_MODE;
  channel_config.channel = LEDC_CHANNEL_0;
  channel_config.timer_sel = LEDC_TIMER_0;
  channel_config.duty = current_duty_;
  channel_config.hpoint = 0;
  ESP_ERROR_CHECK(ledc_channel_config(&channel_config));

  const BaseType_t created =
      xTaskCreatePinnedToCore(&XiaomiLidar::taskEntry, "lidar_serial", config_.task_stack_size,
                              this, config_.task_priority, nullptr, config_.task_core);
  configASSERT(created == pdPASS);
}

bool XiaomiLidar::receiveScan(CompletedScan & scan, TickType_t timeout_ticks)
{
  return xQueueReceive(queue_, &scan, timeout_ticks) == pdTRUE;
}

std::string XiaomiLidar::diagnostics() const
{
  char text[96];
  std::snprintf(text, sizeof(text), "lidar frames %u bad %u dropped_scans %u",
                static_cast<unsigned>(frames_), static_cast<unsigned>(bad_frames_),
                static_cast<unsigned>(dropped_scans_.load()));
  return text;
}

void XiaomiLidar::taskEntry(void * arg)
{
  static_cast<XiaomiLidar *>(arg)->readLoop();
}

void XiaomiLidar::readLoop()
{
  xiaomi::FrameParser parser;
  std::array<uint8_t, READ_BLOCK_SIZE> block;
  while (true)
  {
    // Block until data arrives, then drain everything available.
    const int length = uart_read_bytes(config_.uart_port, block.data(), block.size(),
                                       pdMS_TO_TICKS(READ_TIMEOUT_MS));
    for (int i = 0; i < length; ++i)
    {
      if (parser.feed(block[i]))
      {
        handleFrame(parser.frame());
      }
    }
    bad_frames_ = parser.checksumErrors();
  }
}

void XiaomiLidar::handleFrame(const xiaomi::Frame & frame)
{
  if (frame.parameter_length == 0)
  {
    return;
  }
  // Both kinds of frame carry the rotation speed in their first byte.
  if (frame.command == xiaomi::COMMAND_HEALTH)
  {
    updateSpeedControl(frame.parameters[0] * xiaomi::RPM_PER_SPEED_UNIT);
  }
  else if (frame.command == xiaomi::COMMAND_SCAN)
  {
    updateSpeedControl(frame.parameters[0] * xiaomi::RPM_PER_SPEED_UNIT);
    assembleChunk(frame);
  }
  else
  {
    ESP_LOGW(TAG, "Unknown command word 0x%02X", frame.command);
  }
}

void XiaomiLidar::assembleChunk(const xiaomi::Frame & frame)
{
  if (frame.parameter_length < xiaomi::SCAN_HEADER_BYTES)
  {
    return;
  }
  xiaomi::LidarChunk chunk;
  chunk.start_angle = static_cast<uint16_t>((frame.parameters[3] << 8) | frame.parameters[4]);
  const size_t available =
      (frame.parameter_length - xiaomi::SCAN_HEADER_BYTES) / xiaomi::SAMPLE_BYTES;
  chunk.sample_count = static_cast<uint8_t>(std::min(available, chunk.distances.size()));
  for (size_t i = 0; i < chunk.sample_count; ++i)
  {
    // Each sample is a quality byte followed by the distance.
    const size_t offset = xiaomi::SCAN_HEADER_BYTES + i * xiaomi::SAMPLE_BYTES;
    chunk.distances[i] =
        static_cast<uint16_t>((frame.parameters[offset + 1] << 8) | frame.parameters[offset + 2]);
  }
  ++frames_;
  const int64_t now_us = esp_timer_get_time();
  if (!assembler_.addChunk(chunk, now_us) || assembler_.scanSeconds() > MAX_REVOLUTION_SECONDS)
  {
    return;
  }
  CompletedScan scan;
  scan.distances = assembler_.scan();
  scan.seconds = assembler_.scanSeconds();
  scan.completed_us = now_us;
  // Never block the reading: a revolution the consumer did not take yet is replaced by this one.
  if (uxQueueMessagesWaiting(queue_) > 0)
  {
    dropped_scans_.fetch_add(1, std::memory_order_relaxed);
  }
  xQueueOverwrite(queue_, &scan);
}

void XiaomiLidar::updateSpeedControl(float rpm)
{
  current_rpm_ = rpm;
  const int64_t now_us = esp_timer_get_time();
  if (now_us - last_control_us_ < CONTROL_PERIOD_US)
  {
    return;
  }
  last_control_us_ = now_us;

  if (rpm >= CONTROL_MIN_SPEED_FRACTION * config_.desired_rpm)
  {
    const float error = config_.desired_rpm - rpm;
    if (std::abs(error) > CONTROL_DEADBAND_RPM)
    {
      const float step = std::clamp(CONTROL_GAIN * error, -CONTROL_MAX_STEP, CONTROL_MAX_STEP);
      const int64_t duty = std::clamp<int64_t>(
          static_cast<int64_t>(current_duty_) + static_cast<int64_t>(step), 0, PWM_MAX_DUTY);
      current_duty_ = static_cast<uint32_t>(duty);
      setPwmDuty(current_duty_);
    }
  }

  if (++control_count_ % CONTROL_LOG_EVERY == 0)
  {
    ESP_LOGI(TAG, "Speed %.0f RPM (desired %.0f), duty %u, scans dropped %u", rpm,
             config_.desired_rpm, static_cast<unsigned>(current_duty_),
             static_cast<unsigned>(dropped_scans_.load()));
  }
}

void XiaomiLidar::setPwmDuty(uint32_t duty)
{
  // ledc_set_duty_and_update needs the fade service, which is not installed.
  ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
  ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
}
