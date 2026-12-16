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
 * @file xiaomi_lidar.hpp
 * @brief Driver of the Xiaomi (3irobotix) Delta-2A LIDAR: serial reading and speed control.
 */

#ifndef XIAOMI_LIDAR_HPP
#define XIAOMI_LIDAR_HPP

#include <cstdint>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "xiaomi_protocol.hpp"

/**
 * @brief Reads the LIDAR frames in a task and keeps its motor at the desired speed.
 *
 * The scan frames are sent to a queue as chunks, so the consumer never blocks the serial reading.
 * When the queue is full the newest chunk is discarded.
 */
class XiaomiLidar
{
public:
  /**
   * @brief Hardware and control parameters.
   */
  struct Config
  {
    /** @brief UART port connected to the LIDAR. */
    uart_port_t uart_port;
    /** @brief GPIO of the UART RX pin. */
    gpio_num_t rx_gpio;
    /** @brief UART baud rate. */
    int baud_rate;
    /** @brief GPIO of the PWM output that drives the motor. */
    gpio_num_t pwm_gpio;
    /** @brief Frequency of the motor PWM in Hz. */
    uint32_t pwm_frequency_hz;
    /** @brief Initial duty cycle of the motor PWM in percent. */
    uint32_t pwm_initial_duty_percent;
    /** @brief Desired rotation speed in RPM. */
    float desired_rpm;
    /** @brief Number of chunks the queue can hold. */
    uint32_t queue_length;
    /** @brief Stack size of the reading task in bytes. */
    uint32_t task_stack_size;
    /** @brief Priority of the reading task. */
    UBaseType_t task_priority;
    /** @brief CPU core of the reading task. */
    BaseType_t task_core;
  };

  /**
   * @brief Stores the configuration. The hardware is not touched until begin().
   *
   * @param config Hardware and control parameters.
   */
  explicit XiaomiLidar(const Config & config);

  XiaomiLidar(const XiaomiLidar &) = delete;
  XiaomiLidar & operator=(const XiaomiLidar &) = delete;
  XiaomiLidar(XiaomiLidar &&) = delete;
  XiaomiLidar & operator=(XiaomiLidar &&) = delete;

  /**
   * @brief Configures the UART and the motor PWM, creates the queue and starts the reading task.
   *
   * It aborts if the hardware cannot be set up.
   */
  void begin();

  /**
   * @brief Waits for the next chunk of a scan.
   *
   * @param chunk Receives the chunk.
   * @param timeout_ticks Maximum time to wait.
   * @return True if a chunk was received.
   */
  bool receive(xiaomi::LidarChunk & chunk, TickType_t timeout_ticks);

  /**
   * @brief Last rotation speed reported by the LIDAR.
   *
   * @return The speed in RPM.
   */
  float rpm() const
  {
    return current_rpm_;
  }

private:
  /**
   * @brief Entry point of the reading task.
   *
   * @param arg The driver that owns the task.
   */
  static void taskEntry(void * arg);

  /**
   * @brief Reads the serial port forever and handles every frame.
   */
  void readLoop();

  /**
   * @brief Processes a complete frame.
   *
   * @param frame Frame received from the LIDAR.
   */
  void handleFrame(const xiaomi::Frame & frame);

  /**
   * @brief Converts the samples of a scan frame into a chunk and queues it.
   *
   * @param frame Scan frame.
   */
  void queueChunk(const xiaomi::Frame & frame);

  /**
   * @brief Integral controller of the rotation speed that acts on the motor PWM.
   *
   * It is rate limited, so it can be called with the speed of every frame.
   *
   * @param rpm Rotation speed reported by the LIDAR.
   */
  void updateSpeedControl(float rpm);

  /**
   * @brief Writes the duty cycle of the motor PWM.
   *
   * @param duty Duty cycle in LEDC counts.
   */
  void setPwmDuty(uint32_t duty);

  /** @brief Configuration of the driver. */
  Config config_;
  /** @brief Queue of chunks between the reading task and the consumer. */
  QueueHandle_t queue_ = nullptr;
  /** @brief Last rotation speed reported by the LIDAR in RPM. */
  volatile float current_rpm_ = 0.0f;
  /** @brief Current duty cycle of the motor PWM in LEDC counts. */
  uint32_t current_duty_ = 0;
  /** @brief True while chunks are being dropped, so the warning is logged once per episode. */
  bool dropping_ = false;
  /** @brief Time of the last speed control update in microseconds. */
  int64_t last_control_us_ = 0;
  /** @brief Number of speed control updates, used to log the speed periodically. */
  uint32_t control_count_ = 0;
};

#endif  // XIAOMI_LIDAR_HPP
