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

#include <atomic>
#include <cstdint>
#include <string>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "scan_assembler.hpp"
#include "xiaomi_protocol.hpp"

/**
 * @brief Reads the LIDAR frames in a task and keeps its motor at the desired speed.
 *
 * The reading task joins the chunks of every revolution itself, so a slow consumer (for example
 * a network that delays the publication) can never make it lose part of a revolution. The last
 * complete revolution waits in a queue of one element: if the consumer is late, the older
 * revolution is replaced by the newer one as a whole.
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
   * @brief A complete revolution of the LIDAR.
   */
  struct CompletedScan
  {
    /** @brief Distances of the revolution in distance units, indexed by angle. */
    ScanAssembler::Scan distances{};
    /** @brief Time the revolution took, in seconds. */
    float seconds = 0.0f;
    /** @brief Time the revolution was completed, in the esp_timer clock (microseconds). */
    int64_t completed_us = 0;
  };

  /**
   * @brief Configures the UART and the motor PWM, creates the queue and starts the reading task.
   *
   * It aborts if the hardware cannot be set up.
   */
  void begin();

  /**
   * @brief Waits for the next complete revolution.
   *
   * @param scan Receives the revolution.
   * @param timeout_ticks Maximum time to wait.
   * @return True if a revolution was received.
   */
  bool receiveScan(CompletedScan & scan, TickType_t timeout_ticks);

  /**
   * @brief Number of complete revolutions that were replaced before the consumer took them.
   *
   * @return The count since the start.
   */
  uint32_t droppedScans() const
  {
    return dropped_scans_;
  }

  /**
   * @brief Health of the serial link, as text for the diagnostics of the robot.
   *
   * @return Scan frames received, frames rejected by the checksum and revolutions dropped.
   */
  std::string diagnostics() const;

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
   * @brief Converts the samples of a scan frame into a chunk and adds it to the revolution.
   *
   * When the chunk completes a revolution, it is left in the queue for the consumer.
   *
   * @param frame Scan frame.
   */
  void assembleChunk(const xiaomi::Frame & frame);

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

  /** @brief Number of scan frames received. */
  uint32_t frames_ = 0;
  /** @brief Number of frames rejected by the checksum. */
  uint32_t bad_frames_ = 0;
  /** @brief Configuration of the driver. */
  Config config_;
  /** @brief Queue of one element with the last complete revolution. */
  QueueHandle_t queue_ = nullptr;
  /** @brief Joins the chunks into revolutions. Only the reading task uses it. */
  ScanAssembler assembler_;
  /** @brief Number of revolutions replaced before the consumer took them. */
  std::atomic<uint32_t> dropped_scans_{0};
  /** @brief Last rotation speed reported by the LIDAR in RPM. */
  volatile float current_rpm_ = 0.0f;
  /** @brief Current duty cycle of the motor PWM in LEDC counts. */
  uint32_t current_duty_ = 0;
  /** @brief Time of the last speed control update in microseconds. */
  int64_t last_control_us_ = 0;
  /** @brief Number of speed control updates, used to log the speed periodically. */
  uint32_t control_count_ = 0;
};

#endif  // XIAOMI_LIDAR_HPP
