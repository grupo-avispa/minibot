// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

// The Minibot's laser, encoders and motors. See real_robot.hpp.

#include "real_robot.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace minibot {

namespace nav = micronav::nav;
namespace sys = micronav::system;
namespace idf = micronav::idf;

namespace {

constexpr char kTag[] = "real_robot";
constexpr ledc_mode_t kPwmMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_bit_t kPwmBits = LEDC_TIMER_10_BIT;
constexpr std::uint32_t kPwmMax = (1u << 10) - 1u;
constexpr int kChannels = 4;  // left IN1, left IN2, right IN1, right IN2
constexpr std::size_t kUartBuffer = 2048;

bool ok(esp_err_t error, const char* what) {
  if (error != ESP_OK) {
    ESP_LOGE(kTag, "%s: %s", what, esp_err_to_name(error));
  }
  return error == ESP_OK;
}

std::uint64_t board_now_us() {
  return static_cast<std::uint64_t>(esp_timer_get_time());
}

}  // namespace

RealRobot::RealRobot(sys::NavigationSystem& system, idf::Runner& runner, SensorTap& tap,
                     const RealRobotConfig& config)
    : system_(system),
      runner_(runner),
      tap_(tap),
      config_(config),
      parser_(config.lidar),
      odometry_(config.geometry),
      controller_(config.controller) {}

bool RealRobot::pins_assigned() const {
  const std::array<int, 10> pins = {
      config_.left_in1,  config_.left_in2,          config_.left_enc_a,  config_.left_enc_b,
      config_.right_in1, config_.right_in2,         config_.right_enc_a, config_.right_enc_b,
      config_.lidar_rx,  config_.lidar_motor_enable};
  return std::all_of(pins.begin(), pins.end(), [](int pin) { return pin >= 0; });
}

bool RealRobot::init_lidar() {
  uart_config_t uart{};
  uart.baud_rate = static_cast<int>(config_.lidar_baud);
  uart.data_bits = UART_DATA_8_BITS;
  uart.parity = UART_PARITY_DISABLE;
  uart.stop_bits = UART_STOP_BITS_1;
  uart.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  uart.source_clk = UART_SCLK_DEFAULT;
  const auto port = static_cast<uart_port_t>(config_.lidar_uart);
  if (!ok(uart_driver_install(port, kUartBuffer, 0, 0, nullptr, 0), "uart_driver_install") ||
      !ok(uart_param_config(port, &uart), "uart_param_config") ||
      !ok(uart_set_pin(port, UART_PIN_NO_CHANGE, config_.lidar_rx, UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE),
          "uart_set_pin")) {
    return false;
  }
  // The motor of the laser: it only turns with its enable pin at the active level.
  gpio_config_t enable{};
  enable.pin_bit_mask = 1ULL << config_.lidar_motor_enable;
  enable.mode = GPIO_MODE_OUTPUT;
  if (!ok(gpio_config(&enable), "gpio_config(lidar enable)")) {
    return false;
  }
  return ok(gpio_set_level(static_cast<gpio_num_t>(config_.lidar_motor_enable),
                           config_.lidar_enable_active_high ? 1 : 0),
            "gpio_set_level(lidar enable)");
}

// Full quadrature (4 counts per cycle) with the two channels of the unit watching each other's
// level, as in the rotary encoder example of ESP-IDF. The count accumulates past the 16 bits of
// the counter, so WheelOdometry only sees a number that goes up and down.
bool RealRobot::init_encoder(int pin_a, int pin_b, pcnt_unit_handle_t& unit) {
  pcnt_unit_config_t unit_config{};
  unit_config.low_limit = -32768;
  unit_config.high_limit = 32767;
  unit_config.flags.accum_count = 1;
  if (!ok(pcnt_new_unit(&unit_config, &unit), "pcnt_new_unit")) {
    return false;
  }
  pcnt_glitch_filter_config_t filter{};
  filter.max_glitch_ns = config_.encoder_filter_ns;
  if (!ok(pcnt_unit_set_glitch_filter(unit, &filter), "pcnt glitch filter")) {
    return false;
  }
  pcnt_chan_config_t channel_a{};
  channel_a.edge_gpio_num = pin_a;
  channel_a.level_gpio_num = pin_b;
  pcnt_chan_config_t channel_b{};
  channel_b.edge_gpio_num = pin_b;
  channel_b.level_gpio_num = pin_a;
  pcnt_channel_handle_t a = nullptr;
  pcnt_channel_handle_t b = nullptr;
  if (!ok(pcnt_new_channel(unit, &channel_a, &a), "pcnt_new_channel a") ||
      !ok(pcnt_new_channel(unit, &channel_b, &b), "pcnt_new_channel b")) {
    return false;
  }
  return ok(pcnt_channel_set_edge_action(a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                         PCNT_CHANNEL_EDGE_ACTION_INCREASE),
            "pcnt edge a") &&
         ok(pcnt_channel_set_level_action(a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                          PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
            "pcnt level a") &&
         ok(pcnt_channel_set_edge_action(b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                         PCNT_CHANNEL_EDGE_ACTION_DECREASE),
            "pcnt edge b") &&
         ok(pcnt_channel_set_level_action(b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                          PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
            "pcnt level b") &&
         ok(pcnt_unit_enable(unit), "pcnt_unit_enable") &&
         ok(pcnt_unit_clear_count(unit), "pcnt_unit_clear_count") &&
         ok(pcnt_unit_start(unit), "pcnt_unit_start");
}

bool RealRobot::init_motors() {
  ledc_timer_config_t timer{};
  timer.speed_mode = kPwmMode;
  timer.duty_resolution = kPwmBits;
  timer.timer_num = LEDC_TIMER_0;
  timer.freq_hz = config_.pwm_hz;
  timer.clk_cfg = LEDC_AUTO_CLK;
  if (!ok(ledc_timer_config(&timer), "ledc_timer_config")) {
    return false;
  }
  const std::array<int, kChannels> pins = {config_.left_in1, config_.left_in2, config_.right_in1,
                                           config_.right_in2};
  for (int i = 0; i < kChannels; ++i) {
    ledc_channel_config_t channel{};
    channel.gpio_num = pins[static_cast<std::size_t>(i)];
    channel.speed_mode = kPwmMode;
    channel.channel = static_cast<ledc_channel_t>(i);
    channel.timer_sel = LEDC_TIMER_0;
    channel.duty = 0;
    if (!ok(ledc_channel_config(&channel), "ledc_channel_config")) {
      return false;
    }
  }
  return true;
}

bool RealRobot::start() {
  if (!pins_assigned()) {
    ESP_LOGE(kTag,
             "a pin of MINIBOT_PINS (config_minibot.hpp) is -1: assign the GPIO numbers that the "
             "Minibot is wired to, or use the board with Gazebo (micronav examples/ros_robot_s31)");
    return false;
  }
  if (!init_motors() || !init_encoder(config_.left_enc_a, config_.left_enc_b, left_unit_) ||
      !init_encoder(config_.right_enc_a, config_.right_enc_b, right_unit_) || !init_lidar()) {
    return false;
  }
  command_us_ = 0;
  xTaskCreatePinnedToCore(lidar_task, "lidar", config_.lidar_task_stack, this,
                          config_.lidar_task_priority, nullptr, 1);
  xTaskCreatePinnedToCore(drive_task, "drive", config_.drive_task_stack, this,
                          config_.drive_task_priority, nullptr, 1);
  ESP_LOGI(kTag, "laser on UART%d at %u baud, encoders and motors up", config_.lidar_uart,
           static_cast<unsigned>(config_.lidar_baud));
  return true;
}

void RealRobot::on_velocity(const sys::VelocityCommand& command) noexcept {
  // Only the velocity of a mission moves the robot; a stop, or no mission, is a brake.
  const bool navigating = command.source == sys::VelocitySource::kNavigation;
  v_ = navigating ? command.v : 0.0f;
  w_ = navigating ? command.w : 0.0f;
  command_us_ = board_now_us();
}

RealRobot::Stats RealRobot::stats() const noexcept {
  return Stats{frames_ok_, frames_bad_, revolutions_, left_count_, right_count_};
}

void RealRobot::lidar_task(void* self) {
  static_cast<RealRobot*>(self)->run_lidar();
}

void RealRobot::drive_task(void* self) {
  static_cast<RealRobot*>(self)->run_drive();
}

// The scanner sends 115200 baud of frames: a read of up to 256 bytes with a short timeout keeps
// the task from spinning when the scanner is not there.
void RealRobot::run_lidar() {
  std::array<std::uint8_t, 256> buffer{};
  const auto port = static_cast<uart_port_t>(config_.lidar_uart);
  std::uint64_t last_revolution_us = 0;
  for (;;) {
    const int count = uart_read_bytes(port, buffer.data(), buffer.size(), pdMS_TO_TICKS(20));
    for (int i = 0; i < count; ++i) {
      if (!parser_.push(buffer[static_cast<std::size_t>(i)])) {
        continue;
      }
      // The revolution was completed by this byte: that is the time of its end, and the stamp of
      // the scan is the time of its beginning.
      const std::uint64_t now = idf::Runner::clock_us();
      nav::LaserScanView view = parser_.scan();
      const bool timed = last_revolution_us != 0 && now > last_revolution_us;
      view.scan_time = timed ? static_cast<float>(now - last_revolution_us) * 1.0e-6f : 0.0f;
      view.stamp_us = timed ? last_revolution_us : now;
      last_revolution_us = now;
      system_.feed_scan(view, now);
      runner_.notify_scan();  // wake the normal cycle: a scan is waiting
      tap_.store(view);
      ++revolutions_;
    }
    frames_ok_ = parser_.frames_ok();
    frames_bad_ = parser_.frames_bad();
  }
}

// duty is -1..1 in the direction of travel of that wheel: a positive duty is PWM on IN1 with IN2
// low, a negative one the reverse, and zero is a brake (both inputs high), as the Minibot's own
// firmware does when it stops.
void RealRobot::write_motor(int channel_in1, float duty) {
  const auto in1 = static_cast<ledc_channel_t>(channel_in1);
  const auto in2 = static_cast<ledc_channel_t>(channel_in1 + 1);
  std::uint32_t d1 = kPwmMax;
  std::uint32_t d2 = kPwmMax;
  if (duty > 0.0f) {
    d1 = static_cast<std::uint32_t>(std::min(duty, 1.0f) * static_cast<float>(kPwmMax));
    d2 = 0;
  } else if (duty < 0.0f) {
    d1 = 0;
    d2 = static_cast<std::uint32_t>(std::min(-duty, 1.0f) * static_cast<float>(kPwmMax));
  }
  ledc_set_duty(kPwmMode, in1, d1);
  ledc_set_duty(kPwmMode, in2, d2);
  ledc_update_duty(kPwmMode, in1);
  ledc_update_duty(kPwmMode, in2);
}

void RealRobot::run_drive() {
  const TickType_t period = pdMS_TO_TICKS(config_.drive_period_ms);
  TickType_t last_wake = xTaskGetTickCount();
  std::uint64_t last_us = idf::Runner::clock_us();
  const float half_track = 0.5f * config_.geometry.track_width;
  for (;;) {
    vTaskDelayUntil(&last_wake, period);
    int left = 0;
    int right = 0;
    (void)pcnt_unit_get_count(left_unit_, &left);
    (void)pcnt_unit_get_count(right_unit_, &right);
    const std::uint64_t now = idf::Runner::clock_us();
    const nav::OdomSample sample = odometry_.update(left, right, now);
    system_.feed_odometry(sample);
    tap_.store(sample);
    left_count_ = left;
    right_count_ = right;

    // The command, if the control cycle is alive: otherwise the motors brake.
    const std::uint64_t age_us = now - std::min(now, command_us_.load());
    const bool alive = command_us_ != 0 && age_us < config_.command_timeout_ms * 1000ull;
    const float v =
        alive ? std::clamp(v_.load(), -config_.max_linear_speed, config_.max_linear_speed) : 0.0f;
    const float w =
        alive ? std::clamp(w_.load(), -config_.max_angular_speed, config_.max_angular_speed) : 0.0f;
    const float dt = static_cast<float>(now - last_us) * 1.0e-6f;
    last_us = now;
    const WheelDuty duty = controller_.update(v, w, sample.v - sample.w * half_track,
                                              sample.v + sample.w * half_track, dt);
    write_motor(0, config_.left_motor_sign * duty.left);
    write_motor(2, config_.right_motor_sign * duty.right);
  }
}

}  // namespace minibot
