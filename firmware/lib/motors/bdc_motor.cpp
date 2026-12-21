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
 * @file bdc_motor.cpp
 * @brief Implementation of the brushed DC motor with closed loop speed control.
 */

#include "bdc_motor.hpp"

#include <cstdlib>

#include "esp_check.h"
#include "esp_log.h"

namespace
{

/// Log tag of the motors.
constexpr char TAG[] = "bdc_motor";

/// Glitch filter of the encoder inputs in nanoseconds.
constexpr uint32_t ENCODER_GLITCH_FILTER_NS = 1000;

/// Limit of the integral term of the PID.
constexpr int PID_INTEGRAL_LIMIT = 1000;

}  // namespace

BdcMotor::BdcMotor(const Config & config)
    : period_ms_(config.pid_period_ms), reverse_(config.start_reverse)
{
  createMotor(config);
  createEncoder(config);
  createController(config);
}

BdcMotor::~BdcMotor()
{
  if (timer_ != nullptr)
  {
    esp_timer_stop(timer_);
    esp_timer_delete(timer_);
  }
  if (pid_ != nullptr)
  {
    pid_del_control_block(pid_);
  }
  if (encoder_ != nullptr)
  {
    pcnt_unit_stop(encoder_);
    pcnt_unit_disable(encoder_);
    pcnt_del_channel(channel_a_);
    pcnt_del_channel(channel_b_);
    pcnt_del_unit(encoder_);
  }
  if (motor_ != nullptr)
  {
    bdc_motor_disable(motor_);
    bdc_motor_del(motor_);
  }
}

void BdcMotor::createMotor(const Config & config)
{
  const bdc_motor_config_t motor_config = {
      .pwma_gpio_num = static_cast<uint32_t>(config.pwm_gpio_a),
      .pwmb_gpio_num = static_cast<uint32_t>(config.pwm_gpio_b),
      .pwm_freq_hz = config.pwm_frequency_hz,
  };
  const bdc_motor_mcpwm_config_t mcpwm_config = {
      .group_id = config.mcpwm_group,
      .resolution_hz = config.pwm_resolution_hz,
  };
  ESP_ERROR_CHECK(bdc_motor_new_mcpwm_device(&motor_config, &mcpwm_config, &motor_));
}

void BdcMotor::createEncoder(const Config & config)
{
  pcnt_unit_config_t unit_config = {};
  unit_config.high_limit = config.pcnt_high_limit;
  unit_config.low_limit = config.pcnt_low_limit;
  unit_config.flags.accum_count = true;
  ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &encoder_));

  const pcnt_glitch_filter_config_t filter_config = {.max_glitch_ns = ENCODER_GLITCH_FILTER_NS};
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(encoder_, &filter_config));

  // Each channel uses one signal as the edge and the other one as the level (quadrature decoding).
  pcnt_chan_config_t channel_a_config = {};
  channel_a_config.edge_gpio_num = config.encoder_gpio_a;
  channel_a_config.level_gpio_num = config.encoder_gpio_b;
  ESP_ERROR_CHECK(pcnt_new_channel(encoder_, &channel_a_config, &channel_a_));
  pcnt_chan_config_t channel_b_config = {};
  channel_b_config.edge_gpio_num = config.encoder_gpio_b;
  channel_b_config.level_gpio_num = config.encoder_gpio_a;
  ESP_ERROR_CHECK(pcnt_new_channel(encoder_, &channel_b_config, &channel_b_));

  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(channel_a_, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                               PCNT_CHANNEL_EDGE_ACTION_INCREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(channel_a_, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(channel_b_, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                               PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(channel_b_, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

  // The watch points make the driver accumulate the count beyond the limits of the hardware.
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder_, config.pcnt_high_limit));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder_, config.pcnt_low_limit));
  ESP_ERROR_CHECK(pcnt_unit_enable(encoder_));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(encoder_));
  ESP_ERROR_CHECK(pcnt_unit_start(encoder_));
}

void BdcMotor::createController(const Config & config)
{
  // The output is the PWM duty in MCPWM ticks, so it cannot exceed one PWM period.
  const float max_duty =
      static_cast<float>(config.pwm_resolution_hz) / static_cast<float>(config.pwm_frequency_hz) -
      1.0f;
  const pid_ctrl_parameter_t pid_parameters = {
      .kp = config.pid_kp,
      .ki = config.pid_ki,
      .kd = config.pid_kd,
      .max_output = max_duty,
      .min_output = 0.0f,
      .max_integral = static_cast<float>(PID_INTEGRAL_LIMIT),
      .min_integral = -static_cast<float>(PID_INTEGRAL_LIMIT),
      .cal_type = PID_CAL_TYPE_INCREMENTAL,
  };
  const pid_ctrl_config_t pid_config = {.init_param = pid_parameters};
  ESP_ERROR_CHECK(pid_new_control_block(&pid_config, &pid_));

  const esp_timer_create_args_t timer_args = {
      .callback = &BdcMotor::pidLoopCallback,
      .arg = this,
      .dispatch_method = ESP_TIMER_TASK,
      .name = "pid_loop",
      .skip_unhandled_events = true,
  };
  ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer_));
}

void BdcMotor::start()
{
  ESP_ERROR_CHECK(bdc_motor_enable(motor_));
  setDirection(reverse_);
  ESP_ERROR_CHECK(esp_timer_start_periodic(timer_, static_cast<uint64_t>(period_ms_) * 1000));
  ESP_LOGI(TAG, "Motor started (%s)", reverse_ ? "reverse" : "forward");
}

void BdcMotor::setDirection(bool reverse)
{
  if (reverse)
  {
    ESP_ERROR_CHECK(bdc_motor_reverse(motor_));
  }
  else
  {
    ESP_ERROR_CHECK(bdc_motor_forward(motor_));
  }
  reverse_ = reverse;
}

void BdcMotor::setTarget(int ticks_per_period)
{
  if (ticks_per_period > 0 && reverse_)
  {
    setDirection(false);
  }
  else if (ticks_per_period < 0 && !reverse_)
  {
    setDirection(true);
  }
  target_magnitude_ = std::abs(ticks_per_period);
}

void BdcMotor::stop()
{
  target_magnitude_ = 0;
  ESP_ERROR_CHECK(bdc_motor_brake(motor_));
}

int BdcMotor::pulseCount() const
{
  int count = 0;
  pcnt_unit_get_count(encoder_, &count);
  return count;
}

void BdcMotor::pidLoopCallback(void * arg)
{
  static_cast<BdcMotor *>(arg)->runPidLoop();
}

void BdcMotor::runPidLoop()
{
  const int count = pulseCount();
  const int measured = count - last_count_;
  last_count_ = count;

  // The encoder counts down when the motor is driven in reverse, so the measured speed is
  // compared against the target after restoring its sign.
  const int signed_measured = reverse_ ? -measured : measured;
  const float error = static_cast<float>(target_magnitude_ - signed_measured);

  float duty = 0.0f;
  pid_compute(pid_, error, &duty);
  bdc_motor_set_speed(motor_, static_cast<uint32_t>(duty));
}
