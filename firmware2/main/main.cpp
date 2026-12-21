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
 * @file main.cpp
 * @brief Firmware of the Minibot: differential base, LIDAR and IMU published through micro-ROS.
 *
 * The node connects to the micro-ROS Agent over WiFi (UDP), found by multicast discovery. WiFi
 * credentials and the fallback Agent address are defined in include/config_transport.hpp.
 */

#include "bmi160.hpp"
#include "config_imu.hpp"
#include "config_lidar.hpp"
#include "config_robot.hpp"
#include "config_ros.hpp"
#include "config_transport.hpp"
#include "diff_base.hpp"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ros_node.hpp"
#include "web_server.hpp"
#include "wifi.hpp"
#include "xiaomi_lidar.hpp"

namespace
{

/// Log tag of the firmware.
constexpr char TAG[] = "minibot";

/**
 * @brief Builds the configuration of a wheel motor.
 *
 * @param pwm_gpio_a GPIO of the MCPWM signal A.
 * @param pwm_gpio_b GPIO of the MCPWM signal B.
 * @param mcpwm_group MCPWM group of the motor.
 * @param encoder_gpio_a GPIO of the encoder signal A.
 * @param encoder_gpio_b GPIO of the encoder signal B.
 * @param inverted True if the motor is mounted mirrored.
 * @return The motor configuration.
 */
BdcMotor::Config makeMotorConfig(int pwm_gpio_a, int pwm_gpio_b, int mcpwm_group,
                                 int encoder_gpio_a, int encoder_gpio_b, bool inverted)
{
  BdcMotor::Config config = {};
  config.pwm_gpio_a = static_cast<gpio_num_t>(pwm_gpio_a);
  config.pwm_gpio_b = static_cast<gpio_num_t>(pwm_gpio_b);
  config.mcpwm_group = mcpwm_group;
  config.pwm_frequency_hz = MOTOR_MCPWM_FREQUENCY_HZ;
  config.pwm_resolution_hz = MOTOR_MCPWM_RESOLUTION_HZ;
  config.encoder_gpio_a = static_cast<gpio_num_t>(encoder_gpio_a);
  config.encoder_gpio_b = static_cast<gpio_num_t>(encoder_gpio_b);
  config.pcnt_high_limit = MOTOR_ENCODER_PCNT_HIGH_LIMIT;
  config.pcnt_low_limit = MOTOR_ENCODER_PCNT_LOW_LIMIT;
  config.pid_kp = MOTOR_PID_KP;
  config.pid_ki = MOTOR_PID_KI;
  config.pid_kd = MOTOR_PID_KD;
  config.pid_period_ms = MOTOR_PID_PERIOD_MS;
  config.start_reverse = inverted;
  return config;
}

/**
 * @brief Builds the configuration of the differential base from include/config_robot.hpp.
 *
 * @return The configuration.
 */
DiffBase::Config makeBaseConfig()
{
  DiffBase::Config config = {};
  config.left =
      makeMotorConfig(LEFT_MOTOR_PWM_GPIO_A, LEFT_MOTOR_PWM_GPIO_B, 0, LEFT_MOTOR_ENCODER_GPIO_A,
                      LEFT_MOTOR_ENCODER_GPIO_B, LEFT_MOTOR_INVERTED);
  config.right =
      makeMotorConfig(RIGHT_MOTOR_PWM_GPIO_A, RIGHT_MOTOR_PWM_GPIO_B, 1, RIGHT_MOTOR_ENCODER_GPIO_A,
                      RIGHT_MOTOR_ENCODER_GPIO_B, RIGHT_MOTOR_INVERTED);
  config.left_inverted = LEFT_MOTOR_INVERTED;
  config.right_inverted = RIGHT_MOTOR_INVERTED;
  config.wheel_radius_m = WHEEL_RADIUS_M;
  config.axis_length_m = AXIS_LENGTH_M;
  config.ticks_per_revolution = ENCODER_TICKS_PER_REVOLUTION;
  config.min_speed_mps = MIN_LINEAR_SPEED_MPS;
  config.max_speed_mps = MAX_LINEAR_SPEED_MPS;
  return config;
}

/**
 * @brief Builds the configuration of the LIDAR from include/config_lidar.hpp.
 *
 * @return The configuration.
 */
XiaomiLidar::Config makeLidarConfig()
{
  XiaomiLidar::Config config = {};
  config.uart_port = static_cast<uart_port_t>(LIDAR_UART_PORT);
  config.rx_gpio = static_cast<gpio_num_t>(LIDAR_UART_RX_GPIO);
  config.baud_rate = LIDAR_UART_BAUD_RATE;
  config.pwm_gpio = static_cast<gpio_num_t>(LIDAR_PWM_GPIO);
  config.pwm_frequency_hz = LIDAR_PWM_FREQUENCY_HZ;
  config.pwm_initial_duty_percent = LIDAR_PWM_INITIAL_DUTY_PERCENT;
  config.desired_rpm = LIDAR_DESIRED_RPM;
  config.task_stack_size = LIDAR_TASK_STACK_SIZE;
  config.task_priority = LIDAR_TASK_PRIORITY;
  config.task_core = LIDAR_TASK_CORE;
  return config;
}

/**
 * @brief Builds the configuration of the IMU from include/config_imu.hpp.
 *
 * @return The configuration.
 */
Bmi160::Config makeImuConfig()
{
  Bmi160::Config config = {};
  config.port = static_cast<i2c_port_num_t>(IMU_I2C_PORT);
  config.sda_gpio = static_cast<gpio_num_t>(IMU_I2C_SDA_GPIO);
  config.scl_gpio = static_cast<gpio_num_t>(IMU_I2C_SCL_GPIO);
  config.frequency_hz = IMU_I2C_FREQUENCY_HZ;
  config.address = IMU_I2C_ADDRESS;
  config.accel_range_g = IMU_ACCEL_RANGE_G;
  config.gyro_range_dps = IMU_GYRO_RANGE_DPS;
  config.calibration_samples = IMU_CALIBRATION_SAMPLES;
  config.calibration_max_noise_rads = IMU_CALIBRATION_MAX_NOISE_RADS;
  return config;
}

/**
 * @brief Builds the configuration of the WiFi manager from include/config_transport.hpp.
 *
 * @return The configuration.
 */
WifiManager::Config makeWifiConfig()
{
  WifiManager::Config config = {};
  config.default_ssid = WIFI_SSID;
  config.default_password = WIFI_PASSWORD;
  config.max_retry = WIFI_MAXIMUM_RETRY;
  config.portal_seconds = PORTAL_DURATION_S;
  config.ap_ssid_prefix = PORTAL_SSID_PREFIX;
  config.ap_password = PORTAL_PASSWORD;
  return config;
}

}  // namespace

extern "C" void app_main(void)
{
  // The devices live as long as the firmware.
  static DiffBase base(makeBaseConfig());
  static XiaomiLidar lidar(makeLidarConfig());
  static Bmi160 imu(makeImuConfig());
  static WifiManager wifi(makeWifiConfig());
  static WebServer web(wifi, {UPDATE_USER, UPDATE_PASSWORD, PORTAL_ADDRESS});

  // The IMU measures its bias at start: it goes first, while the robot is still.
  Bmi160 * imu_in_use = imu.begin() ? &imu : nullptr;
  if (imu_in_use == nullptr)
  {
    ESP_LOGW(TAG, "The IMU is not available: /imu/data_raw will not be published");
  }
  base.start();
  lidar.begin();

  // The portal is open for a minute while the robot connects to the stored network.
  wifi.setPortalListener(
      [](bool active)
      {
        web.setPortalActive(active);
      });
  web.setDiagnostics(
      []()
      {
        return lidar.diagnostics();
      });
  web.setBeforeUpdate(
      []()
      {
        base.stop();
      });
  // The network stack is initialised by the WiFi manager: the HTTP server needs it.
  wifi.begin();
  web.start();
  wifi.waitConnected(portMAX_DELAY);

  // The new firmware is kept only if it connected to the network and can be updated again.
  esp_ota_mark_app_valid_cancel_rollback();

  static RosNode node(base, lidar, imu_in_use);
  xTaskCreatePinnedToCore(&RosNode::taskEntry, "micro_ros", MICRO_ROS_TASK_STACK, &node,
                          MICRO_ROS_TASK_PRIORITY, nullptr, MICRO_ROS_TASK_CORE);
}
