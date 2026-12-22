// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

/**
 * @file main.cpp
 * @brief The firmware of the Minibot on the ESP32-S31: the micronav library, fed with the readings
 *        of the robot's own laser and wheel encoders, and micro-ROS to talk to the PC.
 *
 * The robot's drivers (RealRobot) hand every scan and every odometry step to the library with
 * feed_scan() and feed_odometry(), and the velocity that the library asks for goes to the motors.
 * What the sensors read is also published to the PC for RViz (RobotStateModule), and the missions
 * come from there: RViz ("2D Goal Pose") or the action navigate_to_pose. The app does not end.
 *
 * The map comes from the flash (or the SD card); without it the app stops, because a robot has no
 * "built-in" world. One task owns micro-ROS (rcl and rclc are not safe between threads). It
 * connects to the agent over Wi-Fi, and if the agent goes away it closes the session and connects
 * again, so the agent can be restarted without restarting the board. The navigation keeps running
 * all along.
 */

#include <cstdio>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <uros_network_interfaces.h>

#include <micronav/idf/allocators.hpp>
#include <micronav/idf/config_file.hpp>
#include <micronav/idf/map_store.hpp>
#include <micronav/idf/runner.hpp>
#include <micronav/microros/nav2_microros_module.hpp>
#include <micronav/protocol/protocol.hpp>
#include <micronav/system/navigation_system.hpp>

#include "config_minibot.hpp"
#include "real_robot.hpp"
#include "robot_state_module.hpp"
#include "ros_helpers.hpp"
#include "sensor_tap.hpp"

namespace {

namespace nav = micronav::nav;
namespace idf = micronav::idf;
namespace sys = micronav::system;
namespace mros = micronav::microros;

constexpr char kTag[] = "minibot";

double megabytes(std::size_t bytes) {
  return static_cast<double>(bytes) / (1024.0 * 1024.0);
}

// Big objects are static: the stack of the main task is small.
sys::NavigationSystem g_system;
nav::OccupancyGrid g_world;  // the map at its full resolution, as it is stored
nav::OccupancyGrid g_map;    // what the system navigates on: the same, merged in blocks if needed
idf::Runner g_runner;
micronav::protocol::RosClock g_clock;
minibot::SensorTap g_tap;

// What the Nav2 module needs to stamp what it publishes: the PC's time, not the board's.
std::int64_t ros_time(void* clock, std::uint64_t board_us) {
  return static_cast<const micronav::protocol::RosClock*>(clock)->to_ros_ns(board_us);
}

// The two modules of the node: the Nav2 protocol, and what the robot senses. Set in app_main.
mros::MicroRosModule* g_nav2_module = nullptr;
mros::MicroRosModule* g_robot_module = nullptr;

std::uint64_t board_now_us() {
  return static_cast<std::uint64_t>(esp_timer_get_time());
}

// Gives the clock a reading of the PC's time (the agent's) against the board's: the robot's own
// sensors are stamped with the board's clock, and what is published has to carry the PC's.
void sync_clock_with_agent() {
  if (rmw_uros_sync_session(ROS_CLOCK_SYNC_TIMEOUT_MS) != RMW_RET_OK) {
    ESP_LOGW(kTag,
             "the clock could not be synchronized with the agent: the stamps are the board's");
    return;
  }
  g_clock.observe(board_now_us(), rmw_uros_epoch_nanos());
}

// One session with the agent: from the connection to its loss. false if it could not even start.
bool run_session() {
  rcl_allocator_t allocator = rcl_get_default_allocator();
  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&init_options, allocator) != RCL_RET_OK ||
      rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID) != RCL_RET_OK) {
    return false;
  }
  rmw_init_options_t* rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
  if (rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT,
                                       rmw_options) != RMW_RET_OK) {
    return false;
  }
  // Without this, rclc_support_init() waits for an agent that is not there for a long time.
  if (rmw_uros_ping_agent_options(1000, 3, rmw_options) != RMW_RET_OK) {
    minibot::ignore(rcl_init_options_fini(&init_options));
    return false;
  }

  rclc_support_t support;
  rcl_node_t node = rcl_get_zero_initialized_node();
  rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
  bool ok =
      rclc_support_init_with_options(&support, 0, nullptr, &init_options, &allocator) == RCL_RET_OK;
  if (!ok) {
    minibot::ignore(rcl_init_options_fini(&init_options));
    return false;
  }
  ok = rclc_node_init_default(&node, ROS_NODE_NAME, "", &support) == RCL_RET_OK &&
       rclc_executor_init(&executor, &support.context,
                          g_nav2_module->executor_handles() + g_robot_module->executor_handles(),
                          &allocator) == RCL_RET_OK &&
       g_nav2_module->create(node, support, executor) &&
       g_robot_module->create(node, support, executor);
  if (ok) {
    ESP_LOGI(kTag, "connected to the agent at %s:%s: node '%s' with the modules '%s' and '%s'",
             CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, ROS_NODE_NAME,
             g_nav2_module->name(), g_robot_module->name());
    sync_clock_with_agent();
    std::uint64_t last_ping = board_now_us();
    std::uint64_t last_sync = last_ping;
    std::uint32_t misses = 0;
    while (misses < ROS_AGENT_MAX_MISSES && !g_nav2_module->needs_restart() &&
           !g_robot_module->needs_restart()) {
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
      const std::uint64_t now = board_now_us();
      g_nav2_module->spin_once(now);
      g_robot_module->spin_once(now);
      if (now - last_ping >= static_cast<std::uint64_t>(ROS_AGENT_PING_PERIOD_MS) * 1000u) {
        last_ping = now;
        misses = rmw_uros_ping_agent(100, 1) == RMW_RET_OK ? 0 : misses + 1;
      }
      if (now - last_sync >= static_cast<std::uint64_t>(ROS_CLOCK_SYNC_PERIOD_S) * 1000000u) {
        last_sync = now;
        sync_clock_with_agent();
      }
    }
    ESP_LOGW(kTag, "the session ended (%s)",
             misses >= ROS_AGENT_MAX_MISSES ? "the agent does not answer"
                                            : "a module asked for a restart");
  } else {
    ESP_LOGE(kTag, "could not create the micro-ROS entities");
  }
  g_robot_module->destroy(node);
  g_nav2_module->destroy(node);
  minibot::ignore(rclc_executor_fini(&executor));
  minibot::ignore(rcl_node_fini(&node));
  minibot::ignore(rclc_support_fini(&support));
  minibot::ignore(rcl_init_options_fini(&init_options));
  return ok;
}

void micro_ros_task(void* /*arg*/) {
  // Connects to the Wi-Fi of ros_local.defaults and waits for an address. The component logs the
  // outcome but returns the same either way, so the address is what tells.
  (void)uros_network_interface_initialize();
  esp_netif_ip_info_t ip{};
  esp_netif_t* wifi = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
  if (wifi == nullptr || esp_netif_get_ip_info(wifi, &ip) != ESP_OK || ip.ip.addr == 0) {
    ESP_LOGE(kTag, "no Wi-Fi: check ESP_WIFI_SSID and ESP_WIFI_PASSWORD in ros_local.defaults");
  } else {
    ESP_LOGI(kTag, "Wi-Fi up, address " IPSTR "; the agent is expected at %s:%s", IP2STR(&ip.ip),
             CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
  }
  for (;;) {
    if (!run_session()) {
      ESP_LOGW(kTag, "no agent at %s:%s: trying again", CONFIG_MICRO_ROS_AGENT_IP,
               CONFIG_MICRO_ROS_AGENT_PORT);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

void log_status() {
  const sys::SystemStatus status = g_system.status();
  const nav::Pose2D pose = g_system.fresh_pose();
  ESP_LOGI(kTag,
           "localization %d at (%.2f, %.2f, %.2f) | mission state %d | PSRAM free %.2f MB, "
           "internal RAM free %.0f KB",
           static_cast<int>(g_system.localization().status), static_cast<double>(pose.x),
           static_cast<double>(pose.y), static_cast<double>(pose.theta),
           static_cast<int>(status.mission_state),
           megabytes(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)),
           static_cast<double>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)) / 1024.0);
}

idf::MapStoreConfig make_map_store_config() {
  idf::MapStoreConfig store;
  store.tag = kTag;
  store.sd_enabled = MINIBOT_SD_ENABLED;
  store.sd.mount_point = MINIBOT_SD_MOUNT_POINT;
  store.flash_partition = MINIBOT_FLASH_PARTITION;
  store.flash_mount_point = MINIBOT_FLASH_MOUNT_POINT;
  store.map_name = MINIBOT_MAP_NAME;
  store.max_map_cells = MINIBOT_MAX_MAP_CELLS;
  store.psram_headroom = MINIBOT_PSRAM_HEADROOM;
  store.bytes_per_cell = MINIBOT_BYTES_PER_CELL;
  store.fixed_bytes = MINIBOT_FIXED_BYTES;
  return store;
}

sys::SystemConfig make_system_config() {
  sys::SystemConfig config;
  config.cycles.control_frequency = MINIBOT_CONTROL_FREQUENCY;
  config.cycles.normal_frequency = MINIBOT_NORMAL_FREQUENCY;
  config.robot.laser_in_base = nav::Pose2D{MINIBOT_LASER_X, MINIBOT_LASER_Y, MINIBOT_LASER_YAW};
  config.amcl.pf.min_particles = MINIBOT_MIN_PARTICLES;
  config.amcl.pf.max_particles = MINIBOT_MAX_PARTICLES;
  config.amcl.motion.alpha1 = config.amcl.motion.alpha2 = MINIBOT_MOTION_NOISE;
  config.amcl.motion.alpha3 = config.amcl.motion.alpha4 = MINIBOT_MOTION_NOISE;
  return config;
}

minibot::RealRobotConfig make_real_robot_config() {
  minibot::RealRobotConfig c;
  c.left_in1 = MINIBOT_PINS.left_in1;
  c.left_in2 = MINIBOT_PINS.left_in2;
  c.left_enc_a = MINIBOT_PINS.left_enc_a;
  c.left_enc_b = MINIBOT_PINS.left_enc_b;
  c.right_in1 = MINIBOT_PINS.right_in1;
  c.right_in2 = MINIBOT_PINS.right_in2;
  c.right_enc_a = MINIBOT_PINS.right_enc_a;
  c.right_enc_b = MINIBOT_PINS.right_enc_b;
  c.lidar_rx = MINIBOT_PINS.lidar_rx;
  c.lidar_motor_enable = MINIBOT_PINS.lidar_motor_enable;
  c.lidar_enable_active_high = MINIBOT_LIDAR_ENABLE_ACTIVE_HIGH;
  c.lidar_uart = MINIBOT_LIDAR_UART;
  c.lidar_baud = MINIBOT_LIDAR_BAUD;
  c.lidar.range_min = MINIBOT_LIDAR_RANGE_MIN;
  c.lidar.range_max = MINIBOT_LIDAR_RANGE_MAX;
  c.geometry.wheel_radius = MINIBOT_WHEEL_RADIUS;
  c.geometry.track_width = MINIBOT_TRACK_WIDTH;
  c.geometry.ticks_per_rev = MINIBOT_TICKS_PER_REV;
  c.geometry.left_sign = MINIBOT_LEFT_ENCODER_SIGN;
  c.geometry.right_sign = MINIBOT_RIGHT_ENCODER_SIGN;
  c.controller.track_width = MINIBOT_TRACK_WIDTH;
  c.controller.max_wheel_speed = MINIBOT_MAX_WHEEL_SPEED;
  c.controller.kp = MINIBOT_WHEEL_KP;
  c.controller.ki = MINIBOT_WHEEL_KI;
  c.controller.min_duty = MINIBOT_MIN_DUTY;
  c.left_motor_sign = MINIBOT_LEFT_MOTOR_SIGN;
  c.right_motor_sign = MINIBOT_RIGHT_MOTOR_SIGN;
  c.encoder_filter_ns = MINIBOT_ENCODER_FILTER_NS;
  c.drive_period_ms = MINIBOT_DRIVE_PERIOD_MS;
  c.pwm_hz = MINIBOT_PWM_HZ;
  c.max_linear_speed = MINIBOT_MAX_LINEAR_SPEED;
  c.max_angular_speed = MINIBOT_MAX_ANGULAR_SPEED;
  c.command_timeout_ms = MINIBOT_COMMAND_TIMEOUT_MS;
  c.lidar_task_priority = MINIBOT_LIDAR_TASK_PRIORITY;
  c.lidar_task_stack = MINIBOT_LIDAR_TASK_STACK;
  c.drive_task_priority = MINIBOT_DRIVE_TASK_PRIORITY;
  c.drive_task_stack = MINIBOT_DRIVE_TASK_STACK;
  return c;
}

}  // namespace

extern "C" void app_main(void) {
  static idf::InternalAllocator internal;
  static idf::PsramAllocator psram;
  static idf::FreeRtosMutex mutex;

  // The map: from the flash (or the card). A robot without a map has nothing to navigate on.
  const idf::MapStoreConfig store = make_map_store_config();
  const idf::StorageRoots roots = idf::mount_map_storage(store);
  const char* root = idf::load_stored_map(psram, store, roots, g_world);
  if (root == nullptr || !g_world.valid()) {
    ESP_LOGE(kTag,
             "no map '%s': run micronav examples/prepare_map.sh into storage/ and flash again (see "
             "README.md)",
             MINIBOT_MAP_NAME);
    return;
  }
  sys::SystemConfig config = make_system_config();
  sys::ConfigReport report;
  char config_path[96];
  std::snprintf(config_path, sizeof(config_path), "%s/%s", root, MINIBOT_CONFIG_FILE);
  (void)idf::load_config_file(config_path, psram, config, report);  // optional, over the C++
  if (idf::fit_navigation_map(psram, store, g_world, g_map) == 0) {
    ESP_LOGE(kTag, "the map does not fit");
    return;
  }
  if (!g_system.init(config,
                     sys::SystemDeps{internal, psram, psram, mutex, nullptr, idf::Runner::clock_us},
                     MINIBOT_SEED)) {
    ESP_LOGE(kTag, "NavigationSystem::init() failed: is the PSRAM enabled?");
    return;
  }

  // The Nav2 module.
  mros::Nav2ModuleConfig nav2_config;
  nav2_config.map_frame = ROS_MAP_FRAME;
  nav2_config.odom_frame = ROS_ODOM_FRAME;
  nav2_config.base_frame = ROS_BASE_FRAME;
  nav2_config.max_message_bytes = ROS_MAX_MESSAGE_BYTES;
  // The map of the lab does not fit in a message at a useful resolution: a map_server on the PC
  // serves the same file (micronav examples/minibot_sim/ros/pc_tools.launch.py).
  nav2_config.publish_map = false;
  nav2_config.ros_time = ros_time;
  nav2_config.ros_time_ctx = &g_clock;
  static mros::Nav2MicroRosModule nav2_module(g_system, nav2_config);
  g_nav2_module = &nav2_module;

  idf::RunnerConfig runner_config;
  runner_config.control = {0, MINIBOT_CONTROL_TASK_PRIORITY, MINIBOT_CONTROL_TASK_STACK};
  runner_config.navigation = {0, MINIBOT_NAVIGATION_TASK_PRIORITY, MINIBOT_NAVIGATION_TASK_STACK};

  static minibot::RealRobot real_robot(g_system, g_runner, g_tap, make_real_robot_config());
  static minibot::RobotStateModule state_module(
      g_tap, g_clock,
      minibot::RobotStateConfig{ROS_ODOM_FRAME, ROS_BASE_FRAME, ROS_LASER_FRAME, ROS_SCAN_TOPIC,
                                nav::Pose2D{MINIBOT_LASER_X, MINIBOT_LASER_Y, MINIBOT_LASER_YAW},
                                ROS_TF_HZ, ROS_MAX_PUBLISHED_BEAMS});
  g_robot_module = &state_module;
  if (g_runner.start(g_system, real_robot, runner_config) != ESP_OK) {
    ESP_LOGE(kTag, "could not start the runner");
    return;
  }
  if (!real_robot.start()) {
    ESP_LOGE(kTag,
             "could not start the robot's hardware (are the pins assigned in "
             "config_minibot.hpp?): the navigation is stopped");
    g_runner.stop();
    return;
  }
  ESP_LOGI(kTag, "robot: laser on UART%d at %u baud, encoders and motors up", MINIBOT_LIDAR_UART,
           static_cast<unsigned>(MINIBOT_LIDAR_BAUD));

  // The map and the initial pose. Both are queued: the normal cycle carries them out.
  (void)g_system.request_set_map(g_map, MINIBOT_MAP_NAME);
  if (MINIBOT_SET_START_POSE) {
    g_system.set_initial_pose(nav::Pose2D{MINIBOT_START_X, MINIBOT_START_Y, MINIBOT_START_YAW},
                              {0.05f, 0, 0, 0, 0.05f, 0, 0, 0, 0.05f}, idf::Runner::clock_us());
  }
  xTaskCreatePinnedToCore(micro_ros_task, "micro_ros", ROS_TASK_STACK, nullptr, ROS_TASK_PRIORITY,
                          nullptr, 1);

  // This task has nothing else to do: it tells how the system is doing.
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(10000));
    log_status();
    const minibot::RealRobot::Stats stats = real_robot.stats();
    ESP_LOGI(kTag, "laser: %u revolutions, %u frames (%u bad) | encoders: counts %d, %d",
             static_cast<unsigned>(stats.revolutions), static_cast<unsigned>(stats.frames_ok),
             static_cast<unsigned>(stats.frames_bad), static_cast<int>(stats.left_count),
             static_cast<int>(stats.right_count));
  }
}
