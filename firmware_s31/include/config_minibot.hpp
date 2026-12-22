// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

/**
 * @file config_minibot.hpp
 * @brief Configuration of the Minibot's firmware: the map it navigates on, the names it uses on the
 *        ROS side, its hardware (pins, geometry, motors, laser) and its tasks.
 *
 * Same layout as the config_*.hpp headers of the micro-ros-esp32-template: version-controlled
 * constants instead of menuconfig. What cannot be version-controlled (the Wi-Fi network, its
 * password and the address of the agent) is not here: it goes in ros_local.defaults (see
 * ros_local.defaults.example and README.md).
 */

#ifndef CONFIG_MINIBOT_HPP
#define CONFIG_MINIBOT_HPP

#include <cstddef>
#include <cstdint>

/// Log tag of the app.
static constexpr char MINIBOT_TAG[] = "minibot_s31";

/// Seed of the particle filters: the same run every time.
static constexpr std::uint32_t MINIBOT_SEED = 1;

// --- Where the map is kept -----------------------------------------------------------------------
//
// The same tree in every place: <root>/maps/<name>/map.yaml and map.pgm, and an optional
// <root>/micronav.yaml that changes parameters without compiling. The app looks in each place in
// this order and uses the first that has the map; with none it does not start (a robot has no
// "built-in" world).
//   1. an SD card, if MINIBOT_SD_ENABLED;
//   2. the read-only FAT partition 'maps' of the flash, which examples/prepare_map.sh fills and
//      the build writes together with the firmware.

static constexpr bool MINIBOT_SD_ENABLED = false;
static constexpr char MINIBOT_SD_MOUNT_POINT[] = "/sdcard";
static constexpr char MINIBOT_FLASH_PARTITION[] = "maps";
static constexpr char MINIBOT_FLASH_MOUNT_POINT[] = "/flash";
/// The map: <root>/maps/<MINIBOT_MAP_NAME>/map.yaml.
static constexpr char MINIBOT_MAP_NAME[] = "lab1310";
/// The optional configuration file, <root>/<MINIBOT_CONFIG_FILE>. See docs/PARAMETERS.md.
static constexpr char MINIBOT_CONFIG_FILE[] = "micronav.yaml";

/// Cells of the map the system navigates on, at most; the PSRAM that is free is the other limit.
/// 150 000 gives 4 cm for the lab (docs/ESP32_S31.md has the numbers).
static constexpr std::size_t MINIBOT_MAX_MAP_CELLS = 150000;
static constexpr std::size_t MINIBOT_PSRAM_HEADROOM = 1024 * 1024;
static constexpr std::size_t MINIBOT_BYTES_PER_CELL = 42;
static constexpr std::size_t MINIBOT_FIXED_BYTES = 700 * 1024;

/// Where the robot starts, in the frame of the map (the lab has its origin at (-1.65, -6.13)).
/// Put the robot there, or set MINIBOT_SET_START_POSE to false and give it its pose from RViz
/// ("2D Pose Estimate").
static constexpr float MINIBOT_START_X = 1.0f;
static constexpr float MINIBOT_START_Y = -3.0f;
static constexpr float MINIBOT_START_YAW = 0.0f;
static constexpr bool MINIBOT_SET_START_POSE = true;

// --- The navigation ------------------------------------------------------------------------------

/// Rates of the two cycles (Hz). The S31 runs at 320 MHz: these are first guesses to tune on the
/// board (docs/ESP32_S31.md says how).
static constexpr float MINIBOT_CONTROL_FREQUENCY = 20.0f;
static constexpr float MINIBOT_NORMAL_FREQUENCY = 5.0f;

/// Particles of AMCL.
static constexpr std::uint16_t MINIBOT_MIN_PARTICLES = 200;
static constexpr std::uint16_t MINIBOT_MAX_PARTICLES = 500;

/// AMCL's motion noise: raise it if the localization is overconfident (a real robot slips).
static constexpr float MINIBOT_MOTION_NOISE = 0.05f;

/// Where the laser sits on the Minibot, in its base_link: x and y in m, yaw in rad. These are the
/// values of minibot_description (minibot_calibration.xacro: lidar_xyz, and lidar_zero_yaw, the
/// 66.5 degrees by which the zero of its laser is turned from the front of the robot). A scan is in
/// the frame of the laser: with the wrong yaw every beam of the scan points the wrong way and the
/// localization cannot work.
static constexpr float MINIBOT_LASER_X = -0.00921f;
static constexpr float MINIBOT_LASER_Y = -0.00085f;
static constexpr float MINIBOT_LASER_YAW = 1.16f;

/// Tasks of the runner: the control task above the navigation task, both on core 0. The sensors,
/// the drivers and micro-ROS are on core 1, as the recommended split of the cores asks.
static constexpr std::uint32_t MINIBOT_CONTROL_TASK_PRIORITY = 6;
static constexpr std::uint32_t MINIBOT_CONTROL_TASK_STACK = 8192;
static constexpr std::uint32_t MINIBOT_NAVIGATION_TASK_PRIORITY = 4;
static constexpr std::uint32_t MINIBOT_NAVIGATION_TASK_STACK = 16384;

// --- Names on the ROS side -----------------------------------------------------------------------

static constexpr char ROS_NODE_NAME[] = "micronav_s31";
/// 0 is the domain of a PC that has not changed ROS_DOMAIN_ID, and of the agent of the lab.
static constexpr std::uint32_t ROS_DOMAIN_ID = 0;

static constexpr char ROS_MAP_FRAME[] = "map";
static constexpr char ROS_ODOM_FRAME[] = "odom";
static constexpr char ROS_BASE_FRAME[] = "base_link";

static constexpr char ROS_SCAN_TOPIC[] = "/scan";
/// The frame of the laser of the Minibot.
static constexpr char ROS_LASER_FRAME[] = "laser_link";

// --- micro-ROS -----------------------------------------------------------------------------------

/// The most beams of a scan that is published: ranges only, 4 bytes per beam plus 70, which must
/// fit in one datagram of the transport's MTU (2048 bytes, app-colcon.meta in micronav's
/// microros/esp32s31). The Delta-2A gives about 400.
static constexpr std::size_t ROS_MAX_PUBLISHED_BEAMS = 480;
/// Rate at which odom -> base_link is published (Hz): what RViz needs to draw the robot smoothly.
static constexpr float ROS_TF_HZ = 20.0f;

/// The largest message that the middleware carries: the UDP MTU of app-colcon.meta (2048) times
/// the history of the reliable streams (4), minus the headers. The plan and the particles of the
/// Nav2 module are cut to fit.
static constexpr std::size_t ROS_MAX_MESSAGE_BYTES = 6000;

/// The clock of the board is synchronized with the agent's (the PC's) this often, and the call
/// waits at most this long: the sensors are stamped with the board's clock, and what is published
/// carries the PC's.
static constexpr std::uint32_t ROS_CLOCK_SYNC_PERIOD_S = 30;
static constexpr std::int32_t ROS_CLOCK_SYNC_TIMEOUT_MS = 200;

/// The agent is pinged this often; after ROS_AGENT_MAX_MISSES failed pings in a row the app
/// closes the session and connects again, as it also does at boot if the agent is not there yet.
static constexpr std::uint32_t ROS_AGENT_PING_PERIOD_MS = 1000;
static constexpr std::uint32_t ROS_AGENT_MAX_MISSES = 5;

/// The micro-ROS task, on core 1: the control and navigation cycles have core 0.
static constexpr std::uint32_t ROS_TASK_PRIORITY = 4;
static constexpr std::uint32_t ROS_TASK_STACK = 16384;

// --- The robot's hardware
// --------------------------------------------------------------------------
//
// Not run on a robot yet: the drivers compile and their logic is tested on the PC (test/), but
// nobody has connected them to a Minibot. Check the pins, then the signs of the encoders, then the
// laser, then the motors, in this order (README.md, "Bring-up").

/// GPIO numbers of the ESP32-S31 board that the Minibot's PCB is wired to. -1 is "not assigned":
/// the Minibot was designed for an ESP32 DevKit C, whose pins are not the S31's, so there is no
/// number here that could be right. Fill in the ones you wired: with a pin at -1 the board refuses
/// to start the robot.
struct MinibotPins {
  int left_in1;  ///< H-bridge of the left motor, input 1 (PWM: forward)
  int left_in2;  ///< input 2 (PWM: reverse)
  int left_enc_a;
  int left_enc_b;
  int right_in1;
  int right_in2;
  int right_enc_a;
  int right_enc_b;
  int lidar_rx;            ///< UART RX that receives the Delta-2A's data
  int lidar_motor_enable;  ///< switches on the motor of the laser
};
static constexpr MinibotPins MINIBOT_PINS = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1};

/// The UART of the laser (UART0 is the console). The Delta-2A speaks 115200 8N1.
static constexpr int MINIBOT_LIDAR_UART = 1;
static constexpr std::uint32_t MINIBOT_LIDAR_BAUD = 115200;
/// The laser's motor needs its enable pin high; some boards of the Minibot wire it inverted.
static constexpr bool MINIBOT_LIDAR_ENABLE_ACTIVE_HIGH = true;
/// Range of the laser that is believed (m). The datasheet says 0.13 to 8 m; the Minibot's Arduino
/// firmware publishes 0.05 to 6.
static constexpr float MINIBOT_LIDAR_RANGE_MIN = 0.05f;
static constexpr float MINIBOT_LIDAR_RANGE_MAX = 6.0f;

/// The robot of minibot_description (v2): the wheels and the track from its firmware (the CAD says
/// 0.0431 and 0.214), and the encoders after the gears.
static constexpr float MINIBOT_WHEEL_RADIUS = 0.0427f;
static constexpr float MINIBOT_TRACK_WIDTH = 0.2195f;
static constexpr float MINIBOT_TICKS_PER_REV = 1980.0f;
/// +1 or -1 per wheel: whether its counter goes up when the robot moves forward. The two encoders
/// face opposite ways: the Arduino firmware negates the right one. Check it by pushing the robot
/// forward by hand and reading "counts" in the log.
static constexpr float MINIBOT_LEFT_ENCODER_SIGN = 1.0f;
static constexpr float MINIBOT_RIGHT_ENCODER_SIGN = -1.0f;
/// The same for the motors: +1 if a positive duty (PWM on IN1) turns the wheel forward. The Arduino
/// firmware drives both with the same sign.
static constexpr float MINIBOT_LEFT_MOTOR_SIGN = 1.0f;
static constexpr float MINIBOT_RIGHT_MOTOR_SIGN = 1.0f;
/// The encoder glitch filter: pulses shorter than this are noise (ns).
static constexpr std::uint32_t MINIBOT_ENCODER_FILTER_NS = 1000;

/// The wheels' control loop: the Minibot's own period, and the PWM that its H-bridges are given.
static constexpr std::uint32_t MINIBOT_DRIVE_PERIOD_MS = 40;
static constexpr std::uint32_t MINIBOT_PWM_HZ = 20000;
/// The velocity of the robot is limited to what the motors and the safety of a classroom ask: the
/// Arduino firmware clamps to 0.08 to 0.3 m/s.
static constexpr float MINIBOT_MAX_LINEAR_SPEED = 0.3f;
static constexpr float MINIBOT_MAX_ANGULAR_SPEED = 2.0f;
/// If the control cycle does not give a command for this long (it hung), the motors stop (ms).
static constexpr std::uint32_t MINIBOT_COMMAND_TIMEOUT_MS = 500;
/// Gains and limits of the speed loop of each wheel. A first guess: see the tuning in README.md.
static constexpr float MINIBOT_MAX_WHEEL_SPEED = 0.35f;
static constexpr float MINIBOT_WHEEL_KP = 0.8f;
static constexpr float MINIBOT_WHEEL_KI = 2.0f;
static constexpr float MINIBOT_MIN_DUTY = 0.16f;

/// Tasks of the drivers, on core 1.
static constexpr std::uint32_t MINIBOT_LIDAR_TASK_PRIORITY = 5;
static constexpr std::uint32_t MINIBOT_LIDAR_TASK_STACK = 4096;
static constexpr std::uint32_t MINIBOT_DRIVE_TASK_PRIORITY = 5;
static constexpr std::uint32_t MINIBOT_DRIVE_TASK_STACK = 4096;

#endif  // CONFIG_MINIBOT_HPP
