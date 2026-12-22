// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

/**
 * @file robot_state_module.hpp
 * @brief What the real robot tells the PC so that RViz shows it: its laser scan and the transforms
 *        odom -> base_link and base_link -> laser.
 *
 * The robot navigates by itself on the board; this module only publishes what its sensors
 * measured, as the firmware of the Minibot does. Nothing comes back through it. The Nav2 module
 * publishes the rest (map -> odom, /amcl_pose, the plan, the particles).
 *
 * It is the second MicroRosModule of the repository next to Nav2MicroRosModule: the one of the
 * integrator's robot that docs/MICROROS.md describes. It reads what the sensors' task did through
 * a SensorTap and never touches the NavigationSystem.
 *
 * The scan is sent with its ranges only (a LaserScan of 400 beams is 1.7 KB and has to fit in one
 * datagram of 2048 bytes: ROS_MAX_PUBLISHED_BEAMS in config_minibot.hpp); one with more beams is
 * not sent, never cut.
 */

#ifndef ROBOT_STATE_MODULE_HPP
#define ROBOT_STATE_MODULE_HPP

#include <cstddef>
#include <cstdint>
#include <memory>

#include <micronav/microros/microros_module.hpp>
#include <micronav/nav/pose.hpp>
#include <micronav/protocol/protocol.hpp>

#include "sensor_tap.hpp"

namespace minibot {

struct RobotStateConfig {
  const char* odom_frame{"odom"};
  const char* base_frame{"base_link"};
  const char* laser_frame{"laser_link"};
  const char* scan_topic{"/scan"};
  micronav::nav::Pose2D laser_in_base{};  ///< where the laser sits in base_link
  float tf_hz{20.0f};                     ///< rate of the transforms
  std::size_t max_beams{480};             ///< the most beams of a scan that is published
};

class RobotStateModule final : public micronav::microros::MicroRosModule {
 public:
  /// `tap` and `clock` must outlive the module. `clock` converts the board's time to ROS time.
  RobotStateModule(SensorTap& tap, const micronav::protocol::RosClock& clock,
                   const RobotStateConfig& config);
  ~RobotStateModule() override;

  [[nodiscard]] const char* name() const noexcept override { return "robot_state"; }
  /// /scan and /tf.
  [[nodiscard]] micronav::protocol::EntityCount entities() const noexcept override {
    return micronav::protocol::EntityCount{2, 0, 0, 0, 0};
  }
  [[nodiscard]] std::size_t executor_handles() const noexcept override { return 0; }
  [[nodiscard]] bool create(rcl_node_t& node, rclc_support_t& support,
                            rclc_executor_t& executor) override;
  void destroy(rcl_node_t& node) override;
  void spin_once(std::uint64_t now_us) override;

 private:
  struct Messages;  // the messages and their buffers, built in create()

  void publish_transforms(std::uint64_t now_us);
  void publish_scan();

  SensorTap& tap_;
  const micronav::protocol::RosClock& clock_;
  RobotStateConfig config_;
  std::unique_ptr<Messages> m_;
  ScanRecord scan_;  // 2 KB: a member, not a local of the 16 KB stack of the micro-ROS task
  std::uint32_t last_odometry_sequence_{0};
  std::uint32_t last_scan_sequence_{0};
  std::uint64_t last_tf_us_{0};
};

}  // namespace minibot

#endif  // ROBOT_STATE_MODULE_HPP
