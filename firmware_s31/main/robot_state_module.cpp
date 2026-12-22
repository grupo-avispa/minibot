// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

// What the real robot publishes for RViz. See robot_state_module.hpp.

#include "robot_state_module.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <geometry_msgs/msg/transform_stamped.h>
#include <rclc/rclc.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <tf2_msgs/msg/tf_message.h>

#include "ros_helpers.hpp"

namespace minibot {

namespace {

constexpr char kTag[] = "robot_state";
constexpr std::size_t kFrameBytes = 24;
constexpr std::size_t kTransforms = 2;  // odom -> base_link and base_link -> laser

std::uint64_t period_us(float hz) {
  return hz > 0.0f ? static_cast<std::uint64_t>(1.0e6f / hz) : 0;
}

}  // namespace

struct RobotStateModule::Messages {
  rcl_publisher_t scan_pub{};
  rcl_publisher_t tf_pub{};

  sensor_msgs__msg__LaserScan scan{};
  std::unique_ptr<float[]> ranges;
  std::array<char, kFrameBytes> scan_frame{};

  tf2_msgs__msg__TFMessage tf{};
  std::array<geometry_msgs__msg__TransformStamped, kTransforms> transforms{};
  std::array<std::array<char, kFrameBytes>, 2 * kTransforms> transform_frames{};
};

RobotStateModule::RobotStateModule(SensorTap& tap, const micronav::protocol::RosClock& clock,
                                   const RobotStateConfig& config)
    : tap_(tap), clock_(clock), config_(config) {}

RobotStateModule::~RobotStateModule() = default;

bool RobotStateModule::create(rcl_node_t& node, rclc_support_t& /*support*/,
                              rclc_executor_t& /*executor*/) {
  m_ = std::make_unique<Messages>();
  Messages& m = *m_;
  last_odometry_sequence_ = last_scan_sequence_ = 0;
  last_tf_us_ = 0;

  // /scan: the ranges are the buffer that publish_scan() fills; the intensities are not sent.
  m.ranges = std::make_unique<float[]>(config_.max_beams);
  m.scan.ranges.data = m.ranges.get();
  m.scan.ranges.capacity = config_.max_beams;
  bind_string(m.scan.header.frame_id, m.scan_frame.data(), kFrameBytes);
  set_string(m.scan.header.frame_id, config_.laser_frame);

  // /tf: odom -> base_link, and base_link -> laser, which never changes but is sent with it so
  // that the app needs no /tf_static (a transient local topic that RViz must find latched).
  m.tf.transforms.data = m.transforms.data();
  m.tf.transforms.capacity = kTransforms;
  m.tf.transforms.size = kTransforms;
  const char* const parents[kTransforms] = {config_.odom_frame, config_.base_frame};
  const char* const children[kTransforms] = {config_.base_frame, config_.laser_frame};
  for (std::size_t i = 0; i < kTransforms; ++i) {
    char* parent = m.transform_frames[2 * i].data();
    char* child = m.transform_frames[2 * i + 1].data();
    bind_string(m.transforms[i].header.frame_id, parent, kFrameBytes);
    bind_string(m.transforms[i].child_frame_id, child, kFrameBytes);
    set_string(m.transforms[i].header.frame_id, parents[i]);
    set_string(m.transforms[i].child_frame_id, children[i]);
  }
  set_transform(m.transforms[1].transform, config_.laser_in_base);

  // The sensors are best effort: a lost scan is replaced by the next one, and a reliable stream
  // would stop the task of micro-ROS while it waits for the acknowledgement of a scan that the
  // network lost. RViz's LaserScan display must be Best Effort too (ros/s31.rviz is).
  bool ok = true;
  ok &= succeeded(rclc_publisher_init_best_effort(
                      &m.scan_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
                      config_.scan_topic),
                  kTag, "/scan");
  // The transforms are reliable: tf2 listeners subscribe reliable and a best effort publisher
  // would not match them.
  ok &=
      succeeded(rclc_publisher_init_default(
                    &m.tf_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(tf2_msgs, msg, TFMessage), "/tf"),
                kTag, "/tf");
  return ok;
}

void RobotStateModule::destroy(rcl_node_t& node) {
  if (!m_) {
    return;
  }
  ignore(rcl_publisher_fini(&m_->tf_pub, &node));
  ignore(rcl_publisher_fini(&m_->scan_pub, &node));
  m_.reset();
}

void RobotStateModule::spin_once(std::uint64_t now_us) {
  if (!m_) {
    return;
  }
  publish_transforms(now_us);
  publish_scan();
}

// The transforms at tf_hz, with the time at which the odometry was measured (not the time of
// publication: the odometry of a real robot is stamped where it is measured).
void RobotStateModule::publish_transforms(std::uint64_t now_us) {
  Messages& m = *m_;
  if (now_us - last_tf_us_ < period_us(config_.tf_hz)) {
    return;
  }
  OdometryRecord record;
  if (!tap_.copy(record, last_odometry_sequence_)) {
    return;
  }
  last_odometry_sequence_ = record.sequence;
  last_tf_us_ = now_us;
  const std::int64_t stamp = clock_.to_ros_ns(record.odometry.stamp_us);
  for (geometry_msgs__msg__TransformStamped& t : m.transforms) {
    set_stamp(t.header.stamp, stamp);
  }
  set_transform(m.transforms[0].transform, record.odometry.pose);
  succeeded(rcl_publish(&m.tf_pub, &m.tf, nullptr), kTag, "/tf");
}

void RobotStateModule::publish_scan() {
  Messages& m = *m_;
  if (!tap_.copy(scan_, last_scan_sequence_)) {
    return;
  }
  last_scan_sequence_ = scan_.sequence;
  const std::size_t count = scan_.count;
  if (count == 0 || count > config_.max_beams) {
    return;  // nothing, or more than one datagram holds: not cut
  }
  std::copy_n(scan_.ranges.begin(), count, m.ranges.get());
  sensor_msgs__msg__LaserScan& msg = m.scan;
  msg.ranges.size = count;
  set_stamp(msg.header.stamp, clock_.to_ros_ns(scan_.stamp_us));
  msg.angle_min = scan_.angle_min;
  msg.angle_increment = scan_.angle_increment;
  msg.angle_max = scan_.angle_min + static_cast<float>(count - 1) * scan_.angle_increment;
  msg.scan_time = scan_.scan_time;
  msg.time_increment = scan_.scan_time > 0.0f ? scan_.scan_time / static_cast<float>(count) : 0.0f;
  msg.range_min = scan_.range_min;
  msg.range_max = scan_.range_max;
  succeeded(rcl_publish(&m.scan_pub, &msg, nullptr), kTag, "/scan");
}

}  // namespace minibot
