// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

/**
 * @file sensor_tap.hpp
 * @brief What the robot's sensors last gave, handed from the task that reads them to the task of
 *        micro-ROS.
 *
 * Only the real robot (RealRobot) has sensors of its own, and the micro-ROS task is not the one
 * that reads them: the tap is where the last odometry and the last scan wait to be published. The
 * copies are made under a mutex for a few microseconds (a scan is 2 KB), and `sequence` tells the
 * reader whether there is anything new since the one it last took.
 */

#ifndef SENSOR_TAP_HPP
#define SENSOR_TAP_HPP

#include <array>
#include <cstdint>
#include <mutex>

#include <micronav/nav/laser_scan.hpp>
#include <micronav/nav/sensor_sync.hpp>
#include <minibot/delta2a.hpp>

namespace minibot {

/// One step of the odometry.
struct OdometryRecord {
  micronav::nav::OdomSample odometry{};
  std::uint32_t sequence{0};  ///< 0 until the first one; changes with every one
};

/// One laser scan, with a copy of its ranges (the view of the parser is valid until its next byte).
struct ScanRecord {
  std::uint64_t stamp_us{0};
  float scan_time{0.0f};
  float angle_min{0.0f};
  float angle_increment{0.0f};
  float range_min{0.0f};
  float range_max{0.0f};
  std::uint16_t count{0};
  std::array<float, Delta2AParser::kMaxSamples> ranges{};
  std::uint32_t sequence{0};
};

class SensorTap {
 public:
  void store(const micronav::nav::OdomSample& odometry);
  void store(const micronav::nav::LaserScanView& scan);
  /// false if there is nothing newer than `after`.
  [[nodiscard]] bool copy(OdometryRecord& out, std::uint32_t after) const;
  [[nodiscard]] bool copy(ScanRecord& out, std::uint32_t after) const;

 private:
  mutable std::mutex mutex_;
  OdometryRecord odometry_{};
  ScanRecord scan_{};
};

}  // namespace minibot

#endif  // SENSOR_TAP_HPP
