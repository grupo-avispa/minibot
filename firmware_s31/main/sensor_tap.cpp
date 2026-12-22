// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

// What the sensors last gave. See sensor_tap.hpp.

#include "sensor_tap.hpp"

#include <algorithm>

namespace minibot {

namespace nav = micronav::nav;

void SensorTap::store(const nav::OdomSample& odometry) {
  const std::lock_guard<std::mutex> lock(mutex_);
  odometry_.odometry = odometry;
  odometry_.sequence = odometry_.sequence + 1;
}

void SensorTap::store(const nav::LaserScanView& scan) {
  const std::lock_guard<std::mutex> lock(mutex_);
  scan_.stamp_us = scan.stamp_us;
  scan_.scan_time = scan.scan_time;
  scan_.angle_min = scan.angle_min;
  scan_.angle_increment = scan.angle_increment;
  scan_.range_min = scan.range_min;
  scan_.range_max = scan.range_max;
  scan_.count = static_cast<std::uint16_t>(std::min(scan.ranges.size(), scan_.ranges.size()));
  std::copy_n(scan.ranges.begin(), scan_.count, scan_.ranges.begin());
  scan_.sequence = scan_.sequence + 1;
}

bool SensorTap::copy(OdometryRecord& out, std::uint32_t after) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (odometry_.sequence == after) {
    return false;
  }
  out = odometry_;
  return true;
}

bool SensorTap::copy(ScanRecord& out, std::uint32_t after) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (scan_.sequence == after) {
    return false;
  }
  // Only the ranges that exist: the rest of the array is not read.
  out.stamp_us = scan_.stamp_us;
  out.scan_time = scan_.scan_time;
  out.angle_min = scan_.angle_min;
  out.angle_increment = scan_.angle_increment;
  out.range_min = scan_.range_min;
  out.range_max = scan_.range_max;
  out.count = scan_.count;
  out.sequence = scan_.sequence;
  std::copy_n(scan_.ranges.begin(), scan_.count, out.ranges.begin());
  return true;
}

}  // namespace minibot
