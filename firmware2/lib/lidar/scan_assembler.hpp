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
 * @file scan_assembler.hpp
 * @brief Joins the chunks of a LIDAR revolution into a complete scan.
 */

#ifndef SCAN_ASSEMBLER_HPP
#define SCAN_ASSEMBLER_HPP

#include <array>
#include <cstddef>
#include <cstdint>

#include "xiaomi_protocol.hpp"

/**
 * @brief Places the chunks of the LIDAR in a grid of one sample every 0.9 degrees.
 *
 * A revolution is complete when the start angle of a chunk goes back, which means that the
 * LIDAR passed through zero degrees.
 */
class ScanAssembler
{
public:
  /// Number of samples of a complete revolution.
  static constexpr size_t SAMPLES_PER_REVOLUTION =
      xiaomi::ANGLE_UNITS_PER_REVOLUTION / xiaomi::ANGLE_UNITS_PER_SAMPLE;

  /// Distances of a revolution in distance units, indexed by angle. Zero means not valid.
  using Scan = std::array<uint16_t, SAMPLES_PER_REVOLUTION>;

  /**
   * @brief Adds a chunk to the revolution in progress.
   *
   * @param chunk Chunk received from the LIDAR.
   * @param now_us Time of the chunk in microseconds.
   * @return True if the chunk started a new revolution, so the previous one is available
   *         through scan().
   */
  bool addChunk(const xiaomi::LidarChunk & chunk, int64_t now_us);

  /**
   * @brief Last complete revolution.
   *
   * @return The distances of the revolution.
   */
  const Scan & scan() const
  {
    return completed_;
  }

  /**
   * @brief Duration of the last complete revolution.
   *
   * @return The duration in seconds.
   */
  float scanSeconds() const
  {
    return completed_seconds_;
  }

private:
  /// A backward jump of the start angle bigger than this means a new revolution (half a turn).
  static constexpr uint16_t WRAP_THRESHOLD = xiaomi::ANGLE_UNITS_PER_REVOLUTION / 2;

  /** @brief Revolution in progress. */
  Scan current_{};
  /** @brief Last complete revolution. */
  Scan completed_{};
  /** @brief Start angle of the previous chunk. */
  uint16_t last_start_angle_ = 0;
  /** @brief Time when the revolution in progress started, in microseconds. */
  int64_t revolution_start_us_ = 0;
  /** @brief Duration of the last complete revolution in seconds. */
  float completed_seconds_ = 0.0f;
  /** @brief True once a full revolution has started, so partial ones are never published. */
  bool revolution_started_ = false;
};

#endif  // SCAN_ASSEMBLER_HPP
