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
 * @file scan_assembler.cpp
 * @brief Implementation of the LIDAR scan assembler.
 */

#include "scan_assembler.hpp"

bool ScanAssembler::addChunk(const xiaomi::LidarChunk & chunk, int64_t now_us)
{
  bool completed = false;
  if (static_cast<uint32_t>(chunk.start_angle) + WRAP_THRESHOLD < last_start_angle_)
  {
    if (revolution_started_)
    {
      completed_ = current_;
      completed_seconds_ = static_cast<float>(now_us - revolution_start_us_) / 1e6f;
      completed = true;
    }
    current_.fill(0);
    revolution_start_us_ = now_us;
    revolution_started_ = true;
  }
  last_start_angle_ = chunk.start_angle;

  // The frames are contiguous: the angle of the first sample, rounded to the grid of the samples.
  const size_t first_bin = (static_cast<uint32_t>(chunk.start_angle) * SAMPLES_PER_REVOLUTION +
                            xiaomi::ANGLE_UNITS_PER_REVOLUTION / 2) /
                           xiaomi::ANGLE_UNITS_PER_REVOLUTION;
  for (size_t i = 0; i < chunk.sample_count; ++i)
  {
    current_[(first_bin + i) % SAMPLES_PER_REVOLUTION] = chunk.distances[i];
  }
  return completed;
}
