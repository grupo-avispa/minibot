// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

// The frames of the Delta-2A laser scanner. See delta2a.hpp.

#include "minibot/delta2a.hpp"

#include <cmath>
#include <limits>

namespace minibot {

namespace nav = micronav::nav;

namespace {

constexpr std::uint8_t kFrameHeader = 0xAA;
constexpr std::uint8_t kProtocolVersion = 0x01;
constexpr std::uint8_t kFrameType = 0x61;
constexpr std::uint8_t kScanData = 0xAD;

// Layout of the parameters of a scan data frame.
constexpr std::size_t kStartAngleHigh = 3;
constexpr std::size_t kSamplesOffset = 5;
constexpr std::size_t kBytesPerSample = 3;

constexpr float kRangeUnit = 0.25e-3f;  // m per unit of the scanner
constexpr float kTwoPi = 6.28318530717958647692f;

}  // namespace

void Delta2AParser::reset() noexcept {
  state_ = State::kHeader;
  raw_count_ = 0;
  raw_overflow_ = false;
  last_start_angle_ = 0;
  synced_ = false;
}

bool Delta2AParser::push(std::uint8_t byte) noexcept {
  // The checksum covers every byte before it: it is added here, and the two bytes of the checksum
  // itself are not added.
  const bool in_checksum = state_ == State::kChecksumHigh || state_ == State::kChecksumLow;
  if (!in_checksum && state_ != State::kHeader) {
    sum_ = static_cast<std::uint16_t>(sum_ + byte);
  }
  switch (state_) {
    case State::kHeader:
      if (byte == kFrameHeader) {
        sum_ = byte;
        state_ = State::kLengthHigh;
      }
      break;
    case State::kLengthHigh:
      state_ = State::kLengthLow;
      break;
    case State::kLengthLow:
      state_ = State::kProtocol;
      break;
    case State::kProtocol:
      state_ = byte == kProtocolVersion ? State::kType : State::kHeader;
      break;
    case State::kType:
      state_ = byte == kFrameType ? State::kCommand : State::kHeader;
      break;
    case State::kCommand:
      command_ = byte;
      state_ = State::kParametersLengthHigh;
      break;
    case State::kParametersLengthHigh:
      parameters_length_ = static_cast<std::uint16_t>(byte << 8);
      state_ = State::kParametersLengthLow;
      break;
    case State::kParametersLengthLow:
      parameters_length_ = static_cast<std::uint16_t>(parameters_length_ | byte);
      parameters_count_ = 0;
      if (parameters_length_ > kMaxParameters) {
        ++frames_bad_;
        state_ = State::kHeader;  // not a frame of this scanner: look for the next header
      } else {
        state_ = parameters_length_ == 0 ? State::kChecksumHigh : State::kParameters;
      }
      break;
    case State::kParameters:
      parameters_[parameters_count_++] = byte;
      if (parameters_count_ == parameters_length_) {
        state_ = State::kChecksumHigh;
      }
      break;
    case State::kChecksumHigh:
      checksum_ = static_cast<std::uint16_t>(byte << 8);
      state_ = State::kChecksumLow;
      break;
    case State::kChecksumLow:
      checksum_ = static_cast<std::uint16_t>(checksum_ | byte);
      state_ = State::kHeader;
      return finish_frame();
  }
  return false;
}

bool Delta2AParser::finish_frame() noexcept {
  if (checksum_ != sum_) {
    ++frames_bad_;
    return false;
  }
  ++frames_ok_;
  return command_ == kScanData && add_samples();
}

// Adds the samples of the frame to the revolution, and closes the revolution if the scanner
// passed its zero in this frame.
bool Delta2AParser::add_samples() noexcept {
  if (parameters_length_ < kSamplesOffset) {
    ++frames_bad_;
    return false;
  }
  const auto start_angle = static_cast<std::uint16_t>((parameters_[kStartAngleHigh] << 8) |
                                                      parameters_[kStartAngleHigh + 1]);
  const std::size_t count = (parameters_length_ - kSamplesOffset) / kBytesPerSample;
  for (std::size_t i = 0; i < count; ++i) {
    const std::size_t at = kSamplesOffset + i * kBytesPerSample;
    const auto range = static_cast<std::uint16_t>((parameters_[at + 1] << 8) | parameters_[at + 2]);
    if (raw_count_ < raw_.size()) {
      raw_[raw_count_++] = range;
    } else {
      raw_overflow_ = true;
    }
  }
  const bool passed_zero = start_angle < last_start_angle_;
  last_start_angle_ = start_angle;
  if (passed_zero && !synced_) {
    // The first pass of the zero: what came before it is the end of a revolution that started
    // before the first byte, so it is not a whole one.
    synced_ = true;
    raw_count_ = 0;
    raw_overflow_ = false;
    return false;
  }
  return passed_zero && close_revolution();
}

bool Delta2AParser::close_revolution() noexcept {
  const std::size_t count = raw_count_;
  const bool complete = !raw_overflow_ && count >= config_.min_samples;
  raw_count_ = 0;
  raw_overflow_ = false;
  if (!complete) {
    ++revolutions_lost_;
    return false;
  }
  for (std::size_t i = 0; i < count; ++i) {
    const std::uint16_t units = raw_[config_.reverse_order ? count - 1 - i : i];
    const float range = static_cast<float>(units) * kRangeUnit;
    const bool valid = units != 0 && range >= config_.range_min && range <= config_.range_max;
    ranges_[i] = valid ? range : std::numeric_limits<float>::quiet_NaN();
  }
  range_count_ = count;
  return true;
}

nav::LaserScanView Delta2AParser::scan() const noexcept {
  nav::LaserScanView view;
  view.angle_min = 0.0f;
  view.angle_increment = range_count_ > 0 ? kTwoPi / static_cast<float>(range_count_) : 0.0f;
  view.range_min = config_.range_min;
  view.range_max = config_.range_max;
  view.ranges = std::span<const float>(ranges_.data(), range_count_);
  return view;
}

}  // namespace minibot
