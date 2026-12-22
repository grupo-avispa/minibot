// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

// The frames of the 3irobotix Delta-2A laser scanner, as the Minibot has it: from the bytes of its
// UART to one LaserScanView per revolution.
//
// Pure logic: no UART, no clock and no allocation. The board's driver reads the bytes and calls
// push() with each; when a revolution is complete push() returns true and scan() has it. The stamp
// is the caller's, because only the caller knows when the bytes arrived.
//
// The wire format (it is the one that the firmware of the Minibot, grupo-avispa/minibot, parses):
//
//   0xAA | length (2, big endian) | 0x01 protocol | 0x61 type | command | parameter length (2) |
//   parameters | checksum (2)
//
// The checksum is the sum of every byte before it, modulo 65536. Command 0xAD carries samples:
// parameters[3..4] is the angle of the frame's first sample in 0.01 degrees, and from
// parameters[5] on each sample is 3 bytes: the strength of the return and the range in 0.25 mm
// (big endian). A frame has 16 or 17 samples. Command 0xAE carries the health of the device and
// is ignored here.
//
// A revolution ends when the angle of a frame is lower than the one before it: the scanner has
// passed its zero. The samples are spread evenly over the full circle, as the firmware of the
// Minibot publishes them, because the frames do not say the angle of each sample. The frame in
// which the zero was passed still belongs to the revolution that it ends, as it does there: the
// offset that this leaves is part of the calibrated yaw of the laser in the robot (the
// laser_in_base of the system's robot configuration), which was measured with that behaviour.
// The bytes that arrive before the first pass of the zero are the end of a revolution that began
// before them, and are dropped.

#ifndef MICRONAV_ROBOT_DELTA2A_HPP
#define MICRONAV_ROBOT_DELTA2A_HPP

#include <array>
#include <cstddef>
#include <cstdint>

#include "micronav/nav/laser_scan.hpp"

namespace minibot {

struct Delta2AConfig {
  float range_min{0.05f};  ///< m, closer returns are invalid (the datasheet says 0.13 m)
  float range_max{6.0f};   ///< m, farther returns are invalid (the datasheet says 8 m)
  /// The samples of a revolution are published in the order opposite to the one they arrive in:
  /// the scanner turns clockwise and ROS counts angles counter-clockwise.
  bool reverse_order{true};
  /// A revolution with fewer samples than this is thrown away: it is a start that was missed.
  std::uint16_t min_samples{100};
};

class Delta2AParser {
 public:
  /// The most samples of one revolution that are kept (the scanner gives about 400); beyond
  /// them the revolution is cut and counts as lost.
  static constexpr std::size_t kMaxSamples = 512;

  explicit Delta2AParser(const Delta2AConfig& config = {}) noexcept : config_(config) {}

  /**
   * @brief Takes the next byte of the stream.
   * @return true if this byte completed a revolution, which scan() then returns until the next
   *         call of push().
   */
  [[nodiscard]] bool push(std::uint8_t byte) noexcept;

  /// The last complete revolution. stamp_us and scan_time are 0: the caller sets them.
  [[nodiscard]] micronav::nav::LaserScanView scan() const noexcept;

  /// Frames received whole, frames dropped (bad checksum or length) and revolutions thrown away.
  /// They tell a wrong wiring or baud rate from a noisy line.
  [[nodiscard]] std::uint32_t frames_ok() const noexcept { return frames_ok_; }
  [[nodiscard]] std::uint32_t frames_bad() const noexcept { return frames_bad_; }
  [[nodiscard]] std::uint32_t revolutions_lost() const noexcept { return revolutions_lost_; }

  /// Forgets the frame and the revolution that are in progress (after the scanner was restarted).
  void reset() noexcept;

 private:
  enum class State : std::uint8_t {
    kHeader,
    kLengthHigh,
    kLengthLow,
    kProtocol,
    kType,
    kCommand,
    kParametersLengthHigh,
    kParametersLengthLow,
    kParameters,
    kChecksumHigh,
    kChecksumLow,
  };
  /// The largest parameter block that is accepted: a frame of samples has 5 + 3 * 17 bytes.
  static constexpr std::size_t kMaxParameters = 96;

  bool finish_frame() noexcept;
  bool add_samples() noexcept;
  bool close_revolution() noexcept;

  Delta2AConfig config_;
  State state_{State::kHeader};
  std::uint16_t sum_{0};
  std::uint16_t checksum_{0};
  std::uint8_t command_{0};
  std::uint16_t parameters_length_{0};
  std::size_t parameters_count_{0};
  std::array<std::uint8_t, kMaxParameters> parameters_{};

  // Ranges in the units of the scanner (0.25 mm) of the revolution that is being received, and of
  // the one that was last completed (already as meters, in the order they are published).
  std::array<std::uint16_t, kMaxSamples> raw_{};
  std::size_t raw_count_{0};
  bool raw_overflow_{false};
  std::uint16_t last_start_angle_{0};
  bool synced_{false};  // the scanner has passed its zero once since the start
  std::array<float, kMaxSamples> ranges_{};
  std::size_t range_count_{0};

  std::uint32_t frames_ok_{0};
  std::uint32_t frames_bad_{0};
  std::uint32_t revolutions_lost_{0};
};

}  // namespace minibot

#endif  // MICRONAV_ROBOT_DELTA2A_HPP
