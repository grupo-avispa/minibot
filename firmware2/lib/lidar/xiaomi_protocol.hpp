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
 * @file xiaomi_protocol.hpp
 * @brief Serial protocol of the Xiaomi (3irobotix) Delta-2A LIDAR.
 *
 * A frame is made of: header (0xAA), length (2 bytes), protocol version (0x01), frame type
 * (0x61), command word, parameter length (2 bytes), parameters and a 16 bit checksum, which is
 * the sum of all the previous bytes.
 */

#ifndef XIAOMI_PROTOCOL_HPP
#define XIAOMI_PROTOCOL_HPP

#include <array>
#include <cstddef>
#include <cstdint>

namespace xiaomi
{

/// First byte of every frame.
inline constexpr uint8_t FRAME_HEADER = 0xAA;

/// Protocol version supported by the parser.
inline constexpr uint8_t PROTOCOL_VERSION = 0x01;

/// Type of the frames the LIDAR sends.
inline constexpr uint8_t FRAME_TYPE = 0x61;

/// Command word of the device health frames, which carry the rotation speed.
inline constexpr uint8_t COMMAND_HEALTH = 0xAE;

/// Command word of the scan frames, which carry the rotation speed and a block of samples.
inline constexpr uint8_t COMMAND_SCAN = 0xAD;

/// Maximum number of parameter bytes the parser accepts.
inline constexpr size_t MAX_PARAMETERS = 128;

/// Number of bytes of a scan frame before the first sample.
inline constexpr size_t SCAN_HEADER_BYTES = 5;

/// Number of bytes of each sample: quality and distance (2 bytes).
inline constexpr size_t SAMPLE_BYTES = 3;

/// Maximum number of samples a scan frame can carry.
inline constexpr size_t MAX_CHUNK_SAMPLES = (MAX_PARAMETERS - SCAN_HEADER_BYTES) / SAMPLE_BYTES;

/// Rotation speed unit of the frames in RPM (0.05 revolutions per second).
inline constexpr float RPM_PER_SPEED_UNIT = 3.0f;

/// Angle unit of the frames in degrees.
inline constexpr float DEGREES_PER_ANGLE_UNIT = 0.01f;

/// Distance unit of the frames in meters (0.25 mm).
inline constexpr float METERS_PER_DISTANCE_UNIT = 0.25f * 0.001f;

/// Number of angle units of a full revolution (360 degrees).
inline constexpr uint16_t ANGLE_UNITS_PER_REVOLUTION = 36000;

/// Number of samples of a full revolution: 16 frames of 24 samples, 2250 angle units apart
/// (measured on the Delta-2A: 2000 samples per second at 315 RPM).
inline constexpr uint32_t SAMPLES_PER_REVOLUTION = 384;

/**
 * @brief A frame received from the LIDAR.
 */
struct Frame
{
  /** @brief Command word that defines the content of the parameters. */
  uint8_t command = 0;
  /** @brief Number of valid bytes in parameters. */
  uint16_t parameter_length = 0;
  /** @brief Payload of the frame. */
  std::array<uint8_t, MAX_PARAMETERS> parameters{};
};

/**
 * @brief Samples of one scan frame: a block of about 22 degrees of a revolution.
 */
struct LidarChunk
{
  /** @brief Angle of the first sample, in angle units. */
  uint16_t start_angle = 0;
  /** @brief Number of valid entries in distances. */
  uint8_t sample_count = 0;
  /** @brief Distances in distance units. A zero means that the sample is not valid. */
  std::array<uint16_t, MAX_CHUNK_SAMPLES> distances{};
};

/**
 * @brief Incremental parser that rebuilds frames from the bytes of the serial port.
 *
 * Invalid bytes are discarded and the parser resynchronizes on the next header.
 */
class FrameParser
{
public:
  /**
   * @brief Processes one byte of the stream.
   *
   * @param byte Received byte.
   * @return True if the byte completed a valid frame, available through frame().
   */
  bool feed(uint8_t byte);

  /**
   * @brief Last frame completed by feed().
   *
   * @return The frame.
   */
  const Frame & frame() const
  {
    return frame_;
  }

public:
  /** @brief Number of frames rejected by the checksum since the start. */
  uint32_t checksumErrors() const
  {
    return checksum_errors_;
  }

private:
  /**
   * @brief Position of the parser inside a frame.
   */
  enum class State
  {
    /** @brief Waiting for the header. */
    HEADER,
    /** @brief Reading the most significant byte of the frame length. */
    LENGTH_HIGH,
    /** @brief Reading the least significant byte of the frame length. */
    LENGTH_LOW,
    /** @brief Reading the protocol version. */
    VERSION,
    /** @brief Reading the frame type. */
    TYPE,
    /** @brief Reading the command word. */
    COMMAND,
    /** @brief Reading the most significant byte of the parameter length. */
    PARAMETER_LENGTH_HIGH,
    /** @brief Reading the least significant byte of the parameter length. */
    PARAMETER_LENGTH_LOW,
    /** @brief Reading the parameters. */
    PARAMETERS,
    /** @brief Reading the most significant byte of the checksum. */
    CHECKSUM_HIGH,
    /** @brief Reading the least significant byte of the checksum. */
    CHECKSUM_LOW,
  };

  /** @brief Current position in the frame. */
  State state_ = State::HEADER;
  /** @brief Frame being built. */
  Frame frame_;
  /** @brief Checksum computed over the bytes received so far. */
  uint16_t checksum_ = 0;
  /** @brief Checksum received in the frame. */
  uint16_t received_checksum_ = 0;
  /** @brief Number of frames rejected by the checksum. */
  uint32_t checksum_errors_ = 0;
  /** @brief Number of parameter bytes received so far. */
  uint16_t parameter_count_ = 0;
};

}  // namespace xiaomi

#endif  // XIAOMI_PROTOCOL_HPP
