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
 * @file xiaomi_protocol.cpp
 * @brief Implementation of the Xiaomi LIDAR frame parser.
 */

#include "xiaomi_protocol.hpp"

namespace xiaomi
{

bool FrameParser::feed(uint8_t byte)
{
  switch (state_)
  {
    case State::HEADER:
      if (byte == FRAME_HEADER)
      {
        checksum_ = byte;
        state_ = State::LENGTH_HIGH;
      }
      return false;
    case State::LENGTH_HIGH:
      checksum_ += byte;
      state_ = State::LENGTH_LOW;
      return false;
    case State::LENGTH_LOW:
      checksum_ += byte;
      state_ = State::VERSION;
      return false;
    case State::VERSION:
      checksum_ += byte;
      state_ = (byte == PROTOCOL_VERSION) ? State::TYPE : State::HEADER;
      return false;
    case State::TYPE:
      checksum_ += byte;
      state_ = (byte == FRAME_TYPE) ? State::COMMAND : State::HEADER;
      return false;
    case State::COMMAND:
      checksum_ += byte;
      frame_.command = byte;
      state_ = State::PARAMETER_LENGTH_HIGH;
      return false;
    case State::PARAMETER_LENGTH_HIGH:
      checksum_ += byte;
      frame_.parameter_length = static_cast<uint16_t>(byte << 8);
      state_ = State::PARAMETER_LENGTH_LOW;
      return false;
    case State::PARAMETER_LENGTH_LOW:
      checksum_ += byte;
      frame_.parameter_length |= byte;
      parameter_count_ = 0;
      if (frame_.parameter_length > MAX_PARAMETERS)
      {
        state_ = State::HEADER;
      }
      else
      {
        state_ = (frame_.parameter_length == 0) ? State::CHECKSUM_HIGH : State::PARAMETERS;
      }
      return false;
    case State::PARAMETERS:
      checksum_ += byte;
      frame_.parameters[parameter_count_++] = byte;
      if (parameter_count_ == frame_.parameter_length)
      {
        state_ = State::CHECKSUM_HIGH;
      }
      return false;
    case State::CHECKSUM_HIGH:
      received_checksum_ = static_cast<uint16_t>(byte << 8);
      state_ = State::CHECKSUM_LOW;
      return false;
    case State::CHECKSUM_LOW:
      received_checksum_ |= byte;
      state_ = State::HEADER;
      if (received_checksum_ != checksum_)
      {
        ++checksum_errors_;
      }
      return received_checksum_ == checksum_;
  }
  return false;
}

}  // namespace xiaomi
