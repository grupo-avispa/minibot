// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

#include "minibot/delta2a.hpp"

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

namespace {

using minibot::Delta2AConfig;
using minibot::Delta2AParser;

// One scan data frame as the scanner sends it: 5 bytes of header of the parameters, then 3 bytes
// per sample (strength, range high, range low).
std::vector<std::uint8_t> frame(std::uint16_t start_angle, const std::vector<std::uint16_t>& ranges,
                                std::uint8_t command = 0xAD) {
  std::vector<std::uint8_t> parameters = {0x10, 0x00, 0x00,
                                          static_cast<std::uint8_t>(start_angle >> 8),
                                          static_cast<std::uint8_t>(start_angle & 0xFF)};
  for (const std::uint16_t r : ranges) {
    parameters.push_back(0x20);
    parameters.push_back(static_cast<std::uint8_t>(r >> 8));
    parameters.push_back(static_cast<std::uint8_t>(r & 0xFF));
  }
  std::vector<std::uint8_t> bytes = {0xAA,
                                     0x00,
                                     0x00,
                                     0x01,
                                     0x61,
                                     command,
                                     static_cast<std::uint8_t>(parameters.size() >> 8),
                                     static_cast<std::uint8_t>(parameters.size() & 0xFF)};
  bytes.insert(bytes.end(), parameters.begin(), parameters.end());
  std::uint16_t sum = 0;
  for (const std::uint8_t b : bytes) {
    sum = static_cast<std::uint16_t>(sum + b);
  }
  bytes.push_back(static_cast<std::uint8_t>(sum >> 8));
  bytes.push_back(static_cast<std::uint8_t>(sum & 0xFF));
  return bytes;
}

// Pushes the bytes; returns how many revolutions they completed.
int push_all(Delta2AParser& parser, const std::vector<std::uint8_t>& bytes) {
  int revolutions = 0;
  for (const std::uint8_t b : bytes) {
    revolutions += parser.push(b) ? 1 : 0;
  }
  return revolutions;
}

// A revolution of `frames` frames of 16 samples, whose angle grows from `first` by 2250 each.
std::vector<std::uint8_t> revolution(int frames, std::uint16_t range, std::uint16_t first = 0) {
  std::vector<std::uint8_t> out;
  for (int i = 0; i < frames; ++i) {
    const auto bytes = frame(static_cast<std::uint16_t>(first + i * 2250),
                             std::vector<std::uint16_t>(16, static_cast<std::uint16_t>(range + i)));
    out.insert(out.end(), bytes.begin(), bytes.end());
  }
  return out;
}

TEST(Delta2A, FirstRevolutionIsDroppedBecauseItStartedInMidAir) {
  Delta2AParser parser;
  EXPECT_EQ(push_all(parser, revolution(16, 4000)), 0);
  // The zero is passed in the first frame of the next one: the revolution before it is partial.
  EXPECT_EQ(push_all(parser, frame(0, std::vector<std::uint16_t>(16, 4000))), 0);
  EXPECT_EQ(parser.frames_bad(), 0u);
}

// The revolutions of these tests: 16 frames of 16 samples, the samples of frame i being range + i
// units. The first zero that the parser sees only synchronizes it (what came before is the end of
// a revolution that began before the first byte); the next revolution is published when the zero
// is passed again, with the frame that passed it, so 15 + 1 frames.
Delta2AParser synchronized(const Delta2AConfig& config = {}) {
  Delta2AParser parser(config);
  (void)push_all(parser, revolution(16, 4000));
  EXPECT_EQ(push_all(parser, revolution(16, 4000)), 0);  // its first frame passes the zero
  return parser;
}

TEST(Delta2A, ARevolutionIsPublishedWhenTheZeroIsPassed) {
  Delta2AParser parser = synchronized();
  EXPECT_EQ(push_all(parser, revolution(16, 4000)), 1);
  const auto scan = parser.scan();
  EXPECT_EQ(scan.ranges.size(), 256u);
  EXPECT_NEAR(scan.angle_increment * static_cast<float>(scan.ranges.size()), 6.2831853f, 1e-4f);
  EXPECT_FLOAT_EQ(scan.angle_min, 0.0f);
  EXPECT_FLOAT_EQ(scan.range_max, 6.0f);
}

TEST(Delta2A, RangesAreInQuartersOfMillimetreAndReversed) {
  Delta2AParser parser = synchronized();
  ASSERT_EQ(push_all(parser, revolution(16, 4000)), 1);
  const auto scan = parser.scan();
  // Received: frames 1 to 15 of the revolution (4001 to 4015 units) and then the frame that
  // passed the zero (4000). Reversed, that frame comes first, and the first one received last.
  EXPECT_NEAR(scan.ranges[0], 1.0f, 1e-6f);  // 4000 units = 1 m
  EXPECT_NEAR(scan.ranges[16], 4015 * 0.25e-3f, 1e-6f);
  EXPECT_NEAR(scan.ranges[255], 4001 * 0.25e-3f, 1e-6f);
}

TEST(Delta2A, KeepsTheOrderWhenNotReversed) {
  Delta2AConfig config;
  config.reverse_order = false;
  Delta2AParser parser = synchronized(config);
  ASSERT_EQ(push_all(parser, revolution(16, 4000)), 1);
  const auto scan = parser.scan();
  EXPECT_NEAR(scan.ranges[0], 4001 * 0.25e-3f, 1e-6f);
  EXPECT_NEAR(scan.ranges[16], 4002 * 0.25e-3f, 1e-6f);
  EXPECT_NEAR(scan.ranges[255], 1.0f, 1e-6f);
}

TEST(Delta2A, ZeroAndOutOfRangeAreNoReturn) {
  Delta2AConfig config;
  config.range_min = 0.1f;
  config.range_max = 2.0f;
  config.reverse_order = false;
  Delta2AParser parser = synchronized(config);
  (void)push_all(parser,
                 frame(0, std::vector<std::uint16_t>(16, 4000)));  // ends the one in progress
  // 15 frames of the next one, the first with the three cases and a good one, and the frame that
  // passes the zero.
  std::vector<std::uint8_t> bytes;
  auto add = [&bytes](const std::vector<std::uint8_t>& b) {
    bytes.insert(bytes.end(), b.begin(), b.end());
  };
  std::vector<std::uint16_t> first(16, 4000);
  first[0] = 0;      // no return
  first[1] = 1;      // 0.25 mm: closer than range_min
  first[2] = 20000;  // 5 m: farther than range_max
  add(frame(2250, first));
  for (int i = 2; i < 16; ++i) {
    add(frame(static_cast<std::uint16_t>(i * 2250), std::vector<std::uint16_t>(16, 4000)));
  }
  add(frame(0, std::vector<std::uint16_t>(16, 4000)));
  ASSERT_EQ(push_all(parser, bytes), 1);
  const auto scan = parser.scan();
  EXPECT_TRUE(std::isnan(scan.ranges[0]));
  EXPECT_TRUE(std::isnan(scan.ranges[1]));
  EXPECT_TRUE(std::isnan(scan.ranges[2]));
  EXPECT_NEAR(scan.ranges[3], 1.0f, 1e-6f);
}

TEST(Delta2A, ABadChecksumDropsTheFrameAndTheStreamResyncs) {
  Delta2AParser parser;
  auto bad = frame(0, std::vector<std::uint16_t>(16, 4000));
  bad.back() ^= 0xFF;
  EXPECT_EQ(push_all(parser, bad), 0);
  EXPECT_EQ(parser.frames_bad(), 1u);
  EXPECT_EQ(parser.frames_ok(), 0u);
  (void)push_all(parser, frame(0, std::vector<std::uint16_t>(16, 4000)));
  EXPECT_EQ(parser.frames_ok(), 1u);
}

TEST(Delta2A, GarbageBeforeAFrameIsSkipped) {
  Delta2AParser parser;
  (void)push_all(parser,
                 {0x00, 0x13, 0xFF, 0xAA, 0x01, 0x02, 0x07});  // a header, then a wrong version
  (void)push_all(parser, frame(0, std::vector<std::uint16_t>(16, 4000)));
  EXPECT_EQ(parser.frames_ok(), 1u);
}

TEST(Delta2A, OtherCommandsAreCheckedButDoNotMakeSamples) {
  Delta2AParser parser;
  (void)push_all(parser, frame(0, {}, 0xAE));
  EXPECT_EQ(parser.frames_ok(), 1u);
  EXPECT_EQ(parser.scan().ranges.size(), 0u);
}

TEST(Delta2A, AnImpossibleLengthIsNotAFrame) {
  Delta2AParser parser;
  (void)push_all(parser, {0xAA, 0x00, 0x00, 0x01, 0x61, 0xAD, 0xFF, 0xFF});
  EXPECT_EQ(parser.frames_bad(), 1u);
  (void)push_all(parser, frame(0, std::vector<std::uint16_t>(16, 4000)));
  EXPECT_EQ(parser.frames_ok(), 1u);
}

TEST(Delta2A, ARevolutionWithTooFewSamplesIsLost) {
  Delta2AParser parser = synchronized();
  // The zero is passed again after two frames only: 32 samples, below min_samples.
  (void)push_all(parser, frame(1000, std::vector<std::uint16_t>(16, 4000)));
  EXPECT_EQ(push_all(parser, frame(0, std::vector<std::uint16_t>(16, 4000))), 0);
  EXPECT_EQ(parser.revolutions_lost(), 1u);
}

TEST(Delta2A, ResetForgetsTheRevolutionInProgress) {
  Delta2AParser parser;
  (void)push_all(parser, revolution(16, 4000));
  parser.reset();
  EXPECT_EQ(push_all(parser, revolution(16, 4000)), 0);
}

}  // namespace
