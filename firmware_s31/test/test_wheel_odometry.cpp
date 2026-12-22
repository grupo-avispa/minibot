// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

#include "minibot/wheel_odometry.hpp"

#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

namespace {

using minibot::WheelGeometry;
using minibot::WheelOdometry;

constexpr float kPi = 3.14159265358979f;

WheelGeometry geometry() {
  WheelGeometry g;
  g.velocity_smoothing = 1.0f;  // no smoothing: the velocity of each step
  return g;
}

// The counts of a wheel that rolls `meters`.
std::int32_t counts_for(const WheelGeometry& g, float meters) {
  return static_cast<std::int32_t>(
      std::lround(meters / (2.0f * kPi * g.wheel_radius) * g.ticks_per_rev));
}

TEST(WheelOdometry, TheFirstReadingOnlySetsTheBaseline) {
  WheelOdometry odometry(geometry());
  const auto sample = odometry.update(123456, -98765, 1000);
  EXPECT_FLOAT_EQ(sample.pose.x, 0.0f);
  EXPECT_FLOAT_EQ(sample.pose.theta, 0.0f);
  EXPECT_FLOAT_EQ(sample.v, 0.0f);
}

TEST(WheelOdometry, DrivesStraight) {
  const WheelGeometry g = geometry();
  WheelOdometry odometry(g);
  (void)odometry.update(0, 0, 0);
  const std::int32_t counts = counts_for(g, 0.5f);
  const auto sample = odometry.update(counts, counts, 5'000'000);  // 0.5 m in 5 s
  EXPECT_NEAR(sample.pose.x, 0.5f, 1e-3f);
  EXPECT_NEAR(sample.pose.y, 0.0f, 1e-6f);
  EXPECT_NEAR(sample.pose.theta, 0.0f, 1e-6f);
  EXPECT_NEAR(sample.v, 0.1f, 1e-3f);
  EXPECT_NEAR(sample.w, 0.0f, 1e-6f);
}

TEST(WheelOdometry, TurnsInPlaceWhenTheWheelsGoOppositeWays) {
  const WheelGeometry g = geometry();
  WheelOdometry odometry(g);
  (void)odometry.update(0, 0, 0);
  // A quarter turn: each wheel rolls (pi/2) * track / 2.
  const float arc = 0.5f * kPi * 0.5f * g.track_width;
  const auto sample = odometry.update(-counts_for(g, arc), counts_for(g, arc), 1'000'000);
  EXPECT_NEAR(sample.pose.theta, 0.5f * kPi, 5e-3f);
  EXPECT_NEAR(sample.pose.x, 0.0f, 1e-4f);
  EXPECT_NEAR(sample.pose.y, 0.0f, 1e-4f);
  EXPECT_NEAR(sample.w, 0.5f * kPi, 5e-3f);
  EXPECT_NEAR(sample.v, 0.0f, 1e-3f);
}

TEST(WheelOdometry, FollowsTheArcAndNotTheChord) {
  const WheelGeometry g = geometry();
  WheelOdometry odometry(g);
  (void)odometry.update(0, 0, 0);
  // A quarter of a circle of radius 1 m: the centre advances pi/2 m, the wheels differ by track.
  const float inner = 0.5f * kPi * (1.0f - 0.5f * g.track_width);
  const float outer = 0.5f * kPi * (1.0f + 0.5f * g.track_width);
  // Many small steps, as the loop of the robot does.
  std::int32_t left = 0;
  std::int32_t right = 0;
  micronav::nav::OdomSample sample;
  for (int i = 1; i <= 100; ++i) {
    left = counts_for(g, inner * static_cast<float>(i) / 100.0f);
    right = counts_for(g, outer * static_cast<float>(i) / 100.0f);
    sample = odometry.update(left, right, static_cast<std::uint64_t>(i) * 40'000);
  }
  EXPECT_NEAR(sample.pose.theta, 0.5f * kPi, 1e-2f);
  EXPECT_NEAR(sample.pose.x, 1.0f, 1e-2f);
  EXPECT_NEAR(sample.pose.y, 1.0f, 1e-2f);
}

TEST(WheelOdometry, TheSignOfAnEncoderFlipsItsDirection) {
  WheelGeometry g = geometry();
  g.left_sign = -1.0f;  // the left motor is mounted the other way round
  WheelOdometry odometry(g);
  (void)odometry.update(0, 0, 0);
  const std::int32_t counts = counts_for(g, 0.2f);
  const auto sample = odometry.update(-counts, counts, 1'000'000);
  EXPECT_NEAR(sample.pose.x, 0.2f, 1e-3f);
  EXPECT_NEAR(sample.pose.theta, 0.0f, 1e-6f);
}

TEST(WheelOdometry, ACounterThatWrapsIsNotAJump) {
  const WheelGeometry g = geometry();
  WheelOdometry odometry(g);
  const std::int32_t near_max = INT32_MAX - 10;
  (void)odometry.update(near_max, near_max, 0);
  const auto wrapped = static_cast<std::int32_t>(static_cast<std::uint32_t>(near_max) + 100u);
  const auto sample = odometry.update(wrapped, wrapped, 1'000'000);
  EXPECT_NEAR(sample.pose.x, odometry.wheel_distance(100, 1.0f), 1e-6f);
}

TEST(WheelOdometry, SmoothingFiltersTheVelocity) {
  WheelGeometry g = geometry();
  g.velocity_smoothing = 0.5f;
  WheelOdometry odometry(g);
  (void)odometry.update(0, 0, 0);
  const std::int32_t counts = counts_for(g, 0.04f);  // 0.04 m in 40 ms: 1 m/s
  const auto first = odometry.update(counts, counts, 40'000);
  EXPECT_NEAR(first.v, 0.5f, 1e-2f);
  const auto second = odometry.update(2 * counts, 2 * counts, 80'000);
  EXPECT_NEAR(second.v, 0.75f, 1e-2f);
}

TEST(WheelOdometry, ATimeThatDoesNotAdvanceChangesNothing) {
  const WheelGeometry g = geometry();
  WheelOdometry odometry(g);
  (void)odometry.update(0, 0, 1000);
  const auto sample = odometry.update(500, 500, 1000);
  EXPECT_FLOAT_EQ(sample.pose.x, 0.0f);
  EXPECT_TRUE(std::isfinite(sample.v));
}

TEST(WheelOdometry, ResetPutsThePoseWhereItIsTold) {
  WheelOdometry odometry(geometry());
  (void)odometry.update(0, 0, 0);
  odometry.reset({1.0f, 2.0f, 0.5f});
  const auto sample = odometry.update(1000, 1000, 100);
  EXPECT_FLOAT_EQ(sample.pose.x, 1.0f);
  EXPECT_FLOAT_EQ(sample.pose.y, 2.0f);
  EXPECT_FLOAT_EQ(sample.pose.theta, 0.5f);
}

}  // namespace
