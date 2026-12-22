// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
// SPDX-License-Identifier: Apache-2.0

#include "minibot/wheel_controller.hpp"

#include <cmath>

#include <gtest/gtest.h>

namespace {

using minibot::WheelController;
using minibot::WheelControllerConfig;
using minibot::WheelDuty;

// A DC motor: the speed follows the duty with a lag, and does not turn under a dead band.
struct Motor {
  float speed{0.0f};
  float step(float duty, float dt, const WheelControllerConfig& c) {
    const float effective = std::fabs(duty) < 0.12f ? 0.0f : duty;
    const float steady = effective * c.max_wheel_speed * 0.9f;  // the real motor is 10 % slower
    speed += (steady - speed) * dt / 0.15f;
    return speed;
  }
};

struct Speeds {
  float left{0.0f};
  float right{0.0f};
};

Speeds simulate(WheelController& controller, float v, float w, float seconds) {
  const WheelControllerConfig& c = controller.config();
  Motor left;
  Motor right;
  constexpr float dt = 0.04f;
  for (float t = 0.0f; t < seconds; t += dt) {
    const WheelDuty duty = controller.update(v, w, left.speed, right.speed, dt);
    left.step(duty.left, dt, c);
    right.step(duty.right, dt, c);
  }
  return Speeds{left.speed, right.speed};
}

TEST(WheelController, StoppedCommandGivesNoDuty) {
  WheelController controller;
  const WheelDuty duty = controller.update(0.0f, 0.0f, 0.0f, 0.0f, 0.04f);
  EXPECT_FLOAT_EQ(duty.left, 0.0f);
  EXPECT_FLOAT_EQ(duty.right, 0.0f);
}

TEST(WheelController, StraightAheadDrivesBothWheelsTheSame) {
  WheelController controller;
  const WheelDuty duty = controller.update(0.2f, 0.0f, 0.0f, 0.0f, 0.04f);
  EXPECT_GT(duty.left, 0.0f);
  EXPECT_FLOAT_EQ(duty.left, duty.right);
}

TEST(WheelController, TurningLeftSpeedsUpTheRightWheel) {
  WheelController controller;
  const WheelDuty duty = controller.update(0.1f, 1.0f, 0.0f, 0.0f, 0.04f);
  EXPECT_GT(duty.right, duty.left);
}

TEST(WheelController, TurningInPlaceDrivesTheWheelsOppositeWays) {
  WheelController controller;
  WheelDuty duty;
  for (int i = 0; i < 10; ++i) {
    duty = controller.update(0.0f, 1.0f, 0.0f, 0.0f, 0.04f);
  }
  EXPECT_LT(duty.left, 0.0f);
  EXPECT_GT(duty.right, 0.0f);
  EXPECT_NEAR(duty.left, -duty.right, 1e-5f);
}

TEST(WheelController, ASmallCommandStillCrossesTheDeadBand) {
  WheelController controller;
  // 0.05 m/s asks for 0.05 / 0.35 = 0.14 of duty from the feed-forward alone, under min_duty.
  const WheelDuty duty = controller.update(0.05f, 0.0f, 0.05f, 0.05f, 1.0f);
  EXPECT_GE(duty.left, controller.config().min_duty);
}

TEST(WheelController, TheTargetRampsInsteadOfJumping) {
  WheelControllerConfig config;
  config.max_acceleration = 0.5f;
  WheelController controller(config);
  const WheelDuty first = controller.update(0.3f, 0.0f, 0.0f, 0.0f, 0.04f);
  // After 0.04 s the target is 0.02 m/s: the feed-forward is 0.057 and the duty is mostly the
  // dead band and the error term, far from the 0.86 that 0.3 m/s would ask for at once.
  EXPECT_LT(first.left, 0.4f);
}

TEST(WheelController, ReachesTheCommandedSpeedOfARealisticMotor) {
  WheelController controller;
  const Speeds r = simulate(controller, 0.2f, 0.0f, 6.0f);
  EXPECT_NEAR(r.left, 0.2f, 0.01f);
  EXPECT_NEAR(r.right, 0.2f, 0.01f);
}

TEST(WheelController, ReachesTheTwoSpeedsOfACurve) {
  WheelController controller;
  const Speeds r = simulate(controller, 0.15f, 0.5f, 6.0f);
  const float half = 0.5f * controller.config().track_width;
  EXPECT_NEAR(r.left, 0.15f - 0.5f * half, 0.01f);
  EXPECT_NEAR(r.right, 0.15f + 0.5f * half, 0.01f);
}

TEST(WheelController, TheIntegralDoesNotWindUpWhenTheMotorIsBlocked) {
  WheelController controller;
  // The wheel is held (speed 0) for ten seconds with a command: the integral saturates.
  WheelDuty held;
  for (int i = 0; i < 250; ++i) {
    held = controller.update(0.2f, 0.0f, 0.0f, 0.0f, 0.04f);
  }
  EXPECT_LE(held.left, 1.0f);
  // Released, the wheel goes up to speed and the duty comes down: it does not stay at its limit.
  const Speeds r = simulate(controller, 0.2f, 0.0f, 8.0f);
  EXPECT_NEAR(r.left, 0.2f, 0.02f);
}

TEST(WheelController, StoppingEmptiesTheMemory) {
  WheelController controller;
  (void)simulate(controller, 0.2f, 0.0f, 3.0f);
  // The command goes to zero and the wheels have stopped.
  WheelDuty duty;
  for (int i = 0; i < 100; ++i) {
    duty = controller.update(0.0f, 0.0f, 0.0f, 0.0f, 0.04f);
  }
  EXPECT_FLOAT_EQ(duty.left, 0.0f);
  // The next movement starts from nothing: its first duty is the feed-forward and the dead band.
  const WheelDuty next = controller.update(0.1f, 0.0f, 0.0f, 0.0f, 0.04f);
  EXPECT_LT(next.left, 0.5f);
}

TEST(WheelController, ReverseGivesNegativeDuty) {
  WheelController controller;
  const WheelDuty duty = controller.update(-0.1f, 0.0f, 0.0f, 0.0f, 0.04f);
  EXPECT_LT(duty.left, 0.0f);
  EXPECT_LE(duty.left, -controller.config().min_duty);
}

TEST(WheelController, TheDutyIsAlwaysWithinOne) {
  WheelController controller;
  for (int i = 0; i < 100; ++i) {
    const WheelDuty duty = controller.update(10.0f, 10.0f, 0.0f, 0.0f, 0.04f);
    EXPECT_LE(std::fabs(duty.left), 1.0f);
    EXPECT_LE(std::fabs(duty.right), 1.0f);
  }
}

}  // namespace
