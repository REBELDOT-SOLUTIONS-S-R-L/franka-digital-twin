#include <gtest/gtest.h>

#include "fr3_haptic_controller/haptic_law.hpp"

using namespace fr3_haptic_controller;

namespace {
HapticParams params() {
  HapticParams p;
  p.k = {100, 100, 100, 100, 40, 25, 10};
  p.d = {3, 3, 3, 3, 1, 1, 0.5};
  p.max_torque = {20, 20, 20, 20, 8, 8, 5};
  p.deadband = 0.01;
  p.max_torque_rate = 300.0;
  return p;
}
const Vec7 kZero{};
}  // namespace

TEST(HapticLaw, FreeArmGivesNoTorque) {
  Vec7 e{0.005, -0.009, 0, 0, 0.003, 0, 0};  // inside the deadband: drive lag, noise
  auto tau = haptic_torque(params(), e, kZero, 1.0, kZero, 0.001);
  EXPECT_DOUBLE_EQ(max_abs(tau), 0.0);
}

TEST(HapticLaw, SpringPushesTowardTheSimArm) {
  Vec7 e{0.05, -0.05, 0, 0, 0, 0, 0};
  Vec7 prev{};
  for (int i = 0; i < 1000; ++i) prev = haptic_torque(params(), e, kZero, 1.0, prev, 0.001);  // settle the rate limit
  EXPECT_NEAR(prev[0], 100 * 0.04, 1e-9);   // k * (e - deadband)
  EXPECT_NEAR(prev[1], -100 * 0.04, 1e-9);
  EXPECT_DOUBLE_EQ(prev[2], 0.0);
}

TEST(HapticLaw, GainScalesAndTorqueIsClamped) {
  Vec7 e{0.5, 0, 0, 0, 0.5, 0, 0};
  Vec7 prev{};
  for (int i = 0; i < 1000; ++i) prev = haptic_torque(params(), e, kZero, 4.0, prev, 0.001);
  EXPECT_DOUBLE_EQ(prev[0], 20.0);
  EXPECT_DOUBLE_EQ(prev[4], 8.0);
}

TEST(HapticLaw, TorqueRateIsLimited) {
  Vec7 e{0.5, 0, 0, 0, 0, 0, 0};
  auto tau = haptic_torque(params(), e, kZero, 1.0, kZero, 0.001);
  EXPECT_NEAR(tau[0], 0.3, 1e-12);  // 300 N*m/s * 1 ms
}

TEST(HapticLaw, DampingOpposesVelocityEvenWithoutSpring) {
  Vec7 dq{1.0, -1.0, 0, 0, 0, 0, 0};
  Vec7 prev{};
  for (int i = 0; i < 100; ++i) prev = haptic_torque(params(), kZero, dq, 0.0, prev, 0.001);
  EXPECT_NEAR(prev[0], -3.0, 1e-9);
  EXPECT_NEAR(prev[1], 3.0, 1e-9);
}

TEST(HapticLaw, RampMovesAtMostRateTimesDt) {
  EXPECT_NEAR(ramp(0.0, 1.0, 2.0, 0.001), 0.002, 1e-12);
  EXPECT_NEAR(ramp(1.0, 0.0, 10.0, 0.001), 0.99, 1e-12);
  EXPECT_DOUBLE_EQ(ramp(0.999, 1.0, 2.0, 0.001), 1.0);
}
