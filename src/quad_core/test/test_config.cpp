#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "quad_core/config.hpp"

using namespace quad_core;

TEST(Config, DefaultIsValid) { EXPECT_EQ(validate(default_config()), std::nullopt); }
TEST(Config, RejectsInvertedJointLimits) {
  auto c = default_config(); c.joint_lower[0] = 1.0; c.joint_upper[0] = -1.0;
  EXPECT_NE(validate(c), std::nullopt);
}
TEST(Config, RejectsReadyPoseOutsideLimits) {
  auto c = default_config(); c.ready_pose[2] = 3.0;
  EXPECT_NE(validate(c), std::nullopt);
}
TEST(Config, RejectsNonPositiveDurations) {
  auto c = default_config(); c.join_s = 0.0;
  EXPECT_NE(validate(c), std::nullopt);
  c = default_config(); c.walk_settle_s = 0.0;
  EXPECT_NE(validate(c), std::nullopt);
  c.walk_settle_s = std::numeric_limits<double>::quiet_NaN();
  EXPECT_NE(validate(c), std::nullopt);
}
TEST(Config, WalkSettleDefault) { EXPECT_EQ(default_config().walk_settle_s, 0.5); }

TEST(Config, RejectsNanGain) {
  auto c = default_config(); c.stand_kp[4] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_NE(validate(c), std::nullopt);
}
TEST(Config, RejectsEnabledPolicyWithBadDelay) {
  auto c = default_config();
  c.policy.enabled = true; c.policy.default_pose = c.ready_pose;
  c.policy.kp.fill(20.0); c.policy.kd.fill(0.5);
  EXPECT_EQ(validate(c), std::nullopt);
  c.policy.apply_delay_ticks = c.policy.period_ticks;
  EXPECT_NE(validate(c), std::nullopt);
  c.policy.apply_delay_ticks = 0;
  EXPECT_NE(validate(c), std::nullopt);
}
TEST(Config, RejectsGainsAboveMotorRange) {   // RobStride: kp 0–5000, kd 0–100
  auto c = default_config(); c.stand_kp[3] = 5000; c.stand_kd[3] = 100; c.damping_kd[3] = 100;
  EXPECT_EQ(validate(c), std::nullopt);
  c.stand_kp[3] = std::nextafter(5000.0, 1e9);
  EXPECT_NE(validate(c), std::nullopt);
  c = default_config(); c.stand_kd[3] = std::nextafter(100.0, 1e9);
  EXPECT_NE(validate(c), std::nullopt);
  c = default_config(); c.damping_kd[3] = std::nextafter(100.0, 1e9);
  EXPECT_NE(validate(c), std::nullopt);
  c = default_config();
  c.policy.enabled = true; c.policy.default_pose = c.ready_pose; c.policy.kp.fill(5000); c.policy.kd.fill(100);
  EXPECT_EQ(validate(c), std::nullopt);
  c.policy.kp[7] = std::nextafter(5000.0, 1e9);
  EXPECT_NE(validate(c), std::nullopt);
  c.policy.kp[7] = 5000; c.policy.kd[7] = std::nextafter(100.0, 1e9);
  EXPECT_NE(validate(c), std::nullopt);
}
TEST(Config, JointVelocityLimitTicks) {
  auto c = default_config();
  EXPECT_EQ(c.safety.joint_velocity_limit_ticks, 10u);
  EXPECT_EQ(c.joint_velocity_limit[0], 19.0);
  EXPECT_EQ(c.joint_velocity_limit[1], 14.5);
  EXPECT_EQ(c.joint_velocity_limit[2], 14.5);
  c.safety.joint_velocity_limit_ticks = 0;
  EXPECT_NE(validate(c), std::nullopt);
}
