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
// 운용 한계의 가운데. 준비 자세(접힌 휴식 자세)는 운용 한계 밖일 수 있다.
JointArray operating_mid(const Config& c) {
  JointArray q;
  for (int i = 0; i < kNumJoints; ++i) q[i] = (c.joint_lower[i] + c.joint_upper[i]) / 2;
  return q;
}
TEST(Config, RejectsEnabledPolicyWithBadDelay) {
  auto c = default_config();
  c.policy.enabled = true; c.policy.default_pose = operating_mid(c);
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
  c.policy.enabled = true; c.policy.default_pose = operating_mid(c); c.policy.kp.fill(5000); c.policy.kd.fill(100);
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

TEST(Config, FeedbackHoldAndLimit) {   // SAF-09
  EXPECT_EQ(default_config().safety.feedback_hold_ticks, 10u);
  EXPECT_EQ(default_config().safety.feedback_hold_release_s, 1.0);
  EXPECT_EQ(default_config().safety.feedback_age_limit_ticks, 150u);
  auto c = default_config(); c.safety.feedback_hold_ticks = 0;
  EXPECT_NE(validate(c), std::nullopt);
  c.safety.feedback_hold_ticks = c.safety.feedback_age_limit_ticks;   // 같으면 잡기 없이 바로 고장
  EXPECT_EQ(validate(c), std::nullopt);
  ++c.safety.feedback_hold_ticks;
  EXPECT_NE(validate(c), std::nullopt);
  c = default_config(); c.safety.feedback_hold_release_s = 0;
  EXPECT_EQ(validate(c), std::nullopt);
  for (double v : {-0.1, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    c.safety.feedback_hold_release_s = v;
    EXPECT_NE(validate(c), std::nullopt) << v;
  }
}

TEST(Config, MachineLimitsDefault) {   // W-1, 시뮬레이션 전용 값(2026-12-16)
  const Config c = default_config();
  EXPECT_EQ(c.machine_lower, (JointArray{-0.53, -2.19, -0.10, -0.62, -1.49, -2.10, -0.62, -2.19, -0.10, -0.53, -1.49, -2.10}));
  EXPECT_EQ(c.machine_upper, (JointArray{0.62, 1.49, 2.10, 0.53, 2.19, 0.10, 0.53, 1.49, 2.10, 0.62, 2.19, 0.10}));
}
TEST(Config, InitAndSettleDefaults) {
  const Config c = default_config();
  EXPECT_EQ(c.init_hold_s, 0.2);
  EXPECT_EQ(c.init_timeout_s, 5.0);
  EXPECT_EQ(c.safety.settle_window_s, 0.2);
  EXPECT_EQ(c.safety.clear_velocity_threshold, 0.1);
}
TEST(Config, RejectsOperatingLimitsOutsideMachineLimits) {
  auto c = default_config(); c.joint_lower = c.machine_lower; c.joint_upper = c.machine_upper;
  EXPECT_EQ(validate(c), std::nullopt);   // 같으면 안이다
  c = default_config(); c.joint_upper[2] = std::nextafter(c.machine_upper[2], 10.0);
  EXPECT_NE(validate(c), std::nullopt);
  c = default_config(); c.joint_lower[6] = std::nextafter(c.machine_lower[6], -10.0);
  EXPECT_NE(validate(c), std::nullopt);
  c = default_config(); c.machine_upper[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_NE(validate(c), std::nullopt);
}
TEST(Config, RejectsNonPositiveInitAndSettleTimes) {
  for (double v : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN()}) {
    auto c = default_config(); c.init_hold_s = v;
    EXPECT_NE(validate(c), std::nullopt) << v;
    c = default_config(); c.init_timeout_s = v;
    EXPECT_NE(validate(c), std::nullopt) << v;
    c = default_config(); c.safety.settle_window_s = v;
    EXPECT_NE(validate(c), std::nullopt) << v;
  }
}
TEST(Config, StandErrorMax) {   // W-16: s92d 시뮬레이션 처짐 0.0976 + 0.1, 올림
  EXPECT_EQ(default_config().stand_error_max, 0.198);
  for (double v : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN()}) {
    auto c = default_config(); c.stand_error_max = v;
    EXPECT_NE(validate(c), std::nullopt) << v;
  }
}
TEST(Config, SettleWindowFitsTheBuffer) {   // 고리 버퍼는 250틱
  auto c = default_config(); c.safety.settle_window_s = 250 * c.dt;
  EXPECT_EQ(validate(c), std::nullopt);
  c.safety.settle_window_s = 251 * c.dt;
  EXPECT_NE(validate(c), std::nullopt);
}
