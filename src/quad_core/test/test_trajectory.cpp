#include <gtest/gtest.h>

#include "quad_core/trajectory.hpp"

using namespace quad_core;

TEST(Trajectory, MinJerkEndpointsAndMidpoint) {
  EXPECT_DOUBLE_EQ(min_jerk(0.0), 0.0); EXPECT_DOUBLE_EQ(min_jerk(0.5), 0.5);
  EXPECT_DOUBLE_EQ(min_jerk(1.0), 1.0); EXPECT_DOUBLE_EQ(min_jerk(-1.0), 0.0); EXPECT_DOUBLE_EQ(min_jerk(2.0), 1.0);
}
TEST(Trajectory, DurationRespectsVelocityAndAcceleration) {
  EXPECT_NEAR(min_jerk_duration(1.0, 0.5, 0.5), 3.75, 1e-9);        // 속도 한계가 결정
  EXPECT_NEAR(min_jerk_duration(0.1, 5.0, 0.5), 1.074569, 1e-5);    // 가속도 한계가 결정
  EXPECT_DOUBLE_EQ(min_jerk_duration(0.0, 0.5, 0.5), 0.0);
}
TEST(Trajectory, BlendKpIsLinearInCompliance) {
  EXPECT_DOUBLE_EQ(blend_kp(200, 80, 0.0), 200); EXPECT_DOUBLE_EQ(blend_kp(200, 80, 1.0), 80);
  EXPECT_NEAR(blend_kp(200, 80, 0.5), 114.285714, 1e-5);
  EXPECT_DOUBLE_EQ(blend_kp(0, 150, 0.5), 75);                      // 0에서 출발하면 선형
}
