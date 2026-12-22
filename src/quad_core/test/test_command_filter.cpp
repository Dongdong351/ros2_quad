#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>

#include "quad_core/command_filter.hpp"

using namespace quad_core;

namespace {
constexpr double kDt = 0.002;

std::array<double, 3> run(CommandFilter& f, const UserCommand& c, int ticks, bool enabled = true) {
  std::array<double, 3> out{};
  for (int i = 0; i < ticks; ++i) out = f.update(c, enabled, kDt);
  return out;
}
UserCommand fresh() { UserCommand c; c.velocity_age_s = 0.0; return c; }
}  // namespace

TEST(CommandFilter, RampsAtAccelLimit) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = 0.4;
  auto out = run(f, c, 250);
  EXPECT_NEAR(out[0], 0.33, 1e-9);                                   // 0.66 m/s² × 0.5 s
}
TEST(CommandFilter, ClampsToLimit) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = 5.0;
  auto out = run(f, c, 1000);
  EXPECT_DOUBLE_EQ(out[0], CommandLimits{}.vx_max);
}
TEST(CommandFilter, TimeoutDeceleratesTwiceAsFast) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = 0.4;
  ASSERT_DOUBLE_EQ(run(f, c, 1000)[0], 0.4);
  c.velocity_age_s = 0.6;
  auto out = run(f, c, 100);
  EXPECT_NEAR(out[0], 0.136, 1e-9);                                  // 0.4 − 2 × 0.66 × 0.2
}
TEST(CommandFilter, DisabledGoesToZero) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = 0.4;
  ASSERT_DOUBLE_EQ(run(f, c, 1000)[0], 0.4);
  auto out = run(f, c, 1000, false);
  EXPECT_DOUBLE_EQ(out[0], 0.0);
}
TEST(CommandFilter, NonFiniteCommandIsZeroTarget) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = std::nan(""); c.wz = 0.3;
  auto out = run(f, c, 1000);
  EXPECT_DOUBLE_EQ(out[0], 0.0); EXPECT_DOUBLE_EQ(out[2], 0.0);
}
TEST(CommandFilter, AxesAreIndependent) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vy = -0.4; c.wz = 0.5;
  auto out = run(f, c, 250);
  EXPECT_NEAR(out[1], -0.165, 1e-9); EXPECT_NEAR(out[2], 0.5, 1e-9);  // vy는 0.33 m/s²로 오르는 중, wz는 도달
}
TEST(CommandFilter, NanAgeIsTimedOut) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = 0.4; c.velocity_age_s = std::nan("");
  EXPECT_DOUBLE_EQ(run(f, c, 1000)[0], 0.0);
}
// RateLimiter picks the limit by the sign of the previous value: decelerating down to 0, then accelerating.
TEST(CommandFilter, SignReversalDeceleratesToZeroThenAccelerates) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = 0.4;
  double previous = run(f, c, 1000)[0];
  ASSERT_DOUBLE_EQ(previous, 0.4);
  c.vx = -0.4;
  bool above = false, below = false;
  for (int k = 0; k < 1000 && previous > -0.4 + 1e-12; ++k) {
    const double v = f.update(c, true, kDt)[0];
    const double step = previous > 0 ? -2 * 0.66 * kDt : -0.66 * kDt;   // the last step only reaches -0.4
    EXPECT_NEAR(v - previous, std::max(step, -0.4 - previous), 1e-12) << "tick " << k << ", from " << previous;
    above = above || previous > 0;
    below = below || previous < 0;
    previous = v;
  }
  EXPECT_TRUE(above && below);
  EXPECT_NEAR(previous, -0.4, 1e-12);
}
// The command stops: every axis reaches the "명령 0" of ACCEPTANCE.md 2.1, wz from above its limit.
TEST(CommandFilter, ReachesExactlyZero) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = 0.4; c.vy = 0.4; c.wz = 0.5236;
  ASSERT_GT(run(f, c, 1000)[1], 0.4 - 1e-12);
  c.velocity_age_s = 0.6;
  const auto out = run(f, c, 400);
  for (int i = 0; i < 3; ++i) EXPECT_LE(std::abs(out[i]), 1e-6) << "axis " << i;
}
TEST(CommandFilter, ResetStartsFromZero) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = 0.4;
  ASSERT_DOUBLE_EQ(run(f, c, 1000)[0], 0.4);
  f.reset();
  EXPECT_NEAR(run(f, c, 1)[0], 0.00132, 1e-12);                      // 0.66 × 0.002
}
