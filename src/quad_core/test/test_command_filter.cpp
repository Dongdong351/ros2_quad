#include <gtest/gtest.h>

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
  EXPECT_DOUBLE_EQ(out[0], 0.4);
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
TEST(CommandFilter, SignReversalOfEqualMagnitudeUsesAccelLimit) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = 0.4;
  ASSERT_DOUBLE_EQ(run(f, c, 1000)[0], 0.4);
  c.vx = -0.4;
  EXPECT_NEAR(run(f, c, 100)[0], 0.268, 1e-9);                       // 0.4 − 0.66 × 0.2 (감속이면 0.136)
}
TEST(CommandFilter, ResetStartsFromZero) {
  CommandFilter f(CommandLimits{}); auto c = fresh(); c.vx = 0.4;
  ASSERT_DOUBLE_EQ(run(f, c, 1000)[0], 0.4);
  f.reset();
  EXPECT_NEAR(run(f, c, 1)[0], 0.00132, 1e-12);                      // 0.66 × 0.002
}
