#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "quad_core/config.hpp"
#include "quad_core/kinematics.hpp"

using namespace quad_core;

namespace {
// 허용 오차 1e-5
void expect_near(const Vec3& actual, const Vec3& expected, double tolerance = 1e-5) {
  for (int i = 0; i < 3; ++i) EXPECT_NEAR(actual[i], expected[i], tolerance) << "component " << i;
}
}  // namespace

TEST(Kinematics, FootPositionMatchesUrdf) {
  auto g = default_geometry();
  expect_near(foot_position(g[0], {0, 0, 0}),          {0.503134, 0.204000, -0.398830});
  expect_near(foot_position(g[0], {0, -0.8, 0.4}),     {0.256121, 0.204000, -0.377613});
  expect_near(foot_position(g[0], {-0.1, -1.24, 1.7}), {0.329545, 0.218174, -0.136064});
  expect_near(foot_position(g[0], {0.3, -1.2, 0.9}),   {0.225154, 0.114436, -0.305254});
  expect_near(foot_position(g[1], {-0.1, 1.5, -0.5}),  {0.054403, -0.179388, -0.250505});
  expect_near(foot_position(g[2], {-0.3, 0.4, 0.2}),   {-0.019479, 0.122761, -0.278341});
  expect_near(foot_position(g[3], {0.25, 0.7, -1.3}),  {-0.267552, -0.145920, -0.240529});
}
TEST(Kinematics, IkSolvesStandTarget) {
  auto q = leg_ik(default_geometry()[0], {0.329545, 0.218174, -0.386064});
  ASSERT_TRUE(q); expect_near(*q, {-0.036518, -0.594442, 0.371573});
}
TEST(Kinematics, IkRoundTripsInsideLimits) {
  // 네 다리 각각, 관절 한계 안쪽 0.05 rad를 뺀 범위를 5×5×5 격자로 훑는다.
  // 무릎 절댓값이 0.1 미만인 점은 뺀다. leg_ik(foot_position(q)) == q (1e-6)
  // Exception: within 5 cm of the hip's lateral line (|z of the chain below the roll joint|)
  // both roll solutions fit the limits, so the foot cannot identify q; there FK(IK) == foot.
  const auto c = default_config();
  const auto g = default_geometry();
  int compared = 0;
  for (int leg = 0; leg < kNumLegs; ++leg) {
    for (int a = 0; a < 5; ++a) for (int b = 0; b < 5; ++b) for (int k = 0; k < 5; ++k) {
      const int step[3] = {a, b, k};
      Vec3 q;
      for (int j = 0; j < 3; ++j) {
        const double lo = c.joint_lower[leg * kJointsPerLeg + j] + 0.05;
        const double hi = c.joint_upper[leg * kJointsPerLeg + j] - 0.05;
        q[j] = lo + (hi - lo) * step[j] / 4.0;
      }
      if (std::abs(q[2]) < 0.1) continue;
      const Vec3 foot = foot_position(g[leg], q);
      const auto s = leg_ik(g[leg], foot);
      ASSERT_TRUE(s) << "leg " << leg << " q " << q.transpose();
      const double height = (foot_position(g[leg], {0, q[1], q[2]}) - g[leg].roll_origin).z();
      if (std::abs(height) < 0.05) {
        expect_near(foot_position(g[leg], *s), foot, 1e-6);
        for (int j = 0; j < 3; ++j) {
          const int i = leg * kJointsPerLeg + j;
          EXPECT_TRUE(c.joint_lower[i] <= (*s)[j] && (*s)[j] <= c.joint_upper[i]) << "leg " << leg << " joint " << j;
        }
        continue;
      }
      expect_near(*s, q, 1e-6);
      ++compared;
    }
  }
  EXPECT_EQ(compared, 360);   // 500 grid points − 100 removed by the knee filter − 40 in the ambiguous band
}
TEST(Kinematics, IkRejectsUnreachable) {
  EXPECT_FALSE(leg_ik(default_geometry()[0], {0.3, 0.2, -1.0}));
}
TEST(Kinematics, IkRejectsNonFinite) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(leg_ik(default_geometry()[0], {0.3, nan, -0.3}));
  EXPECT_FALSE(leg_ik(default_geometry()[0], {std::numeric_limits<double>::infinity(), 0.2, -0.3}));
}
TEST(Kinematics, ProjectedGravitySigns) {
  expect_near(projected_gravity({1, 0, 0, 0}), {0, 0, -1});
  expect_near(projected_gravity({0.995004, 0, 0.099833, 0}), {0.198669, 0, -0.980067});   // 코를 0.2 rad 내림
  expect_near(projected_gravity({0.995004, 0.099833, 0, 0}), {0, -0.198669, -0.980067});  // 오른쪽을 0.2 rad 내림
}
