#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "quad_policy/observation.hpp"
#include "support.hpp"

using namespace quad_policy;

namespace {

// Term layout from the s92d contract: start offsets for history 10, and sizes.
constexpr int kStart[6] = {0, 30, 60, 90, 210, 330};
constexpr int kSize[6] = {3, 3, 3, 12, 12, 12};
constexpr int kHistory = 10;

float at(const ObservationBuilder& b, int term, int step, int i) { return b.flat()[kStart[term] + step * kSize[term] + i]; }

// Every value of sample n is 0.1 n after scaling, all inside the clip (command: yaw only, so the dead zone leaves
// it alone).
Sample numbered(const Spec& spec, int n, std::array<float, 12>& last_action) {
  const double k = 0.1 * n;
  Sample s;
  s.angular_velocity.fill(k / 0.25);
  s.projected_gravity.fill(k);
  s.velocity_command = {0, 0, k};
  for (int i = 0; i < 12; ++i) s.q[i] = spec.default_pose[i] + k;
  s.dq.fill(k / 0.05);
  last_action.fill(float(k));
  return s;
}

void expect_all_steps_equal(const ObservationBuilder& b) {
  for (int term = 0; term < 6; ++term)
    for (int step = 0; step < kHistory; ++step)
      for (int i = 0; i < kSize[term]; ++i)
        EXPECT_EQ(at(b, term, step, i), at(b, term, kHistory - 1, i)) << term << " " << step << " " << i;
}

}  // namespace

TEST(Observation, LayoutIsTermMajor) {
  const Spec spec = s92d_spec();
  ObservationBuilder b(spec);
  Sample s;
  s.angular_velocity = {1 / 0.25, 2 / 0.25, 3 / 0.25};
  s.q = spec.default_pose;
  b.reset();
  b.push(s, {});
  ASSERT_EQ(b.flat().size(), 450u);
  for (int i = 0; i < 450; ++i) EXPECT_EQ(b.flat()[i], i < 30 ? float(i % 3 + 1) : 0.0f) << i;
}

TEST(Observation, ClipsBeforeScaling) {
  ObservationBuilder b(s92d_spec());
  Sample s;
  s.angular_velocity.fill(400); s.projected_gravity.fill(400); s.velocity_command.fill(400);
  s.q.fill(400); s.dq.fill(400);
  std::array<float, 12> last_action;
  last_action.fill(400);
  b.push(s, last_action);
  const float expected[6] = {25, 100, 100, 100, 5, 100};
  for (int term = 0; term < 6; ++term)
    for (int step = 0; step < kHistory; ++step)
      for (int i = 0; i < kSize[term]; ++i) EXPECT_FLOAT_EQ(at(b, term, step, i), expected[term]) << term << " " << i;
}

TEST(Observation, DeadzoneZeroesXyButKeepsYaw) {
  ObservationBuilder b(s92d_spec());
  const auto newest_command = [&](std::array<double, 3> command) {
    Sample s;
    s.velocity_command = command;
    b.reset();
    b.push(s, {});
    return std::array<float, 3>{at(b, 2, kHistory - 1, 0), at(b, 2, kHistory - 1, 1), at(b, 2, kHistory - 1, 2)};
  };
  EXPECT_EQ(newest_command({0.1, 0.1, 0.3}), (std::array<float, 3>{0.0f, 0.0f, 0.3f}));
  EXPECT_EQ(newest_command({0.2, 0.0, 0.3}), (std::array<float, 3>{0.2f, 0.0f, 0.3f}));
  EXPECT_EQ(newest_command({0.15, 0.0, -0.2}), (std::array<float, 3>{0.0f, 0.0f, -0.2f}));   // inclusive
}

// The same rule as the observation, for /quad_state (PUB-05).
TEST(Observation, ApplyCommandDeadzone) {
  using C = std::array<double, 3>;
  EXPECT_EQ(apply_command_deadzone({0.10, 0.05, 0.3}, 0.15), (C{0, 0, 0.3}));
  EXPECT_EQ(apply_command_deadzone({0.15, 0.0, -0.2}, 0.15), (C{0, 0, -0.2}));   // inclusive
  EXPECT_EQ(apply_command_deadzone({0.0, -0.2, 0.3}, 0.15), (C{0, -0.2, 0.3}));
  EXPECT_EQ(apply_command_deadzone({0.12, 0.12, 0.0}, 0.15), (C{0.12, 0.12, 0}));   // radial, not per axis
}

TEST(Observation, FirstPushFillsWholeHistory) {
  const Spec spec = s92d_spec();
  ObservationBuilder b(spec);
  std::array<float, 12> a;
  b.push(numbered(spec, 1, a), a);   // a new builder starts reset
  expect_all_steps_equal(b);
  EXPECT_FLOAT_EQ(at(b, 0, 0, 0), 0.1f);

  b.push(numbered(spec, 2, a), a);
  b.reset();
  b.push(numbered(spec, 3, a), a);
  expect_all_steps_equal(b);
  EXPECT_FLOAT_EQ(at(b, 0, 0, 0), 0.3f);
}

TEST(Observation, OldestStepComesFirst) {
  const Spec spec = s92d_spec();
  ObservationBuilder b(spec);
  std::array<float, 12> a;
  for (int k = 0; k <= 10; ++k) b.push(numbered(spec, k, a), a);
  for (int term = 0; term < 6; ++term)
    for (int step = 0; step < kHistory; ++step)
      for (int i = 0; i < kSize[term]; ++i) {
        const bool zero = term == 2 && i < 2;   // command x, y are 0 in every sample
        EXPECT_NEAR(at(b, term, step, i), zero ? 0 : 0.1 * (step + 1), 1e-6) << term << " " << step << " " << i;
      }
}

TEST(Observation, MatchesFixtureTrace) {
  const auto& trace = reference()["trace"];
  ASSERT_EQ(trace.size(), 40u);
  ObservationBuilder b(s92d_spec());
  std::array<float, 12> last_action{};
  for (std::size_t step = 0; step < trace.size(); ++step) {
    const auto& t = trace[step];
    Sample s;
    s.angular_velocity = t["angular_velocity"].get<std::array<double, 3>>();
    s.projected_gravity = t["projected_gravity"].get<std::array<double, 3>>();
    s.velocity_command = t["velocity_command"].get<std::array<double, 3>>();   // raw, before the dead zone
    s.q = t["q"].get<std::array<double, 12>>();
    s.dq = t["dq"].get<std::array<double, 12>>();
    b.push(s, last_action);

    const auto expected = t["observation"].get<std::vector<float>>();
    ASSERT_EQ(expected.size(), b.flat().size());
    std::size_t worst = 0;
    for (std::size_t i = 0; i < expected.size(); ++i)
      if (std::abs(b.flat()[i] - expected[i]) > std::abs(b.flat()[worst] - expected[worst])) worst = i;
    EXPECT_NEAR(b.flat()[worst], expected[worst], 1e-5) << "step " << step << " index " << worst;
    last_action = t["action"].get<std::array<float, 12>>();
  }
}
