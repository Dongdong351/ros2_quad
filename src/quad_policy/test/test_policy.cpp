#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "quad_policy/engine.hpp"
#include "quad_policy/policy.hpp"
#include "support.hpp"

namespace fs = std::filesystem;
using namespace quad_policy;

namespace {

constexpr int kLastActionStart = 330, kHistory = 10;   // s92d layout: last-action term, 10 steps of 12

// Returns a fixed action whatever the input; the test changes it through the pointer it keeps.
struct FakeEngine : Engine {
  std::array<float, 12> action{};
  bool ok = true;
  int calls = 0;
  bool infer(std::span<const float>, std::span<float> out) override {
    ++calls;
    std::copy(action.begin(), action.end(), out.begin());
    return ok;
  }
};

struct Fixture {
  FakeEngine* engine;
  std::unique_ptr<Policy> policy;
};

Fixture make(const Spec& spec) {
  auto engine = std::make_unique<FakeEngine>();
  FakeEngine* raw = engine.get();
  return {raw, std::make_unique<Policy>(spec, std::move(engine))};
}

Sample sample(const Spec& spec, double k) {
  Sample s;
  s.angular_velocity = {k, -k, 0.5 * k};
  s.projected_gravity = {0.1 * k, 0, -1};
  s.velocity_command = {0.3, 0, 0.1 * k};
  for (int i = 0; i < 12; ++i) s.q[i] = spec.default_pose[i] + 0.01 * k * (i + 1);
  for (int i = 0; i < 12; ++i) s.dq[i] = 0.1 * k * (i - 6);
  return s;
}

std::array<float, 12> numbered_action(float base) {
  std::array<float, 12> a;
  for (int i = 0; i < 12; ++i) a[i] = base + 0.1f * float(i);
  return a;
}

float last_action_term(const Policy& p, int step, int i) { return p.last_observation()[kLastActionStart + step * 12 + i]; }

std::vector<float> observation(const Policy& p) { return {p.last_observation().begin(), p.last_observation().end()}; }

const fs::path kModel = fs::path(QUAD_MODEL_DIR) / "policy.onnx";

int threads_in_process() {
  int count = 0;
  for (const auto& task : fs::directory_iterator("/proc/self/task")) count += task.is_directory();
  return count;
}

}  // namespace

TEST(Policy, DecodeAppliesScaleDefaultAndLimits) {
  const Spec spec = s92d_spec();
  auto [engine, policy] = make(spec);

  engine->action.fill(1.0f);
  Result r = policy->step(sample(spec, 1));
  ASSERT_TRUE(r.valid);
  EXPECT_DOUBLE_EQ(r.q_target[0], 0.25);
  EXPECT_DOUBLE_EQ(r.q_target[1], -0.35);
  EXPECT_DOUBLE_EQ(r.q_target[2], 0.55);
  for (int i = 0; i < 12; ++i) EXPECT_DOUBLE_EQ(r.q_target[i], spec.default_pose[i] + 0.25) << i;

  engine->action.fill(10.0f);
  r = policy->step(sample(spec, 2));
  ASSERT_TRUE(r.valid);
  EXPECT_DOUBLE_EQ(r.q_target[0], 0.46);
  EXPECT_DOUBLE_EQ(r.q_target[1], 1.2);
  EXPECT_DOUBLE_EQ(r.q_target[2], 1.57);
  for (int i = 0; i < 12; ++i) EXPECT_EQ(r.q_target[i], spec.joint_upper[i]) << i;
  for (int i = 0; i < 12; ++i) EXPECT_EQ(r.action_raw[i], 10.0) << i;

  engine->action.fill(-10.0f);
  r = policy->step(sample(spec, 3));
  for (int i = 0; i < 12; ++i) EXPECT_EQ(r.q_target[i], spec.joint_lower[i]) << i;

  // action_clip applies before the scale; action_raw stays unclipped.
  Spec clipped = spec;
  clipped.action_clip = 0.5;
  auto [engine2, policy2] = make(clipped);
  engine2->action.fill(0.8f);
  r = policy2->step(sample(spec, 1));
  ASSERT_TRUE(r.valid);
  for (int i = 0; i < 12; ++i) EXPECT_DOUBLE_EQ(r.q_target[i], spec.default_pose[i] + 0.25 * 0.5) << i;
  EXPECT_DOUBLE_EQ(r.action_raw[0], double(0.8f));
}

TEST(Policy, GainsComeFromSpec) {
  const Spec spec = s92d_spec();
  auto [engine, policy] = make(spec);
  const Result r = policy->step(sample(spec, 1));
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.kp, spec.kp);
  EXPECT_EQ(r.kd, spec.kd);
  EXPECT_EQ(policy->spec().name, spec.name);
}

TEST(Policy, LastActionFeedsNextObservation) {
  Spec spec = s92d_spec();
  spec.action_clip = 1.0;   // the observation keeps the clipped action, before scaling
  auto [engine, policy] = make(spec);
  const std::array<float, 12> first = numbered_action(0.2f);   // 0.2 .. 1.3: the last two are above the clip
  engine->action = first;
  ASSERT_TRUE(policy->step(sample(spec, 1)).valid);
  for (int step = 0; step < kHistory; ++step)
    for (int i = 0; i < 12; ++i) EXPECT_EQ(last_action_term(*policy, step, i), 0.0f) << step << " " << i;

  engine->action = numbered_action(-0.5f);
  ASSERT_TRUE(policy->step(sample(spec, 2)).valid);
  for (int i = 0; i < 12; ++i) {
    EXPECT_FLOAT_EQ(last_action_term(*policy, kHistory - 1, i), std::min(first[i], 1.0f)) << i;
    EXPECT_EQ(last_action_term(*policy, kHistory - 2, i), 0.0f) << i;
  }
}

TEST(Policy, ResetClearsHistoryAndLastAction) {
  const Spec spec = s92d_spec();
  auto [engine, policy] = make(spec);
  engine->action = numbered_action(0.3f);
  ASSERT_TRUE(policy->step(sample(spec, 1)).valid);
  ASSERT_TRUE(policy->step(sample(spec, 2)).valid);
  policy->reset();
  ASSERT_TRUE(policy->step(sample(spec, 3)).valid);

  for (int step = 0; step < kHistory; ++step)
    for (int i = 0; i < 12; ++i) EXPECT_EQ(last_action_term(*policy, step, i), 0.0f) << step << " " << i;
  // The whole history is the newest sample again: compare with a fresh policy fed only sample 3.
  auto [engine2, fresh] = make(spec);
  ASSERT_TRUE(fresh->step(sample(spec, 3)).valid);
  EXPECT_EQ(observation(*policy), observation(*fresh));
}

TEST(Policy, NanActionIsInvalidAndStateUnchanged) {
  const Spec spec = s92d_spec();
  auto [engine, policy] = make(spec);
  auto [reference_engine, reference_policy] = make(spec);
  engine->action = reference_engine->action = numbered_action(0.1f);
  ASSERT_TRUE(policy->step(sample(spec, 1)).valid);
  ASSERT_TRUE(reference_policy->step(sample(spec, 1)).valid);

  engine->action = numbered_action(0.7f);
  engine->action[5] = std::numeric_limits<float>::quiet_NaN();
  const std::vector<float> before = observation(*policy);
  EXPECT_FALSE(policy->step(sample(spec, 2)).valid);
  EXPECT_EQ(observation(*policy), before);

  engine->action = reference_engine->action = numbered_action(-0.2f);
  ASSERT_TRUE(policy->step(sample(spec, 3)).valid);
  ASSERT_TRUE(reference_policy->step(sample(spec, 3)).valid);
  EXPECT_EQ(observation(*policy), observation(*reference_policy));

  // A pending "fill the history" after reset survives a failed step.
  policy->reset();
  reference_policy->reset();
  engine->action[0] = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(policy->step(sample(spec, 4)).valid);
  engine->action = reference_engine->action;
  ASSERT_TRUE(policy->step(sample(spec, 5)).valid);
  ASSERT_TRUE(reference_policy->step(sample(spec, 5)).valid);
  EXPECT_EQ(observation(*policy), observation(*reference_policy));
}

TEST(Policy, EngineFailureIsInvalid) {
  const Spec spec = s92d_spec();
  auto [engine, policy] = make(spec);
  auto [reference_engine, reference_policy] = make(spec);
  engine->action = reference_engine->action = numbered_action(0.1f);
  ASSERT_TRUE(policy->step(sample(spec, 1)).valid);
  ASSERT_TRUE(reference_policy->step(sample(spec, 1)).valid);

  engine->ok = false;
  EXPECT_FALSE(policy->step(sample(spec, 2)).valid);
  engine->ok = true;
  ASSERT_TRUE(policy->step(sample(spec, 3)).valid);
  ASSERT_TRUE(reference_policy->step(sample(spec, 3)).valid);
  EXPECT_EQ(observation(*policy), observation(*reference_policy));
}

TEST(Policy, NonFiniteInputIsInvalidWithoutInference) {
  const Spec spec = s92d_spec();
  auto [engine, policy] = make(spec);
  auto [reference_engine, reference_policy] = make(spec);
  engine->action = reference_engine->action = numbered_action(0.1f);
  ASSERT_TRUE(policy->step(sample(spec, 1)).valid);
  ASSERT_TRUE(reference_policy->step(sample(spec, 1)).valid);

  const double bad[] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                        -std::numeric_limits<double>::infinity()};
  for (const double value : bad)
    for (int field = 0; field < 5; ++field) {
      Sample s = sample(spec, 2);
      if (field == 0) s.angular_velocity[1] = value;
      if (field == 1) s.projected_gravity[2] = value;
      if (field == 2) s.velocity_command[0] = value;
      if (field == 3) s.q[7] = value;
      if (field == 4) s.dq[11] = value;
      const int calls = engine->calls;
      EXPECT_FALSE(policy->step(s).valid) << field << " " << value;
      EXPECT_EQ(engine->calls, calls) << field << " " << value;
    }

  ASSERT_TRUE(policy->step(sample(spec, 3)).valid);
  ASSERT_TRUE(reference_policy->step(sample(spec, 3)).valid);
  EXPECT_EQ(observation(*policy), observation(*reference_policy));
}

// ---- The rest runs the s92d model in models/ (QUAD_MODEL_DIR). ----

TEST(PolicyModel, NetworkMatchesPackageInference) {
  std::string error;
  const auto engine = make_onnx_engine(kModel, 450, 12, &error);
  ASSERT_TRUE(engine) << error;
  const auto& inference = reference()["inference"];
  ASSERT_EQ(inference["observations"].size(), 8u);
  ASSERT_EQ(inference["actions"].size(), 8u);
  double worst = 0;
  for (std::size_t row = 0; row < 8; ++row) {
    const auto input = inference["observations"][row].get<std::vector<float>>();
    const auto expected = inference["actions"][row].get<std::vector<float>>();
    ASSERT_EQ(input.size(), 450u);
    ASSERT_EQ(expected.size(), 12u);
    std::array<float, 12> action;
    ASSERT_TRUE(engine->infer(input, action));
    for (int i = 0; i < 12; ++i) {
      EXPECT_NEAR(action[i], expected[i], 1e-5) << row << " " << i;   // V-08
      worst = std::max(worst, double(std::abs(action[i] - expected[i])));
    }
  }
  RecordProperty("max_abs_error_action", std::to_string(worst));
  std::cout << "max |action - expected| = " << worst << "\n";
}

// The policy runs on its own thread. Its first inference must not start a thread team for all cores.
TEST(PolicyModel, InferenceOnAnotherThreadUsesOneThread) {
  std::string error;
  const auto engine = make_onnx_engine(kModel, 450, 12, &error);
  ASSERT_TRUE(engine) << error;
  const std::vector<float> input(450, 0.1f);
  const int before = threads_in_process();
  int during = 0;
  bool ok = false;
  std::thread worker([&] {
    std::array<float, 12> action;
    ok = engine->infer(input, action) && engine->infer(input, action);
    during = threads_in_process();
  });
  worker.join();
  EXPECT_TRUE(ok);
  EXPECT_EQ(during, before + 1);   // the worker itself, nothing else
}

TEST(PolicyModel, FullPathMatchesFixtureTrace) {
  std::string error;
  const auto policy = load_policy(QUAD_POLICY_YAML, QUAD_MODEL_DIR, &error);
  ASSERT_TRUE(policy) << error;
  const auto& trace = reference()["trace"];
  ASSERT_EQ(trace.size(), 40u);
  double worst_raw = 0, worst_q = 0;
  for (std::size_t step = 0; step < trace.size(); ++step) {
    const auto& t = trace[step];
    Sample s;
    s.angular_velocity = t["angular_velocity"].get<std::array<double, 3>>();
    s.projected_gravity = t["projected_gravity"].get<std::array<double, 3>>();
    s.velocity_command = t["velocity_command"].get<std::array<double, 3>>();   // raw, before the dead zone
    s.q = t["q"].get<std::array<double, 12>>();
    s.dq = t["dq"].get<std::array<double, 12>>();
    const Result r = policy->step(s);
    ASSERT_TRUE(r.valid) << step;

    const auto observation = t["observation"].get<std::vector<float>>();
    ASSERT_EQ(policy->last_observation().size(), observation.size());
    for (std::size_t i = 0; i < observation.size(); ++i)
      ASSERT_NEAR(policy->last_observation()[i], observation[i], 1e-5) << step << " " << i;
    const auto raw = t["raw_action"].get<std::array<double, 12>>();
    const auto q_target = t["q_target"].get<std::array<double, 12>>();
    for (int i = 0; i < 12; ++i) {
      EXPECT_NEAR(r.action_raw[i], raw[i], 1e-4) << step << " " << i;
      EXPECT_NEAR(r.q_target[i], q_target[i], 1e-4) << step << " " << i;
      worst_raw = std::max(worst_raw, std::abs(r.action_raw[i] - raw[i]));
      worst_q = std::max(worst_q, std::abs(r.q_target[i] - q_target[i]));
    }
    EXPECT_EQ(r.kp, (t["kp"].get<std::array<double, 12>>())) << step;
    EXPECT_EQ(r.kd, (t["kd"].get<std::array<double, 12>>())) << step;
  }
  RecordProperty("max_abs_error_raw_action", std::to_string(worst_raw));
  RecordProperty("max_abs_error_q_target", std::to_string(worst_q));
  std::cout << "max |raw_action - trace| = " << worst_raw << ", max |q_target - trace| = " << worst_q << "\n";
}

// Every spec in quad_bringup with its package in models/: the launch files let the user pick any of them.
TEST(PolicyModel, EverySpecLoadsItsModel) {
  int specs = 0;
  for (const auto& entry : fs::directory_iterator(fs::path(QUAD_POLICY_YAML).parent_path())) {
    const std::string stem = entry.path().stem().string();
    if (stem.rfind("moe_", 0) != 0 || entry.path().extension() != ".yaml") continue;
    ++specs;
    std::string error;
    EXPECT_TRUE(load_policy(entry.path(), fs::path(QUAD_MODEL_DIR).parent_path() / stem.substr(4), &error))
        << entry.path().filename() << ": " << error;
  }
  EXPECT_GE(specs, 6);   // a wrong directory must not pass
}

TEST(PolicyModel, HashMismatchFailsToLoad) {
  const std::string sha = s92d_spec().sha256;
  ASSERT_EQ(sha.size(), 64u);
  const std::string changed = (sha[0] == '0' ? "1" : "0") + sha.substr(1);
  std::string error;
  std::unique_ptr<Policy> policy;
  EXPECT_NO_THROW(policy = load_policy(edited_yaml("sha256", "sha256: \"" + changed + "\""), QUAD_MODEL_DIR, &error));
  EXPECT_EQ(policy, nullptr);
  EXPECT_NE(error.find("sha256"), std::string::npos) << error;
}

TEST(PolicyModel, MissingModelFileNamesThePath) {
  std::string error;
  std::unique_ptr<Policy> policy;
  EXPECT_NO_THROW(policy = load_policy(QUAD_POLICY_YAML, "/no/such/dir", &error));
  EXPECT_EQ(policy, nullptr);
  EXPECT_NE(error.find("/no/such/dir"), std::string::npos) << error;
  // The hash check is skipped when the spec has none; the missing file is still an error.
  error.clear();
  EXPECT_NO_THROW(policy = load_policy(edited_yaml("sha256", "sha256: \"\""), "/no/such/dir", &error));
  EXPECT_EQ(policy, nullptr);
  EXPECT_NE(error.find("/no/such/dir"), std::string::npos) << error;
  EXPECT_NO_THROW(policy = load_policy(QUAD_POLICY_YAML, "/no/such/dir", nullptr));
}

TEST(PolicyModel, WrongInputDimensionFailsToLoad) {
  std::string error;
  EXPECT_EQ(make_onnx_engine(kModel, 449, 12, &error), nullptr);
  EXPECT_NE(error.find("449"), std::string::npos) << error;

  error.clear();
  std::unique_ptr<Policy> policy;
  // 9 frames: 405 inputs for a 450-input network.
  EXPECT_NO_THROW(policy = load_policy(edited_yaml("history_length", "history_length: 9"), QUAD_MODEL_DIR, &error));
  EXPECT_EQ(policy, nullptr);
  EXPECT_NE(error.find("405"), std::string::npos) << error;

  error.clear();
  EXPECT_EQ(make_onnx_engine(kModel, 450, 13, &error), nullptr);
  EXPECT_NE(error.find("13"), std::string::npos) << error;
}

TEST(PolicyModel, EmptyHashSkipsCheck) {
  std::string error;
  const auto policy = load_policy(edited_yaml("sha256", "sha256: \"\""), QUAD_MODEL_DIR, &error);
  EXPECT_NE(policy, nullptr) << error;
}
