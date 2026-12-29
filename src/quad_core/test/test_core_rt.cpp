#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <new>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "quad_core/core.hpp"
#include "support.hpp"

using namespace quad_core;

// Every operator new of this binary counts here, so TickDoesNotAllocate sees any allocation inside Core::tick.
namespace {
std::size_t g_allocations = 0;
}
void* operator new(std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(std::max<std::size_t>(n, 1))) return p;
  throw std::bad_alloc();
}
void* operator new(std::size_t n, std::align_val_t al) {
  ++g_allocations;
  const auto a = static_cast<std::size_t>(al);
  // aligned_alloc takes whole multiples of the alignment.
  if (void* p = std::aligned_alloc(a, (std::max<std::size_t>(n, 1) + a - 1) / a * a)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return ::operator new(n); }
void* operator new[](std::size_t n, std::align_val_t al) { return ::operator new(n, al); }
void* operator new(std::size_t n, const std::nothrow_t&) noexcept {
  try { return ::operator new(n); } catch (...) { return nullptr; }
}
void* operator new[](std::size_t n, const std::nothrow_t&) noexcept {
  try { return ::operator new(n); } catch (...) { return nullptr; }
}
void* operator new(std::size_t n, std::align_val_t al, const std::nothrow_t&) noexcept {
  try { return ::operator new(n, al); } catch (...) { return nullptr; }
}
void* operator new[](std::size_t n, std::align_val_t al, const std::nothrow_t&) noexcept {
  try { return ::operator new(n, al); } catch (...) { return nullptr; }
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }
void operator delete(void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }

namespace {
constexpr int kMaxTicks = 20000;
const std::vector<State> kScenarioStates = {
    State::Init,  State::Error,  State::Init,      State::Passive, State::StandUp, State::Stand,   State::AlignJoin,
    State::Stand, State::AlignJoin, State::Walk,   State::Return,  State::Stand,   State::SitDown, State::Passive,
    State::Error, State::Init,   State::Passive};

std::vector<State> state_sequence(const std::vector<TickOutput>& outputs) {
  std::vector<State> states;
  for (const TickOutput& out : outputs)
    if (states.empty() || states.back() != out.status.state) states.push_back(out.status.state);
  return states;
}

// The inputs of a closed-loop run (FakePlant, FakePolicy answering one tick later): Init without IMU → timeout →
// clear → Init → Passive → a Stand request cancelled (IMU stale) → Walk request, cancelled while aligning → Walk with
// a velocity command → Stand → Passive → motor fault → clear → Init → Passive.
std::vector<TickInput> record_scenario(const Config& c) {
  Core core(c);
  FakePlant plant(c, c.ready_pose);
  FakePolicy policy(c);
  for (int i = 0; i < kNumJoints; ++i) policy.q_target[i] += i % 2 ? 0.05 : -0.05;
  UserCommand command;
  command.vx = 0.3; command.vy = -0.1; command.wz = 0.2; command.velocity_age_s = 0;
  bool motor_fault = false, imu_stale = true;
  std::optional<PolicyOutput> mail;
  std::vector<TickInput> inputs;
  State state = State::Init;
  const auto step = [&] {
    TickInput in = plant.next_input(inputs.size());
    in.command = command;
    in.joints[4].fault = motor_fault;
    if (imu_stale) in.imu.age_s = 1.0;
    in.imu.angular_velocity = Vec3(0.01, -0.02, 0.03) * double(in.tick % 7);
    if (mail && in.tick == mail->request_tick + policy.delay_ticks) in.policy = std::exchange(mail, std::nullopt);
    const TickOutput out = core.tick(in);
    plant.apply(out);
    if (out.policy_request) mail = policy.answer(*out.policy_request);
    inputs.push_back(in);
    state = out.status.state;
  };
  const auto run = [&](int ticks) { for (int n = 0; n < ticks; ++n) step(); };
  const auto run_until = [&](State s) {
    for (int n = 0; n < kMaxTicks; ++n) {
      step();
      if (state == s) return;
    }
    ADD_FAILURE() << "state " << int(s) << " not reached in " << kMaxTicks << " ticks";
  };
  const auto request = [&](Mode goal) { command.goal = goal; ++command.goal_sequence; };
  run_until(State::Error);   // T-02
  run(20);
  imu_stale = false;
  command.clear_request = true;
  run_until(State::Init);
  command.clear_request = false;
  run_until(State::Passive);
  run(20);
  imu_stale = true;
  request(Mode::Stand);
  run(1);   // cancelled
  imu_stale = false;
  run(20);
  request(Mode::Walk);
  run_until(State::AlignJoin);
  run(100);
  request(Mode::Stand);   // T-07
  run_until(State::Stand);
  run(20);
  request(Mode::Walk);
  run_until(State::Walk);
  run(300);
  request(Mode::Stand);
  run_until(State::Stand);
  run(50);
  request(Mode::Passive);
  run_until(State::Passive);
  run(50);
  motor_fault = true;
  run_until(State::Error);
  run(20);
  motor_fault = false;
  command.clear_request = true;
  run_until(State::Passive);
  run(20);
  return inputs;
}

std::vector<TickOutput> replay(const Config& c, const std::vector<TickInput>& inputs) {
  Core core(c);
  std::vector<TickOutput> outputs;
  for (const TickInput& in : inputs) outputs.push_back(core.tick(in));
  return outputs;
}

// Field by field: a memcmp of the whole struct would read padding and the unused bytes of std::optional.
bool same(double a, double b) { return std::bit_cast<uint64_t>(a) == std::bit_cast<uint64_t>(b); }
bool same(const Vec3& a, const Vec3& b) { return same(a.x(), b.x()) && same(a.y(), b.y()) && same(a.z(), b.z()); }
template <size_t N>
bool same(const std::array<double, N>& a, const std::array<double, N>& b) {
  for (size_t i = 0; i < N; ++i)
    if (!same(a[i], b[i])) return false;
  return true;
}
// The first field that differs, or "" if the outputs are bit-identical.
std::string difference(const TickOutput& a, const TickOutput& b) {
  for (int i = 0; i < kNumJoints; ++i) {
    const JointCommand &x = a.joints[i], &y = b.joints[i];
    if (!(same(x.q, y.q) && same(x.dq, y.dq) && same(x.tau_ff, y.tau_ff) && same(x.kp, y.kp) && same(x.kd, y.kd)))
      return "joint " + std::to_string(i);
  }
  if (a.policy_request.has_value() != b.policy_request.has_value()) return "policy_request presence";
  if (a.policy_request) {
    const PolicyRequest &x = *a.policy_request, &y = *b.policy_request;
    if (!(x.tick == y.tick && x.reset == y.reset && same(x.angular_velocity, y.angular_velocity) &&
          same(x.projected_gravity, y.projected_gravity) && same(x.velocity_command, y.velocity_command) &&
          same(x.q, y.q) && same(x.dq, y.dq)))
      return "policy_request";
  }
  const Status &x = a.status, &y = b.status;
  if (!(x.state == y.state && x.goal == y.goal && x.fault == y.fault && x.last_stop == y.last_stop &&
        x.fault_joint == y.fault_joint && x.last_stop_joint == y.last_stop_joint &&
        x.feedback_hold_count == y.feedback_hold_count && same(x.progress, y.progress) &&
        same(x.velocity_command, y.velocity_command) &&
        x.policy_deadline_miss_count == y.policy_deadline_miss_count && x.applied_policy_tick == y.applied_policy_tick &&
        x.init_waiting == y.init_waiting && x.cancelled_request_count == y.cancelled_request_count))
    return "status";
  return "";
}
}  // namespace

TEST(CoreRt, SameInputsGiveBitIdenticalOutputs) {
  const Config c = policy_config();
  const std::vector<TickInput> inputs = record_scenario(c);
  const std::vector<TickOutput> first = replay(c, inputs), second = replay(c, inputs);
  ASSERT_EQ(state_sequence(first), kScenarioStates);
  ASSERT_EQ(first.back().status.cancelled_request_count, 1u);
  ASSERT_EQ(second.size(), first.size());
  for (size_t k = 0; k < first.size(); ++k) ASSERT_EQ(difference(first[k], second[k]), "") << "tick " << k;

  // The comparison itself: one ulp in one joint angle on a walk request tick shows up in that tick's request.
  size_t k = 0;
  while (k < first.size() && !(first[k].status.state == State::Walk && first[k].policy_request)) ++k;
  ASSERT_LT(k, first.size());
  std::vector<TickInput> changed = inputs;
  changed[k].joints[3].q = std::nextafter(changed[k].joints[3].q, 10.0);
  const std::vector<TickOutput> third = replay(c, changed);
  for (size_t t = 0; t < k; ++t) ASSERT_EQ(difference(first[t], third[t]), "") << "tick " << t;
  EXPECT_EQ(difference(first[k], third[k]), "policy_request");
}

TEST(CoreRt, TickDoesNotAllocate) {
  const Config c = policy_config();
  const std::vector<TickInput> inputs = record_scenario(c);
  std::vector<TickOutput> outputs(inputs.size());
  Core core(c);
  g_allocations = 0;
  for (size_t k = 0; k < inputs.size(); ++k) outputs[k] = core.tick(inputs[k]);
  const std::size_t in_ticks = g_allocations;
  int* volatile probe = new int(1);   // the counter itself counts
  delete probe;
  const std::size_t with_probe = g_allocations;
  EXPECT_EQ(in_ticks, 0u);
  EXPECT_EQ(with_probe, 1u);
  EXPECT_EQ(state_sequence(outputs), kScenarioStates);
  EXPECT_EQ(outputs.back().status.cancelled_request_count, 1u);
}

TEST(CoreRt, TickDoesNotThrowOnGarbageInput) {
  // Short motions (joint speeds stay below the limit), so that a healthy stretch of 480 ticks walks.
  Config c = policy_config();
  c.gain_ramp_s = 0.02; c.rise_s = c.sit_s = 0.2; c.join_s = c.return_s = 0.1;
  c.ready_max_velocity = c.align_max_velocity = 12; c.ready_max_acceleration = c.align_max_acceleration = 200;
  Core core(c);
  FakePlant plant(c, c.ready_pose);
  FakePolicy policy(c);
  std::mt19937 rng(20261216);
  constexpr double kInf = std::numeric_limits<double>::infinity();
  const std::array<double, 5> garbage = {std::numeric_limits<double>::quiet_NaN(), kInf, -kInf, 1e300, -1e300};
  bool spoiled = false;   // this tick
  const auto spoil = [&](double& v, double p) {
    if (!(std::uniform_real_distribution<double>(0, 1)(rng) < p)) return;
    v = garbage[rng() % garbage.size()];
    spoiled = true;
  };
  UserCommand command;
  command.vx = 0.3; command.velocity_age_s = 0; command.clear_request = true;
  std::optional<PolicyOutput> mail;
  std::set<State> visited, spoiled_in;
  std::set<Fault> faults;
  State state = State::Init;
  for (uint64_t tick = 0; tick < 10000; ++tick) {
    // Blocks of 500 ticks: healthy, then a 20-tick burst of garbage in the joints, IMU or command (blocks 0–14).
    // The block's goals put the burst into Walk, Return, SitDown, StandUp or AlignJoin, and Stand, for each group.
    // Policy results come only every 10 ticks, so in blocks 15–19 a third of them carry one garbage field, all along.
    const uint64_t t = tick % 500, script = tick / 500 % 5, group = tick / 2500;
    const bool burst = t >= 480;
    const Mode goal = script == 0   ? Mode::Walk
                      : script == 1 ? (t < 470 ? Mode::Walk : Mode::Stand)
                      : script == 2 ? (t < 450 ? Mode::Stand : Mode::Passive)
                      : script == 3 ? (t < 250 ? Mode::Passive : Mode::Walk)
                                    : Mode::Stand;
    // A request made in Error or Init is dropped, so it is made again once the clear has led to Passive.
    if (goal != command.goal || (state == State::Passive && goal != Mode::Passive)) {
      command.goal = goal;
      ++command.goal_sequence;
    }
    TickInput in = plant.next_input(tick);
    in.command = command;
    // Script 1 stops walking before asking for Stand, so Return (which waits for walk_settle_s of zero velocity)
    // starts at t = 470 and the burst lands in it.
    if (script == 1 && t >= 100) in.command.vx = 0;
    if (mail && tick == mail->request_tick + policy.delay_ticks) in.policy = std::exchange(mail, std::nullopt);
    spoiled = false;
    for (JointFeedback& j : in.joints)
      for (double* v : {&j.q, &j.dq, &j.tau, &j.temperature}) spoil(*v, burst && group == 0 ? 0.05 : 0);
    ImuSample& imu = in.imu;
    for (double* v : {&imu.orientation.w(), &imu.orientation.x(), &imu.orientation.y(), &imu.orientation.z(),
                      &imu.angular_velocity.x(), &imu.angular_velocity.y(), &imu.angular_velocity.z(),
                      &imu.linear_acceleration.x(), &imu.linear_acceleration.y(), &imu.linear_acceleration.z(),
                      &imu.age_s})
      spoil(*v, burst && group == 1 ? 0.2 : 0);
    for (double* v : {&in.command.vx, &in.command.vy, &in.command.wz, &in.command.velocity_age_s})
      spoil(*v, burst && group == 2 ? 0.5 : 0);
    if (in.policy && group == 3 && rng() % 3 == 0) {
      PolicyOutput& r = *in.policy;
      const int i = rng() % kNumJoints;
      spoil(*std::array{&r.q_target[i], &r.kp[i], &r.kd[i], &r.action_raw[i]}[rng() % 4], 1.0);
    }
    if (spoiled) spoiled_in.insert(state);

    TickOutput out;
    ASSERT_NO_THROW(out = core.tick(in)) << "tick " << tick;
    for (int i = 0; i < kNumJoints; ++i) {
      const JointCommand& j = out.joints[i];
      ASSERT_TRUE(c.machine_lower[i] <= j.q && j.q <= c.machine_upper[i]) << "tick " << tick << ", joint " << i;
      ASSERT_TRUE(std::isfinite(j.dq) && std::isfinite(j.tau_ff)) << "tick " << tick << ", joint " << i;
      ASSERT_TRUE(j.kp >= 0 && std::isfinite(j.kp) && j.kd >= 0 && std::isfinite(j.kd))
          << "tick " << tick << ", joint " << i;
    }
    const Status& s = out.status;
    ASSERT_TRUE(std::isfinite(s.progress)) << "tick " << tick;
    for (double v : s.velocity_command) ASSERT_TRUE(std::isfinite(v)) << "tick " << tick;
    if (out.policy_request) {
      // angular_velocity is passed on as measured: the policy makes a non-finite one an invalid result (Task 9 note).
      const PolicyRequest& r = *out.policy_request;
      bool finite = r.projected_gravity.allFinite();
      for (double v : r.velocity_command) finite = finite && std::isfinite(v);
      for (int i = 0; i < kNumJoints; ++i) finite = finite && std::isfinite(r.q[i]) && std::isfinite(r.dq[i]);
      ASSERT_TRUE(finite) << "tick " << tick;
    }
    plant.apply(out);
    if (out.policy_request) mail = policy.answer(*out.policy_request);
    state = s.state;
    visited.insert(state);
    faults.insert(s.fault);
  }
  // Healthy stretches reach every state, garbage arrives in them, and more than one check catches it.
  EXPECT_EQ(visited.size(), 9u);
  for (State st : {State::Stand, State::Walk, State::Return, State::SitDown})
    EXPECT_TRUE(spoiled_in.contains(st)) << "no garbage in state " << int(st);
  EXPECT_TRUE(spoiled_in.contains(State::StandUp) || spoiled_in.contains(State::AlignJoin));
  EXPECT_TRUE(faults.contains(Fault::InputInvalid) && faults.contains(Fault::PolicyInvalid));
}
