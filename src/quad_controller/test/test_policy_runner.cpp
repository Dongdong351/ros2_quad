#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <thread>
#include <vector>

#include <pthread.h>
#include <sched.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include "quad_controller/policy_runner.hpp"
#include "quad_policy/policy.hpp"
#include "quad_policy/spec.hpp"

namespace {

using namespace std::chrono_literals;
using quad_controller::PolicyRunner;
using Clock = std::chrono::steady_clock;

// Returns `action` for every call after sleeping `delay`. Keeps the last observation it was given.
struct FakeEngine : quad_policy::Engine {
  std::array<float, 12> action{};
  std::chrono::milliseconds delay{0};
  std::atomic<int> started{0};
  std::vector<float> last_input;   // written on the policy thread before its result is published
  int scheduler = -1;              // of the thread that ran the last inference
  cpu_set_t cpus{};                // its affinity
  bool infer(std::span<const float> observation, std::span<float> out) override {
    started.fetch_add(1);
    scheduler = sched_getscheduler(0);
    sched_getaffinity(0, sizeof cpus, &cpus);
    std::this_thread::sleep_for(delay);
    last_input.assign(observation.begin(), observation.end());
    std::copy(action.begin(), action.end(), out.begin());
    return true;
  }
};

quad_policy::Spec spec() {
  std::string error;
  const auto spec = quad_policy::load_spec(QUAD_POLICY_YAML, &error);
  if (!spec) ADD_FAILURE() << "load_spec: " << error;
  return spec.value_or(quad_policy::Spec{});
}

struct Fixture {
  FakeEngine* engine;
  std::unique_ptr<PolicyRunner> runner;
};

Fixture make(PolicyRunner::Mode mode, std::chrono::milliseconds delay = 0ms, float action = 0.4f) {
  auto engine = std::make_unique<FakeEngine>();
  FakeEngine* raw = engine.get();
  raw->action.fill(action);
  raw->delay = delay;
  auto policy = std::make_unique<quad_policy::Policy>(spec(), std::move(engine));
  return {raw, std::make_unique<PolicyRunner>(std::move(policy), mode)};
}

quad_core::PolicyRequest request(uint64_t tick, bool reset = false) {
  quad_core::PolicyRequest r;
  r.tick = tick;
  r.reset = reset;
  r.angular_velocity = {0.1, -0.2, 0.3};
  r.projected_gravity = {0, 0, -1};
  r.velocity_command = {0.3, 0, 0.1};
  const auto pose = spec().default_pose;
  for (int i = 0; i < 12; ++i) {
    r.q[i] = pose[i] + 0.01 * i;
    r.dq[i] = 0.1 * i;
  }
  return r;
}

// Polls every millisecond until a result arrives or `limit` has passed.
std::optional<quad_core::PolicyOutput> wait_result(PolicyRunner& runner, std::chrono::milliseconds limit) {
  const auto end = Clock::now() + limit;
  while (Clock::now() < end) {
    if (auto result = runner.take_result()) return result;
    std::this_thread::sleep_for(1ms);
  }
  return std::nullopt;
}

bool wait_started(FakeEngine& engine, int calls) {
  for (int i = 0; i < 1000; ++i) {
    if (engine.started.load() >= calls) return true;
    std::this_thread::sleep_for(1ms);
  }
  return false;
}

// The last-action term of an observation: term-major, the sixth term (12 values x history).
std::span<const float> last_action_term(const std::vector<float>& observation) {
  const std::size_t history = observation.size() / quad_policy::kObsTermDim;
  return std::span<const float>(observation).subspan(33 * history, 12 * history);
}

bool all_zero(std::span<const float> values) {
  return std::all_of(values.begin(), values.end(), [](float v) { return v == 0.0f; });
}

TEST(PolicyRunner, InlineAnswersImmediately) {
  auto [engine, runner] = make(PolicyRunner::Mode::Inline);
  runner->start();
  runner->submit(request(40));
  const auto result = runner->take_result();
  ASSERT_TRUE(result);
  EXPECT_EQ(result->request_tick, 40u);
  EXPECT_TRUE(result->valid);
  // The fields come from quad_policy::Result: q_target = default_pose + 0.25 x action, the spec's gains.
  const auto s = spec();
  for (int i = 0; i < 12; ++i) {
    EXPECT_NEAR(result->q_target[i], std::clamp(s.default_pose[i] + 0.25 * 0.4, s.joint_lower[i], s.joint_upper[i]),
                1e-6) << i;
    EXPECT_DOUBLE_EQ(result->kp[i], s.kp[i]);
    EXPECT_DOUBLE_EQ(result->kd[i], s.kd[i]);
    EXPECT_FLOAT_EQ(result->action_raw[i], 0.4f);
  }
}

TEST(PolicyRunner, ThreadedAnswersWithinFiftyMs) {
  auto [engine, runner] = make(PolicyRunner::Mode::Threaded);
  runner->start();
  runner->submit(request(40));
  const auto result = wait_result(*runner, 50ms);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->request_tick, 40u);
  EXPECT_TRUE(result->valid);
}

TEST(PolicyRunner, ResultIsTakenOnce) {
  for (auto mode : {PolicyRunner::Mode::Inline, PolicyRunner::Mode::Threaded}) {
    auto [engine, runner] = make(mode);
    runner->start();
    EXPECT_FALSE(runner->take_result());
    runner->submit(request(40));
    ASSERT_TRUE(wait_result(*runner, 50ms));
    EXPECT_FALSE(runner->take_result());
  }
}

TEST(PolicyRunner, ResetFlagResetsPolicy) {
  auto [engine, runner] = make(PolicyRunner::Mode::Inline);
  runner->start();
  runner->submit(request(10));
  ASSERT_TRUE(runner->take_result());
  runner->submit(request(20));
  ASSERT_TRUE(runner->take_result());
  EXPECT_FALSE(all_zero(last_action_term(engine->last_input)));   // the previous action (0.4) is in the history
  runner->submit(request(30, true));
  ASSERT_TRUE(runner->take_result());
  EXPECT_TRUE(all_zero(last_action_term(engine->last_input)));
}

TEST(PolicyRunner, NewerRequestReplacesPending) {
  auto [engine, runner] = make(PolicyRunner::Mode::Threaded, 20ms);
  runner->start();
  runner->submit(request(10));
  ASSERT_TRUE(wait_started(*engine, 1));   // 10 is being processed, so 20 waits in the slot
  runner->submit(request(20));
  runner->submit(request(30));
  std::vector<uint64_t> ticks;
  for (int i = 0; i < 2; ++i)
    if (auto result = wait_result(*runner, 200ms)) ticks.push_back(result->request_tick);
  EXPECT_EQ(ticks, (std::vector<uint64_t>{10, 30}));
  EXPECT_FALSE(wait_result(*runner, 50ms));
  EXPECT_EQ(engine->started.load(), 2);
}

// A reset request that is overwritten before the thread picks it up still resets the policy.
TEST(PolicyRunner, OverwrittenResetStillResets) {
  auto [engine, runner] = make(PolicyRunner::Mode::Threaded, 20ms);
  runner->start();
  runner->submit(request(10));
  ASSERT_TRUE(wait_started(*engine, 1));
  runner->submit(request(20, true));
  runner->submit(request(30));
  ASSERT_TRUE(wait_result(*runner, 200ms));   // 10
  const auto result = wait_result(*runner, 200ms);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->request_tick, 30u);
  EXPECT_TRUE(all_zero(last_action_term(engine->last_input)));
}

TEST(PolicyRunner, InvalidResultIsForwarded) {
  auto [engine, runner] = make(PolicyRunner::Mode::Threaded, 0ms, std::numeric_limits<float>::quiet_NaN());
  runner->start();
  runner->submit(request(40));
  const auto result = wait_result(*runner, 50ms);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->request_tick, 40u);
  EXPECT_FALSE(result->valid);
}

TEST(PolicyRunner, StopJoinsThread) {
  auto [engine, runner] = make(PolicyRunner::Mode::Threaded, 20ms);
  runner->start();
  runner->submit(request(40));
  ASSERT_TRUE(wait_started(*engine, 1));
  const auto begin = Clock::now();
  runner->stop();
  runner->stop();   // idempotent
  runner.reset();
  EXPECT_LT(Clock::now() - begin, 100ms);
}

// The policy thread must not inherit the control loop's real-time policy or its CPU: controller_manager calls
// on_activate (start) from its update thread. Here the creating thread is pinned to one CPU and given a policy other
// than SCHED_OTHER (SCHED_FIFO if permitted, else SCHED_BATCH, which needs no privilege).
TEST(PolicyRunner, ThreadDoesNotInheritSchedulingOrAffinity) {
  cpu_set_t process;
  ASSERT_EQ(sched_getaffinity(getpid(), sizeof process, &process), 0);
  if (CPU_COUNT(&process) < 2) GTEST_SKIP() << "needs two CPUs";
  auto [engine, runner] = make(PolicyRunner::Mode::Threaded);
  int creator_policy = -1;
  std::thread creator([&] {
    cpu_set_t one;
    CPU_ZERO(&one);
    for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu)
      if (CPU_ISSET(cpu, &process)) {
        CPU_SET(cpu, &one);
        break;
      }
    ASSERT_EQ(pthread_setaffinity_np(pthread_self(), sizeof one, &one), 0);
    sched_param fifo{};
    fifo.sched_priority = 1;
    const sched_param none{};
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &fifo) != 0) {
      ASSERT_EQ(pthread_setschedparam(pthread_self(), SCHED_BATCH, &none), 0);
    }
    creator_policy = sched_getscheduler(0);
    runner->start();
  });
  creator.join();
  ASSERT_NE(creator_policy, SCHED_OTHER);
  runner->submit(request(40));
  ASSERT_TRUE(wait_result(*runner, 50ms));
  EXPECT_EQ(engine->scheduler, SCHED_OTHER);
  EXPECT_TRUE(CPU_EQUAL(&engine->cpus, &process)) << CPU_COUNT(&engine->cpus) << " of " << CPU_COUNT(&process);
}

// policy.cpu pins the thread to one core; with priority 0 it stays SCHED_OTHER. Needs no privilege.
TEST(PolicyRunner, CpuPinsTheThread) {
  cpu_set_t process;
  ASSERT_EQ(sched_getaffinity(getpid(), sizeof process, &process), 0);
  int cpu = 0;
  while (!CPU_ISSET(cpu, &process)) ++cpu;
  auto engine = std::make_unique<FakeEngine>();
  FakeEngine* raw = engine.get();
  PolicyRunner runner(std::make_unique<quad_policy::Policy>(spec(), std::move(engine)), PolicyRunner::Mode::Threaded,
                      0, cpu);
  runner.start();
  runner.submit(request(40));
  ASSERT_TRUE(wait_result(runner, 50ms));
  EXPECT_EQ(raw->scheduler, SCHED_OTHER);
  EXPECT_EQ(CPU_COUNT(&raw->cpus), 1);
  EXPECT_TRUE(CPU_ISSET(cpu, &raw->cpus));
  EXPECT_EQ(runner.sched_error(), 0);
}

// A core the thread cannot use: it falls back to SCHED_OTHER on the process's CPUs and reports the error.
TEST(PolicyRunner, FailedSettingFallsBack) {
  cpu_set_t process;
  ASSERT_EQ(sched_getaffinity(getpid(), sizeof process, &process), 0);
  auto engine = std::make_unique<FakeEngine>();
  FakeEngine* raw = engine.get();
  PolicyRunner runner(std::make_unique<quad_policy::Policy>(spec(), std::move(engine)), PolicyRunner::Mode::Threaded,
                      80, CPU_SETSIZE - 1);   // no such core here
  runner.start();
  runner.submit(request(40));
  ASSERT_TRUE(wait_result(runner, 50ms));
  EXPECT_EQ(raw->scheduler, SCHED_OTHER);
  EXPECT_TRUE(CPU_EQUAL(&raw->cpus, &process));
  EXPECT_NE(runner.sched_error(), 0);
}

// Nothing from an earlier activation survives start(): neither a result nor a request.
TEST(PolicyRunner, StartClearsEarlierRun) {
  auto [engine, runner] = make(PolicyRunner::Mode::Threaded);
  runner->start();
  runner->submit(request(40));
  ASSERT_TRUE(wait_started(*engine, 1));
  std::this_thread::sleep_for(20ms);   // the result for 40 waits in the slot
  runner->stop();
  runner->submit(request(50));         // no thread: stays in the slot
  runner->start();
  EXPECT_FALSE(wait_result(*runner, 50ms));
  EXPECT_EQ(engine->started.load(), 1);
  EXPECT_EQ(runner->stats().count, 0u);
  runner->submit(request(60));
  const auto result = wait_result(*runner, 50ms);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->request_tick, 60u);
}

TEST(PolicyRunner, StatsCountAndTime) {
  auto [engine, runner] = make(PolicyRunner::Mode::Threaded, 2ms);
  runner->start();
  for (uint64_t tick = 10; tick <= 30; tick += 10) {
    runner->submit(request(tick));
    ASSERT_TRUE(wait_result(*runner, 50ms));
  }
  runner->stop();
  const auto stats = runner->stats();
  EXPECT_EQ(stats.count, 3u);
  EXPECT_GE(stats.last_ms, 2.0);
  EXPECT_GE(stats.max_ms, stats.last_ms);
  EXPECT_LT(stats.max_ms, 50.0);
}

}  // namespace
