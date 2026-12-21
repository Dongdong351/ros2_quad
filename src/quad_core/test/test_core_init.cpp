#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "quad_core/core.hpp"
#include "support.hpp"

using namespace quad_core;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
using Edit = std::function<void(TickInput&)>;

const Config kConfig = default_config();
const uint32_t kHold = std::lround(kConfig.init_hold_s / kConfig.dt);                  // T-01: 100틱
const uint32_t kTimeout = std::lround(kConfig.init_timeout_s / kConfig.dt);            // T-02: 2500틱
const uint32_t kWindow = std::lround(kConfig.safety.settle_window_s / kConfig.dt);     // 정지 판정: 100틱

const Edit kImuStale = [](TickInput& in) { in.imu.age_s = 1.0; };
const Edit kDamping = [](TickInput& in) { in.command.damping_request = true; };
const Edit kClear = [](TickInput& in) { in.command.clear_request = true; };

// 매 틱 정상 입력(준비 자세, 속도 0)에 edit를 더해 넣는다.
struct Rig {
  explicit Rig(const Config& c = default_config()) : config(c), core(c) {}
  void request(Mode goal) { command.goal = goal; ++command.goal_sequence; }
  TickOutput step(const Edit& edit = nullptr) {
    TickInput in = healthy_input(config, tick++);
    in.command = command;
    if (edit) edit(in);
    return core.tick(in);
  }
  void reach_passive() {
    for (uint32_t k = 1; k < kHold; ++k) ASSERT_EQ(step().status.state, State::Init);
    ASSERT_EQ(step().status.state, State::Passive);
  }
  void reach_error(Fault expected, const Edit& edit) {
    const TickOutput out = step(edit);
    ASSERT_EQ(out.status.state, State::Error);
    ASSERT_EQ(out.status.fault, expected);
  }

  Config config;
  Core core;
  uint64_t tick{};
  UserCommand command{};
};

void expect_damping(const TickOutput& out, const Config& c, const std::string& where) {
  for (int i = 0; i < kNumJoints; ++i) {
    const JointCommand& j = out.joints[i];
    EXPECT_EQ(j.kp, 0.0) << where << ", joint " << i;
    EXPECT_EQ(j.kd, c.damping_kd[i]) << where << ", joint " << i;
    EXPECT_EQ(j.dq, 0.0) << where << ", joint " << i;
    EXPECT_EQ(j.tau_ff, 0.0) << where << ", joint " << i;
    EXPECT_TRUE(c.machine_lower[i] <= j.q && j.q <= c.machine_upper[i]) << where << ", joint " << i << ": " << j.q;
  }
}
}  // namespace

TEST(CoreInit, T01_PassesAfterHoldTime) {
  ASSERT_EQ(kHold, 100u);
  for (const Config& c : {default_config(), policy_config()}) {
    Rig rig(c);
    for (uint32_t k = 1; k < kHold; ++k) {
      const TickOutput out = rig.step();
      ASSERT_EQ(out.status.state, State::Init) << "tick " << k;
      EXPECT_EQ(out.status.init_waiting, 0) << "tick " << k;
      EXPECT_EQ(out.status.fault, Fault::None) << "tick " << k;
    }
    const TickOutput out = rig.step();
    EXPECT_EQ(out.status.state, State::Passive);
    EXPECT_EQ(out.status.init_waiting, 0);
    EXPECT_EQ(out.status.fault, Fault::None);
    EXPECT_EQ(out.status.last_stop, Fault::None);
  }
}

TEST(CoreInit, T01_AnyMissingConditionBlocks) {
  const Config c = policy_config();
  struct Case { std::string name; Edit edit; uint8_t waiting; };
  const std::vector<Case> cases = {
      {"no feedback", [&](TickInput& in) { in.joints[3].age_ticks = c.safety.feedback_age_limit_ticks + 1; },
       Status::kWaitJoints},
      {"q NaN", [](TickInput& in) { in.joints[5].q = kNaN; }, Status::kWaitJoints},
      {"dq inf", [](TickInput& in) { in.joints[6].dq = std::numeric_limits<double>::infinity(); }, Status::kWaitJoints},
      {"mode 0", [](TickInput& in) { in.joints[7].mode = 0; }, Status::kWaitMotorMode},
      {"IMU too old", [&](TickInput& in) { in.imu.age_s = c.safety.imu_stale_s + 0.001; }, Status::kWaitImu},
      {"zero quaternion", [](TickInput& in) { in.imu.orientation = Eigen::Quaterniond(0, 0, 0, 0); },
       Status::kWaitImu},
      {"policy not ready", [](TickInput& in) { in.policy_ready = false; }, Status::kWaitPolicy},
  };
  for (const Case& test : cases) {
    Rig rig(c);
    for (int k = 0; k < 1000; ++k) {
      const TickOutput out = rig.step(test.edit);
      ASSERT_EQ(out.status.state, State::Init) << test.name << ", tick " << k;
      ASSERT_EQ(out.status.init_waiting, test.waiting) << test.name << ", tick " << k;
    }
    // 기다리던 것이 오면 그때부터 다시 100틱이다.
    for (uint32_t k = 1; k < kHold; ++k) ASSERT_EQ(rig.step().status.state, State::Init) << test.name;
    EXPECT_EQ(rig.step().status.state, State::Passive) << test.name;
  }
  // 정책을 쓰지 않는 설정이면 정책 준비는 조건이 아니다.
  Rig rig(default_config());
  const Edit not_ready = [](TickInput& in) { in.policy_ready = false; };
  for (uint32_t k = 1; k < kHold; ++k) ASSERT_EQ(rig.step(not_ready).status.init_waiting, 0);
  EXPECT_EQ(rig.step(not_ready).status.state, State::Passive);
}

TEST(CoreInit, T01_InterruptedHoldStartsOver) {
  Rig rig;
  for (int k = 0; k < 50; ++k) ASSERT_EQ(rig.step().status.state, State::Init);
  const TickOutput gap = rig.step(kImuStale);
  ASSERT_EQ(gap.status.state, State::Init);
  EXPECT_EQ(gap.status.init_waiting, Status::kWaitImu);
  for (uint32_t k = 1; k < kHold; ++k) ASSERT_EQ(rig.step().status.state, State::Init) << "tick " << k;
  EXPECT_EQ(rig.step().status.state, State::Passive);
}

TEST(CoreInit, OutputIsDampingOnly) {
  Rig rig;
  const Config& c = rig.config;
  // 아직 오지 않은 관절의 값은 무엇이든 될 수 있다. 출력은 유한하고 기계 한계 안이어야 한다.
  const Edit arriving = [&](TickInput& in) {
    in.joints[0].q = kNaN;
    in.joints[1].q = std::numeric_limits<double>::infinity();
    in.joints[2].age_ticks = c.safety.feedback_age_limit_ticks + 1;
    in.joints[2].q = 5.0;
    in.joints[4].mode = 0;
    in.joints[6].q = c.ready_pose[6] + 0.01;
  };
  for (int k = 0; k < 300; ++k) {
    const TickOutput out = rig.step(arriving);
    ASSERT_EQ(out.status.state, State::Init);
    expect_damping(out, c, "waiting, tick " + std::to_string(k));
    EXPECT_EQ(out.joints[6].q, c.ready_pose[6] + 0.01);   // 온 관절의 목표는 실측각
  }
  for (uint32_t k = 1; k < kHold; ++k) {
    const TickOutput out = rig.step();
    ASSERT_EQ(out.status.state, State::Init);
    expect_damping(out, c, "healthy, tick " + std::to_string(k));
    for (int i = 0; i < kNumJoints; ++i) EXPECT_EQ(out.joints[i].q, c.ready_pose[i]) << "joint " << i;
  }
}

TEST(CoreInit, T02_TimeoutIsInitTimeout) {
  ASSERT_EQ(kTimeout, 2500u);
  Rig rig;
  for (uint32_t k = 1; k < kTimeout; ++k) ASSERT_EQ(rig.step(kImuStale).status.state, State::Init) << "tick " << k;
  const TickOutput out = rig.step(kImuStale);
  EXPECT_EQ(out.status.state, State::Error);
  EXPECT_EQ(out.status.fault, Fault::InitTimeout);
  EXPECT_EQ(out.status.last_stop, Fault::InitTimeout);
  EXPECT_EQ(out.status.fault_joint, -1);
  EXPECT_EQ(out.status.goal, Mode::Passive);
  expect_damping(out, rig.config, "timeout");
  for (int k = 0; k < 100; ++k) {   // 원인이 사라져도 해제 전에는 Error
    const TickOutput next = rig.step();
    ASSERT_EQ(next.status.state, State::Error);
    EXPECT_EQ(next.status.fault, Fault::InitTimeout);
  }
}

TEST(CoreInit, T02_TimeoutCountsFromClear) {
  Rig rig;
  rig.reach_passive();
  rig.reach_error(Fault::OperatorStop, kDamping);
  for (uint32_t k = 0; k < kWindow; ++k) rig.step();
  ASSERT_EQ(rig.step(kClear).status.state, State::Init);
  for (uint32_t k = 1; k < kTimeout; ++k) ASSERT_EQ(rig.step(kImuStale).status.state, State::Init) << "tick " << k;
  const TickOutput out = rig.step(kImuStale);
  EXPECT_EQ(out.status.state, State::Error);
  EXPECT_EQ(out.status.fault, Fault::InitTimeout);
}

TEST(CoreInit, T12_RealFaultsStillGoToError) {
  const Config c = default_config();
  struct Case { std::string name; Edit edit; Fault fault; int joint; };
  const std::vector<Case> cases = {
      {"motor fault", [](TickInput& in) { in.joints[4].fault = 1; }, Fault::MotorFault, 4},
      {"bus error", [](TickInput& in) { in.bus_fault[2] = true; }, Fault::CanBusError, -1},
      {"beyond machine limit", [&](TickInput& in) { in.joints[2].q = c.machine_upper[2] + 0.01; }, Fault::JointLimit, 2},
      {"below machine limit", [&](TickInput& in) { in.joints[9].q = c.machine_lower[9] - 0.01; }, Fault::JointLimit, 9},
  };
  for (const Case& test : cases) {
    Rig rig;
    for (int k = 0; k < 10; ++k) ASSERT_EQ(rig.step(kImuStale).status.state, State::Init) << test.name;
    const TickOutput out = rig.step([&](TickInput& in) { kImuStale(in); test.edit(in); });
    EXPECT_EQ(out.status.state, State::Error) << test.name;
    EXPECT_EQ(out.status.fault, test.fault) << test.name;
    EXPECT_EQ(out.status.fault_joint, test.joint) << test.name;
    expect_damping(out, c, test.name);
  }
  {
    Rig rig;
    const Edit overrun = [](TickInput& in) { in.loop_overrun = true; };
    for (uint32_t k = 1; k < c.safety.loop_overrun_limit; ++k) ASSERT_EQ(rig.step(overrun).status.state, State::Init);
    const TickOutput out = rig.step(overrun);
    EXPECT_EQ(out.status.state, State::Error);
    EXPECT_EQ(out.status.fault, Fault::LoopOverrun);
  }
  // 피드백이 오지 않은 관절은 값도 판정하지 않는다.
  const auto stale = [&](TickInput& in, int i) { in.joints[i].age_ticks = c.safety.feedback_age_limit_ticks + 1; };
  const std::vector<std::pair<std::string, Edit>> waiting = {
      {"motor fault, no feedback", [&](TickInput& in) { stale(in, 4); in.joints[4].fault = 1; }},
      {"beyond machine limit, no feedback", [&](TickInput& in) { stale(in, 2); in.joints[2].q = 3.0; }},
      {"fast, no feedback", [&](TickInput& in) { stale(in, 5); in.joints[5].dq = 50.0; }},
  };
  for (const auto& [name, edit] : waiting) {
    Rig rig;
    for (int k = 0; k < 100; ++k) {
      const TickOutput out = rig.step(edit);
      ASSERT_EQ(out.status.state, State::Init) << name << ", tick " << k;
      ASSERT_EQ(out.status.init_waiting, Status::kWaitJoints) << name;
    }
  }
}

TEST(CoreInit, T13_SoftStopGoesToError) {
  Rig rig;
  for (int k = 0; k < 10; ++k) ASSERT_EQ(rig.step(kImuStale).status.state, State::Init);
  const TickOutput out = rig.step(kDamping);
  EXPECT_EQ(out.status.state, State::Error);
  EXPECT_EQ(out.status.fault, Fault::OperatorStop);
  EXPECT_EQ(out.status.last_stop, Fault::OperatorStop);
  EXPECT_EQ(out.status.fault_joint, -1);
}

TEST(CoreInit, GoalRequestIsDropped) {
  Rig rig;
  for (int k = 0; k < 10; ++k) rig.step();
  rig.request(Mode::Stand);
  for (uint32_t k = 11; k < kHold; ++k) {
    const TickOutput out = rig.step();
    ASSERT_EQ(out.status.state, State::Init);
    EXPECT_EQ(out.status.goal, Mode::Passive);
  }
  ASSERT_EQ(rig.step().status.state, State::Passive);
  for (int k = 0; k < 1000; ++k) {
    const TickOutput out = rig.step();
    ASSERT_EQ(out.status.state, State::Passive);
    EXPECT_EQ(out.status.goal, Mode::Passive);
  }
  rig.request(Mode::Stand);   // Passive에서의 새 요청은 받아들인다
  EXPECT_EQ(rig.step().status.state, State::StandUp);
}

TEST(CoreInit, TimeoutThenRecoveryPasses) {   // Review Focus 1
  Rig rig;
  for (uint32_t k = 1; k < kTimeout; ++k) rig.step(kImuStale);
  ASSERT_EQ(rig.step(kImuStale).status.fault, Fault::InitTimeout);
  for (int k = 0; k < 200; ++k) ASSERT_EQ(rig.step().status.state, State::Error);   // IMU가 돌아왔다
  const TickOutput cleared = rig.step(kClear);
  EXPECT_EQ(cleared.status.state, State::Init);
  EXPECT_EQ(cleared.status.fault, Fault::None);
  EXPECT_EQ(cleared.status.last_stop, Fault::InitTimeout);
  for (uint32_t k = 1; k < kHold; ++k) ASSERT_EQ(rig.step().status.state, State::Init) << "tick " << k;
  const TickOutput passive = rig.step();
  EXPECT_EQ(passive.status.state, State::Passive);
  EXPECT_EQ(passive.status.last_stop, Fault::InitTimeout);
}

TEST(CoreInit, T14_ClearGoesToInitNotPassive) {
  Rig rig;
  rig.reach_passive();
  rig.reach_error(Fault::OperatorStop, kDamping);
  for (uint32_t k = 0; k < kWindow; ++k) rig.step();
  const TickOutput cleared = rig.step(kClear);
  EXPECT_EQ(cleared.status.state, State::Init);
  EXPECT_EQ(cleared.status.fault, Fault::None);
  EXPECT_EQ(cleared.status.fault_joint, -1);
  EXPECT_EQ(cleared.status.last_stop, Fault::OperatorStop);
  EXPECT_EQ(cleared.status.goal, Mode::Passive);
  expect_damping(cleared, rig.config, "cleared");
  for (uint32_t k = 1; k < kHold; ++k) {   // Init에서 해제 요청은 아무것도 하지 않는다
    const TickOutput out = rig.step(kClear);
    ASSERT_EQ(out.status.state, State::Init) << "tick " << k;
    expect_damping(out, rig.config, "Init after clear");
  }
  const TickOutput passive = rig.step();
  EXPECT_EQ(passive.status.state, State::Passive);
  EXPECT_EQ(passive.status.last_stop, Fault::OperatorStop);
}

TEST(CoreInit, T14_ClearNeedsAFullWindow) {
  // 정지는 Error에 들어온 뒤에 잰 settle_window_s다. 그 전의 기록(여기서는 Passive의 정지)은 세지 않는다.
  Rig rig;
  rig.reach_passive();
  rig.reach_error(Fault::OperatorStop, kDamping);
  for (uint32_t k = 1; k < kWindow; ++k) ASSERT_EQ(rig.step(kClear).status.state, State::Error) << "tick " << k;
  EXPECT_EQ(rig.step(kClear).status.state, State::Init);
}

TEST(CoreInit, T14_ClearWhileMovingStaysInError) {   // Review Focus 3
  Rig rig;
  rig.reach_passive();
  const Edit moving = [](TickInput& in) { in.joints[7].dq = 0.5; };
  rig.reach_error(Fault::OperatorStop, [&](TickInput& in) { moving(in); kDamping(in); });   // Error에 드는 틱부터 움직인다
  const Edit moving_and_clear = [&](TickInput& in) { moving(in); kClear(in); };
  for (int k = 0; k < 1000; ++k) {
    const TickOutput out = rig.step(moving_and_clear);
    ASSERT_EQ(out.status.state, State::Error) << "tick " << k;
    EXPECT_EQ(out.status.fault, Fault::OperatorStop);
  }
  // 멈추면 창 안에서 해제된다. 멈춘 첫 틱에는 아직 아니다.
  uint32_t n = 1;
  while (n <= kWindow && rig.step(kClear).status.state == State::Error) ++n;
  EXPECT_GT(n, 1u);
  EXPECT_LE(n, kWindow);
}

// T-14: 조건이 안 맞는 해제 요청은 버린다. 지켜 두지 않으므로 다시 요청해야 한다.
TEST(CoreInit, T14_ClearIsNotKept) {
  Rig rig;
  rig.reach_passive();
  const Edit moving = [](TickInput& in) { in.joints[7].dq = 0.5; };
  const Edit fault = [](TickInput& in) { in.joints[4].fault = 1; };
  rig.reach_error(Fault::OperatorStop, [&](TickInput& in) { moving(in); kDamping(in); });
  ASSERT_EQ(rig.step([&](TickInput& in) { moving(in); kClear(in); }).status.state, State::Error);   // 움직이는 중
  for (int k = 0; k < 1000; ++k) ASSERT_EQ(rig.step().status.state, State::Error) << "tick " << k;
  ASSERT_EQ(rig.step([&](TickInput& in) { fault(in); kClear(in); }).status.state, State::Error);    // 고장 중
  for (int k = 0; k < 1000; ++k) ASSERT_EQ(rig.step().status.state, State::Error) << "tick " << k;
  EXPECT_EQ(rig.step(kClear).status.state, State::Init);
}

TEST(CoreInit, T14_NoiseDoesNotBlockClear) {
  Rig rig;
  rig.reach_passive();
  std::mt19937 rng(20261217);
  std::normal_distribution<double> noise(0.0, 0.08);
  const Edit noisy = [&](TickInput& in) { for (JointFeedback& j : in.joints) j.dq = noise(rng); };
  int passed = 0;
  for (int request = 0; request < 100; ++request) {
    ASSERT_EQ(rig.step([&](TickInput& in) { noisy(in); kDamping(in); }).status.state, State::Error);
    for (uint32_t k = 0; k < kWindow; ++k) rig.step(noisy);
    passed += rig.step([&](TickInput& in) { noisy(in); kClear(in); }).status.state == State::Init;
    for (uint32_t k = 0; k < kHold; ++k) rig.step(noisy);
    ASSERT_EQ(rig.step(noisy).status.state, State::Passive) << "request " << request;
  }
  EXPECT_EQ(passed, 100);
}
