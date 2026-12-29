#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "quad_core/core.hpp"
#include "quad_core/kinematics.hpp"
#include "quad_core/trajectory.hpp"
#include "support.hpp"

using namespace quad_core;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr size_t kMaxTicks = 20000;
constexpr uint64_t kNever = std::numeric_limits<uint64_t>::max();
using Edit = std::function<void(TickInput&)>;

// 엎드림: 준비 자세에서 힙 롤만 0(설계 11.6절). 기립의 ② 단계가 0이 아니게 한다.
JointArray lying_pose(const Config& c) {
  JointArray q = c.ready_pose;
  for (int leg = 0; leg < kNumLegs; ++leg) q[leg * kJointsPerLeg] = 0;
  return q;
}
JointArray targets(const TickOutput& out) {
  JointArray q;
  for (int i = 0; i < kNumJoints; ++i) q[i] = out.joints[i].q;
  return q;
}
Vec3 leg_q(const JointArray& q, int leg) {
  return {q[leg * kJointsPerLeg], q[leg * kJointsPerLeg + 1], q[leg * kJointsPerLeg + 2]};
}
Vec3 ready_foot(const Config& c, int leg) { return foot_position(c.legs[leg], leg_q(c.ready_pose, leg)); }
// 기립 경로: 준비 자세의 발에서 뒤로 stand_shift_x, 안쪽으로 stand_shift_y, 아래로 stand_drop (Rust go2_rise)
Vec3 rise_offset(const Config& c, int leg) {
  return {-c.stand_shift_x, -std::copysign(c.stand_shift_y, ready_foot(c, leg).y()), -c.stand_drop};
}
// 연속해서 같은 상태를 하나로 줄인 상태 순서
std::vector<State> state_sequence(const std::vector<TickOutput>& trace) {
  std::vector<State> states;
  for (const auto& out : trace)
    if (states.empty() || states.back() != out.status.state) states.push_back(out.status.state);
  return states;
}

// 만들 때 Init을 지나 Passive에 닿는다. tick은 그다음 틱부터 센다.
struct Rig {
  explicit Rig(const Config& c = default_config()) : Rig(c, lying_pose(c)) {}
  Rig(const Config& c, const JointArray& q0) : config(c), core(c), plant(c, q0) {
    reach_passive();
    first_tick = tick;
    tick = 0;
  }
  void request(Mode goal) { command.goal = goal; ++command.goal_sequence; }
  TickOutput step(const Edit& edit = nullptr) {
    TickInput input = plant.next_input(first_tick + tick++);
    input.command = command;
    if (edit) edit(input);
    const TickOutput out = core.tick(input);
    plant.apply(out);
    return out;
  }
  std::vector<TickOutput> run(size_t ticks, const Edit& edit = nullptr) {
    std::vector<TickOutput> outs;
    for (size_t i = 0; i < ticks; ++i) outs.push_back(step(edit));
    return outs;
  }
  // state가 나오는 틱까지(포함) 돌린다.
  std::vector<TickOutput> run_until(State state) {
    std::vector<TickOutput> outs;
    do outs.push_back(step());
    while (outs.back().status.state != state && outs.size() < kMaxTicks);
    return outs;
  }
  // Init에서 Passive까지. Init 시간 초과 전에 닿아야 한다.
  void reach_passive() {
    const auto outs = run_until(State::Passive);
    ASSERT_EQ(outs.back().status.state, State::Passive);
    ASSERT_LE(outs.size(), size_t(std::lround(config.init_hold_s / config.dt)));
  }
  // 해제 요청을 Error를 벗어날 때까지 계속 보내고(→ Init), Passive까지 간다.
  std::vector<TickOutput> clear() {
    std::vector<TickOutput> outs;
    do outs.push_back(step([](TickInput& in) { in.command.clear_request = true; }));
    while (outs.back().status.state == State::Error && outs.size() < kMaxTicks);
    EXPECT_EQ(outs.back().status.state, State::Init);
    const auto rest = run_until(State::Passive);
    outs.insert(outs.end(), rest.begin(), rest.end());
    return outs;
  }
  // Error에 든 뒤 해제할 수 있을 때까지(정지 판정의 창)의 틱 수
  size_t settle_ticks() const { return std::lround(config.safety.settle_window_s / config.dt); }
  void reach_stand() {
    request(Mode::Stand);
    const auto outs = run_until(State::Stand);
    ASSERT_EQ(outs.back().status.state, State::Stand);
  }
  void reach_error(Fault expected, const Edit& edit) {
    const TickOutput out = step(edit);
    ASSERT_EQ(out.status.state, State::Error);
    ASSERT_EQ(out.status.fault, expected);
  }

  Config config;
  Core core;
  FakePlant plant;
  uint64_t first_tick{};   // the Core's tick when this rig reached Passive
  uint64_t tick{};
  UserCommand command{};
};

const Edit kDamping = [](TickInput& in) { in.command.damping_request = true; };
const Edit kClear = [](TickInput& in) { in.command.clear_request = true; };
const Edit kMotorFault = [](TickInput& in) { in.joints[4].fault = 1; };

// 각본: 틱 10에 Stand, 틱 passive_at에 Passive를 요청한다. 같은 각본은 같은 출력을 낸다.
constexpr uint64_t kStandAt = 10;
TickOutput scripted_step(Rig& rig, uint64_t passive_at, const Edit& edit = nullptr) {
  if (rig.tick == kStandAt) rig.request(Mode::Stand);
  if (rig.tick == passive_at) rig.request(Mode::Passive);
  return rig.step(edit);
}
struct Scenario { std::vector<TickOutput> trace; uint64_t passive_at{kNever}; };
// 엎드림 → 기립 → Stand 50틱 → 착석 → Passive 50틱. trace[k]는 틱 k의 출력이다.
Scenario stand_and_sit(const Config& c = default_config()) {
  Rig rig(c);
  Scenario s;
  int passive_tail = 0;
  while (s.trace.size() < kMaxTicks && passive_tail < 50) {
    s.trace.push_back(scripted_step(rig, s.passive_at));
    const State state = s.trace.back().status.state;
    if (s.passive_at == kNever && state == State::Stand) s.passive_at = rig.tick + 49;
    if (rig.tick > s.passive_at && state == State::Passive) ++passive_tail;
  }
  return s;
}
// trace에서 state인 틱의 처음과 마지막 번호
std::pair<size_t, size_t> span_of(const std::vector<TickOutput>& trace, State state) {
  size_t first = trace.size(), last = 0;
  for (size_t k = 0; k < trace.size(); ++k)
    if (trace[k].status.state == state) { first = std::min(first, k); last = k; }
  return {first, last};
}

void expect_damping(const TickOutput& out, const Config& c, const std::string& where) {   // SAF-03, FSM-16
  for (int i = 0; i < kNumJoints; ++i) {
    EXPECT_EQ(out.joints[i].kp, 0.0) << where << ", joint " << i;
    EXPECT_EQ(out.joints[i].kd, c.damping_kd[i]) << where << ", joint " << i;
    EXPECT_EQ(out.joints[i].dq, 0.0) << where << ", joint " << i;       // at rest the motor torque is then 0
    EXPECT_EQ(out.joints[i].tau_ff, 0.0) << where << ", joint " << i;
  }
}
void expect_stand_gains(const TickOutput& out, const Config& c, const std::string& where) {
  for (int i = 0; i < kNumJoints; ++i) {
    EXPECT_EQ(out.joints[i].kp, c.stand_kp[i]) << where << ", joint " << i;
    EXPECT_EQ(out.joints[i].kd, c.stand_kd[i]) << where << ", joint " << i;
  }
}
void expect_valid_output(const TickOutput& out, const std::string& where) {
  for (int i = 0; i < kNumJoints; ++i) {
    const JointCommand& j = out.joints[i];
    EXPECT_TRUE(std::isfinite(j.q) && std::isfinite(j.kp) && std::isfinite(j.kd)) << where << ", joint " << i;
    EXPECT_TRUE(j.kp >= 0 && j.kd >= 0) << where << ", joint " << i;
    EXPECT_EQ(j.dq, 0.0) << where << ", joint " << i;       // 목표 속도와 전향값은 모든 상태에서 0
    EXPECT_EQ(j.tau_ff, 0.0) << where << ", joint " << i;
  }
  EXPECT_TRUE(out.status.progress >= 0 && out.status.progress <= 1) << where;
}
}  // namespace

TEST(CoreStand, StartsInInitWithDampingOnly) {
  const Config c = default_config();
  Core core(c);
  FakePlant plant(c, lying_pose(c));
  const TickInput input = plant.next_input(0);
  const TickOutput out = core.tick(input);
  EXPECT_EQ(out.status.state, State::Init);
  EXPECT_EQ(out.status.goal, Mode::Passive);
  EXPECT_EQ(out.status.fault, Fault::None);
  EXPECT_EQ(out.status.progress, 0.0);
  expect_damping(out, c, "first tick");
  for (int i = 0; i < kNumJoints; ++i) EXPECT_EQ(out.joints[i].q, input.joints[i].q) << "joint " << i;
  // Init을 지나 Passive가 되어도 댐핑이고 목표는 실측각이다.
  const uint64_t hold = std::lround(c.init_hold_s / c.dt);
  for (uint64_t k = 1; k + 1 < hold; ++k) ASSERT_EQ(core.tick(plant.next_input(k)).status.state, State::Init);
  const TickOutput passive = core.tick(plant.next_input(hold - 1));
  EXPECT_EQ(passive.status.state, State::Passive);
  expect_damping(passive, c, "first Passive tick");
  for (int i = 0; i < kNumJoints; ++i) EXPECT_EQ(passive.joints[i].q, input.joints[i].q) << "joint " << i;
}

TEST(CoreStand, PassiveToStandReachesStandPose) {
  Rig rig;
  rig.run(5);
  rig.request(Mode::Stand);
  std::vector<TickOutput> trace = rig.run_until(State::Stand);
  const std::vector<TickOutput> stand = rig.run(200);
  trace.insert(trace.end(), stand.begin(), stand.end());
  EXPECT_EQ(state_sequence(trace), (std::vector<State>{State::StandUp, State::Stand}));

  double progress = 0;   // 전이 상태 전체에서 0 → 1로 단조
  for (const auto& out : trace) {
    if (out.status.state != State::StandUp) continue;
    EXPECT_GT(out.status.progress, progress);
    progress = out.status.progress;
  }
  EXPECT_DOUBLE_EQ(progress, 1.0);

  for (const auto& out : stand) {
    EXPECT_EQ(out.status.progress, 0.0);
    EXPECT_EQ(out.status.goal, Mode::Stand);
    expect_stand_gains(out, rig.config, "stand");
    for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(out.joints[i].q, rig.core.stand_pose()[i], 1e-6) << i;
  }
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(rig.plant.q[i], rig.core.stand_pose()[i], 1e-6) << i;
  // 기립 자세는 준비 자세의 발을 기립 경로 끝까지 옮긴 것
  for (int leg = 0; leg < kNumLegs; ++leg) {
    const Vec3 standing = foot_position(rig.config.legs[leg], leg_q(rig.core.stand_pose(), leg));
    EXPECT_NEAR((standing - ready_foot(rig.config, leg) - rise_offset(rig.config, leg)).norm(), 0, 1e-9) << leg;
  }
}

TEST(CoreStand, LyingPoseOutsideOperatingLimitsIsNotAFault) {   // SAF-06, FSM-18
  const Config c = default_config();
  JointArray lying = lying_pose(c);
  for (int leg = 0; leg < kNumLegs; ++leg) {   // 완전히 엎드린 무릎 ±1.97: 운용 한계 밖, 기계 한계 안
    const int knee = leg * kJointsPerLeg + 2;
    lying[knee] = std::copysign(1.97, c.ready_pose[knee]);
    ASSERT_FALSE(c.joint_lower[knee] <= lying[knee] && lying[knee] <= c.joint_upper[knee]) << knee;
  }
  Rig rig(c, lying);
  for (const auto& out : rig.run(500)) {
    ASSERT_EQ(out.status.state, State::Passive);
    ASSERT_EQ(out.status.fault, Fault::None);
  }
  rig.request(Mode::Stand);
  const TickInput input = rig.plant.next_input(rig.first_tick + rig.tick);
  const TickOutput first = rig.step();
  ASSERT_EQ(first.status.state, State::StandUp);
  for (int i = 0; i < kNumJoints; ++i) EXPECT_EQ(first.joints[i].q, input.joints[i].q) << "joint " << i;
  const auto up = rig.run_until(State::Stand);
  EXPECT_EQ(state_sequence(up), (std::vector<State>{State::StandUp, State::Stand}));
}

TEST(CoreStand, FirstTargetEqualsActualWhenLeavingPassive) {
  Rig rig;
  rig.run(5);
  rig.request(Mode::Stand);
  const Edit offset = [](TickInput& in) {   // 실제각이 엎드림·준비 자세와 다르고 관절 한계 안이다
    for (int i = 0; i < kNumJoints; ++i) in.joints[i].q += 0.003 * (i + 1);
  };
  const TickInput input = [&] { TickInput in = rig.plant.next_input(rig.tick); offset(in); return in; }();
  const TickOutput out = rig.step(offset);
  ASSERT_EQ(out.status.state, State::StandUp);
  for (int i = 0; i < kNumJoints; ++i) {
    EXPECT_EQ(out.joints[i].q, input.joints[i].q) << "joint " << i;
    EXPECT_GT(out.joints[i].kp, 0.0) << "joint " << i;
    EXPECT_LT(out.joints[i].kp, rig.config.stand_kp[i]) << "joint " << i;
  }
}

// V-06: 목표각과 게인의 틱 사이 변화가 각 단계에 설정된 한계 이하다(first_jump, support.hpp).
TEST(CoreStand, TargetsAndGainsAreContinuous) {
  const Config c = default_config();
  Config ramped = c;   // the default damping_kd equals stand_kd, so its kd ramps are flat; this one ramps kd too
  for (int i = 0; i < kNumJoints; ++i) ramped.damping_kd[i] = c.stand_kd[i] / 4;
  for (const Config& config : {c, ramped}) {
    const auto trace = stand_and_sit(config).trace;
    ASSERT_EQ(state_sequence(trace), (std::vector<State>{State::Passive, State::StandUp, State::Stand,
                                                           State::SitDown, State::Passive}));
    EXPECT_EQ(first_jump(trace, config), "") << "stand and sit, damping_kd[0] " << config.damping_kd[0];
  }

  // 엎드린 실측 자세(무릎 ±1.97, 운용 한계 밖)에서 일어선다.
  JointArray lying = lying_pose(c);
  for (int leg = 0; leg < kNumLegs; ++leg) {
    const int knee = leg * kJointsPerLeg + 2;
    lying[knee] = std::copysign(1.97, c.ready_pose[knee]);
  }
  Rig rig(c, lying);
  std::vector<TickOutput> up = rig.run(10);
  rig.request(Mode::Stand);
  const auto rest = rig.run_until(State::Stand);
  up.insert(up.end(), rest.begin(), rest.end());
  const auto stand = rig.run(10);
  up.insert(up.end(), stand.begin(), stand.end());
  ASSERT_EQ(state_sequence(up), (std::vector<State>{State::Passive, State::StandUp, State::Stand}));
  EXPECT_EQ(first_jump(up, c), "") << "from knees 1.97";
}

TEST(CoreStand, FeetFollowTheRisePath) {
  const Config c = default_config();
  const auto trace = stand_and_sit().trace;
  const auto [first, last] = span_of(trace, State::StandUp);
  const size_t rise_ticks = std::lround(c.rise_s / c.dt);
  ASSERT_GT(last - first + 1, rise_ticks);
  const size_t rise_start = last + 1 - rise_ticks;
  // 기립 단계 직전 틱은 준비 자세다.
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(trace[rise_start - 1].joints[i].q, c.ready_pose[i], 1e-12) << i;

  for (size_t k = rise_start; k <= last; ++k) {
    const JointArray q = targets(trace[k]);
    const double s = min_jerk(double(k - rise_start + 1) / rise_ticks);   // 경로 위 위치는 min_jerk
    for (int leg = 0; leg < kNumLegs; ++leg) {
      const Vec3 foot = foot_position(c.legs[leg], leg_q(q, leg));
      EXPECT_NEAR((foot - ready_foot(c, leg) - rise_offset(c, leg) * s).norm(), 0, 1e-6) << "tick " << k << ", leg " << leg;
    }
    expect_stand_gains(trace[k], c, "rise tick " + std::to_string(k));
  }
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(trace[last].joints[i].q, trace[last + 1].joints[i].q, 1e-9) << i;   // 끝 = Stand의 목표
}

// Rust go2_rise는 모터를 켜기 전에 경로 전체를 검사한다. 경로는 설정으로 정해지므로 실기체 설정(= default_config,
// test_config_loader)으로 여기서 검사한다: 모든 점에서 IK가 풀리고 기계 한계 안이다.
TEST(CoreStand, RisePathOfDefaultConfigStaysInsideMachineLimits) {
  const Config c = default_config();
  for (int leg = 0; leg < kNumLegs; ++leg) {
    for (int k = 0; k <= 130; ++k) {
      const auto q = leg_ik(c.legs[leg], ready_foot(c, leg) + rise_offset(c, leg) * (k / 130.0));
      ASSERT_TRUE(q.has_value()) << "leg " << leg << ", sample " << k;
      for (int j = 0; j < kJointsPerLeg; ++j) {
        const int i = leg * kJointsPerLeg + j;
        EXPECT_LE(c.machine_lower[i], (*q)[j]) << "joint " << i << ", sample " << k;
        EXPECT_LE((*q)[j], c.machine_upper[i]) << "joint " << i << ", sample " << k;
      }
    }
  }
}

TEST(CoreStand, StandToPassiveViaSitDown) {
  Rig rig;
  rig.reach_stand();
  rig.run(10);
  rig.request(Mode::Passive);
  std::vector<TickOutput> trace = rig.run_until(State::Passive);
  EXPECT_EQ(state_sequence(trace), (std::vector<State>{State::SitDown, State::Passive}));
  double progress = 0;
  for (size_t k = 0; k + 1 < trace.size(); ++k) {
    EXPECT_GT(trace[k].status.progress, progress) << "tick " << k;
    progress = trace[k].status.progress;
  }
  EXPECT_DOUBLE_EQ(progress, 1.0);
  size_t sit_ticks = 0;   // 착석 단계(기립 게인)에서 발은 기립 경로를 거꾸로 지난다
  for (const auto& out : trace) {
    if (out.status.state != State::SitDown || out.joints[0].kp != rig.config.stand_kp[0]) continue;
    ++sit_ticks;
    for (int leg = 0; leg < kNumLegs; ++leg) {
      const Vec3 off = rise_offset(rig.config, leg);
      const Vec3 d = foot_position(rig.config.legs[leg], leg_q(targets(out), leg)) - ready_foot(rig.config, leg);
      EXPECT_NEAR((d - off * (d.dot(off) / off.squaredNorm())).norm(), 0, 1e-6) << "leg " << leg;
    }
  }
  EXPECT_EQ(sit_ticks, size_t(std::lround(rig.config.sit_s / rig.config.dt)));
  // 착석 단계가 끝나면 발은 준비 높이, 게인 내리기 단계의 끝에서 kp는 이미 0
  const auto& last_sitdown = trace[trace.size() - 2];
  expect_damping(last_sitdown, rig.config, "last SitDown tick");
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(last_sitdown.joints[i].q, rig.config.ready_pose[i], 1e-9) << i;

  const auto passive = rig.run(100);
  for (const auto& out : passive) {
    EXPECT_EQ(out.status.state, State::Passive);
    expect_damping(out, rig.config, "passive");
  }
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(rig.plant.q[i], rig.config.ready_pose[i], 1e-9) << i;
}

TEST(CoreStand, GoalChangeDuringStandUpIsAppliedAfterwards) {
  const auto reference = stand_and_sit().trace;
  const auto [first, last] = span_of(reference, State::StandUp);

  Rig rig;
  rig.run(kStandAt);
  rig.request(Mode::Stand);
  std::vector<TickOutput> trace = rig.run(100);
  rig.request(Mode::Passive);
  const auto rest = rig.run_until(State::Passive);
  trace.insert(trace.end(), rest.begin(), rest.end());
  EXPECT_EQ(state_sequence(trace), (std::vector<State>{State::StandUp, State::Stand, State::SitDown, State::Passive}));
  EXPECT_EQ(trace[100].status.goal, Mode::Passive);   // 목표는 곧바로 받아들인다
  EXPECT_EQ(trace[100].status.state, State::StandUp);
  const auto [up_first, up_last] = span_of(trace, State::StandUp);
  const auto [stand_first, stand_last] = span_of(trace, State::Stand);
  EXPECT_EQ(up_last - up_first, last - first);   // 기립은 끝까지 간다
  EXPECT_EQ(stand_first, stand_last);            // Stand를 한 틱 거친다
  for (int i = 0; i < kNumJoints; ++i)
    EXPECT_NEAR(trace[stand_first].joints[i].q, rig.core.stand_pose()[i], 1e-6) << i;
}

TEST(CoreStand, WalkGoalWithoutPolicyStopsAtStand) {   // T-05: 정책이 없으면 Stand에 닿은 뒤 Walk 요청을 취소한다
  Config c = default_config();
  c.policy.enabled = false;
  Rig rig(c);
  rig.request(Mode::Walk);
  const auto up = rig.run_until(State::Stand);
  EXPECT_EQ(state_sequence(up), (std::vector<State>{State::StandUp, State::Stand}));
  EXPECT_EQ(up.back().status.cancelled_request_count, 0u);
  for (const auto& out : rig.run(2000)) {
    ASSERT_EQ(out.status.state, State::Stand);
    EXPECT_EQ(out.status.goal, Mode::Stand);
    EXPECT_EQ(out.status.cancelled_request_count, 1u);
    EXPECT_FALSE(out.policy_request.has_value());
  }
}

TEST(CoreStand, T03_StandRequestWithoutImuIsCancelled) {
  const std::vector<std::pair<std::string, Edit>> bad_imu = {
      {"IMU 1 s old", [](TickInput& in) { in.imu.age_s = 1.0; }},
      {"zero quaternion", [](TickInput& in) { in.imu.orientation = Eigen::Quaterniond(0, 0, 0, 0); }}};
  for (const auto& [name, edit] : bad_imu) {
    Rig rig;
    rig.run(5);
    rig.request(Mode::Stand);
    const TickOutput out = rig.step(edit);
    EXPECT_EQ(out.status.state, State::Passive) << name;
    EXPECT_EQ(out.status.goal, Mode::Passive) << name;
    EXPECT_EQ(out.status.cancelled_request_count, 1u) << name;
    expect_damping(out, rig.config, name);
    for (const auto& later : rig.run(1000)) {   // IMU가 돌아와도 일어나지 않는다
      ASSERT_EQ(later.status.state, State::Passive) << name;
      EXPECT_EQ(later.status.goal, Mode::Passive) << name;
      EXPECT_EQ(later.status.cancelled_request_count, 1u) << name;
    }
  }
}

// SAF-09: 피드백이 끊긴 틱부터 돌아와 1.0초가 지날 때까지 기립 요청을 취소한다. 저절로 일어서지 않고, 다시 요청하면 일어선다.
TEST(CoreStand, T03_StandRequestDuringFeedbackHoldIsCancelled) {
  for (const Mode goal : {Mode::Stand, Mode::Walk}) {
    Rig rig;
    const SafetyLimits& s = rig.config.safety;
    const size_t release = std::lround(s.feedback_hold_release_s / rig.config.dt);
    const Edit stale = [&](TickInput& in) { in.joints[9].age_ticks = s.feedback_hold_ticks + 1; };
    const auto expect_cancelled = [&](const TickOutput& out, uint32_t count) {
      EXPECT_EQ(out.status.state, State::Passive);
      EXPECT_EQ(out.status.fault, Fault::None);
      EXPECT_EQ(out.status.goal, Mode::Passive);
      EXPECT_EQ(out.status.cancelled_request_count, count);
      expect_damping(out, rig.config, "cancelled");
    };
    rig.run(5);
    rig.request(goal);
    expect_cancelled(rig.step(stale), 1);   // 끊긴 첫 틱
    rig.request(goal);
    expect_cancelled(rig.step(stale), 2);   // 끊긴 동안
    rig.run(release / 2);
    rig.request(goal);
    expect_cancelled(rig.step(), 3);   // 돌아왔지만 1.0초가 안 지났다
    for (const auto& later : rig.run(2 * release)) ASSERT_EQ(later.status.state, State::Passive);
    rig.request(goal);
    EXPECT_EQ(rig.step().status.state, State::StandUp);
  }
}

// T-03에는 목표 Stand나 Walk가 필요하다. Passive에서 Passive 요청은 아무것도 바꾸지 않고, 취소로 세지도 않는다.
TEST(CoreStand, T03_PassiveRequestInPassiveChangesNothing) {
  Rig rig;
  rig.run(5);
  rig.request(Mode::Passive);
  for (const auto& out : rig.run(1000)) {
    ASSERT_EQ(out.status.state, State::Passive);
    EXPECT_EQ(out.status.goal, Mode::Passive);
    EXPECT_EQ(out.status.cancelled_request_count, 0u);
    expect_damping(out, rig.config, "passive");
  }
}

// 관절 7(RL 힙 피치)과 1(FL 힙 피치)의 실측각을 목표에서 offset만큼 떨어뜨린 채로 기립한다.
std::vector<TickOutput> stand_up_with_offset(Rig& rig, double offset7, double offset1) {
  rig.request(Mode::Stand);
  std::vector<TickOutput> trace;
  do trace.push_back(rig.step([&](TickInput& in) { in.joints[7].q += offset7; in.joints[1].q += offset1; }));
  while (trace.back().status.state == State::StandUp && trace.size() < kMaxTicks);
  return trace;
}

TEST(CoreStand, T04_BlockedLegIsStandUpFailed) {
  Rig rig;
  // 둘 다 기준(0.198)을 넘는다. 가장 큰 차이(음의 방향으로 처진 관절 7)를 알린다
  const auto trace = stand_up_with_offset(rig, -0.30, 0.25);
  ASSERT_GE(trace.size(), 2u);
  const TickOutput& last_up = trace[trace.size() - 2];   // 기립의 마지막 틱까지 출력하고, 그다음 틱에 판정한다
  EXPECT_EQ(last_up.status.state, State::StandUp);
  EXPECT_DOUBLE_EQ(last_up.status.progress, 1.0);
  const TickOutput& out = trace.back();
  EXPECT_EQ(out.status.state, State::Error);
  EXPECT_EQ(out.status.fault, Fault::StandUpFailed);
  EXPECT_EQ(out.status.fault_joint, 7);
  EXPECT_EQ(out.status.goal, Mode::Passive);
  expect_damping(out, rig.config, "Error tick");
}

TEST(CoreStand, T04_DroopWithinLimitReachesStand) {
  Rig rig;
  const auto trace = stand_up_with_offset(rig, 0.15, -0.15);
  EXPECT_EQ(state_sequence(trace), (std::vector<State>{State::StandUp, State::Stand}));
  for (const auto& out : rig.run(500)) {
    ASSERT_EQ(out.status.state, State::Stand);
    ASSERT_EQ(out.status.fault, Fault::None);
  }
}

// 규칙 3·4: 착석 중에 지킨 Stand 요청은 Passive에 닿을 때 판정한다. IMU가 낡았으면 취소한다.
TEST(CoreStand, T03_StandRequestKeptThroughSitDownIsCancelled) {
  const Edit stale = [](TickInput& in) { in.imu.age_s = 1.0; };   // 착석 중에는 고장이 아니다(2.4절)
  Rig rig;
  rig.reach_stand();
  rig.request(Mode::Passive);
  ASSERT_EQ(rig.step().status.state, State::SitDown);
  rig.request(Mode::Stand);
  std::vector<TickOutput> trace;
  do trace.push_back(rig.step(stale));
  while (trace.back().status.state == State::SitDown && trace.size() < kMaxTicks);
  ASSERT_EQ(trace.back().status.state, State::Passive);
  EXPECT_EQ(trace.front().status.goal, Mode::Stand);   // 착석 중에는 목표만 바뀐다
  EXPECT_EQ(trace.back().status.cancelled_request_count, 0u);
  const TickOutput judged = rig.step(stale);   // Passive의 첫 판정 틱
  EXPECT_EQ(judged.status.state, State::Passive);
  EXPECT_EQ(judged.status.goal, Mode::Passive);
  EXPECT_EQ(judged.status.cancelled_request_count, 1u);
  for (const auto& later : rig.run(1000)) {   // IMU가 돌아와도 일어나지 않는다
    ASSERT_EQ(later.status.state, State::Passive);
    EXPECT_EQ(later.status.goal, Mode::Passive);
    EXPECT_EQ(later.status.cancelled_request_count, 1u);
  }
}

TEST(CoreStand, FaultInAnyStateGoesToErrorNextTick) {
  const Config c = default_config();
  const Scenario s = stand_and_sit();
  const auto [up_first, up_last] = span_of(s.trace, State::StandUp);
  const auto [stand_first, stand_last] = span_of(s.trace, State::Stand);
  const auto [sit_first, sit_last] = span_of(s.trace, State::SitDown);
  const size_t ramp = std::lround(c.gain_ramp_s / c.dt);
  const auto kp0 = [&](size_t k) { return s.trace[k].joints[0].kp; };
  const auto q0 = [&](size_t k) { return s.trace[k].joints[0].q; };   // FL 힙 롤
  const auto q1 = [&](size_t k) { return s.trace[k].joints[1].q; };   // FL 힙 피치

  struct Case { std::string name; size_t tick; bool in_phase; };
  const std::vector<Case> cases = {
      {"Passive", kStandAt - 5, s.trace[kStandAt - 5].status.state == State::Passive},
      {"StandUp gain ramp", up_first + 100, 0 < kp0(up_first + 100) && kp0(up_first + 100) < c.stand_kp[0]},
      {"StandUp to ready pose", up_first + ramp + 400,
       kp0(up_first + ramp + 400) == c.stand_kp[0] && 0 < std::abs(q0(up_first + ramp + 400)) &&
           std::abs(q0(up_first + ramp + 400)) < std::abs(c.ready_pose[0])},
      {"StandUp rise", up_last - 700,
       std::abs(q1(up_last - 700) - c.ready_pose[1]) > 1e-3 && std::abs(q1(up_last - 700) - s.trace[stand_first].joints[1].q) > 1e-3},
      {"Stand", stand_first + 10, stand_last > stand_first + 10},
      {"SitDown sit", sit_first + 700,
       kp0(sit_first + 700) == c.stand_kp[0] && std::abs(q1(sit_first + 700) - c.ready_pose[1]) > 1e-3},
      {"SitDown gain ramp", sit_last - 100, 0 < kp0(sit_last - 100) && kp0(sit_last - 100) < c.stand_kp[0]},
  };
  for (const Case& test : cases) {
    ASSERT_TRUE(test.in_phase) << test.name << ": tick " << test.tick << " is not in the phase";
    Rig rig;
    while (rig.tick < test.tick) scripted_step(rig, s.passive_at);
    const TickOutput out = scripted_step(rig, s.passive_at, kMotorFault);
    EXPECT_EQ(out.status.state, State::Error) << test.name;
    EXPECT_EQ(out.status.fault, Fault::MotorFault) << test.name;
    EXPECT_EQ(out.status.fault_joint, 4) << test.name;
    EXPECT_EQ(out.status.last_stop, Fault::MotorFault) << test.name;
    EXPECT_EQ(out.status.goal, Mode::Passive) << test.name;
    expect_damping(out, c, test.name);
    const TickOutput next = scripted_step(rig, s.passive_at);   // 고장이 사라져도 Error에 머문다
    EXPECT_EQ(next.status.state, State::Error) << test.name << ", next tick";
    EXPECT_EQ(next.status.fault, Fault::MotorFault) << test.name << ", next tick";
    expect_damping(next, c, test.name + ", next tick");
  }
}

TEST(CoreStand, OperatorStopSetsCode) {
  Rig rig;
  rig.reach_stand();
  const TickOutput out = rig.step(kDamping);
  EXPECT_EQ(out.status.state, State::Error);
  EXPECT_EQ(out.status.fault, Fault::OperatorStop);
  EXPECT_EQ(out.status.fault_joint, -1);
  EXPECT_EQ(out.status.last_stop, Fault::OperatorStop);
  expect_damping(out, rig.config, "operator stop");
  // Error 중의 다른 고장이나 소프트 정지는 처음 코드를 바꾸지 않는다.
  EXPECT_EQ(rig.step(kMotorFault).status.fault, Fault::OperatorStop);
  EXPECT_EQ(rig.step(kDamping).status.fault, Fault::OperatorStop);
  EXPECT_EQ(rig.step().status.state, State::Error);
}

TEST(CoreStand, ClearIgnoredWhileFaultPersists) {
  Rig rig;
  rig.reach_stand();
  rig.reach_error(Fault::MotorFault, kMotorFault);
  const Edit fault_and_clear = [](TickInput& in) { kMotorFault(in); kClear(in); };
  for (const auto& out : rig.run(500, fault_and_clear)) {
    ASSERT_EQ(out.status.state, State::Error);
    EXPECT_EQ(out.status.fault, Fault::MotorFault);
    expect_damping(out, rig.config, "persisting fault");
  }
  // 소프트 정지가 계속 눌려 있어도 해제하지 않는다.
  const Edit damping_and_clear = [](TickInput& in) { kDamping(in); kClear(in); };
  EXPECT_EQ(rig.step(damping_and_clear).status.state, State::Error);
}

TEST(CoreStand, ClearIgnoredWhileMoving) {
  Rig rig;
  rig.reach_stand();
  const Edit moving = [](TickInput& in) { kClear(in); in.joints[7].dq = 0.5; };
  rig.reach_error(Fault::MotorFault, [&](TickInput& in) { kMotorFault(in); moving(in); });   // Error에 드는 틱부터 움직인다
  for (const auto& out : rig.run(500, moving)) {
    ASSERT_EQ(out.status.state, State::Error);
    EXPECT_EQ(out.status.fault, Fault::MotorFault);
  }
  // 창 내내 한 관절만 음의 방향으로 움직여도 해제하지 않는다: 속도의 크기로 판정한다.
  const size_t window = rig.settle_ticks();
  const Edit moving_back = [](TickInput& in) { kClear(in); in.joints[2].dq = -0.5; };
  for (const auto& out : rig.run(window, moving_back)) ASSERT_EQ(out.status.state, State::Error);
  // 경계: 창의 평균 크기가 기준 바로 위면 해제하지 않고, 바로 아래면 해제한다.
  const double threshold = rig.config.safety.clear_velocity_threshold;
  const auto all_joints = [](double dq) {
    return [dq](TickInput& in) { for (auto& joint : in.joints) joint.dq = dq; };
  };
  const auto with_clear = [](const Edit& edit) { return [edit](TickInput& in) { edit(in); kClear(in); }; };
  for (const auto& out : rig.run(window, with_clear(all_joints(-1.01 * threshold))))
    ASSERT_EQ(out.status.state, State::Error);
  rig.run(window - 1, all_joints(-0.99 * threshold));
  EXPECT_EQ(rig.step(with_clear(all_joints(-0.99 * threshold))).status.state, State::Init);
}

TEST(CoreStand, ClearGoesToInitAndKeepsLastStop) {
  Rig rig;
  rig.reach_stand();
  rig.reach_error(Fault::MotorFault, kMotorFault);
  rig.run(rig.settle_ticks());
  const TickOutput cleared = rig.step(kClear);
  EXPECT_EQ(cleared.status.state, State::Init);
  EXPECT_EQ(cleared.status.fault, Fault::None);
  EXPECT_EQ(cleared.status.fault_joint, -1);
  EXPECT_EQ(cleared.status.last_stop, Fault::MotorFault);
  expect_damping(cleared, rig.config, "cleared");
  rig.reach_passive();
  for (const auto& out : rig.run(100, kClear)) {   // Error 밖의 해제 요청은 아무것도 하지 않는다
    EXPECT_EQ(out.status.state, State::Passive);
    EXPECT_EQ(out.status.last_stop, Fault::MotorFault);
  }
  rig.reach_stand();
  EXPECT_EQ(rig.step().status.last_stop, Fault::MotorFault);
}

TEST(CoreStand, ClearDoesNotResumeOldGoal) {
  Rig rig;
  rig.reach_stand();
  rig.reach_error(Fault::OperatorStop, kDamping);
  rig.run(rig.settle_ticks());
  ASSERT_EQ(rig.step(kClear).status.state, State::Init);
  rig.reach_passive();
  for (const auto& out : rig.run(1000)) {
    ASSERT_EQ(out.status.state, State::Passive);
    EXPECT_EQ(out.status.goal, Mode::Passive);
  }
  rig.request(Mode::Stand);
  const TickOutput out = rig.step();
  EXPECT_EQ(out.status.state, State::StandUp);
  EXPECT_EQ(out.status.goal, Mode::Stand);
}

TEST(CoreStand, GoalRequestDuringErrorIsIgnored) {
  Rig rig;
  rig.reach_stand();
  rig.reach_error(Fault::OperatorStop, kDamping);
  rig.request(Mode::Stand);   // Error 중의 요청
  for (const auto& out : rig.run(rig.settle_ticks())) {   // 해제할 수 있을 때까지
    EXPECT_EQ(out.status.state, State::Error);
    EXPECT_EQ(out.status.goal, Mode::Passive);
  }
  ASSERT_EQ(rig.step(kClear).status.state, State::Init);
  rig.reach_passive();
  for (const auto& out : rig.run(1000)) {
    ASSERT_EQ(out.status.state, State::Passive);
    EXPECT_EQ(out.status.goal, Mode::Passive);
  }

  rig.reach_error(Fault::OperatorStop, kDamping);
  rig.run(rig.settle_ticks());
  rig.request(Mode::Stand);   // 해제하는 틱의 요청
  ASSERT_EQ(rig.step(kClear).status.state, State::Init);
  rig.reach_passive();
  for (const auto& out : rig.run(100)) ASSERT_EQ(out.status.state, State::Passive);

  rig.request(Mode::Stand);   // Error에 들어가는 틱의 요청
  rig.reach_error(Fault::OperatorStop, kDamping);
  rig.run(rig.settle_ticks());
  ASSERT_EQ(rig.step(kClear).status.state, State::Init);
  rig.reach_passive();
  for (const auto& out : rig.run(100)) {
    ASSERT_EQ(out.status.state, State::Passive);
    EXPECT_EQ(out.status.goal, Mode::Passive);
  }

  rig.request(Mode::Stand);   // 새 요청은 받아들인다
  EXPECT_EQ(rig.step().status.state, State::StandUp);
}

TEST(CoreStand, OutputsNeverNonFinite) {
  std::vector<std::pair<std::string, TickOutput>> outs;
  const auto record = [&](const std::string& label, const std::vector<TickOutput>& trace) {
    for (const auto& out : trace) outs.emplace_back(label, out);
  };
  record("stand and sit", stand_and_sit().trace);

  const Edit nan_q = [](TickInput& in) { in.joints[2].q = kNaN; };
  const Edit inf_dq = [](TickInput& in) { in.joints[9].dq = std::numeric_limits<double>::infinity(); };
  {
    Rig rig;   // Passive의 첫 틱부터 비유한값
    const auto bad = rig.run(20, nan_q);
    for (const auto& out : bad) {
      EXPECT_EQ(out.status.state, State::Error);
      EXPECT_EQ(out.status.fault, Fault::InputInvalid);
    }
    record("NaN from the first tick", bad);
  }
  {
    Rig rig;
    rig.request(Mode::Stand);
    record("standing up", rig.run(600));
    const auto bad = rig.run(20, nan_q);   // 기립 도중 NaN
    EXPECT_EQ(bad.front().status.state, State::Error);
    EXPECT_EQ(bad.front().status.fault, Fault::InputInvalid);
    EXPECT_EQ(bad.front().status.fault_joint, 2);
    record("NaN during StandUp", bad);
    record("inf dq in Error", rig.run(20, inf_dq));
    record("clear", rig.clear());
    rig.reach_stand();
    record("stand", rig.run(20));
    record("NaN in Stand", rig.run(20, nan_q));
    record("Error", rig.run(20));
    record("damping in Error", rig.run(20, kDamping));
    record("clear again", rig.clear());
    EXPECT_EQ(outs.back().second.status.state, State::Passive);
  }
  for (const auto& [label, out] : outs) expect_valid_output(out, label);
}

// 생성자 규칙(감독 결정): validate 실패, 기립 자세 IK 실패, 기립 자세가 관절 한계 밖이면 던진다.
TEST(CoreStand, ConstructorRejectsBadConfig) {
  Config c = default_config();
  c.dt = 0;
  EXPECT_THROW(Core{c}, std::invalid_argument);
  c = default_config();
  c.stand_drop = 1.0;   // 다리가 닿지 않는다
  EXPECT_THROW(Core{c}, std::invalid_argument);
  c = default_config();
  c.joint_lower[2] = 1.6;   // 준비 자세의 FL 무릎(1.70)은 안, 기립 자세의 무릎은 밖
  EXPECT_THROW(Core{c}, std::invalid_argument);
  EXPECT_NO_THROW(Core{default_config()});
}

// 속도 제한기(control_toolbox::RateLimiter)도 잘못된 한계에 던지지만, 메시지는 Core의 것이어야 한다.
TEST(CoreStand, BadCommandLimitGivesCoreMessage) {
  for (const auto& [name, edit] : std::vector<std::pair<std::string, std::function<void(Config&)>>>{
           {"command.vx_max", [](Config& c) { c.command.vx_max = -0.4; }},
           {"command.wz_accel", [](Config& c) { c.command.wz_accel = -1.5; }},
           {"command.decel_ratio", [](Config& c) { c.command.decel_ratio = -2.0; }}}) {
    Config c = default_config();
    edit(c);
    try {
      Core core{c};
      ADD_FAILURE() << name << ": no throw";
    } catch (const std::invalid_argument& e) {
      EXPECT_EQ(std::string(e.what()), "quad_core config: " + name + " must be positive");
    }
  }
}

// 작업 10 검토 보강: 단계 시간은 한계에서 올림한 틱 수이고, 나누어떨어지는 시간은 정확하다.
TEST(CoreStand, ToReadyRespectsReadyMaxVelocity) {
  Rig rig;
  const Config& c = rig.config;
  // 힙 롤만 0.08002 rad 이동: 최소 시간 750.19틱. 반올림하면 750틱이라 최고 속도가 한계를 넘는다.
  constexpr double kDelta = 0.08002;
  for (int leg = 0; leg < kNumLegs; ++leg) {
    const int roll = leg * kJointsPerLeg;
    rig.plant.q[roll] = c.ready_pose[roll] - std::copysign(kDelta, c.ready_pose[roll]);
  }
  const size_t ramp = std::lround(c.gain_ramp_s / c.dt), rise = std::lround(c.rise_s / c.dt);
  const size_t to_ready = std::ceil(min_jerk_duration(kDelta, c.ready_max_velocity, c.ready_max_acceleration) / c.dt);
  ASSERT_EQ(to_ready, 751u);
  rig.request(Mode::Stand);
  const auto trace = rig.run_until(State::Stand);
  ASSERT_EQ(state_sequence(trace), (std::vector<State>{State::StandUp, State::Stand}));
  EXPECT_EQ(trace.size() - 1, ramp + to_ready + rise);
  double peak = 0;   // 준비 자세 이동 단계와 그 직전 틱(출발점)
  for (size_t k = ramp; k < ramp + to_ready; ++k)
    for (int i = 0; i < kNumJoints; ++i) peak = std::max(peak, std::abs(trace[k].joints[i].q - trace[k - 1].joints[i].q));
  EXPECT_LE(peak, c.ready_max_velocity * c.dt);
  EXPECT_GT(peak, 0.99 * c.ready_max_velocity * c.dt);   // 한계에 붙어 있다(더 느리지도 않다)
  for (int i = 0; i < kNumJoints; ++i) EXPECT_EQ(trace[ramp + to_ready - 1].joints[i].q, c.ready_pose[i]) << i;
}

TEST(CoreStand, GainRampLengthsAreExact) {
  Config noisy = default_config();
  noisy.dt = 0.01;
  noisy.gain_ramp_s = 0.07;   // 0.07 / 0.01 = 7.000000000000001: 나눗셈 오차로 틱을 더하면 안 된다
  for (const auto& [c, ramp] : {std::pair{default_config(), size_t(250)}, std::pair{noisy, size_t(7)}}) {
    Rig rig(c);
    rig.request(Mode::Stand);
    const auto up = rig.run_until(State::Stand);
    ASSERT_EQ(up.back().status.state, State::Stand);
    rig.request(Mode::Passive);
    const auto down = rig.run_until(State::Passive);
    ASSERT_EQ(down.back().status.state, State::Passive);
    // 기립: kp가 처음 기립 게인에 닿는 틱이 게인 올리기의 마지막 틱이다.
    size_t up_ramp = 0;
    while (up_ramp < up.size() && up[up_ramp].joints[0].kp != c.stand_kp[0]) ++up_ramp;
    EXPECT_EQ(up_ramp + 1, ramp) << "dt " << c.dt;
    size_t down_ramp = 0;   // 착석: 게인 내리기의 모든 틱은 kp < 기립 게인
    for (const auto& out : down)
      if (out.status.state == State::SitDown && out.joints[0].kp < c.stand_kp[0]) ++down_ramp;
    EXPECT_EQ(down_ramp, ramp) << "dt " << c.dt;
  }
}

TEST(CoreStand, SecondStandUpSkipsZeroTimePhase) {
  Rig rig;
  const Config& c = rig.config;
  const size_t ramp = std::lround(c.gain_ramp_s / c.dt), rise = std::lround(c.rise_s / c.dt);
  rig.request(Mode::Stand);
  const size_t first = rig.run_until(State::Stand).size() - 1;
  EXPECT_GT(first, ramp + rise);   // 엎드림에서는 준비 자세 이동이 있다
  rig.request(Mode::Passive);
  ASSERT_EQ(rig.run_until(State::Passive).back().status.state, State::Passive);
  for (int i = 0; i < kNumJoints; ++i) ASSERT_EQ(rig.plant.q[i], c.ready_pose[i]) << i;   // 착석 끝 = 준비 자세
  rig.request(Mode::Stand);
  const auto second = rig.run_until(State::Stand);
  EXPECT_EQ(second.size() - 1, ramp + rise);   // 준비 자세 이동 0틱은 건너뛴다
  // 게인 올리기 바로 다음 틱이 기립 단계의 첫 틱이다: 발이 내려가기 시작한다.
  EXPECT_NE(second[ramp].joints[1].q, c.ready_pose[1]);
  EXPECT_NEAR(second[ramp].joints[1].q, c.ready_pose[1], 1e-4);
}

// 준비 자세를 IK가 그대로 돌려주지 않으면 기립 첫 틱이 튄다.
TEST(CoreStand, ConstructorRejectsReadyPoseIkCannotReproduce) {
  Config c = default_config();
  c.legs[0].knee_sign = -1;   // FL 무릎의 다른 해: 준비 자세의 무릎 1.70 대신 다른 각을 낸다
  c.joint_lower[2] = c.machine_lower[2] = -3.5;
  c.joint_upper[2] = c.machine_upper[2] = 3.5;
  ASSERT_EQ(validate(c), std::nullopt);   // validate가 아니라 IK 검사가 던진다
  EXPECT_THROW(Core{c}, std::invalid_argument);
}
