#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "quad_core/core.hpp"
#include "quad_core/kinematics.hpp"
#include "quad_core/trajectory.hpp"
#include "support.hpp"

using namespace quad_core;

namespace {
constexpr size_t kMaxTicks = 20000;
constexpr uint64_t kNever = std::numeric_limits<uint64_t>::max();
constexpr std::array<double, 3> kZero{};
using Edit = std::function<void(TickInput&)>;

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
// 관절마다 부호를 바꿔 d만큼 옮긴 자세(기준 자세 근처에서 관절 한계 안)
JointArray offset(const JointArray& q, double d) {
  JointArray out = q;
  for (int i = 0; i < kNumJoints; ++i) out[i] += i % 2 ? d : -d;
  return out;
}
// 관절 공간 min_jerk 이동의 틱 수: 가장 느린 관절의 최소 시간을 틱으로 올림
size_t move_ticks(const JointArray& from, const JointArray& to, const Config& c) {
  double t = 0;
  for (int i = 0; i < kNumJoints; ++i)
    t = std::max(t, min_jerk_duration(to[i] - from[i], c.align_max_velocity, c.align_max_acceleration));
  return std::ceil(t / c.dt);
}
std::vector<State> state_sequence(const std::vector<TickOutput>& trace, size_t from = 0) {
  std::vector<State> states;
  for (size_t k = from; k < trace.size(); ++k)
    if (states.empty() || states.back() != trace[k].status.state) states.push_back(trace[k].status.state);
  return states;
}
size_t first_of(const std::vector<TickOutput>& trace, State state, size_t from = 0) {
  size_t k = from;
  while (k < trace.size() && trace[k].status.state != state) ++k;
  return k;
}

void expect_gains(const TickOutput& out, const JointArray& kp, const JointArray& kd, const std::string& where) {
  for (int i = 0; i < kNumJoints; ++i) {
    EXPECT_EQ(out.joints[i].kp, kp[i]) << where << ", joint " << i;
    EXPECT_EQ(out.joints[i].kd, kd[i]) << where << ", joint " << i;
  }
}
void expect_damping(const TickOutput& out, const Config& c, const std::string& where) {
  JointArray zero{};
  expect_gains(out, zero, c.damping_kd, where);
  for (const JointCommand& j : out.joints) EXPECT_TRUE(std::isfinite(j.q)) << where;
}
void expect_policy_gains(const TickOutput& out, const Config& c, const std::string& where) {
  expect_gains(out, c.policy.kp, c.policy.kd, where);
}
void expect_stand_gains(const TickOutput& out, const Config& c, const std::string& where) {
  expect_gains(out, c.stand_kp, c.stand_kd, where);
}

// 설정과 다른 게인을 내는 정책: Core가 결과의 게인을 쓰는지 본다.
void use_result_gains(FakePolicy& policy) {
  for (int i = 0; i < kNumJoints; ++i) {
    policy.kp[i] *= 1.2;
    policy.kd[i] *= 0.8;
  }
}

const Edit kMotorFault = [](TickInput& in) { in.joints[4].fault = 1; };

// FakePolicy가 답하고, 결과를 요청 틱 + delay_ticks의 입력에 실어 준다. history.at(k), inputs.at(k)는 틱 k다.
// 만들 때 Init을 지나 Passive에 닿는다. 그 틱들도 history에 남는다.
struct Rig {
  explicit Rig(const Config& c = policy_config()) : config(c), core(c), plant(c, lying_pose(c)), policy(c) {
    reach_passive();
    passive_tick = tick;
  }
  void request(Mode goal) { command.goal = goal; ++command.goal_sequence; }
  TickOutput step(const Edit& edit = nullptr) {
    TickInput input = plant.next_input(tick);
    input.command = command;
    for (auto it = mail.begin(); it != mail.end(); ++it)
      if (it->first == tick) {
        input.policy = it->second;
        mail.erase(it);
        break;
      }
    if (edit) edit(input);
    const TickOutput out = core.tick(input);
    plant.apply(out);
    if (out.policy_request)
      if (const auto answer = policy.answer(*out.policy_request)) mail.emplace_back(tick + policy.delay_ticks, *answer);
    inputs.push_back(input);
    history.push_back(out);
    ++tick;
    return out;
  }
  void run(size_t ticks, const Edit& edit = nullptr) {
    for (size_t i = 0; i < ticks; ++i) step(edit);
  }
  // state가 나오는 틱까지(포함) 돌린다. kMaxTicks 안에 나오지 않으면 시험 실패.
  TickOutput run_until(State state, const Edit& edit = nullptr) {
    for (size_t n = 0; n < kMaxTicks; ++n)
      if (step(edit).status.state == state) return history.back();
    ADD_FAILURE() << "state " << int(state) << " not reached in " << kMaxTicks << " ticks";
    return history.back();
  }
  // 요청이 나오는 틱까지(포함) 돌린다. kMaxTicks 안에 나오지 않으면 시험 실패.
  void run_until_request() {
    for (size_t n = 0; n < kMaxTicks; ++n)
      if (step().policy_request) return;
    ADD_FAILURE() << "no policy request in " << kMaxTicks << " ticks";
  }
  // 다음 step()이 요청 틱(tick % period == 0)이 되게 한다.
  void run_to_request_tick() {
    while (tick % config.policy.period_ticks != 0) step();
  }
  // Init에서 Passive까지. Init 시간 초과 전에 닿아야 한다.
  void reach_passive() {
    const size_t from = history.size();
    ASSERT_EQ(run_until(State::Passive).status.state, State::Passive);
    ASSERT_LE(history.size() - from, size_t(std::lround(config.init_hold_s / config.dt)));
  }
  void reach_walk() {
    request(Mode::Walk);
    ASSERT_EQ(run_until(State::Walk).status.state, State::Walk);
  }

  Config config;
  Core core;
  FakePlant plant;
  FakePolicy policy;
  uint64_t passive_tick{};   // the first tick after the constructor reached Passive
  uint64_t tick{};
  UserCommand command{};
  std::vector<std::pair<uint64_t, PolicyOutput>> mail;
  std::vector<TickInput> inputs;
  std::vector<TickOutput> history;
};

// 첫 AlignJoin의 단계 경계(틱 번호). 결과가 제때 온다고 가정한다.
struct Phases { size_t align_first{}, align_last{}, first_request{}, first_apply{}, join_last{}, walk_first{}; };
Phases phases_of(const Rig& rig, size_t from = 0) {
  const auto& h = rig.history;
  const Config& c = rig.config;
  Phases p;
  p.align_first = first_of(h, State::AlignJoin, from);
  p.align_last = p.align_first + move_ticks(rig.core.stand_pose(), c.policy.default_pose, c) - 1;
  p.first_request = p.align_first;
  while (p.first_request < h.size() && !h.at(p.first_request).policy_request) ++p.first_request;
  p.first_apply = p.first_request + c.policy.apply_delay_ticks;
  p.join_last = p.first_apply + std::lround(c.join_s / c.dt);
  p.walk_first = first_of(h, State::Walk, from);
  // ① 단계의 마지막 틱에 처음으로 기준 자세에 닿고, 첫 요청은 그 뒤 첫 10의 배수 틱이다.
  EXPECT_EQ(targets(h.at(p.align_last)), c.policy.default_pose);
  EXPECT_NE(targets(h.at(p.align_last - 1)), c.policy.default_pose);
  EXPECT_GT(p.first_request, p.align_last);
  EXPECT_LE(p.first_request, p.align_last + c.policy.period_ticks);
  return p;
}
}  // namespace

TEST(CorePolicy, PassiveToWalkVisitsAllStatesInOrder) {
  Rig rig;
  rig.run(20);
  rig.request(Mode::Walk);
  rig.run_until(State::Walk);
  rig.run(300);
  const auto& h = rig.history;
  EXPECT_EQ(state_sequence(h), (std::vector<State>{State::Init, State::Passive, State::StandUp, State::Stand,
                                                    State::AlignJoin, State::Walk}));
  // 목표가 Walk이고 정책이 켜져 있고 IMU가 신선하면 Stand는 한 틱이다.
  const size_t stand = first_of(h, State::Stand);
  EXPECT_EQ(h.at(stand + 1).status.state, State::AlignJoin);

  double progress = 0;   // 대기를 포함한 AlignJoin 전체에서 0 → 1로 단조
  for (const auto& out : h) {
    if (out.status.state != State::AlignJoin) continue;
    EXPECT_GE(out.status.progress, progress);
    EXPECT_GT(out.status.progress, 0.0);
    progress = out.status.progress;
  }
  EXPECT_DOUBLE_EQ(progress, 1.0);

  for (size_t k = first_of(h, State::Walk); k < h.size(); ++k) {
    const std::string where = "walk tick " + std::to_string(k);
    EXPECT_EQ(h.at(k).status.state, State::Walk) << where;
    EXPECT_EQ(h.at(k).status.goal, Mode::Walk) << where;
    EXPECT_EQ(h.at(k).status.fault, Fault::None) << where;
    EXPECT_EQ(h.at(k).status.progress, 0.0) << where;
    EXPECT_EQ(targets(h.at(k)), rig.config.policy.default_pose) << where;   // FakePolicy의 기본 목표
    expect_policy_gains(h.at(k), rig.config, where);
  }
  EXPECT_EQ(rig.plant.q, rig.config.policy.default_pose);
}

TEST(CorePolicy, RequestsEveryTenTicksOnlyWhenNeeded) {
  Rig rig;
  rig.reach_walk();
  rig.run(500);
  rig.request(Mode::Stand);
  rig.run_until(State::Stand);
  rig.run(200);
  const auto& h = rig.history;
  EXPECT_EQ(state_sequence(h), (std::vector<State>{State::Init, State::Passive, State::StandUp, State::Stand,
                                                    State::AlignJoin, State::Walk, State::Return, State::Stand}));
  const Phases p = phases_of(rig);
  EXPECT_EQ(p.align_last - p.align_first + 1, 926u);    // go2 기립 자세에서 무릎 0.494 rad, 속도 한계 0.5 → 1.875·0.494/0.5 = 1.852 s
  size_t walk_requests = 0, return_ticks = 0;
  for (size_t k = 0; k < h.size(); ++k) {
    const State state = h.at(k).status.state;
    const bool joining = state == State::AlignJoin && k > p.align_last;
    const bool expected = (state == State::Walk || joining) && k % 10 == 0;
    ASSERT_EQ(h.at(k).policy_request.has_value(), expected) << "tick " << k;
    if (expected) { EXPECT_EQ(h.at(k).policy_request->tick, k); }
    walk_requests += state == State::Walk && expected;
    return_ticks += state == State::Return;
  }
  EXPECT_GE(walk_requests, 50u);
  EXPECT_EQ(return_ticks, 750u);   // return_s 1.5 s
}

TEST(CorePolicy, FirstJoinRequestHasResetFlag) {
  Rig rig;
  rig.reach_walk();
  rig.run(100);
  rig.request(Mode::Stand);
  rig.run_until(State::Stand);
  rig.request(Mode::Walk);   // 두 번째 보행
  rig.run_until(State::Walk);
  rig.run(100);
  const auto& h = rig.history;
  bool expect_reset = false;
  size_t resets = 0, requests = 0;
  for (size_t k = 1; k < h.size(); ++k) {
    if (h.at(k).status.state == State::AlignJoin && h.at(k - 1).status.state != State::AlignJoin) expect_reset = true;
    if (!h.at(k).policy_request) continue;
    EXPECT_EQ(h.at(k).policy_request->reset, expect_reset) << "tick " << k;
    resets += h.at(k).policy_request->reset;
    ++requests;
    expect_reset = false;
  }
  EXPECT_EQ(resets, 2u);
  EXPECT_GT(requests, 40u);
}

TEST(CorePolicy, RequestCarriesThisTickObservation) {
  Rig rig;
  rig.command.vx = 0.3;
  rig.command.velocity_age_s = 0;
  rig.reach_walk();
  const Eigen::Quaterniond tilted(Eigen::AngleAxisd(0.1, Vec3::UnitX()) * Eigen::AngleAxisd(-0.05, Vec3::UnitY()));
  const Edit observe = [&](TickInput& in) {
    in.imu.angular_velocity = Vec3(0.1, -0.2, 0.3) * double(1 + in.tick % 7);
    in.imu.orientation.coeffs() = tilted.coeffs() * 1.05;   // 정규화되지 않은 사원수(허용 범위 안)
    for (int i = 0; i < kNumJoints; ++i) {
      in.joints[i].q += 0.001 * (i + 1);
      in.joints[i].dq = 0.05 * (i - 6) + 0.001 * double(in.tick % 5);
    }
  };
  size_t checked = 0;
  for (int n = 0; n < 100; ++n) {
    const TickOutput out = rig.step(observe);
    ASSERT_EQ(out.status.state, State::Walk);
    if (!out.policy_request) continue;
    const TickInput& in = rig.inputs.back();
    const PolicyRequest& r = *out.policy_request;
    EXPECT_EQ(r.tick, in.tick);
    EXPECT_FALSE(r.reset);
    EXPECT_EQ(r.angular_velocity, in.imu.angular_velocity);
    const Vec3 gravity = projected_gravity(in.imu.orientation.normalized());
    EXPECT_EQ(r.projected_gravity, gravity);   // 정규화한 사원수로 만든다
    EXPECT_GT((projected_gravity(in.imu.orientation) - gravity).norm(), 1e-3);
    EXPECT_EQ(r.velocity_command, out.status.velocity_command);
    EXPECT_GT(r.velocity_command[0], 0.0);
    for (int i = 0; i < kNumJoints; ++i) {
      EXPECT_EQ(r.q[i], in.joints[i].q) << "joint " << i;
      EXPECT_EQ(r.dq[i], in.joints[i].dq) << "joint " << i;
    }
    ++checked;
  }
  EXPECT_EQ(checked, 10u);
}

TEST(CorePolicy, ResultAppliedExactlyAtDelayTick) {
  for (const int d : {1, 3, 9}) {
    Rig rig(policy_config(d));
    rig.policy.delay_ticks = d;
    rig.reach_walk();
    rig.run(50);
    for (int delivery = 1; delivery <= d; ++delivery) {   // 적용 틱보다 먼저 오거나 적용 틱에 바로 온다
      const std::string where = "D " + std::to_string(d) + ", delivery " + std::to_string(delivery);
      rig.run_to_request_tick();
      const uint64_t k = rig.tick;
      const JointArray before = targets(rig.history.back());
      ASSERT_EQ(rig.history.back().status.applied_policy_tick, k - 10) << where;
      rig.policy.delay_ticks = delivery;
      rig.policy.q_target = offset(rig.config.policy.default_pose, 0.002 * delivery);
      rig.run(d + 1);
      const auto& h = rig.history;
      ASSERT_TRUE(rig.inputs.at(k + delivery).policy.has_value()) << where;
      ASSERT_EQ(rig.inputs.at(k + delivery).policy->request_tick, k) << where;
      for (uint64_t t = k; t < k + d; ++t) {
        EXPECT_EQ(targets(h.at(t)), before) << where << ", tick k+" << t - k;
        EXPECT_EQ(h.at(t).status.applied_policy_tick, k - 10) << where << ", tick k+" << t - k;
      }
      EXPECT_EQ(targets(h.at(k + d)), rig.policy.q_target) << where;
      EXPECT_EQ(h.at(k + d).status.applied_policy_tick, k) << where;
      expect_policy_gains(h.at(k + d), rig.config, where);
      EXPECT_EQ(h.at(k + d).status.policy_deadline_miss_count, 0u) << where;
    }
  }
}

TEST(CorePolicy, WalkHoldsTargetBetweenUpdates) {
  Rig rig;
  rig.reach_walk();
  rig.run_to_request_tick();
  const uint64_t first = rig.tick;
  const auto wiggle = [&](uint64_t k) { return offset(rig.config.policy.default_pose, 0.002 * double((k / 10) % 5 + 1)); };
  for (int n = 0; n < 200; ++n) {
    rig.policy.q_target = wiggle(rig.tick);
    rig.step();
  }
  const auto& h = rig.history;
  size_t updates = 0;
  for (uint64_t k = first + 2; k < h.size(); ++k) {
    ASSERT_EQ(h.at(k).status.state, State::Walk);
    if (k % 10 == 1) {   // 적용 틱(apply_delay_ticks = 1)
      EXPECT_EQ(targets(h.at(k)), wiggle(k - 1)) << "tick " << k;
      EXPECT_NE(targets(h.at(k)), targets(h.at(k - 1))) << "tick " << k;
      ++updates;
    } else {
      EXPECT_EQ(targets(h.at(k)), targets(h.at(k - 1))) << "tick " << k;   // 비트 단위로 같다
    }
    expect_policy_gains(h.at(k), rig.config, "tick " + std::to_string(k));
  }
  EXPECT_EQ(updates, 19u);
}

TEST(CorePolicy, JoinBlendsTargetsAndGains) {
  Rig rig;
  rig.policy.q_target = offset(rig.config.policy.default_pose, 0.05);
  use_result_gains(rig.policy);
  rig.reach_walk();
  rig.run(10);
  const auto& h = rig.history;
  const Config& c = rig.config;
  const Phases p = phases_of(rig);
  const size_t join = std::lround(c.join_s / c.dt);
  EXPECT_EQ(p.walk_first, p.join_last + 1);

  for (size_t k = p.align_last + 1; k < p.first_apply; ++k) {   // 첫 결과 전: 기준 자세, 기립 게인
    EXPECT_EQ(h.at(k).status.state, State::AlignJoin);
    EXPECT_EQ(targets(h.at(k)), c.policy.default_pose) << "wait tick " << k;
    expect_stand_gains(h.at(k), c, "wait tick " + std::to_string(k));
  }
  EXPECT_EQ(h.at(p.first_apply).status.applied_policy_tick, p.first_request);
  EXPECT_EQ(targets(h.at(p.first_apply)), c.policy.default_pose);   // 합류 시작 틱: s = 0
  expect_stand_gains(h.at(p.first_apply), c, "join start");
  EXPECT_EQ(targets(h.at(p.join_last)), rig.policy.q_target);       // 합류 끝 틱: s = 1
  expect_gains(h.at(p.join_last), rig.policy.kp, rig.policy.kd, "join end");

  for (size_t j = 0; j <= join; ++j) {
    const TickOutput& out = h.at(p.first_apply + j);
    ASSERT_EQ(out.status.state, State::AlignJoin) << "join tick " << j;
    const double s = min_jerk(double(j) / join);
    for (int i = 0; i < kNumJoints; ++i) {
      EXPECT_NEAR(out.joints[i].q, (1 - s) * c.policy.default_pose[i] + s * rig.policy.q_target[i], 1e-12)
          << "join tick " << j << ", joint " << i;
      EXPECT_NEAR(out.joints[i].kp, blend_kp(c.stand_kp[i], rig.policy.kp[i], s), 1e-9) << "join tick " << j;
      EXPECT_NEAR(out.joints[i].kd, lerp(c.stand_kd[i], rig.policy.kd[i], s), 1e-12) << "join tick " << j;
      if (j == 0) continue;
      const TickOutput& prev = h.at(p.first_apply + j - 1);   // 기립 게인 > 정책 게인: 단조 감소
      EXPECT_LE(out.joints[i].kp, prev.joints[i].kp) << "join tick " << j << ", joint " << i;
      EXPECT_LE(out.joints[i].kd, prev.joints[i].kd) << "join tick " << j << ", joint " << i;
    }
  }
}

TEST(CorePolicy, LateResultIsDiscardedAndCounted) {
  Rig rig(policy_config(3));
  rig.policy.delay_ticks = 3;
  rig.reach_walk();
  rig.run(30);
  rig.run_to_request_tick();
  const uint64_t k = rig.tick;
  const JointArray held = targets(rig.history.back());
  ASSERT_EQ(rig.history.back().status.applied_policy_tick, k - 10);
  ASSERT_EQ(rig.history.back().status.policy_deadline_miss_count, 0u);
  const JointArray late = offset(rig.config.policy.default_pose, 0.03);
  const JointArray next = offset(rig.config.policy.default_pose, -0.02);
  rig.policy.delay_ticks = 5;   // 요청 k의 결과는 k + 5에 온다(적용 틱 k + 3보다 늦다)
  rig.policy.q_target = late;
  rig.step();
  rig.policy.delay_ticks = 3;
  rig.policy.q_target = next;
  rig.run(19);
  const auto& h = rig.history;
  ASSERT_TRUE(rig.inputs.at(k + 5).policy.has_value());   // 늦은 결과는 실제로 도착했다
  ASSERT_EQ(rig.inputs.at(k + 5).policy->request_tick, k);
  for (uint64_t t = k; t < k + 13; ++t) {
    const std::string where = "tick k+" + std::to_string(t - k);
    EXPECT_EQ(h.at(t).status.state, State::Walk) << where;
    EXPECT_EQ(targets(h.at(t)), held) << where;
    EXPECT_EQ(h.at(t).status.applied_policy_tick, k - 10) << where;
    EXPECT_EQ(h.at(t).status.policy_deadline_miss_count, t < k + 3 ? 0u : 1u) << where;
  }
  EXPECT_EQ(targets(h.at(k + 13)), next);
  EXPECT_EQ(h.at(k + 13).status.applied_policy_tick, k + 10);
  EXPECT_EQ(h.at(k + 19).status.policy_deadline_miss_count, 1u);
  EXPECT_EQ(h.at(k + 19).status.state, State::Walk);
}

TEST(CorePolicy, ThreeConsecutiveMissesIsPolicyLate) {
  Rig rig;
  rig.reach_walk();
  rig.run(30);
  // 두 번 놓친 뒤 한 번 받으면 연속 횟수는 0부터 다시 센다.
  for (bool silent : {true, true, false, true, true, false}) {
    rig.run_to_request_tick();
    rig.policy.silent = silent;
    rig.step();
  }
  rig.run(5);
  ASSERT_EQ(rig.history.back().status.state, State::Walk);
  ASSERT_EQ(rig.history.back().status.policy_deadline_miss_count, 4u);

  rig.run_to_request_tick();
  const uint64_t k = rig.tick;
  const JointArray held = targets(rig.history.back());
  rig.policy.silent = true;
  rig.run(22);
  const auto& h = rig.history;
  for (uint64_t t = k; t <= k + 20; ++t) {
    const std::string where = "tick k+" + std::to_string(t - k);
    ASSERT_EQ(h.at(t).status.state, State::Walk) << where;
    EXPECT_EQ(targets(h.at(t)), held) << where;   // 직전 목표 유지
    expect_policy_gains(h.at(t), rig.config, where);
  }
  EXPECT_EQ(h.at(k).status.policy_deadline_miss_count, 4u);
  EXPECT_EQ(h.at(k + 1).status.policy_deadline_miss_count, 5u);
  EXPECT_EQ(h.at(k + 11).status.policy_deadline_miss_count, 6u);
  EXPECT_TRUE(h.at(k + 20).policy_request.has_value());
  const TickOutput& late = h.at(k + 21);   // 세 번째 적용 틱
  EXPECT_EQ(late.status.state, State::Error);
  EXPECT_EQ(late.status.fault, Fault::PolicyLate);
  EXPECT_EQ(late.status.last_stop, Fault::PolicyLate);
  EXPECT_EQ(late.status.fault_joint, -1);
  EXPECT_EQ(late.status.goal, Mode::Passive);
  EXPECT_EQ(late.status.policy_deadline_miss_count, 7u);
  EXPECT_FALSE(late.policy_request.has_value());
  expect_damping(late, rig.config, "PolicyLate");
  rig.policy.silent = false;
  for (int n = 0; n < 30; ++n) {
    const TickOutput out = rig.step();
    EXPECT_EQ(out.status.state, State::Error);
    EXPECT_FALSE(out.policy_request.has_value());
  }
}

TEST(CorePolicy, NanResultIsPolicyInvalid) {
  {
    Rig rig;
    rig.reach_walk();
    rig.run(30);
    rig.run_to_request_tick();
    const uint64_t k = rig.tick;
    rig.policy.produce_nan = true;
    rig.run(2);
    EXPECT_EQ(rig.history.at(k).status.state, State::Walk);
    const TickOutput& bad = rig.history.at(k + 1);
    EXPECT_EQ(bad.status.state, State::Error);
    EXPECT_EQ(bad.status.fault, Fault::PolicyInvalid);
    EXPECT_EQ(bad.status.goal, Mode::Passive);
    EXPECT_FALSE(bad.policy_request.has_value());
    expect_damping(bad, rig.config, "NaN in Walk");
    for (int n = 0; n < 20; ++n) expect_damping(rig.step(), rig.config, "Error");
  }
  {
    Rig rig;   // 합류 단계의 첫 결과
    rig.policy.produce_nan = true;
    rig.request(Mode::Walk);
    const TickOutput bad = rig.run_until(State::Error);
    const Phases p = phases_of(rig);
    EXPECT_EQ(rig.history.size() - 1, p.first_apply);
    EXPECT_EQ(bad.status.fault, Fault::PolicyInvalid);
    expect_damping(bad, rig.config, "NaN in AlignJoin");
  }
}

TEST(CorePolicy, VelocityCommandOnlyInWalk) {
  Rig rig;
  rig.command.vx = 0.4;
  rig.command.velocity_age_s = 0;
  rig.request(Mode::Stand);
  rig.run_until(State::Stand);
  rig.run(300);
  rig.request(Mode::Walk);
  rig.run_until(State::Walk);
  rig.run(400);
  const auto& h = rig.history;
  const Config& c = rig.config;
  const size_t walk = first_of(h, State::Walk);
  size_t stand_ticks = 0;
  for (size_t k = 0; k < walk; ++k) {
    EXPECT_EQ(h.at(k).status.velocity_command, kZero) << "tick " << k;
    if (h.at(k).policy_request) { EXPECT_EQ(h.at(k).policy_request->velocity_command, kZero) << "tick " << k; }
    if (h.at(k).status.state == State::Stand) {
      EXPECT_FALSE(h.at(k).policy_request.has_value());
      ++stand_ticks;
    }
  }
  EXPECT_GT(stand_ticks, 300u);
  for (size_t k = walk; k < h.size(); ++k) {
    const double vx = h.at(k).status.velocity_command[0];
    EXPECT_NEAR(vx, std::min(0.4, double(k - walk + 1) * c.command.vx_accel * c.dt), 1e-12) << "tick " << k;
    if (k > walk && vx < 0.4) { EXPECT_GT(vx, h.at(k - 1).status.velocity_command[0]) << "tick " << k; }
    if (h.at(k).policy_request) { EXPECT_EQ(h.at(k).policy_request->velocity_command, h.at(k).status.velocity_command); }
  }
  EXPECT_EQ(h.back().status.velocity_command, (std::array<double, 3>{0.4, 0, 0}));
}

// Review Focus 5: a command sent since Passive does not make Walk start with a jump.
TEST(CorePolicy, CommandSentBeforeWalkRampsFromZero) {
  Rig rig;
  rig.command.vx = 0.4;
  rig.command.velocity_age_s = 0;
  rig.run(100);   // in Passive
  rig.reach_walk();
  const auto& h = rig.history;
  ASSERT_EQ(h.at(rig.passive_tick).status.state, State::Passive);
  const double first = h.back().status.velocity_command[0];
  EXPECT_GT(first, 0.0);
  EXPECT_LE(first, 0.66 * 0.002);
}

TEST(CorePolicy, StaleVelocityCommandBecomesZero) {
  Rig rig;
  rig.command.vx = 0.4;
  rig.command.vy = -0.2;
  rig.command.wz = 0.3;
  rig.command.velocity_age_s = 0;
  rig.reach_walk();
  rig.run(400);
  ASSERT_EQ(rig.history.back().status.velocity_command, (std::array<double, 3>{0.4, -0.2, 0.3}));
  const size_t start = rig.history.size();
  rig.command.velocity_age_s = 0.6;   // timeout_s = 0.5
  rig.run(300);
  const auto& h = rig.history;
  const Config& c = rig.config;
  EXPECT_NEAR(h.at(start).status.velocity_command[0], 0.4 - c.command.vx_accel * c.command.decel_ratio * c.dt, 1e-12);
  std::array<double, 3> previous{0.4, -0.2, 0.3};
  size_t requests = 0;
  for (size_t k = start; k < h.size(); ++k) {
    ASSERT_EQ(h.at(k).status.state, State::Walk);
    if (!h.at(k).policy_request) continue;
    const auto& v = h.at(k).policy_request->velocity_command;
    for (int i = 0; i < 3; ++i) EXPECT_LE(std::abs(v[i]), std::abs(previous[i])) << "tick " << k << ", axis " << i;
    previous = v;
    ++requests;
  }
  EXPECT_EQ(requests, 30u);
  EXPECT_EQ(h.at(start + 160).status.velocity_command, kZero);   // 0.4 / (0.66 · 2) = 0.303 s
  EXPECT_EQ(previous, kZero);
}

// SAF-09: feedback older than the hold limit takes the velocity command to zero and nothing else; older than the fault
// limit it is JointFeedbackLost.
TEST(CorePolicy, FeedbackLossHoldsTheCommandThenFaults) {
  Rig rig;
  const Config& c = rig.config;
  const uint32_t hold = c.safety.feedback_hold_ticks, limit = c.safety.feedback_age_limit_ticks;
  const uint32_t release = std::lround(c.safety.feedback_hold_release_s / c.dt);
  const double up = c.command.vx_accel * c.dt, down = up * c.command.decel_ratio;
  const auto aged = [&rig](uint32_t age) { return rig.step([age](TickInput& in) { in.joints[9].age_ticks = age; }); };
  rig.command.vx = 0.3;
  rig.command.velocity_age_s = 0;
  rig.reach_walk();
  rig.run(400);
  for (uint32_t age = 1; age <= hold; ++age) {
    const Status st = aged(age).status;
    EXPECT_NEAR(st.velocity_command[0], 0.3, 1e-9) << "age " << age;
    EXPECT_EQ(st.last_stop, Fault::None) << "age " << age;
  }
  for (uint32_t age = hold + 1; age <= limit; ++age) {
    const Status st = aged(age).status;
    ASSERT_EQ(st.state, State::Walk) << "age " << age;
    EXPECT_EQ(st.fault, Fault::None) << "age " << age;
    EXPECT_EQ(st.last_stop, Fault::JointFeedbackLost) << "age " << age;
    EXPECT_EQ(st.last_stop_joint, 9) << "age " << age;
    EXPECT_NEAR(st.velocity_command[0], std::max(0.0, 0.3 - down * (age - hold)), 1e-9) << "age " << age;
  }
  EXPECT_NEAR(rig.history.back().status.velocity_command[0], 0, 1e-9);

  for (uint32_t k = 0; k < release / 2; ++k) EXPECT_NEAR(rig.step().status.velocity_command[0], 0, 1e-9);
  aged(hold + 1);   // the wait starts over, in the same hold
  for (uint32_t k = 0; k < release; ++k) EXPECT_NEAR(rig.step().status.velocity_command[0], 0, 1e-9) << "tick " << k;
  EXPECT_EQ(rig.history.back().status.feedback_hold_count, 1u);
  EXPECT_NEAR(rig.step().status.velocity_command[0], up, 1e-9);
  rig.run(400);
  EXPECT_NEAR(rig.history.back().status.velocity_command[0], 0.3, 1e-9);

  EXPECT_EQ(aged(limit).status.state, State::Walk);
  EXPECT_EQ(rig.history.back().status.feedback_hold_count, 2u);
  const TickOutput lost = aged(limit + 1);
  EXPECT_EQ(lost.status.state, State::Error);
  EXPECT_EQ(lost.status.fault, Fault::JointFeedbackLost);
  EXPECT_EQ(lost.status.fault_joint, 9);
  expect_damping(lost, c, "feedback lost");
}

// A hold does not stop the way from Stand-up to Walk, and one still running on entering Walk keeps the command at zero.
TEST(CorePolicy, FeedbackHoldFromBeforeWalkKeepsTheCommandAtZero) {
  Rig rig;
  const Config& c = rig.config;
  rig.command.vx = 0.3;
  rig.command.velocity_age_s = 0;
  rig.request(Mode::Walk);
  rig.run_until(State::StandUp);   // a hold in Passive would cancel the request (T-03)
  rig.run_until(State::Walk, [&](TickInput& in) { in.joints[9].age_ticks = c.safety.feedback_hold_ticks + 1; });
  EXPECT_EQ(state_sequence(rig.history), (std::vector<State>{State::Init, State::Passive, State::StandUp, State::Stand,
                                                              State::AlignJoin, State::Walk}));
  const uint32_t release = std::lround(c.safety.feedback_hold_release_s / c.dt);
  for (uint32_t k = 0; k < release; ++k) EXPECT_EQ(rig.step().status.velocity_command, kZero) << "tick " << k;
  EXPECT_GT(rig.step().status.velocity_command[0], 0.0);
}

TEST(CorePolicy, WalkToStandViaReturn) {
  Rig rig;
  const Config& c = rig.config;
  rig.policy.q_target = offset(c.policy.default_pose, 0.04);
  use_result_gains(rig.policy);
  rig.reach_walk();
  rig.run(300);   // still longer than walk_settle_s, so Return follows the request on the next tick
  rig.run_to_request_tick();
  rig.policy.q_target = offset(c.policy.default_pose, -0.04);   // 요청 k의 결과: Return에 들어가며 버려진다
  rig.step();
  const uint64_t k = rig.tick - 1;
  ASSERT_TRUE(rig.history.at(k).policy_request.has_value());
  rig.request(Mode::Stand);
  rig.run_until(State::Stand);
  rig.run(100);
  const auto& h = rig.history;
  EXPECT_EQ(state_sequence(h, k), (std::vector<State>{State::Walk, State::Return, State::Stand}));
  const size_t first = k + 1;
  ASSERT_EQ(h.at(first).status.state, State::Return);
  ASSERT_TRUE(rig.inputs.at(first).policy.has_value());   // 결과는 도착했지만 쓰지 않는다
  ASSERT_EQ(rig.inputs.at(first).policy->request_tick, k);
  const size_t ticks = std::lround(c.return_s / c.dt);
  ASSERT_EQ(first_of(h, State::Stand, first), first + ticks);

  const JointArray start = targets(h.at(k));
  expect_gains(h.at(k), rig.policy.kp, rig.policy.kd, "last walk tick");   // Walk는 결과의 게인을 쓴다
  EXPECT_EQ(start, offset(c.policy.default_pose, 0.04));
  double progress = 0;
  for (size_t j = 0; j < ticks; ++j) {
    const TickOutput& out = h.at(first + j);
    const std::string where = "return tick " + std::to_string(j);
    ASSERT_EQ(out.status.state, State::Return) << where;
    EXPECT_FALSE(out.policy_request.has_value()) << where;
    EXPECT_GT(out.status.progress, progress) << where;
    progress = out.status.progress;
    const double s = min_jerk(double(j + 1) / ticks);
    for (int i = 0; i < kNumJoints; ++i) {
      EXPECT_NEAR(out.joints[i].q, lerp(start[i], rig.core.stand_pose()[i], s), 1e-12) << where << ", joint " << i;
      EXPECT_NEAR(out.joints[i].kp, blend_kp(rig.policy.kp[i], c.stand_kp[i], s), 1e-9) << where << ", joint " << i;
      EXPECT_NEAR(out.joints[i].kd, lerp(rig.policy.kd[i], c.stand_kd[i], s), 1e-12) << where << ", joint " << i;
      const TickOutput& prev = h.at(first + j - 1);   // j = 0이면 Walk의 마지막 틱
      EXPECT_GE(out.joints[i].kp, prev.joints[i].kp) << where << ", joint " << i;
      EXPECT_LE(std::abs(out.joints[i].q - prev.joints[i].q), 0.01) << where << ", joint " << i;
    }
  }
  EXPECT_DOUBLE_EQ(progress, 1.0);
  const TickOutput& last = h.at(first + ticks - 1);   // Return 끝 = 기립 자세, 기립 게인
  EXPECT_EQ(targets(last), rig.core.stand_pose());
  expect_stand_gains(last, c, "return end");
  for (size_t t = first + ticks; t < h.size(); ++t) {
    EXPECT_EQ(targets(h.at(t)), rig.core.stand_pose());
    expect_stand_gains(h.at(t), c, "stand");
    EXPECT_FALSE(h.at(t).policy_request.has_value());
    EXPECT_EQ(h.at(t).status.applied_policy_tick, k - 10);
    EXPECT_EQ(h.at(t).status.policy_deadline_miss_count, 0u);
  }
}

// Walk를 떠나는 요청: 속도 명령을 0으로 줄이고, 0이 walk_settle_s 동안 이어진 다음 틱에 Return(C1, 최종 검토).
size_t settle_ticks(const Config& c) { return std::lround(c.walk_settle_s / c.dt); }
constexpr std::array<double, 3> kFull{0.4, 0.3, 0.5};
void walk_at_full_speed(Rig& rig) {
  rig.command.vx = kFull[0];
  rig.command.vy = kFull[1];
  rig.command.wz = kFull[2];
  rig.command.velocity_age_s = 0;
  rig.reach_walk();
  rig.run(600);
  ASSERT_EQ(rig.history.back().status.velocity_command, kFull);
}

TEST(CorePolicy, LeavingWalkStopsThenSettlesBeforeReturn) {
  for (const Mode goal : {Mode::Stand, Mode::Passive}) {
    const std::string name = goal == Mode::Stand ? "Stand" : "Passive";
    Rig rig;
    const Config& c = rig.config;
    walk_at_full_speed(rig);
    const size_t r = rig.history.size();
    rig.request(goal);
    rig.run_until(goal == Mode::Stand ? State::Stand : State::Passive);
    const auto& h = rig.history;
    // vy stops last: 0.3 / (0.33 · 2 · 0.002) = 227.3 ticks, so it is zero from tick r + 227 on.
    const size_t zero = r + 227;
    const size_t ret = first_of(h, State::Return, r);
    EXPECT_EQ(ret, zero + settle_ticks(c)) << name;
    EXPECT_NEAR(h.at(r).status.velocity_command[0], 0.4 - c.command.vx_accel * c.command.decel_ratio * c.dt, 1e-12);
    std::array<double, 3> previous = kFull;
    size_t requests = 0;
    for (size_t k = r; k < ret; ++k) {
      const TickOutput& out = h.at(k);
      const std::string where = name + ", tick r+" + std::to_string(k - r);
      ASSERT_EQ(out.status.state, State::Walk) << where;
      EXPECT_EQ(out.status.goal, goal) << where;
      EXPECT_EQ(out.status.fault, Fault::None) << where;
      const auto& v = out.status.velocity_command;
      if (k < zero) { EXPECT_NE(v, kZero) << where; } else { EXPECT_EQ(v, kZero) << where; }
      for (int i = 0; i < 3; ++i) EXPECT_LE(std::abs(v[i]), std::abs(previous[i])) << where << ", axis " << i;
      previous = v;
      ASSERT_EQ(out.policy_request.has_value(), k % 10 == 0) << where;   // the policy keeps walking
      if (out.policy_request) { EXPECT_EQ(out.policy_request->velocity_command, v) << where; ++requests; }
      EXPECT_EQ(targets(out), c.policy.default_pose) << where;
      expect_policy_gains(out, c, where);
    }
    EXPECT_GE(requests, 47u) << name;
    const std::vector<State> expected =
        goal == Mode::Stand ? std::vector<State>{State::Walk, State::Return, State::Stand}
                            : std::vector<State>{State::Walk, State::Return, State::Stand, State::SitDown, State::Passive};
    EXPECT_EQ(state_sequence(h, r), expected) << name;
  }
}

TEST(CorePolicy, StillForSettleTimeReturnsOnTheNextTick) {
  // Zero velocity counts from the first Walk tick on, so a robot already standing still leaves at once.
  for (const size_t after : {size_t{100}, size_t{249}, size_t{250}, size_t{400}}) {
    Rig rig;
    rig.reach_walk();
    const size_t walk = rig.history.size() - 1;
    rig.run(after - 1);
    rig.request(Mode::Stand);
    rig.run_until(State::Return);
    EXPECT_EQ(rig.history.size() - 1, walk + std::max(after, settle_ticks(rig.config))) << "after " << after;
  }
}

TEST(CorePolicy, WalkGoalBeforeReturnKeepsWalking) {
  for (const size_t at : {size_t{100}, size_t{327}}) {   // decelerating, and zero for 100 ticks
    Rig rig;
    walk_at_full_speed(rig);
    const size_t r = rig.history.size();
    rig.request(Mode::Stand);
    rig.run(at);
    rig.request(Mode::Walk);
    rig.run(1000);
    const auto& h = rig.history;
    EXPECT_EQ(state_sequence(h, r), std::vector<State>{State::Walk}) << "at " << at;
    EXPECT_GT(h.at(r + at).status.velocity_command[0], h.at(r + at - 1).status.velocity_command[0]) << "at " << at;
    EXPECT_EQ(h.back().status.velocity_command, kFull) << "at " << at;
    EXPECT_EQ(h.back().status.fault, Fault::None) << "at " << at;
  }
}

TEST(CorePolicy, FaultsWhileLeavingWalkAreImmediate) {
  const std::vector<std::tuple<std::string, Edit, Fault>> cases = {
      {"damping_request", [](TickInput& in) { in.command.damping_request = true; }, Fault::OperatorStop},
      {"motor fault", kMotorFault, Fault::MotorFault}};
  for (const auto& [name, edit, fault] : cases) {
    for (const size_t at : {size_t{100}, size_t{327}}) {   // decelerating, settling
      const std::string where = name + ", at " + std::to_string(at);
      Rig rig;
      walk_at_full_speed(rig);
      rig.request(Mode::Stand);
      rig.run(at);
      ASSERT_EQ(rig.history.back().status.state, State::Walk) << where;
      const TickOutput out = rig.step(edit);
      EXPECT_EQ(out.status.state, State::Error) << where;
      EXPECT_EQ(out.status.fault, fault) << where;
      EXPECT_FALSE(out.policy_request.has_value()) << where;
      expect_damping(out, rig.config, where);
    }
  }
}

TEST(CorePolicy, AlignPoseAbortReturnsToStand) {
  Rig rig;
  const Config& c = rig.config;
  const JointArray& stand = rig.core.stand_pose();
  rig.request(Mode::Walk);
  rig.run_until(State::AlignJoin);
  const size_t align_first = rig.history.size() - 1;
  rig.run(299);
  const JointArray from = targets(rig.history.back());   // ① 단계 안(455틱 중 300번째)
  ASSERT_NE(from, c.policy.default_pose);
  ASSERT_NE(from, stand);
  const size_t abort = rig.tick;
  rig.request(Mode::Stand);
  rig.run_until(State::Stand);
  rig.run(100);
  const auto& h = rig.history;
  const size_t back = move_ticks(from, stand, c);
  ASSERT_EQ(first_of(h, State::Stand, abort), abort + back);
  double progress = 0;
  for (size_t k = align_first; k < abort + back; ++k) {
    const std::string where = "tick " + std::to_string(k);
    ASSERT_EQ(h.at(k).status.state, State::AlignJoin) << where;
    EXPECT_FALSE(h.at(k).policy_request.has_value()) << where;
    expect_stand_gains(h.at(k), c, where);
    EXPECT_GE(h.at(k).status.progress, progress) << where;
    progress = h.at(k).status.progress;
    for (int i = 0; i < kNumJoints; ++i)   // 목표각 연속: 정렬 한계 속도 이하
      EXPECT_LE(std::abs(h.at(k).joints[i].q - h.at(k - 1).joints[i].q), c.align_max_velocity * c.dt) << where;
  }
  EXPECT_DOUBLE_EQ(progress, 1.0);
  for (size_t k = abort; k < abort + back; ++k) {   // 기립 자세로 가는 min_jerk
    const double s = min_jerk(double(k - abort + 1) / back);
    for (int i = 0; i < kNumJoints; ++i)
      EXPECT_NEAR(h.at(k).joints[i].q, lerp(from[i], stand[i], s), 1e-12) << "tick " << k << ", joint " << i;
  }
  EXPECT_EQ(targets(h.at(abort + back - 1)), stand);
  for (size_t k = abort + back; k < h.size(); ++k) {
    EXPECT_EQ(h.at(k).status.state, State::Stand);
    EXPECT_EQ(targets(h.at(k)), stand);
  }

  // 되돌아가는 중에 Walk가 다시 오면 Stand에 돌아온 뒤 처리한다.
  rig.request(Mode::Walk);
  rig.run_until(State::AlignJoin);
  rig.run(199);
  rig.request(Mode::Stand);
  rig.run(50);
  const size_t second_abort = rig.tick - 50;
  rig.request(Mode::Walk);
  ASSERT_EQ(rig.run_until(State::Stand).status.state, State::Stand);
  const size_t stand_tick = rig.history.size() - 1;
  EXPECT_EQ(stand_tick, second_abort + move_ticks(targets(h.at(second_abort - 1)), stand, c));
  rig.run_until(State::Walk);
  EXPECT_EQ(state_sequence(rig.history, second_abort),
            (std::vector<State>{State::AlignJoin, State::Stand, State::AlignJoin, State::Walk}));
  EXPECT_EQ(rig.history.at(stand_tick + 1).status.state, State::AlignJoin);
}

TEST(CorePolicy, ImuStaleInWalkGoesToError) {
  const Edit stale = [](TickInput& in) { in.imu.age_s = 0.2; };
  {
    Rig rig;
    rig.reach_walk();
    rig.run(30);
    rig.run_to_request_tick();
    const TickOutput out = rig.step(stale);
    EXPECT_EQ(out.status.state, State::Error);
    EXPECT_EQ(out.status.fault, Fault::ImuStale);
    EXPECT_EQ(out.status.fault_joint, -1);
    EXPECT_EQ(out.status.goal, Mode::Passive);
    EXPECT_FALSE(out.policy_request.has_value());   // 요청 틱이지만 Error로 끝났다
    expect_damping(out, rig.config, "ImuStale");
    for (int n = 0; n < 30; ++n) {   // IMU가 돌아와도 Error. 남은 결과도 쓰지 않는다
      const TickOutput next = rig.step();
      EXPECT_EQ(next.status.fault, Fault::ImuStale);
      EXPECT_FALSE(next.policy_request.has_value());
      expect_damping(next, rig.config, "Error");
    }
  }
  {
    Rig rig;   // AlignJoin에서도 같다
    rig.request(Mode::Walk);
    rig.run_until(State::AlignJoin);
    rig.run(10);
    const TickOutput out = rig.step(stale);
    EXPECT_EQ(out.status.state, State::Error);
    EXPECT_EQ(out.status.fault, Fault::ImuStale);
  }
}

TEST(CorePolicy, FaultInPolicyStatesGoesToError) {
  // 각본: Passive가 되고 10틱 뒤 Walk, Walk에 들어가고 200틱 뒤 Stand.
  const auto scripted_step = [](Rig& rig, uint64_t stand_at, const Edit& edit = nullptr) {
    if (rig.tick == rig.passive_tick + 10) rig.request(Mode::Walk);
    if (rig.tick == stand_at) rig.request(Mode::Stand);
    return rig.step(edit);
  };
  Rig reference;
  uint64_t stand_at = kNever;
  while (reference.history.size() < kMaxTicks) {
    const TickOutput out = scripted_step(reference, stand_at);
    if (stand_at == kNever && out.status.state == State::Walk) stand_at = reference.tick + 199;
    if (reference.tick > stand_at && out.status.state == State::Stand) break;
  }
  const auto& h = reference.history;
  ASSERT_EQ(state_sequence(h), (std::vector<State>{State::Init, State::Passive, State::StandUp, State::Stand,
                                                    State::AlignJoin, State::Walk, State::Return, State::Stand}));
  const Config& c = reference.config;
  const Phases p = phases_of(reference);
  const size_t return_first = first_of(h, State::Return);
  size_t walk_tick = p.walk_first + 20;
  while (walk_tick % 10 != 0) ++walk_tick;

  struct Case { std::string name; size_t tick; bool in_phase; };
  const std::vector<Case> cases = {
      {"AlignJoin align", p.align_first + 300,
       targets(h.at(p.align_first + 300)) != c.policy.default_pose && targets(h.at(p.align_first + 300)) != reference.core.stand_pose()},
      {"AlignJoin wait", p.first_apply - 1, p.first_apply - 1 > p.align_last && h.at(p.first_apply - 1).status.state == State::AlignJoin},
      {"AlignJoin blend", p.first_apply + 250,
       h.at(p.first_apply + 250).joints[0].kp < c.stand_kp[0] && h.at(p.first_apply + 250).joints[0].kp > c.policy.kp[0]},
      {"Walk request tick", walk_tick, h.at(walk_tick).status.state == State::Walk && h.at(walk_tick).policy_request.has_value()},
      {"Walk apply tick", walk_tick + 1,   // 요청 walk_tick의 결과가 이 틱에 도착한다
       h.at(walk_tick + 1).status.state == State::Walk && reference.inputs.at(walk_tick + 1).policy.has_value()},
      {"Return", return_first + 500, h.at(return_first + 500).status.state == State::Return},
  };
  for (const Case& test : cases) {
    ASSERT_TRUE(test.in_phase) << test.name << ": tick " << test.tick << " is not in the phase";
    Rig rig;
    while (rig.tick < test.tick) scripted_step(rig, stand_at);
    const TickOutput out = scripted_step(rig, stand_at, kMotorFault);
    EXPECT_EQ(out.status.state, State::Error) << test.name;
    EXPECT_EQ(out.status.fault, Fault::MotorFault) << test.name;
    EXPECT_EQ(out.status.fault_joint, 4) << test.name;
    EXPECT_EQ(out.status.goal, Mode::Passive) << test.name;
    EXPECT_FALSE(out.policy_request.has_value()) << test.name;
    expect_damping(out, c, test.name);
    // 남은 요청과 결과는 버린다: 적용도, 기한 초과 집계도 없다.
    const Status& before = h.at(test.tick - 1).status;
    EXPECT_EQ(out.status.applied_policy_tick, before.applied_policy_tick) << test.name;
    EXPECT_EQ(out.status.policy_deadline_miss_count, before.policy_deadline_miss_count) << test.name;
    for (int n = 0; n < 15; ++n) {   // 도착하는 결과가 있어도 Error에 머문다
      const TickOutput next = scripted_step(rig, stand_at);
      EXPECT_EQ(next.status.state, State::Error) << test.name;
      EXPECT_EQ(next.status.applied_policy_tick, before.applied_policy_tick) << test.name;
      EXPECT_EQ(next.status.policy_deadline_miss_count, before.policy_deadline_miss_count) << test.name;
      EXPECT_EQ(next.status.fault, Fault::MotorFault) << test.name;
      EXPECT_FALSE(next.policy_request.has_value()) << test.name;
      expect_damping(next, c, test.name + ", after");
    }
  }
}

// ACCEPTANCE 2.4 (2026-12-18): the joint velocity is judged in the pose move of Align·Join, not in its join (phase ②)
// or in Walk, and its count does not run there: Return needs joint_velocity_limit_ticks new ticks over the limit.
TEST(CorePolicy, JointVelocityNotJudgedWhilePolicyDrives) {
  const Edit fast = [](TickInput& in) { in.joints[5].dq = in.tick % 2 ? 20.0 : -20.0; };
  const auto expect_velocity_fault = [](const TickOutput& out, const std::string& where) {
    EXPECT_EQ(out.status.state, State::Error) << where;
    EXPECT_EQ(out.status.fault, Fault::JointVelocity) << where;
    EXPECT_EQ(out.status.fault_joint, 5) << where;
  };
  Rig reference;
  reference.reach_walk();
  const Phases p = phases_of(reference);
  const uint64_t n = reference.config.safety.joint_velocity_limit_ticks;
  {
    // n ticks over the limit ending on the last tick of the pose move: a fault on that tick.
    Rig rig;
    rig.request(Mode::Walk);
    while (rig.tick + n < p.align_last + 1) rig.step();
    for (uint64_t k = 1; k < n; ++k) ASSERT_EQ(rig.step(fast).status.state, State::AlignJoin) << k;
    ASSERT_EQ(rig.tick, p.align_last);
    expect_velocity_fault(rig.step(fast), "last tick of the pose move");
  }
  // One tick less in the pose move, then over the limit through the join and 2 s of Walk: no fault.
  Rig rig;
  rig.request(Mode::Walk);
  while (rig.tick + n < p.align_last + 2) rig.step();
  rig.run_until(State::Walk, fast);
  rig.run(1000, fast);
  rig.request(Mode::Stand);
  rig.run_until(State::Return, fast);
  for (size_t k = p.align_last + 2 - n; k < rig.history.size(); ++k)
    ASSERT_NE(rig.history[k].status.state, State::Error) << "tick " << k;
  // The first Return tick was judged as Walk; from the next one n ticks are needed.
  for (uint64_t k = 1; k < n; ++k) ASSERT_EQ(rig.step(fast).status.state, State::Return) << k;
  expect_velocity_fault(rig.step(fast), "Return");
}

// An Align·Join turned back in its pose move (T-07) is not the policy driving: on the way back to Stand, still
// reported as AlignJoin, the joint velocity is judged (ACCEPTANCE 2.4).
TEST(CorePolicy, JointVelocityJudgedOnTheWayBackFromAnAbortedAlign) {
  const Edit fast = [](TickInput& in) { in.joints[5].dq = in.tick % 2 ? 20.0 : -20.0; };
  Rig rig;
  const Config& c = rig.config;
  rig.request(Mode::Walk);
  rig.run_until(State::AlignJoin);
  rig.run(299);   // inside the pose move, as in AlignPoseAbortReturnsToStand
  const JointArray from = targets(rig.history.back());
  ASSERT_NE(from, c.policy.default_pose);
  const uint64_t n = c.safety.joint_velocity_limit_ticks;
  ASSERT_GT(move_ticks(from, rig.core.stand_pose(), c), n + 1);   // n ticks later it is still on the way back
  rig.request(Mode::Stand);
  ASSERT_EQ(rig.step().status.state, State::AlignJoin);   // the abort tick
  for (uint64_t k = 1; k < n; ++k) ASSERT_EQ(rig.step(fast).status.state, State::AlignJoin) << k;
  const TickOutput out = rig.step(fast);
  EXPECT_EQ(out.status.state, State::Error);
  EXPECT_EQ(out.status.fault, Fault::JointVelocity);
  EXPECT_EQ(out.status.fault_joint, 5);
}

TEST(CorePolicy, TargetsContinuousAcrossJoinAndReturn) {
  for (const double away : {0.0, 0.3}) {   // 정책 목표와 기준 자세의 거리(관절마다 부호를 바꿔)
    Rig rig;
    const Config& c = rig.config;
    rig.policy.q_target = offset(c.policy.default_pose, away);
    for (int i = 0; i < kNumJoints; ++i)
      ASSERT_TRUE(c.joint_lower[i] <= rig.policy.q_target[i] && rig.policy.q_target[i] <= c.joint_upper[i]) << i;
    rig.request(Mode::Walk);
    rig.run_until(State::Walk);
    rig.run(300);
    ASSERT_EQ(targets(rig.history.back()), rig.policy.q_target) << "away " << away;
    rig.request(Mode::Stand);
    rig.run_until(State::Stand);
    rig.run(50);
    const auto& h = rig.history;
    ASSERT_EQ(state_sequence(h), (std::vector<State>{State::Init, State::Passive, State::StandUp, State::Stand,
                                                      State::AlignJoin, State::Walk, State::Return, State::Stand}))
        << "away " << away;
    EXPECT_EQ(first_jump(h, c), "") << "away " << away;   // V-06: 단계마다 설정된 한계(support.hpp)
    EXPECT_EQ(targets(h.back()), rig.core.stand_pose()) << "away " << away;
  }
}

// 아래는 브리프에 없는 결정(감독 지시)의 시험이다.
TEST(CorePolicy, AlignJoinNeedsPolicyEnabledAndFreshImu) {
  {
    Config c = policy_config();
    c.policy.enabled = false;
    Rig rig(c);
    rig.request(Mode::Walk);
    rig.run_until(State::Stand);
    for (int n = 0; n < 500; ++n) {
      const TickOutput out = rig.step();
      ASSERT_EQ(out.status.state, State::Stand);
      EXPECT_FALSE(out.policy_request.has_value());
    }
  }
  {
    // 기립 중에 지킨 Walk 요청은 Stand에 닿을 때 판정한다(규칙 3). IMU가 낡았으면 취소하고 기다리지 않는다(규칙 4).
    Rig rig;
    const Edit stale = [&](TickInput& in) { in.imu.age_s = rig.config.safety.imu_stale_s * 1.5; };
    rig.request(Mode::Walk);
    ASSERT_EQ(rig.step().status.state, State::StandUp);
    rig.run_until(State::Stand, stale);
    for (int n = 0; n < 500; ++n) {
      const TickOutput out = rig.step(stale);
      ASSERT_EQ(out.status.state, State::Stand);
      EXPECT_EQ(out.status.goal, Mode::Stand);
      EXPECT_EQ(out.status.cancelled_request_count, 1u);   // 한 번만 센다
    }
    for (int n = 0; n < 1000; ++n) ASSERT_EQ(rig.step().status.state, State::Stand);   // 신선해져도 걷지 않는다
  }
}

// T-05의 조건이 안 맞는 Walk 요청: Stand에 머물고 목표는 Stand로 돌아간다. 조건이 돌아와도 걷지 않는다.
void expect_walk_request_cancelled(const Edit& bad, const std::string& name) {
  Rig rig;
  rig.request(Mode::Stand);
  ASSERT_EQ(rig.run_until(State::Stand).status.state, State::Stand);
  rig.run(10);
  rig.request(Mode::Walk);
  const TickOutput out = rig.step(bad);
  EXPECT_EQ(out.status.state, State::Stand) << name;
  EXPECT_EQ(out.status.goal, Mode::Stand) << name;
  EXPECT_EQ(out.status.cancelled_request_count, 1u) << name;
  for (int n = 0; n < 1000; ++n) {
    const TickOutput later = rig.step();
    ASSERT_EQ(later.status.state, State::Stand) << name;
    EXPECT_EQ(later.status.goal, Mode::Stand) << name;
    EXPECT_EQ(later.status.cancelled_request_count, 1u) << name;
  }
}

TEST(CorePolicy, T05_WalkRequestWithoutImuIsCancelled) {
  expect_walk_request_cancelled([](TickInput& in) { in.imu.age_s = 1.0; }, "IMU 1 s old");
}

TEST(CorePolicy, T05_WalkRequestBeforePolicyReadyIsCancelled) {
  expect_walk_request_cancelled([](TickInput& in) { in.policy_ready = false; }, "policy not ready");
}

// 규칙 3·4: Return 중에 지킨 Walk 요청은 Stand에 닿을 때 판정한다. IMU가 낡았으면 취소한다.
TEST(CorePolicy, T05_WalkRequestKeptThroughReturnIsCancelled) {
  const Edit stale = [](TickInput& in) { in.imu.age_s = 1.0; };   // Return에서는 고장이 아니다(2.4절)
  Rig rig;
  rig.reach_walk();
  rig.request(Mode::Stand);
  rig.run_until(State::Return);
  rig.request(Mode::Walk);
  const size_t from = rig.history.size();
  rig.run_until(State::Stand, stale);
  const auto& h = rig.history;
  EXPECT_EQ(state_sequence(h, from), (std::vector<State>{State::Return, State::Stand}));
  EXPECT_EQ(h.at(from).status.goal, Mode::Walk);   // Return 중에는 목표만 바뀐다
  EXPECT_EQ(h.back().status.cancelled_request_count, 0u);
  const TickOutput judged = rig.step(stale);   // Stand의 첫 판정 틱
  EXPECT_EQ(judged.status.state, State::Stand);
  EXPECT_EQ(judged.status.goal, Mode::Stand);
  EXPECT_EQ(judged.status.cancelled_request_count, 1u);
  for (int n = 0; n < 1000; ++n) {   // IMU가 돌아와도 걷지 않는다
    const TickOutput later = rig.step();
    ASSERT_EQ(later.status.state, State::Stand);
    EXPECT_EQ(later.status.goal, Mode::Stand);
    EXPECT_EQ(later.status.cancelled_request_count, 1u);
  }
}

TEST(CorePolicy, T09_SettleNeedsHalfASecondOfZeroCommand) {
  Rig rig;
  walk_at_full_speed(rig);
  rig.request(Mode::Stand);
  rig.run_until(State::Return);
  const auto& h = rig.history;
  size_t zero = h.size() - 1;   // 명령 0이 시작된 틱
  while (h.at(zero - 1).status.velocity_command == kZero) --zero;
  EXPECT_EQ(h.size() - 1 - zero, size_t(std::lround(0.5 / rig.config.dt)));   // 0.5초를 채운 다음 틱에 Return
  for (size_t k = zero; k + 1 < h.size(); ++k) ASSERT_EQ(h.at(k).status.state, State::Walk) << k;
}

// T-08에는 첫 정책 결과가 필요하다. 하나도 오지 않으면 기준 자세를 지키다가 policy_late_limit번째 요청의 적용 틱에
// POLICY_LATE로 Error가 된다. Walk에는 가지 않는다.
TEST(CorePolicy, T08_NoFirstResultIsPolicyLate) {
  Rig rig;
  rig.policy.silent = true;
  rig.request(Mode::Walk);
  const TickOutput bad = rig.run_until(State::Error);
  const auto& h = rig.history;
  const size_t align = first_of(h, State::AlignJoin);
  std::vector<size_t> requests;
  for (size_t k = align; k < h.size(); ++k)
    if (h.at(k).policy_request) requests.push_back(k);
  ASSERT_EQ(requests.size(), size_t(rig.config.safety.policy_late_limit));
  EXPECT_EQ(h.size() - 1, requests.back() + rig.config.policy.apply_delay_ticks);
  EXPECT_EQ(state_sequence(h, align), (std::vector<State>{State::AlignJoin, State::Error}));
  EXPECT_EQ(bad.status.fault, Fault::PolicyLate);
  EXPECT_EQ(bad.status.policy_deadline_miss_count, rig.config.safety.policy_late_limit);
  expect_damping(bad, rig.config, "PolicyLate");
  for (size_t k = requests.front(); k + 1 < h.size(); ++k)
    EXPECT_EQ(targets(h.at(k)), rig.config.policy.default_pose) << "tick " << k;   // 기준 자세를 지킨다
}

TEST(CorePolicy, StaleResultsAreNeverApplied) {
  Rig rig;
  rig.reach_walk();
  rig.run(30);
  rig.run_to_request_tick();
  const uint64_t k = rig.tick;
  rig.run(2);
  const PolicyOutput old = *rig.inputs.at(k + 1).policy;   // 요청 k의 결과(적용됨)
  ASSERT_EQ(rig.history.at(k + 1).status.applied_policy_tick, k);
  rig.policy.q_target = offset(rig.config.policy.default_pose, 0.02);
  // 다음 요청의 적용 틱에 요청 k의 결과가 다시 온다: 틱이 다르므로 버리고 기한 초과로 센다.
  rig.run_to_request_tick();
  rig.step();
  const TickOutput out = rig.step([&](TickInput& in) { in.policy = old; });
  EXPECT_EQ(out.status.state, State::Walk);
  EXPECT_EQ(out.status.applied_policy_tick, k);
  EXPECT_EQ(out.status.policy_deadline_miss_count, 1u);
  EXPECT_EQ(targets(out), rig.config.policy.default_pose);

  // 두 번째 보행의 합류 단계: 앞 보행의 결과는 쓰지 않는다.
  rig.request(Mode::Stand);
  rig.run_until(State::Stand);
  rig.request(Mode::Walk);
  rig.run_until(State::AlignJoin);
  const size_t second = rig.history.size() - 1;
  rig.run_until_request();
  const uint64_t r = rig.tick - 1;
  PolicyOutput future = old;
  future.request_tick = r + 10;
  const TickOutput wait = rig.step([&](TickInput& in) { in.policy = old; });
  EXPECT_EQ(wait.status.state, State::AlignJoin);
  EXPECT_EQ(wait.status.policy_deadline_miss_count, 2u);
  EXPECT_EQ(targets(wait), rig.config.policy.default_pose);
  expect_stand_gains(wait, rig.config, "still waiting");
  rig.run(9, [&](TickInput& in) { in.policy = future; });   // 아직 요청하지 않은 틱의 결과도 버린다
  rig.run(2);   // 요청 r + 10의 결과가 r + 11에 적용된다
  EXPECT_EQ(rig.history.back().status.applied_policy_tick, r + 10);
  EXPECT_EQ(rig.history.back().status.policy_deadline_miss_count, 2u);
  EXPECT_EQ(state_sequence(rig.history, second), (std::vector<State>{State::AlignJoin}));
}

TEST(CorePolicy, MissCountIsCumulativeAndConsecutiveResetsOnJoin) {
  Rig rig;
  rig.reach_walk();
  rig.run(300);   // past walk_settle_s: Stand below then leaves Walk before a third miss
  rig.policy.silent = true;
  rig.run_to_request_tick();
  rig.step();
  rig.run_to_request_tick();
  rig.step();
  rig.step();   // 연속 두 번째 기한 초과
  ASSERT_EQ(rig.history.back().status.policy_deadline_miss_count, 2u);
  rig.request(Mode::Stand);
  rig.run_until(State::Stand);
  rig.request(Mode::Walk);
  rig.run_until(State::AlignJoin);
  rig.run_until_request();   // 합류 단계의 첫 요청에도 답하지 않는다
  rig.policy.silent = false;
  const TickOutput walk = rig.run_until(State::Walk);
  EXPECT_EQ(walk.status.state, State::Walk);
  EXPECT_EQ(walk.status.policy_deadline_miss_count, 3u);
}

TEST(CorePolicy, JoinPhaseRunsToTheEnd) {
  for (const bool in_blend : {false, true}) {
    Rig rig;
    rig.request(Mode::Walk);
    rig.run_until(State::Walk);
    const Phases p = phases_of(rig);
    Rig replay;   // 같은 입력으로 다시 돌려 ② 단계의 한 틱에 Stand를 요청한다
    const size_t at = in_blend ? p.first_apply + 100 : p.align_last + 1;
    replay.request(Mode::Walk);
    while (replay.tick < at) replay.step();
    replay.request(Mode::Stand);
    replay.run_until(State::Stand);
    const auto& h = replay.history;
    EXPECT_EQ(state_sequence(h, at), (std::vector<State>{State::AlignJoin, State::Walk, State::Return, State::Stand}))
        << "in_blend " << in_blend;
    EXPECT_EQ(first_of(h, State::Walk, at), p.walk_first) << "in_blend " << in_blend;   // 합류는 끝까지 간다
    // Walk then waits until the zero velocity command has lasted walk_settle_s.
    EXPECT_EQ(first_of(h, State::Return, at), p.walk_first + settle_ticks(replay.config)) << "in_blend " << in_blend;
  }
}

TEST(CorePolicy, InvalidResultIsPolicyInvalid) {
  const std::vector<std::pair<std::string, std::function<void(PolicyOutput&)>>> cases = {
      {"valid false", [](PolicyOutput& o) { o.valid = false; }},
      {"negative kp", [](PolicyOutput& o) { o.kp[3] = -1; }},
      {"negative kd", [](PolicyOutput& o) { o.kd[9] = -0.5; }},
      {"inf kd", [](PolicyOutput& o) { o.kd[7] = std::numeric_limits<double>::infinity(); }},
      {"NaN action_raw", [](PolicyOutput& o) { o.action_raw[0] = std::numeric_limits<double>::quiet_NaN(); }},
      {"kp 1e300", [](PolicyOutput& o) { o.kp[5] = 1e300; }},   // 모터 범위: kp 0–5000, kd 0–100
      {"kp above 5000", [](PolicyOutput& o) { o.kp[2] = std::nextafter(5000.0, 1e9); }},
      {"kd above 100", [](PolicyOutput& o) { o.kd[11] = std::nextafter(100.0, 1e9); }},
  };
  for (const auto& [name, spoil] : cases) {
    Rig rig;
    rig.reach_walk();
    rig.run(30);
    rig.run_to_request_tick();
    rig.step();
    const TickOutput out = rig.step([&](TickInput& in) {
      if (in.policy) spoil(*in.policy);
    });
    ASSERT_TRUE(rig.inputs.back().policy.has_value()) << name;
    EXPECT_EQ(out.status.state, State::Error) << name;
    EXPECT_EQ(out.status.fault, Fault::PolicyInvalid) << name;
    expect_damping(out, rig.config, name);
  }
}

TEST(CorePolicy, GainsAtMotorRangeAreApplied) {
  Rig rig;
  rig.policy.kp.fill(5000);
  rig.policy.kd.fill(100);
  rig.reach_walk();
  const TickOutput out = rig.run_until(State::Walk);   // 이미 Walk: 한 틱 더
  EXPECT_EQ(out.status.fault, Fault::None);
  expect_gains(out, rig.policy.kp, rig.policy.kd, "walk");
}
