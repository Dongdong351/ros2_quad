#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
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
using Edit = std::function<void(TickInput&)>;

// One closed-loop run (FakePlant, FakePolicy answering one tick later). inputs[k] and outputs[k] are tick k.
struct Loop {
  explicit Loop(const Config& c) : config(c), core(c), plant(c, c.ready_pose), policy(c) {}
  void request(Mode goal) { command.goal = goal; ++command.goal_sequence; }
  TickOutput step(const Edit& edit = nullptr) {
    const uint64_t tick = inputs.size();
    TickInput in = plant.next_input(tick);
    in.command = command;
    if (mail && tick == mail->request_tick + policy.delay_ticks) in.policy = std::exchange(mail, std::nullopt);
    if (edit) edit(in);
    const TickOutput out = core.tick(in);
    plant.apply(out);
    if (out.policy_request) mail = policy.answer(*out.policy_request);
    inputs.push_back(in);
    outputs.push_back(out);
    return out;
  }
  // Steps until the output state is `state` (that tick included), then `after` ticks more.
  void wait(State state, int after = 0) {
    while (outputs.size() < 30000 && (outputs.empty() || outputs.back().status.state != state)) step();
    ASSERT_EQ(outputs.back().status.state, state);
    for (int k = 0; k < after; ++k) step();
  }
  size_t first(State state, size_t from = 0) const {
    while (from < outputs.size() && outputs[from].status.state != state) ++from;
    return from;
  }

  Config config;
  Core core;
  FakePlant plant;
  FakePolicy policy;
  UserCommand command{};
  std::optional<PolicyOutput> mail;
  std::vector<TickInput> inputs;
  std::vector<TickOutput> outputs;
};

// Init → Passive → Stand → Walk → Return → Stand → SitDown → Passive → Error (motor fault of joint 10) → clear.
Loop baseline() {
  Loop run(policy_config());
  run.wait(State::Passive, 50);
  run.request(Mode::Stand);
  run.wait(State::Stand, 100);
  run.request(Mode::Walk);
  run.wait(State::Walk, 400);
  run.request(Mode::Stand);
  run.wait(State::Return);
  run.wait(State::Stand, 100);
  run.request(Mode::Passive);
  run.wait(State::SitDown);
  run.wait(State::Passive, 50);
  run.step([](TickInput& in) { in.joints[10].fault = 1; });
  run.wait(State::Error, 150);
  run.step([](TickInput& in) { in.command.clear_request = true; });
  return run;
}

// Rows of ACCEPTANCE.md 2.4. Stand-up has two: its last tick checks STAND_UP_FAILED. Align·Join has two: the policy
// faults are checked only once the join (phase ②) has begun, the joint velocity only before it.
enum Row { kInit, kPassive, kStandUp, kStandUpLast, kStand, kAlign, kJoin, kWalk, kReturn, kSitDown, kError, kRows };
const char* const kRowNames[kRows] = {"Init", "Passive", "StandUp", "StandUp last tick", "Stand", "AlignJoin align",
                                      "AlignJoin join", "Walk", "Return", "SitDown", "Error"};

struct FaultCase {
  std::string name;
  Fault code;
  int lead;   // the condition lasts from tick T - lead to T: the fault is the condition held that long
  Edit edit;
  std::vector<Row> checked;
};

std::vector<Row> all_but(std::vector<Row> skip) {
  std::vector<Row> rows;
  for (int r = 0; r < kRows; ++r)
    if (std::find(skip.begin(), skip.end(), Row(r)) == skip.end()) rows.push_back(Row(r));
  return rows;
}

void expect_damping(const TickOutput& out, const std::string& where) {   // SAF-03
  for (int i = 0; i < kNumJoints; ++i) {
    EXPECT_EQ(out.joints[i].kp, 0.0) << where << ", joint " << i;
    EXPECT_GT(out.joints[i].kd, 0.0) << where << ", joint " << i;
    EXPECT_EQ(out.joints[i].dq, 0.0) << where << ", joint " << i;
  }
}

// IK fails only between the ready and the stand height: each foot starts 0.2 m above its hip pitch axis and is
// lowered 0.4 m straight through it, where the target is nearer than |thigh − shank| (1.1 cm).
Config ik_hole_config() {
  Config c = default_config();
  c.joint_lower.fill(-std::numbers::pi);
  c.joint_upper.fill(std::numbers::pi);
  c.machine_lower.fill(-3.2);
  c.machine_upper.fill(3.2);
  c.stand_drop = 0.4;
  c.stand_shift_x = c.stand_shift_y = 0;   // a vertical drop through the hole
  c.rise_s = c.sit_s = 9.0;                // slow, so the joint speed near the hole stays under its limit and IK fails first
  for (int leg = 0; leg < kNumLegs; ++leg) {
    const LegGeometry& g = c.legs[leg];
    const double d = g.pitch_origin.y() + g.knee_origin.y() + g.foot_offset.y();
    const auto q = leg_ik(g, g.roll_origin + Vec3(g.pitch_origin.x(), d, 0.2));
    EXPECT_TRUE(q.has_value()) << "leg " << leg;
    for (int j = 0; j < kJointsPerLeg; ++j) c.ready_pose[leg * kJointsPerLeg + j] = q.value_or(Vec3::Zero())[j];
  }
  return c;
}
// Whether IK reaches every foot lowered by `down` · stand_drop from the ready pose.
bool ik_reaches(const Config& c, double down) {
  for (int leg = 0; leg < kNumLegs; ++leg) {
    const int i = leg * kJointsPerLeg;
    const Vec3 ready = foot_position(c.legs[leg], {c.ready_pose[i], c.ready_pose[i + 1], c.ready_pose[i + 2]});
    if (!leg_ik(c.legs[leg], ready + Vec3(0, 0, -c.stand_drop * down))) return false;
  }
  return true;
}
}  // namespace

// V-04: every state × (every fault ACCEPTANCE.md 2.4 checks in it + soft stop). The table below is written from 2.4,
// not from the code. A checked combination is Error on the tick the fault occurs, with kp 0 and kd > 0; an unchecked
// one leaves the state as it would have been. In Error "goes to Error" is seen as the clear made on that tick being
// refused (and the first fault kept); an unchecked condition lets that clear through to Init.
TEST(CoreFaults, EveryStateTimesEveryFault) {
  const Loop base = baseline();
  const auto& out = base.outputs;
  const auto& in = base.inputs;
  ASSERT_EQ(out.back().status.state, State::Init);
  const Config& c = base.config;
  const SafetyLimits& s = c.safety;

  // T of each row: a tick in that state (phase), found in the baseline run.
  size_t tick[kRows];
  tick[kInit] = 30;
  tick[kPassive] = base.first(State::Passive) + 20;
  tick[kStandUp] = base.first(State::StandUp) + 600;
  tick[kStandUpLast] = base.first(State::Stand);   // the tick that judges the last Stand-up tick (T-04)
  tick[kStand] = base.first(State::Stand) + 50;
  tick[kAlign] = base.first(State::AlignJoin) + 100;
  size_t applied = base.first(State::AlignJoin);
  while (out.at(applied).status.applied_policy_tick == 0) ++applied;
  const uint32_t period = c.policy.period_ticks;
  tick[kJoin] = applied + s.policy_late_limit * period;   // the late misses all fall after the first result
  tick[kWalk] = base.first(State::Walk) + 100;
  while (!in.at(tick[kWalk]).policy) ++tick[kWalk];
  tick[kReturn] = base.first(State::Return) + 100;
  tick[kSitDown] = base.first(State::SitDown) + 100;
  tick[kError] = out.size() - 1;   // the clear tick
  const State row_state[kRows] = {State::Init, State::Passive, State::StandUp, State::Stand, State::Stand,
                                  State::AlignJoin, State::AlignJoin, State::Walk, State::Return, State::SitDown,
                                  State::Init};
  for (int r = 0; r < kRows; ++r) {
    ASSERT_EQ(out.at(tick[r]).status.state, row_state[r]) << kRowNames[r];
    const State before = r == kStandUpLast ? State::StandUp : r == kError ? State::Error : row_state[r];
    ASSERT_EQ(out.at(tick[r] - 1).status.state, before) << kRowNames[r];
  }
  size_t requested = base.first(State::AlignJoin);   // phase ② asks for its first result within a period
  while (!out.at(requested).policy_request) ++requested;
  ASSERT_LT(tick[kAlign] + period, requested);   // still moving to the reference pose (phase ①)
  // In the policy rows a result arrives on T and on each period before it that "policy late" drops.
  for (const Row r : {kJoin, kWalk})
    for (uint32_t n = 0; n < s.policy_late_limit; ++n)
      ASSERT_TRUE(in.at(tick[r] - n * period).policy.has_value()) << kRowNames[r];

  const std::vector<Row> all = all_but({});
  const std::vector<FaultCase> faults = {
      {"motor fault", Fault::MotorFault, 0, [](TickInput& i) { i.joints[4].fault = 1; }, all},
      {"bus error", Fault::CanBusError, 0, [](TickInput& i) { i.bus_fault[1] = true; }, all},
      {"joint limit", Fault::JointLimit, 0, [&](TickInput& i) { i.joints[2].q = c.machine_upper[2] + 0.01; }, all},
      // Alternating sign: over limit on every tick, yet a mean velocity of 0, so in Error it is not "moving".
      // Not judged while the policy drives the legs (2.4, 2026-12-18).
      {"joint velocity", Fault::JointVelocity, int(s.joint_velocity_limit_ticks) - 1,
       [](TickInput& i) { i.joints[5].dq = i.tick % 2 ? 20.0 : -20.0; }, all_but({kJoin, kWalk})},
      {"loop overrun", Fault::LoopOverrun, int(s.loop_overrun_limit) - 1,
       [](TickInput& i) { i.loop_overrun = true; }, all},
      // 2.4: Init takes a joint with a non-finite value as one that has not arrived yet, and judges nothing of it.
      {"non-finite joint value", Fault::InputInvalid, 0, [](TickInput& i) { i.joints[5].q = kNaN; }, all_but({kInit})},
      // In Error a non-finite velocity also makes the joints "not still", so there the refused clear has two causes.
      {"non-finite joint velocity", Fault::InputInvalid, 0,
       [](TickInput& i) { i.joints[6].dq = std::numeric_limits<double>::infinity(); }, all_but({kInit})},
      {"joint feedback lost", Fault::JointFeedbackLost, 0,
       [&](TickInput& i) { i.joints[3].age_ticks = s.feedback_age_limit_ticks + 1; }, all_but({kInit})},
      // Older than the hold limit only: no fault anywhere (SAF-09), but in Error it refuses the clear.
      {"joint feedback held", Fault::JointFeedbackLost, 0,
       [&](TickInput& i) { i.joints[3].age_ticks = s.feedback_hold_ticks + 1; }, {kError}},
      {"motor mode", Fault::MotorNotRunning, 0, [](TickInput& i) { i.joints[7].mode = 0; }, all_but({kInit})},
      {"tilt", Fault::Tilt, 0,
       [](TickInput& i) { i.imu.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(1.2, Vec3::UnitX())); },
       all_but({kInit, kPassive, kError})},
      {"bad quaternion", Fault::InputInvalid, 0,
       [](TickInput& i) { i.imu.orientation = Eigen::Quaterniond(0, 0, 0, 0); }, all_but({kInit, kPassive, kError})},
      {"NaN quaternion", Fault::InputInvalid, 0, [](TickInput& i) { i.imu.orientation.w() = kNaN; },
       all_but({kInit, kPassive, kError})},
      {"IMU stale", Fault::ImuStale, 0, [](TickInput& i) { i.imu.age_s = 1.0; }, {kAlign, kJoin, kWalk}},
      // Where no result is due, one arrives anyway: an answer to a request that was never made.
      {"policy invalid", Fault::PolicyInvalid, 0,
       [&](TickInput& i) {
         PolicyRequest never;
         never.tick = i.tick - 1;
         if (!i.policy) i.policy = FakePolicy(c).answer(never);
         i.policy->q_target[4] = kNaN;
       },
       {kJoin, kWalk}},
      {"policy late", Fault::PolicyLate, int((s.policy_late_limit - 1) * period),
       [](TickInput& i) { i.policy.reset(); }, {kJoin, kWalk}},
      {"stand-up failed", Fault::StandUpFailed, 0, [&](TickInput& i) { i.joints[7].q += c.stand_error_max + 0.08; },
       {kStandUpLast}},
      {"soft stop", Fault::OperatorStop, 0, [](TickInput& i) { i.command.damping_request = true; }, all},
  };

  for (const FaultCase& f : faults) {
    for (int r = 0; r < kRows; ++r) {
      const std::string where = f.name + " in " + kRowNames[r];
      const size_t t = tick[r];
      Core core(c);
      std::vector<TickOutput> trace;
      for (size_t k = 0; k <= t; ++k) {
        TickInput input = in[k];
        if (k + f.lead >= t) f.edit(input);
        trace.push_back(core.tick(input));
      }
      // Not before T: a condition that must last is not a fault before it has.
      EXPECT_EQ(trace[t - 1].status.state, out[t - 1].status.state) << where << ", tick before";
      const Status& st = trace[t].status;
      if (std::find(f.checked.begin(), f.checked.end(), Row(r)) != f.checked.end()) {
        EXPECT_EQ(st.state, State::Error) << where;
        EXPECT_EQ(st.fault, r == kError ? Fault::MotorFault : f.code) << where;   // Error keeps its first fault
        if (r == kError) { EXPECT_EQ(st.fault_joint, 10) << where; }
        expect_damping(trace[t], where);
      } else {
        EXPECT_EQ(st.state, out[t].status.state) << where;
        EXPECT_EQ(st.fault, Fault::None) << where;
      }
    }
  }

  // INIT_TIMEOUT: only Init has the timer. 5 s after entering Init, on that tick.
  {
    Core core(c);
    const uint32_t timeout = std::lround(c.init_timeout_s / c.dt);
    TickOutput last;
    for (uint32_t k = 0; k < timeout; ++k) {
      TickInput input = healthy_input(c, k);
      input.imu.age_s = 1.0;
      last = core.tick(input);
      if (k + 1 < timeout) { ASSERT_EQ(last.status.state, State::Init) << "tick " << k; }
    }
    EXPECT_EQ(last.status.state, State::Error);
    EXPECT_EQ(last.status.fault, Fault::InitTimeout);
    expect_damping(last, "Init timeout");
  }

  // IK_FAILED: only Stand-up and Sit-down solve IK. No input makes it fail, so the config has a hole on the way.
  const Config hole = ik_hole_config();
  ASSERT_TRUE(ik_reaches(hole, 0) && ik_reaches(hole, 1));
  ASSERT_FALSE(ik_reaches(hole, 0.5));
  // The first tick of a phase of n ticks whose foot height is out of reach; height(j) is tick j's height.
  const auto first_hole = [&](uint32_t n, const std::function<double(uint32_t)>& height) {
    uint32_t j = 0;
    while (j < n && ik_reaches(hole, height(j))) ++j;
    EXPECT_LT(j, n);
    return j;
  };
  const uint32_t ramp = std::lround(hole.gain_ramp_s / hole.dt);
  {
    // Stand-up: gain ramp, no move (the robot starts in the ready pose), then the rise lowers the feet.
    Loop run(hole);
    run.wait(State::Passive);
    run.request(Mode::Stand);
    run.wait(State::StandUp);
    const size_t up = run.outputs.size() - 1;
    const uint32_t n = std::lround(hole.rise_s / hole.dt);
    const uint32_t j = first_hole(n, [&](uint32_t t) { return min_jerk(double(t + 1) / n); });
    run.wait(State::Error);
    EXPECT_EQ(run.outputs.size() - 1, up + ramp + j);
    EXPECT_EQ(run.outputs.back().status.fault, Fault::IkFailed);
    expect_damping(run.outputs.back(), "IK failed in StandUp");
  }
  {
    // Sit-down. A one-tick rise steps over the hole to reach Stand; the sit then passes through it.
    Config jump = hole;
    jump.rise_s = jump.dt;
    Loop run(jump);
    run.wait(State::Passive);
    run.request(Mode::Stand);
    run.wait(State::Stand, 10);
    run.request(Mode::Passive);
    run.wait(State::SitDown);
    const size_t sit = run.outputs.size() - 1;
    const uint32_t n = std::lround(jump.sit_s / jump.dt);
    const uint32_t j = first_hole(n, [&](uint32_t t) { return 1 - min_jerk(double(t + 1) / n); });
    run.wait(State::Error);
    EXPECT_EQ(run.outputs.size() - 1, sit + j);
    EXPECT_EQ(run.outputs.back().status.fault, Fault::IkFailed);
    expect_damping(run.outputs.back(), "IK failed in SitDown");
  }
}
