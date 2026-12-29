#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <utility>

#include "quad_core/core.hpp"
#include "support.hpp"

using namespace quad_core;

namespace {
constexpr uint64_t kTicksPerSeed = 100000;
constexpr uint64_t kSeeds = 10;   // 1 … 10

const char* name(State s) {
  switch (s) {
    case State::Init: return "Init";
    case State::Passive: return "Passive";
    case State::StandUp: return "StandUp";
    case State::Stand: return "Stand";
    case State::AlignJoin: return "AlignJoin";
    case State::Walk: return "Walk";
    case State::Return: return "Return";
    case State::SitDown: return "SitDown";
    case State::Error: return "Error";
  }
  return "?";
}

// The row of ACCEPTANCE.md 2.3 a state change belongs to, or 0 if it is in no row. Entries to Error are told apart
// by the fault they report: INIT_TIMEOUT is T-02 (from Init only), OPERATOR_STOP is T-13, any other fault T-12.
int transition_id(State from, State to, Fault fault) {
  if (to == State::Error) {
    if (fault == Fault::None) return 0;
    if (fault == Fault::InitTimeout) return from == State::Init ? 2 : 0;
    return fault == Fault::OperatorStop ? 13 : 12;
  }
  const std::pair<std::pair<State, State>, int> rows[] = {
      {{State::Init, State::Passive}, 1},     {{State::Passive, State::StandUp}, 3},
      {{State::StandUp, State::Stand}, 4},    {{State::Stand, State::AlignJoin}, 5},
      {{State::Stand, State::SitDown}, 6},    {{State::AlignJoin, State::Stand}, 7},
      {{State::AlignJoin, State::Walk}, 8},   {{State::Walk, State::Return}, 9},
      {{State::Return, State::Stand}, 10},    {{State::SitDown, State::Passive}, 11},
      {{State::Error, State::Init}, 14}};
  for (const auto& [edge, id] : rows)
    if (edge == std::pair{from, to}) return id;
  return 0;
}

struct Outcome {
  std::string failure;                   // the first broken invariant, with its seed and tick; "" if none
  std::map<int, uint64_t> taken;         // T-nn → how often, all seeds
  std::set<std::string> edges;           // "From To" of every state change taken
  std::map<std::string, uint64_t> ticks;   // ticks spent in each state, all seeds
  std::map<int, uint64_t> errors;          // entries to Error by fault code, all seeds
};

// The operator, the plant and the policy are random, but steered: requests mostly come once the robot has settled,
// faults are rare, and on entering Init the inputs sometimes stay missing for up to 8 s (so T-02 happens).
std::string run_seed(uint64_t seed, Outcome& outcome) {
  const Config c = policy_config();
  Core core(c);
  FakePlant plant(c, c.ready_pose);
  std::mt19937_64 rng(seed);
  const auto uniform = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  const auto chance = [&](double p) { return uniform(0, 1) < p; };
  const auto pick = [&](int n) { return int(rng() % uint64_t(n)); };
  std::normal_distribution<double> normal(0.0, 1.0);
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();

  UserCommand command;
  command.velocity_age_s = 0;
  std::optional<std::pair<uint64_t, PolicyOutput>> mail;   // result and the tick it arrives
  enum Kind { kMotor, kBus, kLimit, kVelocity, kOverrun, kNanQ, kInfDq, kFeedback, kMode, kTilt, kQuaternion,
              kNanImu, kImuStale, kPolicyNan, kPolicyGain, kPolicySilent, kPolicyNotReady, kKinds };
  int fault = -1;
  uint64_t fault_until = 0;
  enum Outage { kNoImu, kNoJoint, kNotMotorMode, kPolicyNotReadyOutage, kOutages };
  int outage = -1;
  uint64_t outage_until = 0;
  State state = State::Init;
  int64_t init_from = -1;   // the tick whose output first showed this Init; the Core starts in Init before tick 0
  const int64_t init_timeout = std::lround(c.init_timeout_s / c.dt);
  Mode goal = Mode::Passive;   // the Core's goal, as last reported
  bool entered_init = true;

  for (uint64_t tick = 0; tick < kTicksPerSeed; ++tick) {
    const auto at = [&] {
      return "seed " + std::to_string(seed) + ", tick " + std::to_string(tick) + " (" + name(state) + "): ";
    };
    // The operator.
    command.damping_request = chance(1.0 / 30000);
    command.clear_request = state == State::Error ? chance(1.0 / 300) : chance(1.0 / 5000);
    const Mode rest = state == State::Walk ? Mode::Walk : state == State::Stand ? Mode::Stand : Mode::Passive;
    const bool settled = (state == State::Passive || state == State::Stand || state == State::Walk) && rest == goal;
    if (chance(settled ? 1.0 / 1500 : 1.0 / 2500)) {
      command.goal = chance(0.15) ? goal : Mode((int(goal) + 1 + pick(2)) % 3);
      command.goal_sequence += 1 + pick(3);   // sometimes several requests in one tick: only the last counts
    }
    if (chance(1.0 / 750)) {
      const bool zero = chance(0.3);
      command.vx = zero ? 0 : uniform(-1.2, 1.2) * c.command.vx_max;
      command.vy = zero ? 0 : uniform(-1.2, 1.2) * c.command.vy_max;
      command.wz = zero ? 0 : uniform(-1.2, 1.2) * c.command.wz_max;
      command.velocity_age_s = chance(0.1) ? 1.0 : 0.0;
    }

    // Sensors: the plant plus noise.
    TickInput in = plant.next_input(tick);
    in.command = command;
    for (int i = 0; i < kNumJoints; ++i) {   // a joint cannot be measured beyond its mechanical stop
      in.joints[i].q = std::clamp(in.joints[i].q + 0.003 * normal(rng), c.machine_lower[i], c.machine_upper[i]);
      in.joints[i].dq += 0.05 * normal(rng);
    }
    const Vec3 axis = Vec3(normal(rng), normal(rng), normal(rng)).normalized();
    in.imu.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(0.03 * normal(rng), axis));
    in.imu.orientation.coeffs() *= uniform(0.97, 1.03);
    in.imu.age_s = uniform(0, 0.02);
    in.imu.angular_velocity = 0.2 * Vec3(normal(rng), normal(rng), normal(rng));
    if (mail && mail->first == tick) in.policy = std::exchange(mail, std::nullopt)->second;

    // Missing inputs after entering Init (T-01 waits, T-02 ends the wait).
    if (entered_init && chance(0.35)) {
      outage = pick(kOutages);
      outage_until = tick + uint64_t(uniform(0.2, 8.0) / c.dt);
    }
    entered_init = false;
    if (tick < outage_until) {
      if (outage == kNoImu) in.imu.age_s = 1.0;
      if (outage == kNoJoint) in.joints[pick(kNumJoints)].age_ticks = 50;
      if (outage == kNotMotorMode) in.joints[pick(kNumJoints)].mode = 1;
      if (outage == kPolicyNotReadyOutage) in.policy_ready = false;
    }
    // Rare faults, for a few ticks; some only matter in some states.
    if (tick >= fault_until && chance(1.0 / 15000)) {
      fault = pick(kKinds);
      const bool long_one = fault == kImuStale || fault == kPolicyNotReady;
      fault_until = tick + 1 + pick(fault == kPolicySilent ? 60 : long_one ? 600 : 20);
    }
    if (tick < fault_until) {
      JointFeedback& j = in.joints[pick(kNumJoints)];
      const int i = int(&j - in.joints.data());
      switch (fault) {
        case kMotor: j.fault = 1; break;
        case kBus: in.bus_fault[pick(kNumLegs)] = true; break;
        case kLimit: j.q = chance(0.5) ? c.machine_upper[i] + uniform(0, 1) : c.machine_lower[i] - uniform(0, 1); break;
        case kVelocity: in.joints[3].dq = chance(0.5) ? 30 : -30; break;
        case kOverrun: in.loop_overrun = true; break;
        case kNanQ: j.q = chance(0.5) ? kNaN : kInf; break;
        case kInfDq: j.dq = chance(0.5) ? kNaN : -kInf; break;
        case kFeedback: j.age_ticks = 11 + pick(300); break;   // hold or fault
        case kMode: j.mode = pick(2); break;
        case kTilt: in.imu.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(uniform(1.1, 3.1), axis)); break;
        case kQuaternion: in.imu.orientation.coeffs() *= chance(0.5) ? 0.0 : 1.5; break;
        case kNanImu: in.imu.orientation.w() = kNaN; break;
        case kImuStale: in.imu.age_s = uniform(0.11, 10); break;
        case kPolicyNan: if (in.policy) in.policy->q_target[i] = kNaN; break;
        case kPolicyGain: if (in.policy) in.policy->kp[i] = -1; break;
        case kPolicySilent: in.policy.reset(); break;
        case kPolicyNotReady: in.policy_ready = false; break;
      }
    }

    TickOutput out;
    try {
      out = core.tick(in);
    } catch (const std::exception& e) {
      return at() + "tick() threw " + e.what();
    } catch (...) {
      return at() + "tick() threw";
    }

    // Invariants of every tick (V-05).
    for (int i = 0; i < kNumJoints; ++i) {
      const JointCommand& j = out.joints[i];
      const auto joint = [i] { return "joint " + std::to_string(i); };
      if (!(std::isfinite(j.q) && std::isfinite(j.dq) && std::isfinite(j.tau_ff) && std::isfinite(j.kp) &&
            std::isfinite(j.kd)))
        return at() + joint() + " has a non-finite command";
      if (!(c.machine_lower[i] <= j.q && j.q <= c.machine_upper[i]))
        return at() + joint() + " target " + std::to_string(j.q) + " outside the machine limits";
      if (!(j.kp >= 0 && j.kd >= 0)) return at() + joint() + " has a negative gain";
      const State now = out.status.state;
      if ((now == State::Error || now == State::Init || now == State::Passive) && j.kp != 0)
        return at() + joint() + " kp " + std::to_string(j.kp) + " in " + name(now);
    }
    if (!std::isfinite(out.status.progress)) return at() + "non-finite progress";
    for (const double v : out.status.velocity_command)
      if (!std::isfinite(v)) return at() + "non-finite velocity command";
    if (out.policy_request) {
      // angular_velocity is passed on as measured: the policy makes a non-finite one an invalid result.
      const PolicyRequest& r = *out.policy_request;
      bool finite = r.projected_gravity.allFinite();
      for (const double v : r.velocity_command) finite = finite && std::isfinite(v);
      for (int i = 0; i < kNumJoints; ++i) finite = finite && std::isfinite(r.q[i]) && std::isfinite(r.dq[i]);
      if (!finite) return at() + "non-finite policy request";
    }
    const State next = out.status.state;
    if (next != state) {
      const int id = transition_id(state, next, out.status.fault);
      if (id == 0)
        return at() + "transition " + name(state) + " -> " + name(next) + " (fault " +
               std::to_string(int(out.status.fault)) + ") is in no row of the table";
      // The cause of each transition is on the tick it happens.
      if (id == 14 && !in.command.clear_request) return at() + "left Error without a clear request";
      if (id == 13 && !in.command.damping_request) return at() + "OPERATOR_STOP without a soft stop request";
      // T-02 after exactly init_timeout_s of ticks that began in Init (W-14).
      if (id == 2 && int64_t(tick) - init_from != init_timeout)
        return at() + "INIT_TIMEOUT after " + std::to_string(int64_t(tick) - init_from) + " ticks in Init";
      if (next == State::Init) init_from = int64_t(tick);
      ++outcome.taken[id];
      if (next == State::Error) ++outcome.errors[int(out.status.fault)];
      outcome.edges.insert(std::string(name(state)) + " " + name(next));
      entered_init = next == State::Init;
    }
    state = next;
    goal = out.status.goal;
    ++outcome.ticks[name(state)];

    // The plant follows; the policy answers with targets around its reference pose, now and then one beyond the
    // machine limits, mostly on time, sometimes late or not at all.
    plant.apply(out);
    if (out.policy_request && !chance(0.03)) {
      PolicyOutput r;
      r.request_tick = out.policy_request->tick;
      r.valid = true;
      for (int i = 0; i < kNumJoints; ++i) {
        r.q_target[i] = c.policy.default_pose[i] + 0.15 * normal(rng);
        r.kp[i] = c.policy.kp[i] * uniform(0.8, 1.2);
        r.kd[i] = c.policy.kd[i] * uniform(0.8, 1.2);
        r.action_raw[i] = normal(rng);
      }
      if (chance(0.01)) {
        const int i = pick(kNumJoints);
        r.q_target[i] = chance(0.5) ? c.machine_upper[i] + uniform(0.01, 1) : c.machine_lower[i] - uniform(0.01, 1);
      }
      mail.emplace(r.request_tick + (chance(0.03) ? 2 + pick(3) : c.policy.apply_delay_ticks), r);
    }
  }
  return "";
}

// transitions.txt is written only by a run that passed (no broken invariant, every T-nn taken), so a failed run
// leaves no list behind, not even one from an earlier build.
Outcome run_all() {
  std::remove(QUAD_CORE_TRANSITIONS_FILE);
  Outcome outcome;
  for (uint64_t seed = 1; seed <= kSeeds && outcome.failure.empty(); ++seed) outcome.failure = run_seed(seed, outcome);
  if (outcome.failure.empty() && outcome.taken.size() == 14) {
    std::ofstream file(QUAD_CORE_TRANSITIONS_FILE);   // std::set: sorted
    for (const std::string& edge : outcome.edges) file << edge << '\n';
  }
  return outcome;
}

// Both tests read the one run, whichever of them runs first or alone.
const Outcome& outcome() {
  static const Outcome result = run_all();
  return result;
}
}  // namespace

// V-05: a million ticks of random input keep every output finite and inside the machine limits, the gains
// non-negative (kp 0 in Error, Init and Passive), and every state change in the table.
TEST(CoreRandom, MillionTicksKeepInvariants) {
  EXPECT_EQ(outcome().failure, "");
  uint64_t transitions = 0;
  for (const auto& [id, n] : outcome().taken) transitions += n;
  std::ostringstream counts;
  for (const auto& [id, n] : outcome().taken) counts << " T-" << (id < 10 ? "0" : "") << id << ": " << n;
  RecordProperty("transition_counts", counts.str());
  std::cout << "transitions taken:" << counts.str() << "\nticks per state:";
  for (const auto& [state, n] : outcome().ticks) std::cout << ' ' << state << ' ' << n;
  std::cout << "\nentries to Error by fault code:";
  for (const auto& [fault, n] : outcome().errors) std::cout << ' ' << fault << ": " << n;
  std::cout << '\n';
  EXPECT_GT(transitions, 0u);
}

TEST(CoreRandom, EveryTransitionIsVisited) {
  ASSERT_EQ(outcome().failure, "");
  for (int id = 1; id <= 14; ++id) EXPECT_GT(outcome().taken.count(id), 0u) << "T-" << id << " never taken";
}
