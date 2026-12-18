#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "quad_core/config.hpp"

namespace quad_core {

// 배포 모델 s92d의 기준 자세와 게인(quad_bringup/config/policy/moe_s92d_65206.yaml)
inline Config policy_config(int apply_delay_ticks = 1) {
  Config c = default_config();
  c.policy.enabled = true;
  c.policy.apply_delay_ticks = apply_delay_ticks;
  c.policy.default_pose = {0.0, -0.6, 0.3, 0.0, 0.6, -0.3, 0.0, -0.6, 0.3, 0.0, 0.6, -0.3};
  c.policy.kp = {60, 85, 70, 60, 85, 70, 60, 85, 70, 60, 85, 70};
  c.policy.kd = {3.5, 3.0, 3.0, 3.5, 3.0, 3.0, 3.5, 3.0, 3.0, 3.5, 3.0, 3.0};
  return c;
}

// 관절은 준비 자세, 속도 0, 모드 2, 나이 0. IMU는 수평, 나이 0.
inline TickInput healthy_input(const Config& config, uint64_t tick) {
  TickInput input;
  input.tick = tick;
  for (int i = 0; i < kNumJoints; ++i) {
    input.joints[i].q = config.ready_pose[i];
    input.joints[i].mode = 2;
  }
  return input;
}

// 이상적인 가짜 기구: kp > 0인 관절은 다음 틱에 명령 q가 되고, kp == 0인 관절은 그대로다. 속도는 틱 사이 차분이다.
struct FakePlant {
  FakePlant(const Config& config, const JointArray& q0) : config(config), q(q0) {}
  void apply(const TickOutput& output) {
    for (int i = 0; i < kNumJoints; ++i) {
      const double next = output.joints[i].kp > 0 ? output.joints[i].q : q[i];
      dq[i] = (next - q[i]) / config.dt;
      q[i] = next;
    }
  }
  TickInput next_input(uint64_t tick) const {
    TickInput input = healthy_input(config, tick);
    for (int i = 0; i < kNumJoints; ++i) {
      input.joints[i].q = q[i];
      input.joints[i].dq = dq[i];
    }
    return input;
  }

  Config config;
  JointArray q{}, dq{};
};

// 가짜 정책: 기본은 q_target = 기준 자세, 게인 = 설정값, valid = true. 시험이 Rig로 배달한다:
// 요청 틱 k의 결과는 틱 k + delay_ticks의 입력에 실린다. silent면 답하지 않는다.
struct FakePolicy {
  explicit FakePolicy(const Config& config)
      : q_target(config.policy.default_pose), kp(config.policy.kp), kd(config.policy.kd) {}
  std::optional<PolicyOutput> answer(const PolicyRequest& request) const {
    if (silent) return std::nullopt;
    PolicyOutput out;
    out.request_tick = request.tick;
    out.q_target = q_target;
    out.kp = kp;
    out.kd = kd;
    out.valid = true;
    if (produce_nan) out.q_target[4] = std::numeric_limits<double>::quiet_NaN();
    return out;
  }

  JointArray q_target{}, kp{}, kd{};
  bool produce_nan{};
  int delay_ticks{1};
  bool silent{};
};

// V-06: the first tick of an output trace (trace[k] is tick k) where a target angle or a gain changes faster than the
// config allows in that tick's phase, or "" if there is none. Phases are told by the state and the phase times:
//  - the ready move (Stand-up between gain ramp and rise) and the align move (Align·Join until it first reaches the
//    reference pose): |Δq| <= max_velocity · dt and |Δ²q| <= max_acceleration · dt²;
//  - the gain ramps (first gain_ramp_s of Stand-up, last gain_ramp_s of Sit-down): linear, kp and kd change by
//    (end − start) / ramp ticks;
//  - the join and the return blend the gains with min_jerk (slope at most 1.875) over join_s and return_s; blend_kp
//    changes kp by at most |a − b| · max(a, b) / min(a, b) per unit of blend;
//  - elsewhere the gains do not change, except in Walk, where the policy sets them (bound 0.01 · stand gains, as before).
// The rise, the sit, the join and the return targets and Walk have only a time in the config, no speed limit: there
// |Δq| <= 0.01 rad, the bound used so far. Error is not checked: it drops the gains at once, on purpose.
inline std::string first_jump(const std::vector<TickOutput>& trace, const Config& c) {
  const auto ticks = [&](double seconds) { return size_t(std::lround(seconds / c.dt)); };
  const size_t ramp = ticks(c.gain_ramp_s), rise = ticks(c.rise_s), sit = ticks(c.sit_s);
  const auto kp_blend = [](double a, double b, double weight_step) {
    return weight_step * std::abs(a - b) * (a > 0 && b > 0 ? std::max(a, b) / std::min(a, b) : 1.0);
  };
  size_t first = 0, last = 0;   // the run of ticks in the current state
  bool moving = false;          // Align·Join: still in the pose move
  for (size_t k = 0; k < trace.size(); ++k) {
    const State state = trace[k].status.state;
    if (k == 0 || state != trace[k - 1].status.state) {
      first = last = k;
      while (last + 1 < trace.size() && trace[last + 1].status.state == state) ++last;
      moving = state == State::AlignJoin;
    }
    if (k == 0 || state == State::Error) continue;
    const size_t j = k - first, length = last - first + 1;
    double dq = 0.01, ddq = -1;   // -1: no acceleration limit
    JointArray dkp{}, dkd{};
    const auto gain_ramp = [&] {
      for (int i = 0; i < kNumJoints; ++i) {
        dkp[i] = c.stand_kp[i] / ramp;
        dkd[i] = std::abs(c.stand_kd[i] - c.damping_kd[i]) / ramp;
      }
    };
    // A min_jerk blend over `seconds` from the gains of tick `from` to the gains of tick `to`.
    const auto blend = [&](double seconds, const TickOutput& from, const TickOutput& to) {
      const double w = 1.875 / ticks(seconds);
      for (int i = 0; i < kNumJoints; ++i) {
        dkp[i] = kp_blend(from.joints[i].kp, to.joints[i].kp, w);
        dkd[i] = w * std::abs(from.joints[i].kd - to.joints[i].kd);
      }
    };
    switch (state) {
      case State::StandUp:
        if (j < ramp) {
          gain_ramp();
        } else if (j + rise < length) {
          dq = c.ready_max_velocity * c.dt;
          ddq = c.ready_max_acceleration * c.dt * c.dt;
        }
        break;
      case State::SitDown:
        if (j >= sit) gain_ramp();
        break;
      case State::AlignJoin:
        if (moving) {
          dq = c.align_max_velocity * c.dt;
          ddq = c.align_max_acceleration * c.dt * c.dt;
          bool reached = true;
          for (int i = 0; i < kNumJoints; ++i) reached = reached && trace[k].joints[i].q == c.policy.default_pose[i];
          moving = !reached;
        } else {
          blend(c.join_s, trace[first - 1], trace[last]);
        }
        break;
      case State::Return:
        blend(c.return_s, trace[first - 1], trace[last]);
        break;
      case State::Walk:
        for (int i = 0; i < kNumJoints; ++i) {
          dkp[i] = 0.01 * c.stand_kp[i];
          dkd[i] = 0.01 * c.stand_kd[i];
        }
        break;
      default:
        break;
    }
    for (int i = 0; i < kNumJoints; ++i) {
      const JointCommand &a = trace[k - 1].joints[i], &b = trace[k].joints[i];
      const auto at = [&] {
        return "tick " + std::to_string(k) + " (state " + std::to_string(int(state)) + ", " + std::to_string(j) +
               " ticks in), joint " + std::to_string(i) + ": ";
      };
      if (!(std::abs(b.q - a.q) <= dq + 1e-12))
        return at() + "target moved " + std::to_string(std::abs(b.q - a.q)) + " > " + std::to_string(dq);
      if (ddq >= 0 && k >= 2) {
        const double accel = std::abs(b.q - 2 * a.q + trace[k - 2].joints[i].q);
        if (!(accel <= ddq + 1e-12))
          return at() + "target accelerated " + std::to_string(accel) + " > " + std::to_string(ddq);
      }
      if (!(std::abs(b.kp - a.kp) <= dkp[i] + 1e-9))
        return at() + "kp changed " + std::to_string(std::abs(b.kp - a.kp)) + " > " + std::to_string(dkp[i]);
      if (!(std::abs(b.kd - a.kd) <= dkd[i] + 1e-9))
        return at() + "kd changed " + std::to_string(std::abs(b.kd - a.kd)) + " > " + std::to_string(dkd[i]);
    }
  }
  return "";
}

}  // namespace quad_core
