#pragma once

#include <cstdint>
#include <limits>
#include <optional>

#include "quad_core/config.hpp"

namespace quad_core {

// c14 정책 규격의 기준 자세와 게인(작업 17)
inline Config policy_config(int apply_delay_ticks = 1) {
  Config c = default_config();
  c.policy.enabled = true;
  c.policy.apply_delay_ticks = apply_delay_ticks;
  c.policy.default_pose = {0.0, -0.8, 0.4, 0.0, 0.8, -0.4, 0.0, -0.8, 0.4, 0.0, 0.8, -0.4};
  c.policy.kp = {60, 85, 80, 60, 85, 80, 60, 85, 80, 60, 85, 80};
  c.policy.kd = {3.5, 2.2, 2.2, 3.5, 2.2, 2.2, 3.5, 2.2, 2.2, 3.5, 2.2, 2.2};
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

}  // namespace quad_core
