#pragma once

#include <cstdint>

#include "quad_core/config.hpp"

namespace quad_core {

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

}  // namespace quad_core
