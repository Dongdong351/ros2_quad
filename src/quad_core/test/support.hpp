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

}  // namespace quad_core
