#pragma once

#include <array>

#include "quad_core/config.hpp"

namespace quad_core {

// Limits and rate-limits the user velocity command (vx, vy, wz).
// Real-time safe: no allocation, no exceptions, no locks.
class CommandFilter {
 public:
  explicit CommandFilter(const CommandLimits& limits);
  // 비활성, 기한 초과, 비유한값이면 목표는 0. 목표의 절댓값이 줄면 decel_ratio배 빠르게 움직인다.
  std::array<double, 3> update(const UserCommand& command, bool enabled, double dt);
  void reset();

 private:
  CommandLimits limits_;
  std::array<double, 3> output_{};
};

}  // namespace quad_core
