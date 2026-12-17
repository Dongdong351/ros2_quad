#pragma once

#include <array>

#include "control_toolbox/rate_limiter.hpp"
#include "quad_core/config.hpp"

namespace quad_core {

// Limits and rate-limits the user velocity command (vx, vy, wz) with control_toolbox::RateLimiter.
// The constructor throws std::invalid_argument on negative limits (RateLimiter's check); update() is real-time safe.
class CommandFilter {
 public:
  explicit CommandFilter(const CommandLimits& limits);
  // 비활성, 기한 초과, 비유한값이면 목표는 0. 0 쪽으로는 decel_ratio배 빠르게 움직인다.
  std::array<double, 3> update(const UserCommand& command, bool enabled, double dt);
  void reset();

 private:
  double timeout_s_;
  std::array<control_toolbox::RateLimiter<double>, 3> limiters_;
  std::array<double, 3> output_{};
};

}  // namespace quad_core
