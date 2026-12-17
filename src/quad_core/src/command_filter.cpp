#include "quad_core/command_filter.hpp"

#include <cmath>

namespace quad_core {

namespace {
// Decelerating (towards 0) is decel_ratio times faster than accelerating; RateLimiter tells them apart by the sign
// of the previous value.
control_toolbox::RateLimiter<double> limiter(double max, double accel, double decel_ratio) {
  return {-max, max, -accel, accel, -decel_ratio * accel, decel_ratio * accel};
}
}  // namespace

CommandFilter::CommandFilter(const CommandLimits& limits)
    : timeout_s_(limits.timeout_s),
      limiters_{limiter(limits.vx_max, limits.vx_accel, limits.decel_ratio),
                limiter(limits.vy_max, limits.vy_accel, limits.decel_ratio),
                limiter(limits.wz_max, limits.wz_accel, limits.decel_ratio)} {}

std::array<double, 3> CommandFilter::update(const UserCommand& command, bool enabled, double dt) {
  std::array<double, 3> target{command.vx, command.vy, command.wz};
  const bool finite = std::isfinite(target[0]) && std::isfinite(target[1]) && std::isfinite(target[2]);
  // Before the limiter, which passes a NaN through. Written as !(age <= timeout) so that a NaN age counts as timed out.
  if (!enabled || !(command.velocity_age_s <= timeout_s_) || !finite) target = {};
  for (int i = 0; i < 3; ++i) {
    limiters_[i].limit(target[i], output_[i], output_[i], dt);
    output_[i] = target[i];
  }
  return output_;
}

void CommandFilter::reset() { output_ = {}; }

}  // namespace quad_core
