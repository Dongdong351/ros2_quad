#include "quad_core/command_filter.hpp"

#include <algorithm>
#include <cmath>

namespace quad_core {

CommandFilter::CommandFilter(const CommandLimits& limits) : limits_(limits) {}

std::array<double, 3> CommandFilter::update(const UserCommand& command, bool enabled, double dt) {
  std::array<double, 3> target{command.vx, command.vy, command.wz};
  const bool finite = std::isfinite(target[0]) && std::isfinite(target[1]) && std::isfinite(target[2]);
  // Written as !(age <= timeout) so that a NaN age counts as timed out.
  if (!enabled || !(command.velocity_age_s <= limits_.timeout_s) || !finite) target = {};

  const std::array<double, 3> max{limits_.vx_max, limits_.vy_max, limits_.wz_max};
  const std::array<double, 3> accel{limits_.vx_accel, limits_.vy_accel, limits_.wz_accel};
  for (int i = 0; i < 3; ++i) {
    const double goal = std::clamp(target[i], -max[i], max[i]);
    const double rate = std::abs(goal) < std::abs(output_[i]) ? accel[i] * limits_.decel_ratio : accel[i];
    const double step = rate * dt;
    const double error = goal - output_[i];
    // Land exactly on the goal instead of adding a rounded remainder.
    output_[i] = std::abs(error) <= step ? goal : output_[i] + std::copysign(step, error);
  }
  return output_;
}

void CommandFilter::reset() { output_ = {}; }

}  // namespace quad_core
