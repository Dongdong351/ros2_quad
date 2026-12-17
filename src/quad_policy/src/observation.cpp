#include "quad_policy/observation.hpp"

#include <algorithm>
#include <cmath>

namespace quad_policy {
namespace {
// Per-step terms: angular velocity, projected gravity, velocity command, q - default_pose, dq, last action.
constexpr std::array<int, 6> kTermSize{3, 3, 3, 12, 12, 12};
}  // namespace

std::array<double, 3> apply_command_deadzone(std::array<double, 3> command, double deadzone_xy) {
  if (std::hypot(command[0], command[1]) <= deadzone_xy) command[0] = command[1] = 0;
  return command;
}

ObservationBuilder::ObservationBuilder(const Spec& spec)
    : spec_(spec), flat_(std::size_t(kObsTermDim) * std::max(spec.history_length, 0)) {}

void ObservationBuilder::reset() { fill_ = true; }

void ObservationBuilder::push(const Sample& s, const std::array<float, 12>& last_action) {
  const std::array<double, 3> command = apply_command_deadzone(s.velocity_command, spec_.command_deadzone_xy);

  std::array<float, kObsTermDim> frame;
  std::size_t k = 0;
  const auto add = [&](double value, double scale) {   // clip first, then scale
    frame[k++] = float(std::clamp(value, -spec_.observation_clip, spec_.observation_clip) * scale);
  };
  for (double v : s.angular_velocity) add(v, spec_.angular_velocity_scale);
  for (double v : s.projected_gravity) add(v, 1);
  for (double v : command) add(v, 1);
  for (int i = 0; i < kActionDim; ++i) add(s.q[i] - spec_.default_pose[i], 1);
  for (double v : s.dq) add(v, spec_.joint_velocity_scale);
  for (float v : last_action) add(v, 1);

  // Term-major history; inside a term the oldest step comes first.
  const int history = spec_.history_length;
  if (history <= 0) return;   // only a spec that load_spec would reject
  float* term = flat_.data();
  const float* src = frame.data();
  for (const int size : kTermSize) {
    if (fill_) {
      for (int step = 0; step < history; ++step) std::copy_n(src, size, term + step * size);
    } else {
      std::copy(term + size, term + history * size, term);
      std::copy_n(src, size, term + (history - 1) * size);
    }
    term += history * size;
    src += size;
  }
  fill_ = false;
}

std::span<const float> ObservationBuilder::flat() const { return flat_; }

}  // namespace quad_policy
