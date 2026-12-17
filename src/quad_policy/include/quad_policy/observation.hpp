#pragma once

#include <array>
#include <span>
#include <vector>

#include "quad_policy/spec.hpp"

namespace quad_policy {

// One policy step of raw inputs. velocity_command is before the dead zone.
struct Sample { std::array<double, 3> angular_velocity{}, projected_gravity{}, velocity_command{};
                std::array<double, 12> q{}, dq{}; };

// The command the policy sees: x and y become 0 when |(x, y)| <= deadzone_xy, yaw is kept.
std::array<double, 3> apply_command_deadzone(std::array<double, 3> command, double deadzone_xy);

// Policy input history (DESIGN.md 12.3): term-major, oldest step first inside each term.
// push() does not allocate; the buffer is sized at construction.
class ObservationBuilder {
 public:
  explicit ObservationBuilder(const Spec& spec);
  void reset();                                              // 다음 push가 이력 전체를 채운다
  // last_action: the previous action after clipping to ±action_clip, before scaling.
  void push(const Sample& sample, const std::array<float, 12>& last_action);
  std::span<const float> flat() const;                       // 길이 45 × history_length

 private:
  Spec spec_;
  std::vector<float> flat_;
  bool fill_{true};
};

}  // namespace quad_policy
