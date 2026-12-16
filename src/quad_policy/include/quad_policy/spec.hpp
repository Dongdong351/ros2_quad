#pragma once

#include <array>
#include <filesystem>
#include <optional>
#include <string>

namespace quad_policy {

inline constexpr int kObsTermDim = 45, kActionDim = 12;

// Model spec YAML (DESIGN.md 12.4). Joint arrays: [FL, FR, RL, RR] x [hip_roll, hip_pitch, knee_pitch].
struct Spec {
  std::string name; std::filesystem::path model_file; std::string sha256;
  int policy_period_ticks{10}; int history_length{10};
  double observation_clip{}, angular_velocity_scale{}, joint_velocity_scale{}, command_deadzone_xy{};
  double action_scale{}, action_clip{};
  std::array<double, 12> default_pose{}, joint_lower{}, joint_upper{}, kp{}, kd{};
  std::array<double, 3> command_limits{};
};

// Never throws. On failure returns nullopt and, if error is given, names the bad field.
// model_file is kept as written; load_policy resolves a relative one against the policy package directory.
std::optional<Spec> load_spec(const std::filesystem::path& yaml_path, std::string* error);

}  // namespace quad_policy
