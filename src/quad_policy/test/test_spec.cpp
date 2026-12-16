#include <gtest/gtest.h>

#include <fstream>
#include <string>

#include "quad_policy/spec.hpp"
#include "support.hpp"

namespace fs = std::filesystem;
using nlohmann::json;
using namespace quad_policy;

namespace {

// The c14 YAML with the line that starts with `key:` replaced (removed if replacement is empty), in a temp file.
fs::path edited_yaml(const std::string& key, const std::string& replacement) {
  static int count = 0;
  std::ifstream in(QUAD_POLICY_YAML);
  std::string text, line;
  bool found = false;
  while (std::getline(in, line)) {
    if (line.rfind(key + ":", 0) == 0) {
      found = true;
      if (!replacement.empty()) text += replacement + "\n";
    } else {
      text += line + "\n";
    }
  }
  EXPECT_TRUE(found) << key;
  const fs::path path = fs::path(::testing::TempDir()) / ("quad_policy_spec_" + std::to_string(count++) + ".yaml");
  std::ofstream(path) << text;
  return path;
}

}  // namespace

TEST(Spec, LoadsC14AndMatchesFixtureContract) {
  std::string error;
  const auto spec = load_spec(QUAD_POLICY_YAML, &error);
  ASSERT_TRUE(spec) << error;
  const json& c = reference()["contract"]["real_controller_config"];
  const json& obs = c["observation"];

  EXPECT_EQ(spec->name, "moe_c14_20968");
  EXPECT_EQ(spec->model_file, fs::path(QUAD_POLICY_YAML).parent_path() / "policy.pt");
  EXPECT_EQ(spec->sha256, "");
  EXPECT_EQ(c["joint_names"], json({"FL_hip_roll", "FL_hip_pitch", "FL_knee_pitch", "FR_hip_roll", "FR_hip_pitch",
                                    "FR_knee_pitch", "RL_hip_roll", "RL_hip_pitch", "RL_knee_pitch", "RR_hip_roll",
                                    "RR_hip_pitch", "RR_knee_pitch"}));
  EXPECT_DOUBLE_EQ(spec->policy_period_ticks * 0.002, 1.0 / c["policy_hz"].get<double>());   // 500 Hz loop

  EXPECT_EQ(spec->history_length, obs["history_frames"]);
  EXPECT_EQ(spec->history_length * kObsTermDim, reference()["contract"]["policy_contract"]["input_dim"]);
  EXPECT_EQ(obs["layout"], "term-major, oldest-to-newest");
  EXPECT_EQ(obs["frame_term_sizes"], json({3, 3, 3, 12, 12, 12}));
  EXPECT_EQ(obs["scales"], json({spec->angular_velocity_scale, 1.0, 1.0, 1.0, spec->joint_velocity_scale, 1.0}));
  EXPECT_EQ(spec->observation_clip, obs["raw_clip_abs_before_scaling"]);

  const json& deadzone = c["command_deadzone"];
  EXPECT_EQ(spec->command_deadzone_xy, deadzone["threshold_m_s"]);
  EXPECT_EQ(deadzone["metric"], "l2");
  EXPECT_EQ(deadzone["inclusive"], true);
  EXPECT_EQ(deadzone["preserve_yaw"], true);

  EXPECT_EQ(spec->action_clip, c["action_clip_abs"]);
  EXPECT_EQ(spec->action_scale, c["action_scale"]);
  EXPECT_EQ(json(spec->default_pose), c["default_joint_pos_rad"]);
  EXPECT_EQ(json(spec->joint_lower), c["joint_lower_rad"]);
  EXPECT_EQ(json(spec->joint_upper), c["joint_upper_rad"]);
  EXPECT_EQ(json(spec->kp), c["kp_nm_per_rad"]);
  EXPECT_EQ(json(spec->kd), c["kd_nm_s_per_rad"]);
}

TEST(Spec, MissingFieldFails) {
  std::string error;
  EXPECT_EQ(load_spec(edited_yaml("default_pose", ""), &error), std::nullopt);
  EXPECT_NE(error.find("default_pose"), std::string::npos) << error;
}

TEST(Spec, WrongArrayLengthFails) {
  std::string error;
  EXPECT_EQ(load_spec(edited_yaml("kp", "kp: [60, 85, 80, 60, 85, 80, 60, 85, 80, 60, 85]"), &error), std::nullopt);
  EXPECT_NE(error.find("kp"), std::string::npos) << error;
}

TEST(Spec, MissingFileFails) {
  std::string error;
  std::optional<Spec> spec;
  EXPECT_NO_THROW(spec = load_spec("/nonexistent/quad_policy/spec.yaml", &error));
  EXPECT_EQ(spec, std::nullopt);
  EXPECT_FALSE(error.empty());
  EXPECT_NO_THROW(spec = load_spec("/nonexistent/quad_policy/spec.yaml", nullptr));
}

TEST(Spec, RejectsBadValues) {
  const std::string obs = "observation: { clip: 100.0, angular_velocity_scale: 0.25, joint_velocity_scale: 0.05, ";
  const struct { const char* key; std::string line; const char* field; } cases[] = {
      {"history_length", "history_length: 0", "history_length"},
      {"history_length", "history_length: 10.5", "history_length"},
      {"policy_period_ticks", "policy_period_ticks: -1", "policy_period_ticks"},
      {"observation", obs + "command_deadzone_xy: .nan }", "observation.command_deadzone_xy"},
      {"observation", "observation: { clip: 100.0 }", "observation.angular_velocity_scale"},
      {"action", "action: { scale: 0.0, clip: 100.0 }", "action.scale"},
      {"action", "action: { scale: 0.25, clip: .inf }", "action.clip"},
      {"joint_lower", "joint_lower: [0.5, -1.8, 0.05, -0.46, -1.2, -1.57, -0.46, -1.8, 0.05, -0.38, -1.2, -1.57]",
       "joint_lower"},
      {"kd", "kd: [3.5, 2.2, 2.2, 3.5, 2.2, 2.2, 3.5, 2.2, 2.2, 3.5, 2.2, x]", "kd"},
      {"command_limits", "command_limits: [0.4, 0.4, -0.5]", "command_limits"},
      {"name", "name: [a, b]", "name"},
  };
  for (const auto& c : cases) {
    std::string error;
    EXPECT_EQ(load_spec(edited_yaml(c.key, c.line), &error), std::nullopt) << c.line;
    EXPECT_NE(error.find(c.field), std::string::npos) << c.line << " -> " << error;
  }
}
