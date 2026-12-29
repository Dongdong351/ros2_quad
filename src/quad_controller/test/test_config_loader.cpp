#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "quad_controller/config_loader.hpp"
#include "quad_controller/quad_controller.hpp"
#include "rclcpp/rclcpp.hpp"

using quad_core::Config;
using quad_core::default_config;

namespace {

class ConfigLoader : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // Parameters reach the node the way the controller manager passes them: as overrides, on top of the node
  // options QuadController asks the controller manager for.
  static std::shared_ptr<rclcpp::Node> node(const std::vector<rclcpp::Parameter>& overrides,
                                            const std::vector<std::string>& arguments = {}) {
    return std::make_shared<rclcpp::Node>(
        "quad_controller", quad_controller::QuadController()
                               .define_custom_node_options()
                               .parameter_overrides(overrides)
                               .arguments(arguments)
                               .start_parameter_services(false)
                               .start_parameter_event_publisher(false)
                               .enable_rosout(false));
  }
  static Config load(const std::shared_ptr<rclcpp::Node>& n) {
    return quad_controller::load_config(n->get_node_parameters_interface());
  }
};

// A new Config field must be added to load_config, quad_core.yaml and the comparison below.
static_assert(sizeof(Config) == 2144, "Config changed: update load_config, quad_core.yaml and expect_same_config");

void expect_same_vec(const quad_core::Vec3& a, const quad_core::Vec3& b) { EXPECT_EQ(a, b); }

void expect_same_config(const Config& a, const Config& b) {
  EXPECT_EQ(a.dt, b.dt);
  for (int leg = 0; leg < quad_core::kNumLegs; ++leg) {
    const auto &x = a.legs[leg], &y = b.legs[leg];
    expect_same_vec(x.roll_origin, y.roll_origin); expect_same_vec(x.roll_axis, y.roll_axis);
    expect_same_vec(x.pitch_origin, y.pitch_origin); expect_same_vec(x.pitch_axis, y.pitch_axis);
    expect_same_vec(x.knee_origin, y.knee_origin); expect_same_vec(x.knee_axis, y.knee_axis);
    expect_same_vec(x.foot_offset, y.foot_offset); EXPECT_EQ(x.knee_sign, y.knee_sign);
  }
  EXPECT_EQ(a.joint_lower, b.joint_lower);
  EXPECT_EQ(a.joint_upper, b.joint_upper);
  EXPECT_EQ(a.machine_lower, b.machine_lower);
  EXPECT_EQ(a.machine_upper, b.machine_upper);
  EXPECT_EQ(a.joint_velocity_limit, b.joint_velocity_limit);
  EXPECT_EQ(a.stand_kp, b.stand_kp);
  EXPECT_EQ(a.stand_kd, b.stand_kd);
  EXPECT_EQ(a.damping_kd, b.damping_kd);
  EXPECT_EQ(a.ready_pose, b.ready_pose);
  EXPECT_EQ(a.stand_drop, b.stand_drop);
  EXPECT_EQ(a.stand_shift_x, b.stand_shift_x);
  EXPECT_EQ(a.stand_shift_y, b.stand_shift_y);
  EXPECT_EQ(a.stand_error_max, b.stand_error_max);
  EXPECT_EQ(a.ready_max_velocity, b.ready_max_velocity);
  EXPECT_EQ(a.ready_max_acceleration, b.ready_max_acceleration);
  EXPECT_EQ(a.align_max_velocity, b.align_max_velocity);
  EXPECT_EQ(a.align_max_acceleration, b.align_max_acceleration);
  EXPECT_EQ(a.gain_ramp_s, b.gain_ramp_s);
  EXPECT_EQ(a.rise_s, b.rise_s);
  EXPECT_EQ(a.sit_s, b.sit_s);
  EXPECT_EQ(a.join_s, b.join_s);
  EXPECT_EQ(a.return_s, b.return_s);
  EXPECT_EQ(a.walk_settle_s, b.walk_settle_s);
  EXPECT_EQ(a.init_hold_s, b.init_hold_s);
  EXPECT_EQ(a.init_timeout_s, b.init_timeout_s);
  EXPECT_EQ(a.command.vx_max, b.command.vx_max);
  EXPECT_EQ(a.command.vy_max, b.command.vy_max);
  EXPECT_EQ(a.command.wz_max, b.command.wz_max);
  EXPECT_EQ(a.command.vx_accel, b.command.vx_accel);
  EXPECT_EQ(a.command.vy_accel, b.command.vy_accel);
  EXPECT_EQ(a.command.wz_accel, b.command.wz_accel);
  EXPECT_EQ(a.command.decel_ratio, b.command.decel_ratio);
  EXPECT_EQ(a.command.timeout_s, b.command.timeout_s);
  EXPECT_EQ(a.safety.feedback_hold_ticks, b.safety.feedback_hold_ticks);
  EXPECT_EQ(a.safety.feedback_hold_release_s, b.safety.feedback_hold_release_s);
  EXPECT_EQ(a.safety.feedback_age_limit_ticks, b.safety.feedback_age_limit_ticks);
  EXPECT_EQ(a.safety.imu_stale_s, b.safety.imu_stale_s);
  EXPECT_EQ(a.safety.tilt_gravity_z_max, b.safety.tilt_gravity_z_max);
  EXPECT_EQ(a.safety.policy_late_limit, b.safety.policy_late_limit);
  EXPECT_EQ(a.safety.loop_overrun_limit, b.safety.loop_overrun_limit);
  EXPECT_EQ(a.safety.joint_velocity_limit_ticks, b.safety.joint_velocity_limit_ticks);
  EXPECT_EQ(a.safety.clear_velocity_threshold, b.safety.clear_velocity_threshold);
  EXPECT_EQ(a.safety.settle_window_s, b.safety.settle_window_s);
  EXPECT_EQ(a.policy.enabled, b.policy.enabled);
  EXPECT_EQ(a.policy.period_ticks, b.policy.period_ticks);
  EXPECT_EQ(a.policy.apply_delay_ticks, b.policy.apply_delay_ticks);
  EXPECT_EQ(a.policy.default_pose, b.policy.default_pose);
  EXPECT_EQ(a.policy.kp, b.policy.kp);
  EXPECT_EQ(a.policy.kd, b.policy.kd);
}

// Expects load_config to throw std::invalid_argument whose message names the parameter.
void expect_rejected(const std::shared_ptr<rclcpp::Node>& n, const std::string& name) {
  try {
    quad_controller::load_config(n->get_node_parameters_interface());
    ADD_FAILURE() << name << ": no exception";
  } catch (const std::invalid_argument& e) {
    EXPECT_NE(std::string(e.what()).find(name), std::string::npos) << e.what();
  }
}

}  // namespace

TEST_F(ConfigLoader, UndeclaredParametersFallBackToDefaults) {
  expect_same_config(load(node({})), default_config());
}

TEST_F(ConfigLoader, OverridesScalarAndArrayFields) {
  const std::vector<double> kp = {101, 102, 103, 104, 105, 106, 107, 108, 109, 110, 111, 112};
  const Config c = load(node({{"join_s", 2.0}, {"stand_kp", kp}, {"command.vx_max", 0.3},
                              {"safety.loop_overrun_limit", 7}, {"walk_settle_s", 0.8},
                              {"safety.joint_velocity_limit_ticks", 4}}));
  EXPECT_EQ(c.join_s, 2.0);
  EXPECT_EQ(c.walk_settle_s, 0.8);
  for (int i = 0; i < quad_core::kNumJoints; ++i) EXPECT_EQ(c.stand_kp[i], kp[i]);
  EXPECT_EQ(c.command.vx_max, 0.3);
  EXPECT_EQ(c.safety.loop_overrun_limit, 7u);
  EXPECT_EQ(c.safety.joint_velocity_limit_ticks, 4u);

  Config expected = default_config();   // nothing else moved
  expected.join_s = c.join_s; expected.stand_kp = c.stand_kp; expected.command.vx_max = c.command.vx_max;
  expected.safety.loop_overrun_limit = c.safety.loop_overrun_limit;
  expected.safety.joint_velocity_limit_ticks = c.safety.joint_velocity_limit_ticks;
  expected.walk_settle_s = c.walk_settle_s;
  expect_same_config(c, expected);
}

TEST_F(ConfigLoader, WrongArrayLengthThrows) {
  expect_rejected(node({{"stand_kp", std::vector<double>(11, 100.0)}}), "stand_kp");
}

TEST_F(ConfigLoader, IntegersAreAcceptedForDoubles) {   // YAML `5` instead of `5.0`
  const Config c = load(node({{"rise_s", 5}, {"damping_kd", std::vector<int64_t>(12, 3)}}));
  EXPECT_EQ(c.rise_s, 5.0);
  for (double kd : c.damping_kd) EXPECT_EQ(kd, 3.0);
}

TEST_F(ConfigLoader, WrongTypeThrows) {
  expect_rejected(node({{"join_s", "fast"}}), "join_s");
  expect_rejected(node({{"stand_kd", true}}), "stand_kd");
  expect_rejected(node({{"safety.policy_late_limit", 2.5}}), "safety.policy_late_limit");
  expect_rejected(node({{"safety.feedback_age_limit_ticks", -1}}), "safety.feedback_age_limit_ticks");
  expect_rejected(node({{"safety.loop_overrun_limit", int64_t{1} << 32}}), "safety.loop_overrun_limit");
}

TEST_F(ConfigLoader, QuadCoreYamlEqualsDefaultConfig) {
  const auto n = node({}, {"--ros-args", "--params-file", QUAD_CORE_YAML});
  ASSERT_TRUE(n->has_parameter("join_s")) << "quad_core.yaml was not loaded: " << QUAD_CORE_YAML;
  expect_same_config(load(n), default_config());

  // Every entry of the file is a parameter load_config reads (a misspelled key would be silently ignored),
  // and the file has one entry per loaded Config field.
  std::vector<std::string> names = n->list_parameters({}, 0).names;
  for (const auto& builtin : node({})->list_parameters({}, 0).names) std::erase(names, builtin);
  EXPECT_EQ(names.size(), 44u);
  for (const auto& name : names) expect_rejected(node({{name, "wrong type"}}), name);
}

TEST(UsePolicy, SpeedLimitsAreTheSmallerOfConfigAndSpec) {
  quad_policy::Spec spec;
  spec.policy_period_ticks = 10;
  spec.default_pose.fill(0.1);
  spec.kp.fill(60);
  spec.kd.fill(2);
  spec.command_limits = {0.4, 0.4, 0.5};
  Config c = default_config();
  c.command.vx_max = 0.2;   // lowered in quad_core.yaml for a first walk
  c.command.vy_max = 0.4;   // equal
  c.command.wz_max = 0.8;   // above the policy's range
  quad_controller::use_policy(c, spec);
  EXPECT_EQ(c.command.vx_max, 0.2);
  EXPECT_EQ(c.command.vy_max, 0.4);
  EXPECT_EQ(c.command.wz_max, 0.5);
  EXPECT_TRUE(c.policy.enabled);
  EXPECT_EQ(c.policy.period_ticks, 10);
  for (int i = 0; i < quad_core::kNumJoints; ++i) {
    EXPECT_EQ(c.policy.default_pose[i], 0.1);
    EXPECT_EQ(c.policy.kp[i], 60);
    EXPECT_EQ(c.policy.kd[i], 2);
  }
}
