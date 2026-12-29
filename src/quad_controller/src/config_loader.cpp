#include "quad_controller/config_loader.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/parameter.hpp"

namespace quad_controller {

namespace {

using Params = rclcpp::node_interfaces::NodeParametersInterface;

[[noreturn]] void reject(const std::string& name, const std::string& why) {
  throw std::invalid_argument("parameter '" + name + "': " + why);
}

void read(Params& params, const std::string& name, double& out) {
  if (!params.has_parameter(name)) return;
  const rclcpp::Parameter p = params.get_parameter(name);
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) out = p.as_double();
  else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) out = static_cast<double>(p.as_int());
  else reject(name, "expected a number, got " + p.get_type_name());
}

void read(Params& params, const std::string& name, quad_core::JointArray& out) {
  if (!params.has_parameter(name)) return;
  const rclcpp::Parameter p = params.get_parameter(name);
  std::vector<double> values;
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
    values = p.as_double_array();
  } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    for (int64_t v : p.as_integer_array()) values.push_back(static_cast<double>(v));
  } else {
    reject(name, "expected an array of numbers, got " + p.get_type_name());
  }
  if (values.size() != out.size())
    reject(name, "expected " + std::to_string(out.size()) + " values, got " + std::to_string(values.size()));
  for (std::size_t i = 0; i < out.size(); ++i) out[i] = values[i];
}

void read(Params& params, const std::string& name, uint32_t& out) {
  if (!params.has_parameter(name)) return;
  const rclcpp::Parameter p = params.get_parameter(name);
  if (p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER)
    reject(name, "expected an integer, got " + p.get_type_name());
  const int64_t v = p.as_int();
  if (v < 0 || v > std::numeric_limits<uint32_t>::max()) reject(name, "out of range: " + std::to_string(v));
  out = static_cast<uint32_t>(v);
}

}  // namespace

quad_core::Config load_config(const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr& params) {
  quad_core::Config c = quad_core::default_config();
  Params& p = *params;
  read(p, "dt", c.dt);
  read(p, "machine_lower", c.machine_lower);
  read(p, "machine_upper", c.machine_upper);
  read(p, "joint_lower", c.joint_lower);
  read(p, "joint_upper", c.joint_upper);
  read(p, "joint_velocity_limit", c.joint_velocity_limit);
  read(p, "stand_kp", c.stand_kp);
  read(p, "stand_kd", c.stand_kd);
  read(p, "damping_kd", c.damping_kd);
  read(p, "ready_pose", c.ready_pose);
  read(p, "stand_drop", c.stand_drop);
  read(p, "stand_shift_x", c.stand_shift_x);
  read(p, "stand_shift_y", c.stand_shift_y);
  read(p, "stand_error_max", c.stand_error_max);
  read(p, "ready_max_velocity", c.ready_max_velocity);
  read(p, "ready_max_acceleration", c.ready_max_acceleration);
  read(p, "align_max_velocity", c.align_max_velocity);
  read(p, "align_max_acceleration", c.align_max_acceleration);
  read(p, "gain_ramp_s", c.gain_ramp_s);
  read(p, "rise_s", c.rise_s);
  read(p, "sit_s", c.sit_s);
  read(p, "join_s", c.join_s);
  read(p, "return_s", c.return_s);
  read(p, "walk_settle_s", c.walk_settle_s);
  read(p, "init_hold_s", c.init_hold_s);
  read(p, "init_timeout_s", c.init_timeout_s);
  read(p, "command.vx_max", c.command.vx_max);
  read(p, "command.vy_max", c.command.vy_max);
  read(p, "command.wz_max", c.command.wz_max);
  read(p, "command.vx_accel", c.command.vx_accel);
  read(p, "command.vy_accel", c.command.vy_accel);
  read(p, "command.wz_accel", c.command.wz_accel);
  read(p, "command.decel_ratio", c.command.decel_ratio);
  read(p, "command.timeout_s", c.command.timeout_s);
  read(p, "safety.feedback_hold_ticks", c.safety.feedback_hold_ticks);
  read(p, "safety.feedback_hold_release_s", c.safety.feedback_hold_release_s);
  read(p, "safety.feedback_age_limit_ticks", c.safety.feedback_age_limit_ticks);
  read(p, "safety.imu_stale_s", c.safety.imu_stale_s);
  read(p, "safety.tilt_gravity_z_max", c.safety.tilt_gravity_z_max);
  read(p, "safety.policy_late_limit", c.safety.policy_late_limit);
  read(p, "safety.loop_overrun_limit", c.safety.loop_overrun_limit);
  read(p, "safety.joint_velocity_limit_ticks", c.safety.joint_velocity_limit_ticks);
  read(p, "safety.clear_velocity_threshold", c.safety.clear_velocity_threshold);
  read(p, "safety.settle_window_s", c.safety.settle_window_s);
  return c;
}

void use_policy(quad_core::Config& config, const quad_policy::Spec& spec) {
  config.policy.enabled = true;
  config.policy.period_ticks = spec.policy_period_ticks;
  config.policy.default_pose = spec.default_pose;
  config.policy.kp = spec.kp;
  config.policy.kd = spec.kd;
  config.command.vx_max = std::min(config.command.vx_max, spec.command_limits[0]);
  config.command.vy_max = std::min(config.command.vy_max, spec.command_limits[1]);
  config.command.wz_max = std::min(config.command.wz_max, spec.command_limits[2]);
}

}  // namespace quad_controller
