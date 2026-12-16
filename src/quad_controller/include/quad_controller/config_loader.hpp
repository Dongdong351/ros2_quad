#pragma once

#include "quad_core/config.hpp"
#include "quad_policy/spec.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"

namespace quad_controller {

// Builds a Config from parameters named like its fields (nested with dots, e.g. command.vx_max).
// A parameter that does not exist keeps the default_config() value. legs (URDF geometry) and policy.* are not read.
// Integers are accepted where doubles are expected. Throws std::invalid_argument naming the parameter
// when its type or array length is wrong. Does not call validate().
quad_core::Config load_config(const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr& params);

// Enables the policy with the spec's period, pose and gains. Speed limits become the smaller of the config's and the
// spec's, so a limit lowered in quad_core.yaml still holds.
void use_policy(quad_core::Config& config, const quad_policy::Spec& spec);

}  // namespace quad_controller
