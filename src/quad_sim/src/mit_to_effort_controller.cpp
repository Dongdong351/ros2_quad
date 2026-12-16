#include "quad_sim/mit_to_effort_controller.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <memory>

#include "pluginlib/class_list_macros.hpp"
#include "quad_sim/mit_torque.hpp"

namespace quad_sim
{
namespace
{
using controller_interface::CallbackReturn;
using controller_interface::return_type;

// Per joint, in this order.
constexpr std::array<const char *, 5> kRefs = {"position", "velocity", "effort", "kp", "kd"};
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

CallbackReturn MitToEffortController::on_init()
{
  auto_declare<std::vector<std::string>>("joints", {});
  auto_declare<std::vector<double>>("torque_limits", {});
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
MitToEffortController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config{
    controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joints_) {
    config.names.push_back(joint + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
MitToEffortController::state_interface_configuration() const
{
  // state_interfaces_[2i] is position, [2i + 1] is velocity of joint i.
  controller_interface::InterfaceConfiguration config{
    controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joints_) {
    config.names.push_back(joint + "/position");
    config.names.push_back(joint + "/velocity");
  }
  return config;
}

CallbackReturn MitToEffortController::on_configure(const rclcpp_lifecycle::State &)
{
  const auto logger = get_node()->get_logger();
  joints_ = get_node()->get_parameter("joints").as_string_array();
  torque_limits_ = get_node()->get_parameter("torque_limits").as_double_array();
  if (joints_.empty()) {
    RCLCPP_ERROR(logger, "'joints' is empty");
    return CallbackReturn::ERROR;
  }
  if (torque_limits_.size() != joints_.size()) {
    RCLCPP_ERROR(
      logger, "'torque_limits' has %zu entries but 'joints' has %zu", torque_limits_.size(),
      joints_.size());
    return CallbackReturn::ERROR;
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    if (!std::isfinite(torque_limits_[i]) || !(torque_limits_[i] > 0.0)) {
      RCLCPP_ERROR(
        logger, "torque limit of '%s' must be finite and positive, got %f", joints_[i].c_str(),
        torque_limits_[i]);
      return CallbackReturn::ERROR;
    }
  }
  // The base class checks this size on export; the values themselves live in the handles.
  reference_interfaces_.assign(joints_.size() * kRefs.size(), 0.0);
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
MitToEffortController::on_export_reference_interfaces_list()
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> refs;
  for (const auto & joint : joints_) {
    for (const char * name : kRefs) {
      refs.push_back(std::make_shared<hardware_interface::CommandInterface>(
        std::string(get_node()->get_name()) + "/" + joint, name, "double", "0.0"));
    }
  }
  return refs;
}

CallbackReturn MitToEffortController::on_activate(const rclcpp_lifecycle::State &)
{
  if (ordered_exported_reference_interfaces_.size() != joints_.size() * kRefs.size()) {
    RCLCPP_ERROR(get_node()->get_logger(), "reference interfaces were not exported");
    return CallbackReturn::ERROR;
  }
  // Zero gains and targets: no torque until an upstream controller writes references.
  // shortcut: so deactivating quad_controller in simulation ends in zero torque, not its damping:
  // controller_manager deactivates and re-activates mit_sim outside chained mode, which lands here
  // (seen 2026-12-17: effort exactly 0, body 0.39 -> 0.10 m, peak |dq| 14.2 rad/s). Keep the last
  // kd here if a simulated deactivation must damp.
  for (const auto & ref : ordered_exported_reference_interfaces_) {
    if (!ref->set_value(0.0, true)) {
      return CallbackReturn::ERROR;
    }
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn MitToEffortController::on_deactivate(const rclcpp_lifecycle::State &)
{
  bool ok = true;
  for (auto & cmd : command_interfaces_) {
    ok = cmd.set_value(0.0) && ok;
  }
  return ok ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

return_type MitToEffortController::update_reference_from_subscribers(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  // No subscriber: outside chained mode the references keep their values.
  return return_type::OK;
}

return_type MitToEffortController::update_and_write_commands(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto ref = [&](std::size_t k) {
      return ordered_exported_reference_interfaces_[i * kRefs.size() + k]->get_optional().value_or(
        kNaN);
    };
    const double q = state_interfaces_[2 * i].get_optional().value_or(kNaN);
    const double dq = state_interfaces_[2 * i + 1].get_optional().value_or(kNaN);
    // A missed write leaves the previous torque for one tick.
    (void)command_interfaces_[i].set_value(
      mit_torque(ref(0), ref(1), ref(2), ref(3), ref(4), q, dq, torque_limits_[i]));
  }
  return return_type::OK;
}
}  // namespace quad_sim

PLUGINLIB_EXPORT_CLASS(quad_sim::MitToEffortController, controller_interface::ChainableControllerInterface)
