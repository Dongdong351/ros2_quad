#pragma once

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "quad_controller/diagnostics.hpp"
#include "quad_controller/policy_runner.hpp"
#include "quad_core/core.hpp"
#include "quad_msgs/msg/quad_debug.hpp"
#include "quad_msgs/msg/quad_state.hpp"
#include "quad_msgs/srv/set_locomotion_mode.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"

namespace quad_controller {

// period > 1.5·dt, in nanoseconds. Exactly 1.5·dt is not an overrun, and 1 µs absorbs clock rounding: simulation time
// adds 1 ms physics steps in floating point, so 3 ms can arrive as 3'000'001 ns.
inline bool is_loop_overrun(int64_t period_ns, double dt) { return period_ns > std::llround(1.5e9 * dt) + 1000; }

// Runs quad_core::Core once per controller manager update and connects it to /cmd_vel, /set_locomotion_mode,
// /quad_state, /quad_debug and /diagnostics (DESIGN.md 9, 13). With policy.spec_file set it runs the walking policy
// through a PolicyRunner (DESIGN.md 12.2); without it Walk requests are refused.
class QuadController : public controller_interface::ControllerInterface {
 public:
  controller_interface::CallbackReturn on_init() override;
  // Declares every parameter override, so load_config sees quad_core.yaml (Jazzy's base options no longer do).
  rclcpp::NodeOptions define_custom_node_options() const override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  quad_core::State state() const { return state_.load(); }   // as of the last update(); for tests

 private:
  struct Velocity { double vx{}, vy{}, wz{}; int64_t received_ns{}; bool received{}; };   // steady_clock
  using SetMode = quad_msgs::srv::SetLocomotionMode;

  void on_set_mode(const std::shared_ptr<SetMode::Request>& request, const std::shared_ptr<SetMode::Response>& response);
  void reset_requests();
  void publish(const rclcpp::Time& time, const quad_core::TickInput& input, const quad_core::TickOutput& output);
  void publish_diagnostics();   // 1 Hz timer, not real-time

  // Parameters.
  std::vector<std::string> joints_;
  std::string imu_name_, command_prefix_;
  bool has_motor_status_{true};
  bool use_sim_time_{false};
  uint64_t publish_every_{1};   // ticks between /quad_state messages
  double motor_warning_c_{};    // motor_warning_temperature

  quad_core::Config config_;
  std::optional<quad_core::Core> core_;
  uint64_t tick_{};
  uint32_t loop_overrun_count_{};
  int last_stop_joint_{-1};      // joint of the fault that set last_stop
  quad_core::JointArray last_q_{};   // last commanded position, for on_deactivate

  std::unique_ptr<PolicyRunner> policy_;   // null without a policy
  double command_deadzone_xy_{};            // the policy's; 0 without a policy
  std::optional<quad_core::PolicyOutput> taken_;   // the last result taken from policy_
  quad_core::JointArray applied_action_raw_{};   // action_raw of the result Core applied last

  // Written by ROS callbacks, read by update(). Goal and sequence share one word so update() never sees half a request:
  // bits 0-7 the Mode, bits 8-63 the sequence.
  std::atomic<uint64_t> goal_{};
  std::atomic<bool> damping_request_{}, clear_request_{};
  realtime_tools::RealtimeBuffer<Velocity> velocity_;
  std::atomic<quad_core::State> state_{quad_core::State::Init};   // as published by the last update()
  // Requests are refused unless active: on_activate would drop them, and on_configure may be rewriting config_.
  std::atomic<bool> active_{false};
  uint32_t activation_{};   // counts on_activate calls; read by update()

  // update() writes one snapshot per tick; the diagnostics timer takes the latest and owns the logged_* counts.
  LatestSlot<DiagnosticSnapshot> diagnostics_;
  uint32_t logged_activation_{}, logged_cancelled_{};
  bool logged_sched_error_{};

  // last_stop_detail strings, built in on_configure: [fault code][joint + 1] (joint -1: no joint).
  std::vector<std::array<std::string, quad_core::kNumJoints + 1>> stop_details_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Service<SetMode>::SharedPtr set_mode_srv_;
  std::unique_ptr<realtime_tools::RealtimePublisher<quad_msgs::msg::QuadState>> state_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<quad_msgs::msg::QuadDebug>> debug_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace quad_controller
