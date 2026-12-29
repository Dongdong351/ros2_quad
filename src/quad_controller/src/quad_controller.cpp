#include "quad_controller/quad_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <limits>
#include <stdexcept>

#include <sched.h>
#include <unistd.h>

#include "pluginlib/class_list_macros.hpp"
#include "quad_controller/config_loader.hpp"
#include "quad_controller/diagnostics.hpp"
#include "quad_policy/observation.hpp"
#include "quad_policy/policy.hpp"

namespace quad_controller {

namespace {

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using controller_interface::return_type;
using quad_core::kNumJoints;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr int kImuValues = 10;         // orientation xyzw, angular velocity xyz, linear acceleration xyz

// Per joint, in this order: command_interfaces_[5 i + k], state_interfaces_[stride i + k].
constexpr std::array<const char*, 5> kCommands = {"position", "velocity", "effort", "kp", "kd"};
constexpr std::array<const char*, 7> kStates = {"position", "velocity", "effort", "temperature", "fault", "mode", "age"};
constexpr std::array<const char*, 11> kImuStates = {
    "orientation.x", "orientation.y", "orientation.z", "orientation.w", "angular_velocity.x", "angular_velocity.y",
    "angular_velocity.z", "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z", "age"};
// One CAN bus per leg, after the IMU, only with has_motor_status (DESIGN.md 10); in simulation every bus is healthy.
constexpr std::array<const char*, quad_core::kNumLegs> kBuses = {"bus_FL", "bus_FR", "bus_RL", "bus_RR"};

// fault and mode: anything but an exact integer in [0, 255] becomes 255, which is neither "no fault" (0)
// nor "running" (2).
uint8_t to_code(double v) { return v >= 0 && v <= 255 && v == std::floor(v) ? static_cast<uint8_t>(v) : 255; }
// age: an unknown age is the oldest possible.
uint32_t to_age(double v) {
  return v >= 0 && v <= std::numeric_limits<uint32_t>::max() ? static_cast<uint32_t>(std::ceil(v))
                                                              : std::numeric_limits<uint32_t>::max();
}

// RT-07: command ages on the monotonic clock, never on the ROS clock, which a simulation or an NTP step can move.
int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

CallbackReturn QuadController::on_init() {
  try {
    auto_declare<std::vector<std::string>>(
        "joints", {"FL_hip_roll", "FL_hip_pitch", "FL_knee_pitch", "FR_hip_roll", "FR_hip_pitch", "FR_knee_pitch",
                   "RL_hip_roll", "RL_hip_pitch", "RL_knee_pitch", "RR_hip_roll", "RR_hip_pitch", "RR_knee_pitch"});
    auto_declare<std::string>("imu_name", "imu");
    auto_declare<std::string>("command_prefix", "");   // "mit_sim/" in simulation
    auto_declare<bool>("has_motor_status", true);      // false in simulation
    if (!get_node()->has_parameter("state_publish_rate")) get_node()->declare_parameter("state_publish_rate", 50.0);
    auto_declare<double>("motor_warning_temperature", 135.0);   // °C, /diagnostics WARN (W-9 provisional)
    auto_declare<std::string>("policy.spec_file", "");     // empty: no policy
    auto_declare<std::string>("policy.package_dir", "");   // directory of the spec's model_file
    auto_declare<std::string>("policy.mode", "threaded");  // or "inline"
    auto_declare<int>("policy.thread_priority", 0);        // 0: SCHED_OTHER, 1..98: SCHED_FIFO (robot.launch.py: 80)
    auto_declare<int>("policy.cpu", -1);                   // -1: the process's CPUs, else one core (robot.launch.py: 2)
    // shortcut: 3 is the simulation value, set it from the measured inference times on the Jetson (M4/M7).
    auto_declare<int>("policy.apply_delay_ticks", 3);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "parameter declaration failed: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

rclcpp::NodeOptions QuadController::define_custom_node_options() const {
  rclcpp::NodeOptions options = ControllerInterface::define_custom_node_options();
  options.automatically_declare_parameters_from_overrides(true);
  return options;
}

InterfaceConfiguration QuadController::command_interface_configuration() const {
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto& joint : joints_)
    for (const char* name : kCommands) config.names.push_back(command_prefix_ + joint + "/" + name);
  return config;
}

InterfaceConfiguration QuadController::state_interface_configuration() const {
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  const std::size_t per_joint = has_motor_status_ ? kStates.size() : 3;
  for (const auto& joint : joints_)
    for (std::size_t k = 0; k < per_joint; ++k) config.names.push_back(joint + "/" + kStates[k]);
  for (int k = 0; k < (has_motor_status_ ? kImuValues + 1 : kImuValues); ++k)
    config.names.push_back(imu_name_ + "/" + kImuStates[k]);
  if (has_motor_status_)
    for (const char* bus : kBuses) config.names.push_back(std::string(bus) + "/fault");
  return config;
}

CallbackReturn QuadController::on_configure(const rclcpp_lifecycle::State&) {
  const auto node = get_node();
  double rate = 0;
  try {
    joints_ = node->get_parameter("joints").as_string_array();
    imu_name_ = node->get_parameter("imu_name").as_string();
    command_prefix_ = node->get_parameter("command_prefix").as_string();
    has_motor_status_ = node->get_parameter("has_motor_status").as_bool();
    use_sim_time_ = node->get_parameter("use_sim_time").as_bool();
    const rclcpp::Parameter rate_param = node->get_parameter("state_publish_rate");
    rate = rate_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? double(rate_param.as_int())
                                                                               : rate_param.as_double();
    if (joints_.size() != kNumJoints)
      throw std::invalid_argument("'joints' must have 12 names, got " + std::to_string(joints_.size()));
    if (!(rate > 0 && std::isfinite(rate))) throw std::invalid_argument("'state_publish_rate' must be positive");
    motor_warning_c_ = node->get_parameter("motor_warning_temperature").as_double();
    if (!std::isfinite(motor_warning_c_)) throw std::invalid_argument("'motor_warning_temperature' must be finite");
    const std::string spec_file = node->get_parameter("policy.spec_file").as_string();
    const std::string package_dir = node->get_parameter("policy.package_dir").as_string();
    const std::string mode = node->get_parameter("policy.mode").as_string();
    const int64_t delay = node->get_parameter("policy.apply_delay_ticks").as_int();
    const int64_t priority = node->get_parameter("policy.thread_priority").as_int();
    const int64_t cpu = node->get_parameter("policy.cpu").as_int();
    if (mode != "inline" && mode != "threaded")
      throw std::invalid_argument("'policy.mode' must be 'inline' or 'threaded', got '" + mode + "'");
    if (priority < 0 || priority > 98)
      throw std::invalid_argument("'policy.thread_priority' must be in 0..98, got " + std::to_string(priority));
    const long cpus = std::min<long>(sysconf(_SC_NPROCESSORS_CONF), CPU_SETSIZE);
    if (cpu < -1 || cpu >= cpus)
      throw std::invalid_argument("'policy.cpu' must be -1 or in 0.." + std::to_string(cpus - 1) + ", got " +
                                  std::to_string(cpu));
    config_ = load_config(node->get_node_parameters_interface());
    std::unique_ptr<quad_policy::Policy> policy;
    if (!spec_file.empty()) {
      std::string error;
      policy = quad_policy::load_policy(spec_file, package_dir, &error);
      if (!policy) throw std::invalid_argument("policy: " + error);
      use_policy(config_, policy->spec());
    }
    if (delay < 1 || delay >= config_.policy.period_ticks)
      throw std::invalid_argument("'policy.apply_delay_ticks' must be in 1.." +
                                  std::to_string(config_.policy.period_ticks - 1) + ", got " + std::to_string(delay));
    config_.policy.apply_delay_ticks = static_cast<int>(delay);
    if (mode == "inline")
      RCLCPP_WARN(node->get_logger(), "policy.mode 'inline' runs the network inside update(): for tests and replay, "
                                      "not for the robot");
    if (std::abs(config_.dt * get_update_rate() - 1) > 1e-9)
      throw std::invalid_argument("dt " + std::to_string(config_.dt) + " does not match the update rate " +
                                  std::to_string(get_update_rate()) + " Hz");
    core_.emplace(config_);   // validates the config and checks the stand pose
    command_deadzone_xy_ = policy ? policy->spec().command_deadzone_xy : 0.0;
    policy_ = policy ? std::make_unique<PolicyRunner>(std::move(policy),
                                                      mode == "inline" ? PolicyRunner::Mode::Inline
                                                                       : PolicyRunner::Mode::Threaded,
                                                      static_cast<int>(priority), static_cast<int>(cpu))
                     : nullptr;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node->get_logger(), "configuration failed: %s", e.what());
    return CallbackReturn::FAILURE;
  }
  publish_every_ = std::max<uint64_t>(1, static_cast<uint64_t>(std::lround(get_update_rate() / rate)));

  std::size_t longest = 0;
  stop_details_.assign(kFaultNames.size(), {});
  for (std::size_t f = 1; f < kFaultNames.size(); ++f) {
    stop_details_[f][0] = kFaultNames[f];
    for (int j = 0; j < kNumJoints; ++j) stop_details_[f][j + 1] = std::string(kFaultNames[f]) + " " + joints_[j];
    for (const auto& detail : stop_details_[f]) longest = std::max(longest, detail.size());
  }

  cmd_vel_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(10), [this](const geometry_msgs::msg::Twist& msg) {
        velocity_.writeFromNonRT({msg.linear.x, msg.linear.y, msg.angular.z, steady_ns(), true});
      });
  set_mode_srv_ = node->create_service<SetMode>(
      "/set_locomotion_mode",
      [this](const std::shared_ptr<SetMode::Request> request, std::shared_ptr<SetMode::Response> response) {
        on_set_mode(request, response);
      });
  state_pub_ = std::make_unique<realtime_tools::RealtimePublisher<quad_msgs::msg::QuadState>>(
      node->create_publisher<quad_msgs::msg::QuadState>("/quad_state", rclcpp::QoS(10)));
  debug_pub_ = std::make_unique<realtime_tools::RealtimePublisher<quad_msgs::msg::QuadDebug>>(
      node->create_publisher<quad_msgs::msg::QuadDebug>("/quad_debug", rclcpp::QoS(10)));
  // Once per node: a timer replaced here could still be running publish_diagnostics() on another executor thread.
  if (!diagnostics_timer_) {
    diagnostics_pub_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
    diagnostics_timer_ = node->create_wall_timer(std::chrono::seconds(1), [this] { publish_diagnostics(); });
  }
  // Copying a detail into this string in update() then never allocates.
  state_pub_->lock();
  state_pub_->msg_.last_stop_detail.reserve(longest);
  state_pub_->unlock();
  return CallbackReturn::SUCCESS;
}

void QuadController::reset_requests() {
  goal_.store(0);   // Passive, sequence 0: the fresh Core sees no request
  damping_request_.store(false);
  clear_request_.store(false);
  velocity_.writeFromNonRT(Velocity{});
}

CallbackReturn QuadController::on_activate(const rclcpp_lifecycle::State&) {
  const std::size_t per_joint = has_motor_status_ ? kStates.size() : 3;
  const std::size_t imu = has_motor_status_ ? kImuValues + 1 : kImuValues;
  const std::size_t buses = has_motor_status_ ? kBuses.size() : 0;
  if (command_interfaces_.size() != kNumJoints * kCommands.size() ||
      state_interfaces_.size() != kNumJoints * per_joint + imu + buses) {
    RCLCPP_ERROR(get_node()->get_logger(), "interfaces were not assigned");
    return CallbackReturn::ERROR;
  }
  // update() reads and writes doubles; a handle of another type would throw there.
  const auto is_double = [this](const auto& interface) {
    if (interface.get_data_type() == hardware_interface::HandleDataType::DOUBLE) return true;
    RCLCPP_ERROR(get_node()->get_logger(), "interface '%s' has data type '%s', expected double",
                 interface.get_name().c_str(), interface.get_data_type().to_string().c_str());
    return false;
  };
  for (const auto& interface : command_interfaces_)
    if (!is_double(interface)) return CallbackReturn::ERROR;
  for (const auto& interface : state_interfaces_)
    if (!is_double(interface)) return CallbackReturn::ERROR;
  // A fresh Core in Init, and nothing left over from before: an old goal would make the robot stand up by itself.
  // The tick restarts at 0, so the runner must not deliver a result from before either.
  try {
    core_.emplace(config_);
    if (policy_) policy_->start();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  tick_ = 0;
  loop_overrun_count_ = 0;
  last_q_ = config_.ready_pose;   // Core's own starting target
  taken_.reset();
  applied_action_raw_ = {};
  state_.store(quad_core::State::Init);
  ++activation_;
  reset_requests();
  active_.store(true);   // last: no request may arrive before the reset above
  return CallbackReturn::SUCCESS;
}

CallbackReturn QuadController::on_deactivate(const rclcpp_lifecycle::State&) {
  active_.store(false);
  // Damping first, before waiting for the policy thread: kp 0, so the position only has to be finite.
  const std::size_t per_joint = has_motor_status_ ? kStates.size() : 3;
  bool ok = true;
  for (int i = 0; i < kNumJoints; ++i) {
    const double q = state_interfaces_[per_joint * i].get_optional().value_or(kNaN);
    const std::array<double, 5> command = {std::isfinite(q) ? q : last_q_[i], 0.0, 0.0, 0.0, config_.damping_kd[i]};
    for (std::size_t k = 0; k < command.size(); ++k)
      ok = command_interfaces_[kCommands.size() * i + k].set_value(command[k]) && ok;
  }
  if (policy_) {
    policy_->stop();
    const PolicyRunner::Stats stats = policy_->stats();
    RCLCPP_INFO(get_node()->get_logger(), "policy steps %lu, last %.3f ms, max %.3f ms (0 in inline mode)",
                static_cast<unsigned long>(stats.count), stats.last_ms, stats.max_ms);
  }
  return ok ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

void QuadController::on_set_mode(const std::shared_ptr<SetMode::Request>& request,
                                 const std::shared_ptr<SetMode::Response>& response) {
  using Req = SetMode::Request;
  response->accepted = false;
  if (!active_.load()) {
    response->message = "제어기가 활성 상태가 아닙니다";
    return;
  }
  // ACCEPTANCE.md 2.5. A request accepted as "무시" or "변화 없음" is not stored, so it cannot act later. Error ends
  // only with a clear stored here: a CLEAR or PASSIVE seen in Error is taken in Error.
  const quad_core::State state = state_.load();
  const bool init = state == quad_core::State::Init, error = state == quad_core::State::Error;
  if (init && request->mode != Req::MODE_DAMPING) {   // FSM-23
    response->message = "Init 상태입니다. 안전검사를 마치고 Passive가 되면 다시 요청하세요";
    return;
  }
  switch (request->mode) {
    case Req::MODE_PASSIVE:
    case Req::MODE_STAND:
    case Req::MODE_WALK: {
      if (request->mode != Req::MODE_PASSIVE && error) {
        response->message = "Error 상태입니다. 먼저 MODE_CLEAR로 해제하세요";
        return;
      }
      if (request->mode == Req::MODE_WALK && !config_.policy.enabled) {
        response->message = "정책이 준비되지 않았습니다";
        return;
      }
      if (error) break;   // PASSIVE: Error's goal already
      uint64_t old = goal_.load();
      while (!goal_.compare_exchange_weak(old, (((old >> 8) + 1) << 8) | request->mode)) {
      }
      break;
    }
    case Req::MODE_DAMPING:
      damping_request_.store(true);
      break;
    case Req::MODE_CLEAR:
      if (error) clear_request_.store(true);
      break;
    default:
      response->message = "알 수 없는 모드입니다: " + std::to_string(request->mode);
      return;
  }
  response->accepted = true;
  response->message = "요청을 받았습니다";
}

return_type QuadController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
  const auto value = [this](std::size_t index) { return state_interfaces_[index].get_optional().value_or(kNaN); };
  quad_core::TickInput input;
  input.tick = tick_++;
  input.dt = period.seconds();
  // Counted in simulation too, so a control loop that falls behind sim time shows up in /quad_state; a fault only on
  // wall time.
  const bool overrun = is_loop_overrun(period.nanoseconds(), config_.dt);
  if (overrun) ++loop_overrun_count_;
  input.loop_overrun = overrun && !use_sim_time_;

  const std::size_t per_joint = has_motor_status_ ? kStates.size() : 3;
  for (int i = 0; i < kNumJoints; ++i) {
    const std::size_t base = per_joint * i;
    auto& joint = input.joints[i];
    joint.q = value(base);
    joint.dq = value(base + 1);
    joint.tau = value(base + 2);
    if (has_motor_status_) {
      joint.temperature = value(base + 3);
      joint.fault = to_code(value(base + 4));
      joint.mode = to_code(value(base + 5));
      joint.age_ticks = to_age(value(base + 6));
    }   // else the defaults: temperature 0, fault 0, mode 2, age 0
  }
  const std::size_t imu = per_joint * kNumJoints;
  input.imu.orientation = Eigen::Quaterniond(value(imu + 3), value(imu), value(imu + 1), value(imu + 2));
  input.imu.angular_velocity = {value(imu + 4), value(imu + 5), value(imu + 6)};
  input.imu.linear_acceleration = {value(imu + 7), value(imu + 8), value(imu + 9)};
  input.imu.age_s = has_motor_status_ ? value(imu + 10) : 0.0;
  if (has_motor_status_)
    for (int k = 0; k < quad_core::kNumLegs; ++k) input.bus_fault[k] = to_code(value(imu + 11 + k)) != 0;
  input.policy_ready = policy_ != nullptr;   // load_policy checked hash and dimensions and warmed up in on_configure

  auto& command = input.command;
  const uint64_t goal = goal_.load();
  command.goal = static_cast<quad_core::Mode>(goal & 0xff);
  command.goal_sequence = static_cast<uint32_t>(goal >> 8);
  command.damping_request = damping_request_.exchange(false);
  command.clear_request = clear_request_.exchange(false);
  const Velocity* velocity = velocity_.readFromRT();
  if (velocity && velocity->received) {
    command.vx = velocity->vx;
    command.vy = velocity->vy;
    command.wz = velocity->wz;
    command.velocity_age_s = static_cast<double>(steady_ns() - velocity->received_ns) * 1e-9;
  }   // else velocity_age_s stays 1e9

  if (policy_) input.policy = policy_->take_result();
  if (input.policy) taken_ = input.policy;
  const quad_core::TickOutput output = core_->tick(input);
  if (policy_ && output.policy_request) policy_->submit(*output.policy_request);
  // Core applies a result only at its apply tick (and only if valid); the debug message shows that one, not the
  // newest taken.
  if (taken_ && taken_->request_tick == output.status.applied_policy_tick) applied_action_raw_ = taken_->action_raw;
  for (int i = 0; i < kNumJoints; ++i) {
    const auto& joint = output.joints[i];
    const std::array<double, 5> values = {joint.q, joint.dq, joint.tau_ff, joint.kp, joint.kd};
    // A missed write keeps the previous command for one tick.
    for (std::size_t k = 0; k < values.size(); ++k)
      (void)command_interfaces_[kCommands.size() * i + k].set_value(values[k]);
    last_q_[i] = joint.q;
  }
  state_.store(output.status.state);
  if (input.tick % publish_every_ == 0) publish(time, input, output);

  DiagnosticSnapshot snapshot;
  snapshot.state = output.status.state;
  snapshot.fault = output.status.fault;
  snapshot.last_stop = output.status.last_stop;
  snapshot.init_waiting = output.status.init_waiting;
  snapshot.cancelled_requests = output.status.cancelled_request_count;
  snapshot.feedback_holds = output.status.feedback_hold_count;
  snapshot.loop_overruns = loop_overrun_count_;
  snapshot.policy_deadline_misses = output.status.policy_deadline_miss_count;
  snapshot.max_motor_temperature = -std::numeric_limits<double>::infinity();
  for (const auto& joint : input.joints)   // a NaN, once seen, stays
    if (std::isnan(joint.temperature) || joint.temperature > snapshot.max_motor_temperature)
      snapshot.max_motor_temperature = joint.temperature;
  snapshot.motor_warning_temperature = motor_warning_c_;
  snapshot.activation = activation_;
  snapshot.policy_sched_error = policy_ ? policy_->sched_error() : 0;
  diagnostics_.write(snapshot);
  return return_type::OK;
}

void QuadController::publish_diagnostics() {
  DiagnosticSnapshot snapshot;
  if (!diagnostics_.read(snapshot)) return;   // no tick since the last status: inactive
  if (snapshot.activation != logged_activation_) {
    logged_activation_ = snapshot.activation;
    logged_cancelled_ = logged_holds_ = 0;
    logged_sched_error_ = false;
  }
  if (snapshot.policy_sched_error && !logged_sched_error_) {
    logged_sched_error_ = true;
    RCLCPP_ERROR(get_node()->get_logger(), "policy thread: policy.thread_priority or policy.cpu could not be set (%s); "
                 "it runs SCHED_OTHER on the process's CPUs", std::strerror(snapshot.policy_sched_error));
  }
  if (snapshot.cancelled_requests > logged_cancelled_)   // FSM-25
    RCLCPP_WARN(get_node()->get_logger(), "조건이 맞지 않아 목표 요청 %u개를 취소했습니다 (활성화 후 모두 %u개)",
                snapshot.cancelled_requests - logged_cancelled_, snapshot.cancelled_requests);
  logged_cancelled_ = snapshot.cancelled_requests;
  if (snapshot.feedback_holds > logged_holds_)   // SAF-09
    RCLCPP_WARN(get_node()->get_logger(), "관절 피드백이 잠깐 끊겨 속도 명령을 0으로 잡았습니다: %u회 (활성화 후 모두 "
                "%u회). 관절은 /quad_state의 last_stop_detail에 있습니다",
                snapshot.feedback_holds - logged_holds_, snapshot.feedback_holds);
  logged_holds_ = snapshot.feedback_holds;
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = get_node()->now();
  msg.status.push_back(make_status(snapshot));
  diagnostics_pub_->publish(msg);
}

void QuadController::publish(const rclcpp::Time& time, const quad_core::TickInput& input,
                             const quad_core::TickOutput& output) {
  const quad_core::Status& status = output.status;
  if (state_pub_->trylock()) {
    auto& msg = state_pub_->msg_;
    msg.header.stamp = time;
    msg.state = static_cast<uint8_t>(status.state);
    msg.goal_mode = static_cast<uint8_t>(status.goal);
    msg.fault_code = static_cast<uint16_t>(status.fault);
    msg.last_stop_code = static_cast<uint16_t>(status.last_stop);
    const auto fault = static_cast<std::size_t>(status.last_stop);
    const int stop_joint = status.last_stop_joint;
    const std::size_t joint = stop_joint >= 0 && stop_joint < kNumJoints ? stop_joint + 1 : 0;
    if (fault < stop_details_.size()) msg.last_stop_detail = stop_details_[fault][joint];
    // PUB-05: what the policy sees, after its dead zone.
    const auto command = quad_policy::apply_command_deadzone(status.velocity_command, command_deadzone_xy_);
    for (int k = 0; k < 3; ++k) msg.velocity_command[k] = static_cast<float>(command[k]);
    msg.loop_overrun_count = loop_overrun_count_;
    msg.policy_deadline_miss_count = status.policy_deadline_miss_count;
    state_pub_->unlockAndPublish();
  }
  if (debug_pub_->trylock()) {
    auto& msg = debug_pub_->msg_;
    msg.header.stamp = time;
    msg.tick = input.tick;
    for (int i = 0; i < kNumJoints; ++i) {
      const auto& joint = output.joints[i];
      msg.q_target[i] = joint.q;
      msg.dq_target[i] = joint.dq;
      msg.tau_ff[i] = joint.tau_ff;
      msg.kp[i] = joint.kp;
      msg.kd[i] = joint.kd;
      msg.feedback_age_ticks[i] = input.joints[i].age_ticks;
      msg.action_raw[i] = static_cast<float>(applied_action_raw_[i]);   // 0 without a policy
    }
    msg.policy_request_tick = status.applied_policy_tick;
    debug_pub_->unlockAndPublish();
  }
}

}  // namespace quad_controller

PLUGINLIB_EXPORT_CLASS(quad_controller::QuadController, controller_interface::ControllerInterface)
