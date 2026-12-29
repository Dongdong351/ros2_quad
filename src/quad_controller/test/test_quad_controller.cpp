#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include <cstdarg>
#include <cstdio>
#include <vector>

#include <unistd.h>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "quad_controller/quad_controller.hpp"
#include "quad_core/kinematics.hpp"
#include "quad_policy/policy.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"

// QuadController with fake hardware interfaces, as the controller manager drives it: init, configure, assign the
// interfaces, activate, update every 2 ms. Mode requests go through the real /set_locomotion_mode service.

using namespace std::chrono_literals;
using quad_msgs::msg::QuadDebug;
using quad_msgs::msg::QuadState;
using Req = quad_msgs::srv::SetLocomotionMode::Request;
using quad_core::State;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
namespace hi = hardware_interface;

namespace {

constexpr int kJoints = 12;
const std::vector<std::string> kNames = {"FL_hip_roll", "FL_hip_pitch", "FL_knee_pitch", "FR_hip_roll",
                                         "FR_hip_pitch", "FR_knee_pitch", "RL_hip_roll", "RL_hip_pitch",
                                         "RL_knee_pitch", "RR_hip_roll", "RR_hip_pitch", "RR_knee_pitch"};
const quad_core::Config kDefault = quad_core::default_config();
// Updates from activation (or a clear) until Core leaves Init, when every input is healthy from the start.
const int kInitTicks = std::lround(kDefault.init_hold_s / kDefault.dt);
const int kSettleTicks = std::lround(kDefault.safety.settle_window_s / kDefault.dt);   // still before a clear

// Distinct per joint, inside the joint limits and the motor gain range.
double measured_q(int i) { return kDefault.ready_pose[i] + 0.003 * i; }
std::vector<double> per_joint(double base, double step) {
  std::vector<double> v;
  for (int i = 0; i < kJoints; ++i) v.push_back(base + step * i);
  return v;
}
const std::vector<double> kStandKp = per_joint(100, 10), kStandKd = per_joint(10, 0.5), kDampingKd = per_joint(2, 0.25);

class QuadControllerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // Configures with these parameters on top of the distinct gains and assigns fake interfaces.
  void start(const std::vector<rclcpp::Parameter>& extra = {}) {
    std::vector<rclcpp::Parameter> overrides = {
        {"stand_kp", kStandKp}, {"stand_kd", kStandKd}, {"damping_kd", kDampingKd}, {"state_publish_rate", 500.0}};
    overrides.insert(overrides.end(), extra.begin(), extra.end());
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "quad_controller";
    params.update_rate = 500;
    params.controller_manager_update_rate = 500;
    params.node_options = controller_->define_custom_node_options().parameter_overrides(overrides);
    ASSERT_EQ(controller_->init(params), controller_interface::return_type::OK);
    ASSERT_EQ(controller_->configure().label(), "inactive");

    std::vector<hi::LoanedStateInterface> states;
    std::vector<hi::LoanedCommandInterface> commands;
    for (const auto& name : controller_->state_interface_configuration().names) {
      const auto slash = name.rfind('/');
      auto handle = std::make_shared<hi::StateInterface>(name.substr(0, slash), name.substr(slash + 1), "double", "0");
      state_[name] = handle;
      states.emplace_back(handle, [] {});
    }
    for (const auto& name : controller_->command_interface_configuration().names) {
      const auto slash = name.rfind('/');
      auto handle = std::make_shared<hi::CommandInterface>(name.substr(0, slash), name.substr(slash + 1));   // NaN
      command_[name] = handle;
      commands.emplace_back(handle, [] {});
    }
    ASSERT_EQ(state_.size(), 12u * 7 + 11 + 4);
    ASSERT_EQ(command_.size(), 12u * 5);
    for (int i = 0; i < kJoints; ++i) {
      set(kNames[i] + "/position", measured_q(i));
      set(kNames[i] + "/temperature", 30.0 + i);
      set(kNames[i] + "/mode", 2);
    }
    set("imu/orientation.w", 1);
    controller_->assign_interfaces(std::move(commands), std::move(states));

    probe_ = std::make_shared<rclcpp::Node>("probe");
    state_sub_ = probe_->create_subscription<QuadState>("/quad_state", 100, [this](const QuadState& m) { last_ = m; });
    diagnostics_sub_ = probe_->create_subscription<DiagnosticArray>("/diagnostics", 10, [this](const DiagnosticArray& m) {
      for (const auto& status : m.status)
        if (status.name == "quad_controller: state") statuses_.push_back(status);
    });
    debug_sub_ =
        probe_->create_subscription<QuadDebug>("/quad_debug", 100, [this](const QuadDebug& m) { debug_.push_back(m); });
    client_ = probe_->create_client<quad_msgs::srv::SetLocomotionMode>("/set_locomotion_mode");
    cmd_vel_pub_ = probe_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    executor_.add_node(controller_->get_node()->get_node_base_interface());
    executor_.add_node(probe_);
  }

  void TearDown() override {
    if (!probe_) return;
    executor_.remove_node(probe_);
    executor_.remove_node(controller_->get_node()->get_node_base_interface());
  }

  void set(const std::string& name, double value) { ASSERT_TRUE(state_.at(name)->set_value(value)) << name; }
  double command(int joint, const char* name) const {
    return command_.at(kNames[joint] + "/" + name)->get_optional().value();
  }
  bool activate() { return controller_->get_node()->activate().label() == "active"; }
  rclcpp::Time update(int ticks = 1) {
    rclcpp::Time time = controller_->get_node()->now() + offset_;
    for (int n = 0; n < ticks; ++n) {
      time = controller_->get_node()->now() + offset_;
      EXPECT_EQ(controller_->update(time, rclcpp::Duration(2ms)), controller_interface::return_type::OK);
    }
    return time;
  }
  // Spins until done() or 2 s; the realtime publishers send from their own thread.
  bool spin_until(const std::function<bool()>& done) {
    for (int n = 0; n < 400 && !done(); ++n) {
      executor_.spin_some();
      std::this_thread::sleep_for(5ms);
    }
    return done();
  }
  // Lets the publishers send what they hold, so the next update() can publish.
  void drain() {
    for (int n = 0; n < 4; ++n) {
      executor_.spin_some();
      std::this_thread::sleep_for(5ms);
    }
  }
  // One update, then the /quad_state it published.
  QuadState state_after_update() {
    drain();
    const rclcpp::Time time = update();
    const auto mine = [&] { return last_ && rclcpp::Time(last_->header.stamp, time.get_clock_type()) == time; };
    EXPECT_TRUE(spin_until(mine)) << "no /quad_state for this update";
    return mine() ? *last_ : QuadState{};
  }
  // Through the service, as an operator would. Returns accepted; message receives the reply text.
  bool request(uint8_t mode, std::string* message = nullptr) {
    EXPECT_TRUE(client_->wait_for_service(5s));
    auto request = std::make_shared<Req>();
    request->mode = mode;
    auto future = client_->async_send_request(request);
    if (executor_.spin_until_future_complete(future, 5s) != rclcpp::FutureReturnCode::SUCCESS) {
      ADD_FAILURE() << "no reply to mode " << int(mode);
      return false;
    }
    const auto reply = future.get();
    if (message) *message = reply->message;
    return reply->accepted;
  }
  // One /cmd_vel through the topic, updating until /quad_state shows that the controller has it: wz must not be 0,
  // and the filtered yaw rate 0 before.
  void send_velocity(double vx, double vy, double wz) {
    ASSERT_TRUE(spin_until([this] { return cmd_vel_pub_->get_subscription_count() >= 1; }));
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vx;
    msg.linear.y = vy;
    msg.angular.z = wz;
    cmd_vel_pub_->publish(msg);
    for (int n = 0; n < 200; ++n) {
      executor_.spin_some();
      if (state_after_update().velocity_command[2] != 0.0f) return;
    }
    FAIL() << "/cmd_vel did not reach the controller";
  }
  // The plant follows the commanded positions exactly.
  void follow() {
    for (int i = 0; i < kJoints; ++i) set(kNames[i] + "/position", command(i, "position"));
  }
  // From Passive with the inline policy, the plant following.
  void reach_walk() {
    ASSERT_TRUE(request(Req::MODE_WALK));
    for (int n = 0; n < 200; ++n) {
      for (int k = 0; k < 50; ++k) {
        update();
        follow();
      }
      const QuadState state = state_after_update();
      ASSERT_EQ(state.fault_code, 0);
      if (state.state == QuadState::STATE_WALK) return;
    }
    FAIL() << "Walk not reached";
  }
  // Damping on every joint: kp 0, kd = damping_kd, finite position, no velocity or torque.
  void expect_damping(const std::string& where) {
    for (int i = 0; i < kJoints; ++i) {
      EXPECT_EQ(command(i, "kp"), 0.0) << where << ", " << kNames[i];
      EXPECT_EQ(command(i, "kd"), kDampingKd[i]) << where << ", " << kNames[i];
      EXPECT_TRUE(std::isfinite(command(i, "position"))) << where << ", " << kNames[i];
      EXPECT_EQ(command(i, "velocity"), 0.0) << where << ", " << kNames[i];
      EXPECT_EQ(command(i, "effort"), 0.0) << where << ", " << kNames[i];
    }
  }
  void step(int ticks = 1) {
    for (int n = 0; n < ticks; ++n) {
      update();
      follow();
    }
  }
  // Updates every 2 ms of wall time, spinning in between, so the 1 Hz diagnostics timer always finds a fresh tick.
  // Returns when done() holds or after `duration`, with done().
  bool run_for(std::chrono::milliseconds duration, const std::function<bool()>& done = [] { return false; }) {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (!done() && std::chrono::steady_clock::now() < end) {
      update();
      executor_.spin_some();
      std::this_thread::sleep_for(2ms);
    }
    return done();
  }
  static std::string value(const DiagnosticStatus& status, const std::string& key) {
    for (const auto& kv : status.values)
      if (kv.key == key) return kv.value;
    return "(missing)";
  }
  // Steps until the controller is in `state`; false after `ticks` steps.
  bool step_until(State state, int ticks = 10000) {
    for (int n = 0; n < ticks && controller_->state() != state; ++n) step();
    return controller_->state() == state;
  }
  // Where a request of ACCEPTANCE.md 2.5 is made. Align·Join is split where its join (phase ②) begins.
  enum class At { Init, Passive, StandUp, Stand, AlignBeforeJoin, AlignJoining, Walk, Return, SitDown, Error };
  // From a fresh activation, the plant following and at rest at measured_q, to `at` (needs the inline policy).
  void reach(At at) {
    if (controller_->get_node()->get_current_state().label() == "active") {
      ASSERT_EQ(controller_->get_node()->deactivate().label(), "inactive");
    }
    for (int i = 0; i < kJoints; ++i) set(kNames[i] + "/position", measured_q(i));
    ASSERT_TRUE(activate());
    if (at == At::Init) return step(10);
    ASSERT_TRUE(step_until(State::Passive, kInitTicks));
    switch (at) {
      case At::StandUp:
        ASSERT_TRUE(request(Req::MODE_STAND));
        return step(10);
      case At::SitDown:
      case At::Stand:
      case At::AlignBeforeJoin:
      case At::AlignJoining:
      case At::Walk:
      case At::Return:
        ASSERT_TRUE(request(Req::MODE_STAND));
        ASSERT_TRUE(step_until(State::Stand));
        break;
      case At::Error:
        ASSERT_TRUE(request(Req::MODE_DAMPING));
        return step(1 + kSettleTicks);   // still for a whole window, so a clear can take
      default:
        return;
    }
    if (at == At::SitDown) {
      ASSERT_TRUE(request(Req::MODE_PASSIVE));
      ASSERT_TRUE(step_until(State::SitDown));
      return step(10);
    }
    if (at == At::Stand) return;
    ASSERT_TRUE(request(Req::MODE_WALK));
    ASSERT_TRUE(step_until(State::AlignJoin));   // its first tick, still in the pose move
    if (at == At::AlignBeforeJoin) return;
    // The join blends the gains from the stand gains to the policy's: once kp has moved, phase ② has begun.
    for (int n = 0; n < 5000 && controller_->state() == State::AlignJoin && command(0, "kp") == kStandKp[0]; ++n)
      step();
    ASSERT_EQ(controller_->state(), State::AlignJoin);
    if (at == At::AlignJoining) return;
    ASSERT_TRUE(step_until(State::Walk));
    if (at == At::Walk) return;
    ASSERT_TRUE(request(Req::MODE_STAND));
    ASSERT_TRUE(step_until(State::Return));
    step(10);
  }
  // Steps until the states passed through, the current one first, are `path` and the last has held for kRest ticks,
  // or they can no longer become `path`. Returns them.
  std::vector<State> follow_path(const std::vector<State>& path) {
    constexpr int kRest = 250;
    std::vector<State> seen = {controller_->state()};
    for (int n = 0, held = 0; n < 15000 && (seen != path || held < kRest); ++n) {
      if (seen.size() > path.size() || !std::equal(seen.begin(), seen.end(), path.begin())) break;
      step();
      if (controller_->state() == seen.back()) {
        ++held;
      } else {
        seen.push_back(controller_->state());
        held = 0;
      }
    }
    return seen;
  }
  static std::string names(const std::vector<State>& states) {
    static const char* const kStateNames[] = {"Passive", "StandUp", "Stand", "AlignJoin", "Walk",
                                              "Return",  "SitDown", "Error", "Init"};
    std::string s;
    for (const State state : states) s += std::string(s.empty() ? "" : " → ") + kStateNames[int(state)];
    return s;
  }

  std::shared_ptr<quad_controller::QuadController> controller_ = std::make_shared<quad_controller::QuadController>();
  std::map<std::string, std::shared_ptr<hi::StateInterface>> state_;
  std::map<std::string, std::shared_ptr<hi::CommandInterface>> command_;
  std::shared_ptr<rclcpp::Node> probe_;
  rclcpp::Subscription<QuadState>::SharedPtr state_sub_;
  rclcpp::Subscription<QuadDebug>::SharedPtr debug_sub_;
  rclcpp::Client<quad_msgs::srv::SetLocomotionMode>::SharedPtr client_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Duration offset_{0, 0};   // added to the ROS time of every update()
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::optional<QuadState> last_;
  std::vector<QuadDebug> debug_;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr diagnostics_sub_;
  std::vector<DiagnosticStatus> statuses_;   // "quad_controller: state" from /diagnostics
};

}  // namespace

TEST_F(QuadControllerTest, InterfacesReachCoreAndEveryCommandLandsOnItsJoint) {
  start();
  std::string message;
  EXPECT_FALSE(request(Req::MODE_STAND, &message)) << "refused while inactive";
  EXPECT_EQ(message, "제어기가 활성 상태가 아닙니다");
  ASSERT_TRUE(activate());
  update(kInitTicks - 1);   // Init; the next update is its last tick

  // Passive: damping at the measured angle of the same joint.
  const QuadState passive = state_after_update();
  EXPECT_EQ(passive.state, QuadState::STATE_PASSIVE);
  for (int i = 0; i < kJoints; ++i) EXPECT_EQ(command(i, "position"), measured_q(i)) << kNames[i];
  expect_damping("passive");

  // First StandUp tick: gains ramp from damping towards the stand gains, s = 1 / (gain_ramp_s / dt).
  ASSERT_TRUE(request(Req::MODE_STAND));
  const QuadState up = state_after_update();
  EXPECT_EQ(up.state, QuadState::STATE_STAND_UP);
  EXPECT_EQ(up.fault_code, 0);   // the identity orientation was read as level (no TILT)
  const double s = kDefault.dt / kDefault.gain_ramp_s;
  for (int i = 0; i < kJoints; ++i) {
    EXPECT_EQ(command(i, "position"), measured_q(i)) << kNames[i];
    EXPECT_NEAR(command(i, "kp"), kStandKp[i] * s, 1e-9) << kNames[i];
    EXPECT_NEAR(command(i, "kd"), kDampingKd[i] + (kStandKd[i] - kDampingKd[i]) * s, 1e-9) << kNames[i];
    EXPECT_EQ(command(i, "velocity"), 0.0) << kNames[i];
    EXPECT_EQ(command(i, "effort"), 0.0) << kNames[i];
  }

  // Upside down while standing up. Tilt sees only x² + y² against w² + z², so this catches an x/w mix-up but not a
  // w/z or x/y swap; ImuReachesThePolicyInPlace checks every component.
  set("imu/orientation.w", 0);
  set("imu/orientation.x", 1);
  const QuadState tilt = state_after_update();
  EXPECT_EQ(tilt.state, QuadState::STATE_ERROR);
  EXPECT_EQ(tilt.fault_code, QuadState::FAULT_TILT);
}

TEST_F(QuadControllerTest, FaultOnOneJointNamesThatJoint) {
  start();
  struct Case { int joint; const char* interface; double value; uint16_t fault; const char* detail; int ticks = 1; };
  const std::vector<Case> cases = {
      {7, "fault", 3, QuadState::FAULT_MOTOR_FAULT, "MOTOR_FAULT RL_hip_pitch"},
      {4, "mode", 0, QuadState::FAULT_MOTOR_NOT_RUNNING, "MOTOR_NOT_RUNNING FR_hip_pitch"},
      {10, "age", 151, QuadState::FAULT_JOINT_FEEDBACK_LOST, "JOINT_FEEDBACK_LOST RR_hip_pitch"},
      {2, "position", std::nan(""), QuadState::FAULT_INPUT_INVALID, "INPUT_INVALID FL_knee_pitch"},
      {5, "velocity", std::nan(""), QuadState::FAULT_INPUT_INVALID, "INPUT_INVALID FR_knee_pitch"},
      {9, "velocity", -25.0, QuadState::FAULT_JOINT_VELOCITY, "JOINT_VELOCITY RR_hip_roll", 10},
  };
  ASSERT_TRUE(activate());
  update(kInitTicks);
  for (const Case& c : cases) {
    const std::string where = std::string(c.interface) + " of " + kNames[c.joint];
    // From StandUp, where kp > 0, so the drop to damping shows.
    ASSERT_TRUE(request(Req::MODE_STAND)) << where;
    update(10);
    ASSERT_GT(command(0, "kp"), 0.0) << where;
    const double good = state_.at(kNames[c.joint] + "/" + c.interface)->get_optional().value();
    set(kNames[c.joint] + "/" + c.interface, c.value);
    if (c.ticks > 1) update(c.ticks - 1);   // joint_velocity_limit_ticks
    const QuadState error = state_after_update();
    EXPECT_EQ(error.state, QuadState::STATE_ERROR) << where;
    EXPECT_EQ(error.fault_code, c.fault) << where;
    EXPECT_EQ(error.last_stop_detail, c.detail) << where;
    EXPECT_EQ(error.goal_mode, Req::MODE_PASSIVE) << where;
    expect_damping(where);
    std::string message;
    EXPECT_FALSE(request(Req::MODE_STAND, &message)) << where;
    EXPECT_EQ(message, "Error 상태입니다. 먼저 MODE_CLEAR로 해제하세요") << where;
    // Clear for the next case: the joints must be still for a whole window, and a clear leads through Init.
    set(kNames[c.joint] + "/" + c.interface, good);
    update(kSettleTicks);
    ASSERT_TRUE(request(Req::MODE_CLEAR)) << where;
    update(kInitTicks);   // the clearing tick, then Init
    ASSERT_EQ(state_after_update().state, QuadState::STATE_PASSIVE) << where;
  }
}

// SAF-09: feedback older than the hold limit shows as the last stop, without Error.
TEST_F(QuadControllerTest, ShortFeedbackLossIsReportedWithoutError) {
  start();
  ASSERT_TRUE(activate());
  update(kInitTicks);
  ASSERT_TRUE(request(Req::MODE_STAND));
  update(10);
  set(kNames[9] + "/age", 11);
  const QuadState held = state_after_update();
  EXPECT_EQ(held.state, QuadState::STATE_STAND_UP);
  EXPECT_EQ(held.fault_code, 0);
  EXPECT_EQ(held.last_stop_code, QuadState::FAULT_JOINT_FEEDBACK_LOST);
  EXPECT_EQ(held.last_stop_detail, "JOINT_FEEDBACK_LOST RR_hip_roll");
}

TEST_F(QuadControllerTest, WalkNeedsAPolicyAndReactivationStartsOver) {
  start();
  ASSERT_TRUE(activate());
  update(kInitTicks);
  std::string message;
  EXPECT_FALSE(request(Req::MODE_WALK, &message));
  EXPECT_EQ(message, "정책이 준비되지 않았습니다");

  ASSERT_TRUE(request(Req::MODE_STAND));
  update(50);
  ASSERT_GT(command(0, "kp"), 0.0);
  for (int i = 0; i < kJoints; ++i) set(kNames[i] + "/position", measured_q(i) - 0.002);
  // Left unread by any update(): replayed after reactivation, it would end in Error.
  ASSERT_TRUE(request(Req::MODE_DAMPING));
  ASSERT_EQ(controller_->get_node()->deactivate().label(), "inactive");
  expect_damping("deactivated");
  for (int i = 0; i < kJoints; ++i) EXPECT_EQ(command(i, "position"), measured_q(i) - 0.002) << kNames[i];
  EXPECT_FALSE(request(Req::MODE_STAND));

  drain();
  ASSERT_TRUE(activate());
  const rclcpp::Time first = update();
  const auto published = [&] {
    for (const auto& m : debug_)
      if (rclcpp::Time(m.header.stamp, first.get_clock_type()) == first) return true;
    return false;
  };
  ASSERT_TRUE(spin_until(published));
  for (const auto& m : debug_) {
    if (rclcpp::Time(m.header.stamp, first.get_clock_type()) == first) { EXPECT_EQ(m.tick, 0u); }
  }
  // Nothing requested before deactivation is replayed: not the pending DAMPING, and not the STAND (Init would drop
  // that one anyway).
  update(200);
  const QuadState state = state_after_update();
  EXPECT_EQ(state.state, QuadState::STATE_PASSIVE);
  EXPECT_EQ(state.goal_mode, Req::MODE_PASSIVE);
  expect_damping("reactivated");
}

// Every IMU component reaches Core in place: the first policy step of the join sees the robot still at the policy's
// reference pose (the align move ends there and the plant follows exactly), so its whole observation is known.
// The test runs the same policy on that observation and compares action_raw; a swapped component changes it.
TEST_F(QuadControllerTest, ImuReachesThePolicyInPlace) {
  start({{"policy.spec_file", std::string(QUAD_POLICY_YAML)}, {"policy.package_dir", std::string(QUAD_MODEL_DIR)},
         {"policy.mode", "inline"}});
  // Asymmetric: roll 0.08, pitch -0.05, yaw 0.6, so w, x, y, z all differ; angular velocity distinct per axis.
  const Eigen::Quaterniond orientation(Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitZ()) *
                                       Eigen::AngleAxisd(-0.05, Eigen::Vector3d::UnitY()) *
                                       Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitX()));
  const std::array<double, 3> angular_velocity = {0.31, -0.17, 0.52};
  set("imu/orientation.x", orientation.x());
  set("imu/orientation.y", orientation.y());
  set("imu/orientation.z", orientation.z());
  set("imu/orientation.w", orientation.w());
  for (int k = 0; k < 3; ++k) set(std::string("imu/angular_velocity.") + "xyz"[k], angular_velocity[k]);
  ASSERT_TRUE(activate());
  update(kInitTicks);
  ASSERT_TRUE(request(Req::MODE_WALK));

  std::string error;
  auto policy = quad_policy::load_policy(QUAD_POLICY_YAML, QUAD_MODEL_DIR, &error);
  ASSERT_TRUE(policy) << error;
  const auto& pose = policy->spec().default_pose;
  // The plant follows the commanded position exactly; fast until the align move reaches the reference pose.
  const auto follow = [&] {
    for (int i = 0; i < kJoints; ++i) set(kNames[i] + "/position", command(i, "position"));
  };
  const auto at_pose = [&] {
    for (int i = 0; i < kJoints; ++i)
      if (command(i, "position") != pose[i]) return false;
    return true;
  };
  bool reached = false;
  for (int n = 0; n < 12000 && !reached; ++n) {   // go2 rise 9 s + align move
    update();
    follow();
    reached = at_pose();
  }
  ASSERT_TRUE(reached) << "the align move never reached the policy's reference pose";
  // Tick by tick now, so the debug message of the first applied result is published.
  debug_.clear();
  const auto applied = [this] {
    for (const auto& m : debug_)
      if (m.policy_request_tick != 0) return true;
    return false;
  };
  for (int n = 0; n < 30 && !applied(); ++n) {
    drain();
    update();
    follow();
  }
  ASSERT_TRUE(spin_until(applied)) << "no policy result applied";
  const QuadDebug first = *std::find_if(debug_.begin(), debug_.end(), [](const QuadDebug& m) {
    return m.policy_request_tick != 0;
  });

  const auto action = [&](const Eigen::Quaterniond& q, const std::array<double, 3>& w) {
    quad_policy::Sample sample;
    const quad_core::Vec3 g = quad_core::projected_gravity(q.normalized());
    for (int k = 0; k < 3; ++k) {
      sample.projected_gravity[k] = g[k];
      sample.angular_velocity[k] = w[k];
    }
    for (int i = 0; i < kJoints; ++i) sample.q[i] = pose[i];
    policy->reset();
    return policy->step(sample).action_raw;
  };
  const auto distance = [&](const std::array<double, 12>& a) {
    double d = 0;
    for (int i = 0; i < kJoints; ++i) d = std::max(d, std::abs(a[i] - double(first.action_raw[i])));
    return d;
  };
  const auto& w = angular_velocity;
  const Eigen::Quaterniond q = orientation;
  EXPECT_LT(distance(action(q, w)), 1e-4);
  // Each swap must move the result clearly, or this test could not see it.
  const std::vector<std::pair<std::string, std::array<double, 12>>> swaps = {
      {"orientation w/z", action(Eigen::Quaterniond(q.z(), q.x(), q.y(), q.w()), w)},
      {"orientation x/y", action(Eigen::Quaterniond(q.w(), q.y(), q.x(), q.z()), w)},
      {"orientation w/x", action(Eigen::Quaterniond(q.x(), q.w(), q.y(), q.z()), w)},
      {"angular velocity x/y", action(q, {w[1], w[0], w[2]})},
      {"angular velocity y/z", action(q, {w[0], w[2], w[1]})},
  };
  for (const auto& [name, a] : swaps) EXPECT_GT(distance(a), 1e-3) << name;
}

// PUB-05: /quad_state shows the command the policy sees, after the policy's dead zone (0.15 m/s on xy, yaw kept).
TEST_F(QuadControllerTest, StateShowsCommandAfterDeadzone) {
  start({{"policy.spec_file", std::string(QUAD_POLICY_YAML)}, {"policy.package_dir", std::string(QUAD_MODEL_DIR)},
         {"policy.mode", "inline"}});
  ASSERT_TRUE(activate());
  update(kInitTicks);
  reach_walk();
  send_velocity(0.10, 0.05, 0.3);
  update(150);   // wz reaches 0.3 after 100 ticks at 1.5 rad/s²
  const QuadState state = state_after_update();
  EXPECT_EQ(state.state, QuadState::STATE_WALK);
  EXPECT_EQ(state.velocity_command[0], 0.0f);
  EXPECT_EQ(state.velocity_command[1], 0.0f);
  EXPECT_FLOAT_EQ(state.velocity_command[2], 0.3f);
}

// RT-07: the age of /cmd_vel is steady time since it arrived, whatever the ROS time given to update() says.
TEST_F(QuadControllerTest, CommandAgeUsesSteadyClock) {
  start({{"policy.spec_file", std::string(QUAD_POLICY_YAML)}, {"policy.package_dir", std::string(QUAD_MODEL_DIR)},
         {"policy.mode", "inline"}});
  ASSERT_TRUE(activate());
  update(kInitTicks);
  reach_walk();

  // The ROS clock jumps an hour back: a command that has just arrived is still new.
  offset_ = rclcpp::Duration(-3600s);
  send_velocity(0, 0, 0.5);   // yaw: /quad_state shows it without a dead zone
  const rclcpp::Time arrived = controller_->get_node()->now();
  update(50);
  const QuadState fresh = state_after_update();
  EXPECT_EQ(fresh.state, QuadState::STATE_WALK);
  EXPECT_GT(fresh.velocity_command[2], 0.1f);   // 51 ticks or more since it arrived, at 1.5 rad/s²: 0.153 or more

  // 600 ms later, with a ROS time that says it has just arrived: the command is old and goes to 0 (CMD-02, CMD-03).
  std::this_thread::sleep_for(600ms);
  offset_ = arrived - controller_->get_node()->now();
  update(100);   // from 0.3 at most, at 2 · 1.5 rad/s²: 0 within 50 ticks
  const QuadState stale = state_after_update();
  EXPECT_EQ(stale.state, QuadState::STATE_WALK);
  EXPECT_EQ(stale.velocity_command[2], 0.0f);
}

// FSM-23, CMD-11: in Init only the soft stop is taken.
TEST_F(QuadControllerTest, InitRejectsEverythingButSoftStop) {
  start({{"policy.spec_file", std::string(QUAD_POLICY_YAML)}, {"policy.package_dir", std::string(QUAD_MODEL_DIR)},
         {"policy.mode", "inline"}});
  ASSERT_TRUE(activate());
  update(10);
  for (const uint8_t mode : {Req::MODE_PASSIVE, Req::MODE_STAND, Req::MODE_WALK, Req::MODE_CLEAR}) {
    std::string message;
    EXPECT_FALSE(request(mode, &message)) << "mode " << int(mode);
    EXPECT_EQ(message, "Init 상태입니다. 안전검사를 마치고 Passive가 되면 다시 요청하세요") << "mode " << int(mode);
  }
  EXPECT_TRUE(request(Req::MODE_DAMPING));
  const QuadState stopped = state_after_update();
  EXPECT_EQ(stopped.state, QuadState::STATE_ERROR);
  EXPECT_EQ(stopped.fault_code, QuadState::FAULT_OPERATOR_STOP);
}

// ACCEPTANCE.md 2.5 (V-03), every cell: whether the service accepts the request, the states the robot then passes
// through (rule 2: none skipped), and the goal it rests with. "거절" is accepted == false; "무시" and "변화 없음" are
// accepted and change nothing, also not later: after an ignored CLEAR a soft stop must stay in Error.
TEST_F(QuadControllerTest, RequestTableMatchesAcceptance) {
  start({{"policy.spec_file", std::string(QUAD_POLICY_YAML)}, {"policy.package_dir", std::string(QUAD_MODEL_DIR)},
         {"policy.mode", "inline"}});
  using S = State;
  struct Cell { At at; uint8_t mode; bool accepted; std::vector<S> path; };
  const uint8_t P = Req::MODE_PASSIVE, ST = Req::MODE_STAND, W = Req::MODE_WALK, D = Req::MODE_DAMPING,
                C = Req::MODE_CLEAR;
  const std::vector<Cell> table = {
      {At::Init, P, false, {S::Init, S::Passive}},
      {At::Init, ST, false, {S::Init, S::Passive}},
      {At::Init, W, false, {S::Init, S::Passive}},
      {At::Init, D, true, {S::Init, S::Error}},
      {At::Init, C, false, {S::Init, S::Passive}},

      {At::Passive, P, true, {S::Passive}},
      {At::Passive, ST, true, {S::Passive, S::StandUp, S::Stand}},
      {At::Passive, W, true, {S::Passive, S::StandUp, S::Stand, S::AlignJoin, S::Walk}},
      {At::Passive, D, true, {S::Passive, S::Error}},
      {At::Passive, C, true, {S::Passive}},

      {At::StandUp, P, true, {S::StandUp, S::Stand, S::SitDown, S::Passive}},
      {At::StandUp, ST, true, {S::StandUp, S::Stand}},
      {At::StandUp, W, true, {S::StandUp, S::Stand, S::AlignJoin, S::Walk}},
      {At::StandUp, D, true, {S::StandUp, S::Error}},
      {At::StandUp, C, true, {S::StandUp, S::Stand}},

      {At::Stand, P, true, {S::Stand, S::SitDown, S::Passive}},
      {At::Stand, ST, true, {S::Stand}},
      {At::Stand, W, true, {S::Stand, S::AlignJoin, S::Walk}},
      {At::Stand, D, true, {S::Stand, S::Error}},
      {At::Stand, C, true, {S::Stand}},

      {At::AlignBeforeJoin, P, true, {S::AlignJoin, S::Stand, S::SitDown, S::Passive}},
      {At::AlignBeforeJoin, ST, true, {S::AlignJoin, S::Stand}},
      {At::AlignBeforeJoin, W, true, {S::AlignJoin, S::Walk}},
      {At::AlignBeforeJoin, D, true, {S::AlignJoin, S::Error}},
      {At::AlignBeforeJoin, C, true, {S::AlignJoin, S::Walk}},

      {At::AlignJoining, P, true, {S::AlignJoin, S::Walk, S::Return, S::Stand, S::SitDown, S::Passive}},
      {At::AlignJoining, ST, true, {S::AlignJoin, S::Walk, S::Return, S::Stand}},
      {At::AlignJoining, W, true, {S::AlignJoin, S::Walk}},
      {At::AlignJoining, D, true, {S::AlignJoin, S::Error}},
      {At::AlignJoining, C, true, {S::AlignJoin, S::Walk}},

      {At::Walk, P, true, {S::Walk, S::Return, S::Stand, S::SitDown, S::Passive}},
      {At::Walk, ST, true, {S::Walk, S::Return, S::Stand}},
      {At::Walk, W, true, {S::Walk}},
      {At::Walk, D, true, {S::Walk, S::Error}},
      {At::Walk, C, true, {S::Walk}},

      {At::Return, P, true, {S::Return, S::Stand, S::SitDown, S::Passive}},
      {At::Return, ST, true, {S::Return, S::Stand}},
      {At::Return, W, true, {S::Return, S::Stand, S::AlignJoin, S::Walk}},
      {At::Return, D, true, {S::Return, S::Error}},
      {At::Return, C, true, {S::Return, S::Stand}},

      {At::SitDown, P, true, {S::SitDown, S::Passive}},
      {At::SitDown, ST, true, {S::SitDown, S::Passive, S::StandUp, S::Stand}},
      {At::SitDown, W, true, {S::SitDown, S::Passive, S::StandUp, S::Stand, S::AlignJoin, S::Walk}},
      {At::SitDown, D, true, {S::SitDown, S::Error}},
      {At::SitDown, C, true, {S::SitDown, S::Passive}},

      {At::Error, P, true, {S::Error}},
      {At::Error, ST, false, {S::Error}},
      {At::Error, W, false, {S::Error}},
      {At::Error, D, true, {S::Error}},
      {At::Error, C, true, {S::Error, S::Init, S::Passive}},
  };
  ASSERT_EQ(table.size(), 50u);
  for (std::size_t k = 0; k < table.size(); ++k) {
    const Cell& cell = table[k];
    const std::string where = "row " + std::to_string(k / 5 + 1) + ", mode " + std::to_string(cell.mode);
    reach(cell.at);
    ASSERT_FALSE(HasFatalFailure()) << where;
    ASSERT_EQ(controller_->state(), cell.path.front()) << where;
    EXPECT_EQ(request(cell.mode), cell.accepted) << where;
    EXPECT_EQ(names(follow_path(cell.path)), names(cell.path)) << where;
    const S rest = cell.path.back();
    const uint8_t goal = rest == S::Stand ? Req::MODE_STAND : rest == S::Walk ? Req::MODE_WALK : Req::MODE_PASSIVE;
    EXPECT_EQ(state_after_update().goal_mode, goal) << where;
    if (cell.mode == C && cell.at != At::Error) {
      ASSERT_TRUE(request(Req::MODE_DAMPING)) << where;
      step(1 + 2 * kSettleTicks);   // still: a CLEAR kept from before would take
      EXPECT_EQ(controller_->state(), S::Error) << where;
    }
  }
}

// Review Focus 2: several requests between two ticks, the last one counts.
TEST_F(QuadControllerTest, LastOfSeveralRequestsInOneTickWins) {
  start({{"policy.spec_file", std::string(QUAD_POLICY_YAML)}, {"policy.package_dir", std::string(QUAD_MODEL_DIR)},
         {"policy.mode", "inline"}});
  reach(At::Stand);
  ASSERT_FALSE(HasFatalFailure());
  for (const uint8_t mode : {Req::MODE_STAND, Req::MODE_WALK, Req::MODE_STAND}) ASSERT_TRUE(request(mode));
  EXPECT_EQ(names(follow_path({State::Stand})), names({State::Stand}));
  EXPECT_EQ(state_after_update().goal_mode, Req::MODE_STAND);

  for (const uint8_t mode : {Req::MODE_WALK, Req::MODE_PASSIVE, Req::MODE_WALK}) ASSERT_TRUE(request(mode));
  EXPECT_EQ(names(follow_path({State::Stand, State::AlignJoin, State::Walk})),
            names({State::Stand, State::AlignJoin, State::Walk}));
}

// One CAN bus per leg, [FL, FR, RL, RR]; an error on any of them stops the robot (DESIGN.md 10).
TEST_F(QuadControllerTest, BusFaultReachesCore) {
  start();
  ASSERT_TRUE(activate());
  update(kInitTicks);
  for (const char* bus : {"bus_FL", "bus_FR", "bus_RL", "bus_RR"}) {
    ASSERT_EQ(state_after_update().state, QuadState::STATE_PASSIVE) << bus;
    set(std::string(bus) + "/fault", 1);
    const QuadState error = state_after_update();
    EXPECT_EQ(error.state, QuadState::STATE_ERROR) << bus;
    EXPECT_EQ(error.fault_code, QuadState::FAULT_CAN_BUS_ERROR) << bus;
    EXPECT_EQ(error.last_stop_detail, "CAN_BUS_ERROR") << bus;
    set(std::string(bus) + "/fault", 0);
    update(kSettleTicks);
    ASSERT_TRUE(request(Req::MODE_CLEAR)) << bus;
    update(kInitTicks);
  }
}

// FSM-19: every activation runs the checks again. With the IMU gone the robot waits in Init and times out (T-02).
TEST_F(QuadControllerTest, ReactivationStartsInInit) {
  start();
  ASSERT_TRUE(activate());
  EXPECT_EQ(state_after_update().state, QuadState::STATE_INIT);
  update(kInitTicks);
  ASSERT_EQ(state_after_update().state, QuadState::STATE_PASSIVE);

  ASSERT_EQ(controller_->get_node()->deactivate().label(), "inactive");
  set("imu/orientation.w", 0);
  drain();
  ASSERT_TRUE(activate());
  EXPECT_EQ(state_after_update().state, QuadState::STATE_INIT);
  update(std::lround(kDefault.init_timeout_s / kDefault.dt) - 3);
  EXPECT_EQ(state_after_update().state, QuadState::STATE_INIT);
  const QuadState timeout = state_after_update();
  EXPECT_EQ(timeout.state, QuadState::STATE_ERROR);
  EXPECT_EQ(timeout.fault_code, QuadState::FAULT_INIT_TIMEOUT);
  EXPECT_EQ(timeout.last_stop_detail, "INIT_TIMEOUT");
}

// An Init that timed out is an Error like any other (T-02): once its cause is gone, a clear made after a whole still
// window in Error goes back to Init (T-14), whose checks then pass (T-01).
TEST_F(QuadControllerTest, InitTimeoutClearsThroughInitToPassive) {
  start();
  set("imu/orientation.w", 0);   // no valid IMU: Init waits for it until the timeout
  ASSERT_TRUE(activate());
  update(std::lround(kDefault.init_timeout_s / kDefault.dt) - 1);
  const QuadState timeout = state_after_update();
  ASSERT_EQ(timeout.state, QuadState::STATE_ERROR);
  ASSERT_EQ(timeout.fault_code, QuadState::FAULT_INIT_TIMEOUT);

  set("imu/orientation.w", 1);   // the cause goes away
  ASSERT_TRUE(request(Req::MODE_CLEAR));   // the service takes it, but Core drops it: not still for a window yet
  EXPECT_EQ(state_after_update().state, QuadState::STATE_ERROR);
  update(kSettleTicks);
  ASSERT_TRUE(request(Req::MODE_CLEAR));   // made again
  const QuadState init = state_after_update();
  EXPECT_EQ(init.state, QuadState::STATE_INIT);
  EXPECT_EQ(init.fault_code, QuadState::FAULT_NONE);
  update(kInitTicks);
  const QuadState passive = state_after_update();
  EXPECT_EQ(passive.state, QuadState::STATE_PASSIVE);
  EXPECT_EQ(passive.fault_code, QuadState::FAULT_NONE);
  EXPECT_EQ(passive.last_stop_code, QuadState::FAULT_INIT_TIMEOUT);
}

// PUB-03: the 1 Hz /diagnostics status shows the latest tick, the joint temperatures and the cancelled requests.
TEST_F(QuadControllerTest, DiagnosticsShowTheLatestTick) {
  start();
  ASSERT_TRUE(activate());
  update(kInitTicks);
  ASSERT_EQ(state_after_update().state, QuadState::STATE_PASSIVE);
  set("imu/orientation.w", 0);   // Passive does not check the IMU, but a stand-up needs it (T-03)
  ASSERT_TRUE(request(Req::MODE_STAND));
  update(2);
  const auto cancelled = [&] { return !statuses_.empty() && value(statuses_.back(), "cancelled_requests") == "1"; };
  for (int n = 0; n < 300 && !cancelled(); ++n) {
    executor_.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(cancelled()) << "no /diagnostics with the cancelled request within 3 s";
  const DiagnosticStatus& status = statuses_.back();
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(value(status, "state"), "PASSIVE");
  EXPECT_EQ(value(status, "max_motor_temperature"), "41.0");   // joint 11
  EXPECT_EQ(value(status, "waiting_for"), "");
}

// W-9: the warning temperature is a parameter. At the default 135 °C, 41 °C is OK (DiagnosticsShowTheLatestTick);
// with the parameter at 41 it warns.
TEST_F(QuadControllerTest, WarningTemperatureIsAParameter) {
  start({{"motor_warning_temperature", 41.0}});
  ASSERT_TRUE(activate());
  update(kInitTicks);
  ASSERT_EQ(state_after_update().state, QuadState::STATE_PASSIVE);
  const auto passive = [&] { return !statuses_.empty() && value(statuses_.back(), "state") == "PASSIVE"; };
  ASSERT_TRUE(run_for(3s, passive));
  EXPECT_EQ(statuses_.back().level, DiagnosticStatus::WARN) << statuses_.back().message;   // joint 11 at 41.0

  set(kNames[11] + "/temperature", 40.9);
  statuses_.clear();
  ASSERT_TRUE(run_for(3s, passive));
  EXPECT_EQ(statuses_.back().level, DiagnosticStatus::OK) << statuses_.back().message;
  EXPECT_EQ(value(statuses_.back(), "max_motor_temperature"), "40.9");
}

// FSM-25: a cancelled request is logged once, from the diagnostics timer; a count that stays the same logs nothing.
TEST_F(QuadControllerTest, CancelledRequestIsLoggedOnce) {
  start();
  ASSERT_TRUE(activate());
  update(kInitTicks);
  ASSERT_EQ(state_after_update().state, QuadState::STATE_PASSIVE);
  set("imu/orientation.w", 0);   // a stand-up needs the IMU (T-03): STAND is cancelled

  static std::vector<std::string> lines;   // the timer logs on this thread, inside spin_some()
  lines.clear();
  const rcutils_logging_output_handler_t previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler([](const rcutils_log_location_t*, int, const char* name,
                                        rcutils_time_point_value_t, const char* format, va_list* args) {
    char text[512];
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(text, sizeof text, format, copy);
    va_end(copy);
    if (std::string(name) == "quad_controller" && std::string(text).find("취소") != std::string::npos)
      lines.push_back(text);
  });
  const bool requested = request(Req::MODE_STAND);
  statuses_.clear();
  run_for(3500ms);
  rcutils_logging_set_output_handler(previous);
  ASSERT_TRUE(requested);
  ASSERT_GE(statuses_.size(), 3u) << "the timer must have run at least twice after the first report";
  EXPECT_EQ(value(statuses_.back(), "cancelled_requests"), "1");
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find("1개"), std::string::npos) << lines[0];
}

// A second configure keeps the one diagnostics timer: two would publish twice a second.
TEST_F(QuadControllerTest, ReconfigureKeepsOneDiagnosticsTimer) {
  start();
  ASSERT_TRUE(activate());
  ASSERT_EQ(controller_->get_node()->deactivate().label(), "inactive");
  ASSERT_EQ(controller_->get_node()->cleanup().label(), "unconfigured");
  std::this_thread::sleep_for(500ms);   // a second timer would fire half a period after the first
  ASSERT_EQ(controller_->configure().label(), "inactive");
  ASSERT_TRUE(activate());
  run_for(500ms);
  statuses_.clear();
  run_for(4s);
  EXPECT_GE(statuses_.size(), 3u);
  EXPECT_LE(statuses_.size(), 5u);
}

// policy.thread_priority must be in 0..98 and policy.cpu -1 or a core of this machine; anything else fails configure.
TEST_F(QuadControllerTest, PolicyThreadParametersAreChecked) {
  const int64_t cpus = sysconf(_SC_NPROCESSORS_CONF);
  const auto configures = [](int64_t priority, int64_t cpu) {
    auto controller = std::make_shared<quad_controller::QuadController>();
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "quad_controller";
    params.update_rate = 500;
    params.controller_manager_update_rate = 500;
    params.node_options = controller->define_custom_node_options().parameter_overrides(
        {{"policy.thread_priority", priority}, {"policy.cpu", cpu}});
    EXPECT_EQ(controller->init(params), controller_interface::return_type::OK);
    return controller->configure().label() == "inactive";
  };
  EXPECT_TRUE(configures(0, -1));
  EXPECT_TRUE(configures(98, cpus - 1));
  EXPECT_FALSE(configures(-1, -1));
  EXPECT_FALSE(configures(99, -1));
  EXPECT_FALSE(configures(0, -2));
  EXPECT_FALSE(configures(0, cpus));
}
