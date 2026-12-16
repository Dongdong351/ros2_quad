#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "quad_controller/quad_controller.hpp"
#include "rclcpp/rclcpp.hpp"

// QuadController with fake hardware interfaces, as the controller manager drives it: init, configure, assign the
// interfaces, activate, update every 2 ms. Mode requests go through the real /set_locomotion_mode service.

using namespace std::chrono_literals;
using quad_msgs::msg::QuadDebug;
using quad_msgs::msg::QuadState;
using Req = quad_msgs::srv::SetLocomotionMode::Request;
namespace hi = hardware_interface;

namespace {

constexpr int kJoints = 12;
const std::vector<std::string> kNames = {"FL_hip_roll", "FL_hip_pitch", "FL_knee_pitch", "FR_hip_roll",
                                         "FR_hip_pitch", "FR_knee_pitch", "RL_hip_roll", "RL_hip_pitch",
                                         "RL_knee_pitch", "RR_hip_roll", "RR_hip_pitch", "RR_knee_pitch"};
const quad_core::Config kDefault = quad_core::default_config();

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

  void SetUp() override {
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "quad_controller";
    params.update_rate = 500;
    params.controller_manager_update_rate = 500;
    params.node_options = controller_->define_custom_node_options().parameter_overrides(
        {{"stand_kp", kStandKp}, {"stand_kd", kStandKd}, {"damping_kd", kDampingKd}, {"state_publish_rate", 500.0}});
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
    ASSERT_EQ(state_.size(), 12u * 7 + 11);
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
    debug_sub_ =
        probe_->create_subscription<QuadDebug>("/quad_debug", 100, [this](const QuadDebug& m) { debug_.push_back(m); });
    client_ = probe_->create_client<quad_msgs::srv::SetLocomotionMode>("/set_locomotion_mode");
    executor_.add_node(controller_->get_node()->get_node_base_interface());
    executor_.add_node(probe_);
  }

  void TearDown() override {
    executor_.remove_node(probe_);
    executor_.remove_node(controller_->get_node()->get_node_base_interface());
  }

  void set(const std::string& name, double value) { ASSERT_TRUE(state_.at(name)->set_value(value)) << name; }
  double command(int joint, const char* name) const {
    return command_.at(kNames[joint] + "/" + name)->get_optional().value();
  }
  bool activate() { return controller_->get_node()->activate().label() == "active"; }
  rclcpp::Time update(int ticks = 1) {
    rclcpp::Time time = controller_->get_node()->now();
    for (int n = 0; n < ticks; ++n) {
      time = controller_->get_node()->now();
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

  std::shared_ptr<quad_controller::QuadController> controller_ = std::make_shared<quad_controller::QuadController>();
  std::map<std::string, std::shared_ptr<hi::StateInterface>> state_;
  std::map<std::string, std::shared_ptr<hi::CommandInterface>> command_;
  std::shared_ptr<rclcpp::Node> probe_;
  rclcpp::Subscription<QuadState>::SharedPtr state_sub_;
  rclcpp::Subscription<QuadDebug>::SharedPtr debug_sub_;
  rclcpp::Client<quad_msgs::srv::SetLocomotionMode>::SharedPtr client_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::optional<QuadState> last_;
  std::vector<QuadDebug> debug_;
};

}  // namespace

TEST_F(QuadControllerTest, InterfacesReachCoreAndEveryCommandLandsOnItsJoint) {
  std::string message;
  EXPECT_FALSE(request(Req::MODE_STAND, &message)) << "refused while inactive";
  EXPECT_EQ(message, "제어기가 활성 상태가 아닙니다");
  ASSERT_TRUE(activate());

  // Passive: damping at the measured angle of the same joint.
  const QuadState passive = state_after_update();
  EXPECT_EQ(passive.state, QuadState::STATE_PASSIVE);
  EXPECT_FLOAT_EQ(passive.max_motor_temperature, 41.0f);   // temperature of joint 11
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

  // Upside down while standing up: the IMU quaternion's x and w reach Core in the right places.
  set("imu/orientation.w", 0);
  set("imu/orientation.x", 1);
  const QuadState tilt = state_after_update();
  EXPECT_EQ(tilt.state, QuadState::STATE_ERROR);
  EXPECT_EQ(tilt.fault_code, QuadState::FAULT_TILT);
}

TEST_F(QuadControllerTest, FaultOnOneJointNamesThatJoint) {
  struct Case { int joint; const char* interface; double value; uint16_t fault; const char* detail; };
  const std::vector<Case> cases = {
      {7, "fault", 3, QuadState::FAULT_MOTOR_FAULT, "MOTOR_FAULT RL_hip_pitch"},
      {4, "mode", 0, QuadState::FAULT_MOTOR_NOT_RUNNING, "MOTOR_NOT_RUNNING FR_hip_pitch"},
      {10, "age", 11, QuadState::FAULT_JOINT_FEEDBACK_LOST, "JOINT_FEEDBACK_LOST RR_hip_pitch"},
      {2, "position", std::nan(""), QuadState::FAULT_INPUT_INVALID, "INPUT_INVALID FL_knee_pitch"},
      {5, "velocity", std::nan(""), QuadState::FAULT_INPUT_INVALID, "INPUT_INVALID FR_knee_pitch"},
      {9, "velocity", -25.0, QuadState::FAULT_JOINT_VELOCITY, "JOINT_VELOCITY RR_hip_roll"},
  };
  ASSERT_TRUE(activate());
  for (const Case& c : cases) {
    const std::string where = std::string(c.interface) + " of " + kNames[c.joint];
    // From StandUp, where kp > 0, so the drop to damping shows.
    ASSERT_TRUE(request(Req::MODE_STAND)) << where;
    update(10);
    ASSERT_GT(command(0, "kp"), 0.0) << where;
    const double good = state_.at(kNames[c.joint] + "/" + c.interface)->get_optional().value();
    set(kNames[c.joint] + "/" + c.interface, c.value);
    const QuadState error = state_after_update();
    EXPECT_EQ(error.state, QuadState::STATE_ERROR) << where;
    EXPECT_EQ(error.fault_code, c.fault) << where;
    EXPECT_EQ(error.last_stop_detail, c.detail) << where;
    EXPECT_EQ(error.goal_mode, Req::MODE_PASSIVE) << where;
    expect_damping(where);
    std::string message;
    EXPECT_FALSE(request(Req::MODE_STAND, &message)) << where;
    EXPECT_EQ(message, "Error 상태입니다. 먼저 MODE_CLEAR로 해제하세요") << where;
    // Clear for the next case.
    set(kNames[c.joint] + "/" + c.interface, good);
    ASSERT_TRUE(request(Req::MODE_CLEAR)) << where;
    ASSERT_EQ(state_after_update().state, QuadState::STATE_PASSIVE) << where;
  }
}

TEST_F(QuadControllerTest, WalkNeedsAPolicyAndReactivationStartsOver) {
  ASSERT_TRUE(activate());
  std::string message;
  EXPECT_FALSE(request(Req::MODE_WALK, &message));
  EXPECT_EQ(message, "정책이 준비되지 않았습니다");

  ASSERT_TRUE(request(Req::MODE_STAND));
  update(50);
  ASSERT_GT(command(0, "kp"), 0.0);
  for (int i = 0; i < kJoints; ++i) set(kNames[i] + "/position", measured_q(i) - 0.002);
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
  // The STAND requested before deactivation is not replayed.
  update(200);
  const QuadState state = state_after_update();
  EXPECT_EQ(state.state, QuadState::STATE_PASSIVE);
  EXPECT_EQ(state.goal_mode, Req::MODE_PASSIVE);
  expect_damping("reactivated");
}
