#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "quad_controller/diagnostics.hpp"

using diagnostic_msgs::msg::DiagnosticStatus;
using quad_controller::DiagnosticSnapshot;
using quad_controller::make_status;
using quad_core::Fault;
using quad_core::State;
using quad_core::Status;

namespace {

std::string value(const DiagnosticStatus& status, const std::string& key) {
  for (const auto& kv : status.values)
    if (kv.key == key) return kv.value;
  return "(missing)";
}

DiagnosticSnapshot passive() {
  DiagnosticSnapshot s;
  s.state = State::Passive;
  s.max_motor_temperature = 40.0;
  s.motor_warning_temperature = 135.0;
  return s;
}

}  // namespace

TEST(Diagnostics, InitNamesWhatItWaitsFor) {
  DiagnosticSnapshot s = passive();
  s.state = State::Init;
  s.init_waiting = Status::kWaitImu;
  DiagnosticStatus status = make_status(s);
  EXPECT_EQ(status.name, "quad_controller: state");
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(value(status, "state"), "INIT");
  EXPECT_EQ(value(status, "waiting_for"), "imu");

  s.init_waiting = Status::kWaitJoints | Status::kWaitMotorMode | Status::kWaitImu | Status::kWaitPolicy;
  EXPECT_EQ(value(make_status(s), "waiting_for"), "joints, motor_mode, imu, policy");
  s.init_waiting = 0;   // the checks pass and Init holds them for init_hold_s
  status = make_status(s);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(value(status, "waiting_for"), "");
}

TEST(Diagnostics, ErrorIsErrorLevelWithStopReason) {
  DiagnosticSnapshot s = passive();
  s.state = State::Error;
  s.fault = s.last_stop = Fault::StandUpFailed;
  s.cancelled_requests = 3;
  s.loop_overruns = 4;
  s.policy_deadline_misses = 5;
  const DiagnosticStatus status = make_status(s);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(value(status, "state"), "ERROR");
  EXPECT_EQ(value(status, "fault"), "STAND_UP_FAILED");
  EXPECT_EQ(value(status, "last_stop"), "STAND_UP_FAILED");
  EXPECT_EQ(value(status, "cancelled_requests"), "3");
  EXPECT_EQ(value(status, "loop_overruns"), "4");
  EXPECT_EQ(value(status, "policy_deadline_misses"), "5");
  EXPECT_NE(status.message.find("STAND_UP_FAILED"), std::string::npos) << status.message;

  // Cleared: the fault is gone, the reason stays.
  s.state = State::Passive;
  s.fault = Fault::None;
  const DiagnosticStatus cleared = make_status(s);
  EXPECT_EQ(cleared.level, DiagnosticStatus::OK);
  EXPECT_EQ(value(cleared, "fault"), "NONE");
  EXPECT_EQ(value(cleared, "last_stop"), "STAND_UP_FAILED");
}

// SAF-24: motor_warning_temperature (135 °C) and above is a warning, never a fault; an unreadable (NaN) temperature counts as hot.
TEST(Diagnostics, OverheatIsWarningNotError) {
  DiagnosticSnapshot s = passive();
  s.max_motor_temperature = 134.9;
  EXPECT_EQ(make_status(s).level, DiagnosticStatus::OK);
  s.max_motor_temperature = 135.0;
  const DiagnosticStatus hot = make_status(s);
  EXPECT_EQ(hot.level, DiagnosticStatus::WARN);
  EXPECT_EQ(value(hot, "state"), "PASSIVE");
  EXPECT_EQ(value(hot, "fault"), "NONE");
  EXPECT_EQ(value(hot, "max_motor_temperature"), "135.0");
  s.max_motor_temperature = std::nan("");
  EXPECT_EQ(make_status(s).level, DiagnosticStatus::WARN);
  s.state = State::Error;
  s.max_motor_temperature = 150.0;
  EXPECT_EQ(make_status(s).level, DiagnosticStatus::ERROR);

  // The limit is the snapshot's, not a fixed 135.
  s.state = State::Passive;
  s.max_motor_temperature = 125.0;
  s.motor_warning_temperature = 120.0;
  EXPECT_EQ(make_status(s).level, DiagnosticStatus::WARN);
  s.motor_warning_temperature = 125.5;
  EXPECT_EQ(make_status(s).level, DiagnosticStatus::OK);
}
