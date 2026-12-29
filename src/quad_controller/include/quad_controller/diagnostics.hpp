#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "quad_core/types.hpp"

namespace quad_controller {

// quad_msgs/QuadState FAULT_* names, indexed by quad_core::Fault.
inline constexpr std::array<const char*, 17> kFaultNames = {
    "NONE", "JOINT_FEEDBACK_LOST", "MOTOR_FAULT", "MOTOR_NOT_RUNNING", "JOINT_LIMIT", "JOINT_VELOCITY", "IMU_STALE",
    "TILT", "POLICY_INVALID", "POLICY_LATE", "LOOP_OVERRUN", "INPUT_INVALID", "OPERATOR_STOP", "IK_FAILED",
    "CAN_BUS_ERROR", "INIT_TIMEOUT", "STAND_UP_FAILED"};
static_assert(kFaultNames.size() == static_cast<std::size_t>(quad_core::Fault::StandUpFailed) + 1,
              "kFaultNames must name every quad_core::Fault");

// What one tick leaves for the 1 Hz /diagnostics status (PUB-03).
struct DiagnosticSnapshot {
  quad_core::State state{quad_core::State::Init};
  quad_core::Fault fault{quad_core::Fault::None}, last_stop{quad_core::Fault::None};
  uint8_t init_waiting{};   // quad_core::Status::InitWait bits
  uint32_t cancelled_requests{}, feedback_holds{}, loop_overruns{}, policy_deadline_misses{};
  double max_motor_temperature{};   // °C over the 12 joints; NaN if any joint reads NaN
  double motor_warning_temperature{};   // °C, the parameter of that name
  uint32_t activation{};            // which activation the tick belongs to: Core restarts its counts with each
  int policy_sched_error{};         // PolicyRunner::sched_error(), logged once per activation
};

// "quad_controller: state". ERROR in Error; WARN in Init, or at motor_warning_temperature and above (a NaN
// temperature too); else OK.
diagnostic_msgs::msg::DiagnosticStatus make_status(const DiagnosticSnapshot& snapshot);

}  // namespace quad_controller
