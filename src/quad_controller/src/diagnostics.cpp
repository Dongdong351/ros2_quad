#include "quad_controller/diagnostics.hpp"

#include <cmath>
#include <cstdio>
#include <string>

namespace quad_controller {

namespace {

constexpr double kOverheatC = 135.0;   // DESIGN.md 11.4 warning temperature (W-9)
// quad_msgs/QuadState STATE_* names, indexed by quad_core::State.
constexpr std::array<const char*, 9> kStateNames = {"PASSIVE", "STAND_UP", "STAND",    "ALIGN_JOIN", "WALK",
                                                    "RETURN",  "SIT_DOWN", "ERROR", "INIT"};
static_assert(kStateNames.size() == static_cast<std::size_t>(quad_core::State::Init) + 1,
              "kStateNames must name every quad_core::State");
// quad_core::Status::InitWait bits, lowest first.
constexpr std::array<const char*, 4> kWaitNames = {"joints", "motor_mode", "imu", "policy"};

}  // namespace

diagnostic_msgs::msg::DiagnosticStatus make_status(const DiagnosticSnapshot& snapshot) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  std::string waiting;
  for (std::size_t k = 0; k < kWaitNames.size(); ++k)
    if (snapshot.init_waiting & (1u << k)) waiting += std::string(waiting.empty() ? "" : ", ") + kWaitNames[k];
  char temperature[32];
  std::snprintf(temperature, sizeof temperature, "%.1f", snapshot.max_motor_temperature);
  const bool error = snapshot.state == quad_core::State::Error;
  const bool hot = !(snapshot.max_motor_temperature < kOverheatC);   // NaN included

  DiagnosticStatus status;
  status.name = "quad_controller: state";
  status.level = error ? DiagnosticStatus::ERROR
                 : snapshot.state == quad_core::State::Init || hot ? DiagnosticStatus::WARN
                                                                   : DiagnosticStatus::OK;
  status.message = kStateNames[static_cast<std::size_t>(snapshot.state)];
  if (error) status.message += std::string(" ") + kFaultNames[static_cast<std::size_t>(snapshot.fault)];
  if (!waiting.empty()) status.message += ", waiting for " + waiting;
  if (hot) status.message += ", motor temperature " + std::string(temperature) + " °C";
  const auto add = [&status](const char* key, const std::string& value) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = value;
    status.values.push_back(kv);
  };
  add("state", kStateNames[static_cast<std::size_t>(snapshot.state)]);
  add("fault", kFaultNames[static_cast<std::size_t>(snapshot.fault)]);
  add("last_stop", kFaultNames[static_cast<std::size_t>(snapshot.last_stop)]);
  add("waiting_for", waiting);
  add("cancelled_requests", std::to_string(snapshot.cancelled_requests));
  add("loop_overruns", std::to_string(snapshot.loop_overruns));
  add("policy_deadline_misses", std::to_string(snapshot.policy_deadline_misses));
  add("max_motor_temperature", temperature);
  return status;
}

}  // namespace quad_controller
