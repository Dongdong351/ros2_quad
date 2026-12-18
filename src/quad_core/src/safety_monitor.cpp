#include "quad_core/safety_monitor.hpp"
#include "quad_core/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace quad_core {

bool imu_ok(const ImuSample& imu, const SafetyLimits& limits) {
  const double norm = imu.orientation.coeffs().norm();   // NaN or inf in any coefficient fails the range
  return imu.age_s <= limits.imu_stale_s && 0.9 <= norm && norm <= 1.1;
}

bool joint_arrived(const JointFeedback& joint, const SafetyLimits& limits) {
  return joint.age_ticks <= limits.feedback_age_limit_ticks && std::isfinite(joint.q) && std::isfinite(joint.dq);
}

SafetyMonitor::SafetyMonitor(const Config& config) : config_(config) {
  // Core validates the config before building this (core.cpp validated()); the clamp guards a direct use, as in tests.
  const double n = config.safety.settle_window_s / config.dt;
  window_ = n >= 1 ? static_cast<uint32_t>(std::lround(std::min<double>(n, kSettleWindowMaxTicks))) : 1;
}

Detection SafetyMonitor::check(const TickInput& input, State state, bool joining) {
  const SafetyLimits& s = config_.safety;
  const auto& j = input.joints;
  const bool init = state == State::Init;
  // In Init a joint that has not arrived yet is waited for: none of its faults are judged.
  const auto judged = [&](int i) { return !init || joint_arrived(j[i], s); };
  // The s92d gait keeps a knee over 14.5 rad/s for 7-11 ticks in MuJoCo (ACCEPTANCE 2.4, docs/notes/a-sim-results.md).
  const bool policy_drives = state == State::Walk || (state == State::AlignJoin && joining);

  // Counted before any return so that "consecutive" holds on every tick. Saturates at the limit.
  if (!input.loop_overrun) overrun_count_ = 0;
  else if (overrun_count_ < s.loop_overrun_limit) ++overrun_count_;
  for (int i = 0; i < kNumJoints; ++i) {
    uint32_t& n = velocity_over_[i];
    // NaN counts as over; a joint not yet arrived, or the policy driving, carries no count into the next judged tick.
    if (policy_drives || !judged(i) || std::abs(j[i].dq) <= config_.joint_velocity_limit[i]) n = 0;
    else if (n < s.joint_velocity_limit_ticks) ++n;
  }
  for (int i = 0; i < kNumJoints; ++i) dq_[next_][i] = j[i].dq;
  next_ = (next_ + 1) % kSettleWindowMaxTicks;
  if (recorded_ < kSettleWindowMaxTicks) ++recorded_;

  // A dead bus comes first: it is the cause of whatever its joints show. Comparisons are written so that NaN fails.
  for (const bool fault : input.bus_fault)
    if (fault) return {Fault::CanBusError, -1};
  for (int i = 0; i < kNumJoints; ++i)
    if (judged(i) && !(std::isfinite(j[i].q) && std::isfinite(j[i].dq))) return {Fault::InputInvalid, i};
  for (int i = 0; i < kNumJoints; ++i)
    if (judged(i) && j[i].fault != 0) return {Fault::MotorFault, i};
  for (int i = 0; i < kNumJoints && !init; ++i)
    if (j[i].mode != 2) return {Fault::MotorNotRunning, i};
  for (int i = 0; i < kNumJoints && !init; ++i)
    if (j[i].age_ticks > s.feedback_age_limit_ticks) return {Fault::JointFeedbackLost, i};
  for (int i = 0; i < kNumJoints; ++i)
    if (judged(i) && !(config_.machine_lower[i] <= j[i].q && j[i].q <= config_.machine_upper[i]))
      return {Fault::JointLimit, i};
  for (int i = 0; i < kNumJoints; ++i)
    if (velocity_over_[i] >= s.joint_velocity_limit_ticks) return {Fault::JointVelocity, i};

  const ImuSample& imu = input.imu;
  const bool imu_fresh = imu.age_s <= s.imu_stale_s;
  if (!imu_fresh && (state == State::AlignJoin || state == State::Walk)) return {Fault::ImuStale, -1};
  // Not in Init, Passive or Error: a robot lying on its side must still be able to clear and reach Passive.
  if (imu_fresh && !init && state != State::Passive && state != State::Error) {
    if (!imu_ok(imu, s)) return {Fault::InputInvalid, -1};   // fresh, so the quaternion is what failed
    // Normalized: for norm s Eigen gives (1 − s²)v + s²·Rv, which would move the 60° threshold to 54–67° over s = 0.9–1.1.
    if (!(projected_gravity(imu.orientation.normalized()).z() <= s.tilt_gravity_z_max)) return {Fault::Tilt, -1};
  }

  if (overrun_count_ >= s.loop_overrun_limit) return {Fault::LoopOverrun, -1};
  return {};
}

bool SafetyMonitor::still() const {
  if (recorded_ < window_) return false;
  for (int i = 0; i < kNumJoints; ++i) {
    double sum = 0;   // summed afresh each time: a running sum would keep a NaN or inf, or drift
    for (uint32_t k = 1; k <= window_; ++k) sum += dq_[(next_ + kSettleWindowMaxTicks - k) % kSettleWindowMaxTicks][i];
    if (!(std::abs(sum / window_) <= config_.safety.clear_velocity_threshold)) return false;   // NaN fails
  }
  return true;
}

void SafetyMonitor::reset() {
  overrun_count_ = 0;
  velocity_over_.fill(0);
}

}  // namespace quad_core
