#include "quad_core/safety_monitor.hpp"
#include "quad_core/kinematics.hpp"

#include <cmath>

namespace quad_core {

SafetyMonitor::SafetyMonitor(const Config& config) : config_(config) {}

Detection SafetyMonitor::check(const TickInput& input, State state) {
  const SafetyLimits& s = config_.safety;
  // Counted before any return so that "consecutive" holds on every tick. Saturates at the limit.
  if (!input.loop_overrun) overrun_count_ = 0;
  else if (overrun_count_ < s.loop_overrun_limit) ++overrun_count_;
  for (int i = 0; i < kNumJoints; ++i) {
    uint32_t& n = velocity_over_[i];
    if (std::abs(input.joints[i].dq) <= config_.joint_velocity_limit[i]) n = 0;   // NaN counts as over
    else if (n < s.joint_velocity_limit_ticks) ++n;
  }

  // Comparisons are written so that NaN fails them.
  const auto& j = input.joints;
  for (int i = 0; i < kNumJoints; ++i)
    if (!std::isfinite(j[i].q) || !std::isfinite(j[i].dq)) return {Fault::InputInvalid, i};
  for (int i = 0; i < kNumJoints; ++i)
    if (j[i].fault != 0) return {Fault::MotorFault, i};
  for (int i = 0; i < kNumJoints; ++i)
    if (j[i].mode != 2) return {Fault::MotorNotRunning, i};
  for (int i = 0; i < kNumJoints; ++i)
    if (j[i].age_ticks > s.feedback_age_limit_ticks) return {Fault::JointFeedbackLost, i};
  for (int i = 0; i < kNumJoints; ++i)
    if (!(config_.joint_lower[i] - s.joint_limit_margin <= j[i].q && j[i].q <= config_.joint_upper[i] + s.joint_limit_margin))
      return {Fault::JointLimit, i};
  for (int i = 0; i < kNumJoints; ++i)
    if (velocity_over_[i] >= s.joint_velocity_limit_ticks) return {Fault::JointVelocity, i};

  const ImuSample& imu = input.imu;
  const bool imu_fresh = imu.age_s <= s.imu_stale_s;
  if (!imu_fresh && (state == State::AlignJoin || state == State::Walk)) return {Fault::ImuStale, -1};
  if (imu_fresh && state != State::Passive && state != State::Error) {
    const double norm = imu.orientation.coeffs().norm();   // NaN or inf in any coefficient fails the range
    if (!(0.9 <= norm && norm <= 1.1)) return {Fault::InputInvalid, -1};
    // Normalized: for norm s Eigen gives (1 − s²)v + s²·Rv, which would move the 60° threshold to 54–67° over s = 0.9–1.1.
    if (!(projected_gravity(imu.orientation.normalized()).z() <= s.tilt_gravity_z_max)) return {Fault::Tilt, -1};
  }

  if (overrun_count_ >= s.loop_overrun_limit) return {Fault::LoopOverrun, -1};
  return {};
}

void SafetyMonitor::reset() {
  overrun_count_ = 0;
  velocity_over_.fill(0);
}

}  // namespace quad_core
