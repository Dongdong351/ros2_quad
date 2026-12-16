#pragma once

#include <algorithm>
#include <cmath>

namespace quad_sim
{
// The torque an MIT-mode motor computes internally, clamped to +-tau_limit.
// Returns 0 for any non-finite input and for a non-finite or non-positive limit.
inline double mit_torque(
  double q_des, double dq_des, double tau_ff, double kp, double kd, double q, double dq,
  double tau_limit)
{
  // Every input reaches tau, so a NaN or inf input makes tau non-finite.
  const double tau = kp * (q_des - q) + kd * (dq_des - dq) + tau_ff;
  if (!std::isfinite(tau) || !std::isfinite(tau_limit) || !(tau_limit > 0.0)) {
    return 0.0;
  }
  return std::clamp(tau, -tau_limit, tau_limit);
}
}  // namespace quad_sim
