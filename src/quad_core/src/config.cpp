#include "quad_core/config.hpp"
#include "quad_core/kinematics.hpp"

#include <cmath>
#include <initializer_list>
#include <utility>

namespace quad_core {

Config default_config() {
  Config c;
  c.legs = default_geometry();
  // shortcut: 시뮬레이션 전용, 실기체는 CAL-01로 잰다 (W-1, 2026-12-16 설정값).
  c.machine_lower = {-0.53, -2.19, -0.10,  -0.62, -1.49, -2.10,  -0.62, -2.19, -0.10,  -0.53, -1.49, -2.10};
  c.machine_upper = { 0.62,  1.49,  2.10,   0.53,  2.19,  0.10,   0.53,  1.49,  2.10,   0.62,  2.19,  0.10};
  c.joint_lower = {-0.43633, -2.0944, 0,       -0.5236, -1.3963, -1.7453,
                   -0.5236,  -2.0944, 0,       -0.43633, -1.3963, -1.7453};
  c.joint_upper = {0.5236,  1.3963, 1.7453,  0.43633, 2.0944, 0,
                   0.43633, 1.3963, 1.7453,  0.5236,  2.0944, 0};
  // Rust go2_rise (~/robot-rest-go2.json rest_pose_rad, 2026-12-17): rise from the folded rest pose.
  c.ready_pose = {-0.197, -1.145, 1.966,  0.192, 1.151, -1.949,  0.169, -1.094, 1.943,  -0.189, 1.144, -1.941};
  c.stand_drop = 0.26;
  c.stand_shift_x = 0.025;
  c.stand_shift_y = 0.009;
  // Tuned on the robot 2026-12-22: stand and sit about 4 s each (Rust go2_rise 9 s felt too slow).
  c.rise_s = 3.2;
  c.sit_s = 3.5;
  c.join_s = 1.5;
  c.return_s = 1.5;
  c.align_max_acceleration = 2.0;
  for (int leg = 0; leg < kNumLegs; ++leg) {
    for (int j = 0; j < kJointsPerLeg; ++j) {
      const int i = leg * kJointsPerLeg + j;
      // Below the motor feedback range (RS03 ±20, RS04 ±15 rad/s) so that saturated feedback counts as over.
      // shortcut: joint_velocity_limit_ticks = 10 is tuned in MuJoCo only; check it on the robot at M6/M7.
      c.joint_velocity_limit[i] = j == 0 ? 19.0 : 14.5;
      c.stand_kp[i] = j == 0 ? 150.0 : 200.0;
      c.stand_kd[i] = j == 0 ? 12.0 : 20.0;
      // Real robot 2026-12-22 on the hanger: 25/50/50 lowers the 52 kg body in about 2.5 s, knee at most 0.8 rad/s
      // (5.0 from MuJoCo fell nearly freely; 12/20/20 = stand_kd was not tried).
      c.damping_kd[i] = j == 0 ? 25.0 : 50.0;
    }
  }
  return c;
}

std::optional<std::string> validate(const Config& c) {
  // Comparisons are written so that NaN fails them.
  const auto positive = [](double v) { return v > 0 && std::isfinite(v); };
  const auto kp_ok = [&](double v) { return positive(v) && v <= kKpMax; };
  const auto kd_ok = [&](double v) { return positive(v) && v <= kKdMax; };
  const auto inside_limits = [&c](const JointArray& q, int i) {
    return c.joint_lower[i] <= q[i] && q[i] <= c.joint_upper[i];
  };
  const auto inside_machine = [&c](const JointArray& q, int i) {
    return c.machine_lower[i] <= q[i] && q[i] <= c.machine_upper[i];
  };
  const auto joint_error = [](int i, const char* what) {
    return "joint " + std::to_string(i) + ": " + what;
  };

  if (!positive(c.dt)) return "dt must be positive";
  for (int i = 0; i < kNumJoints; ++i) {
    if (!(std::isfinite(c.joint_lower[i]) && std::isfinite(c.joint_upper[i]) && c.joint_lower[i] < c.joint_upper[i]))
      return joint_error(i, "joint_lower must be below joint_upper");
    if (!(std::isfinite(c.machine_lower[i]) && std::isfinite(c.machine_upper[i]) &&
          c.machine_lower[i] <= c.joint_lower[i] && c.joint_upper[i] <= c.machine_upper[i]))
      return joint_error(i, "joint limits must lie within the machine limits");
    if (!inside_machine(c.ready_pose, i)) return joint_error(i, "ready_pose outside machine limits");
    if (!positive(c.joint_velocity_limit[i])) return joint_error(i, "velocity limit must be positive");
    if (!(kp_ok(c.stand_kp[i]) && kd_ok(c.stand_kd[i]) && kd_ok(c.damping_kd[i])))
      return joint_error(i, "gains must be positive and within the motor range");
    if (c.policy.enabled) {
      if (!inside_limits(c.policy.default_pose, i)) return joint_error(i, "policy default_pose outside joint limits");
      if (!(kp_ok(c.policy.kp[i]) && kd_ok(c.policy.kd[i])))
        return joint_error(i, "policy gains must be positive and within the motor range");
    }
  }

  const std::initializer_list<std::pair<const char*, double>> must_be_positive = {
      {"stand_drop", c.stand_drop}, {"stand_error_max", c.stand_error_max},
      {"ready_max_velocity", c.ready_max_velocity}, {"ready_max_acceleration", c.ready_max_acceleration},
      {"align_max_velocity", c.align_max_velocity}, {"align_max_acceleration", c.align_max_acceleration},
      {"gain_ramp_s", c.gain_ramp_s}, {"rise_s", c.rise_s}, {"sit_s", c.sit_s}, {"join_s", c.join_s},
      {"return_s", c.return_s}, {"walk_settle_s", c.walk_settle_s},
      {"init_hold_s", c.init_hold_s}, {"init_timeout_s", c.init_timeout_s},
      {"command.vx_max", c.command.vx_max}, {"command.vy_max", c.command.vy_max},
      {"command.wz_max", c.command.wz_max}, {"command.vx_accel", c.command.vx_accel},
      {"command.vy_accel", c.command.vy_accel}, {"command.wz_accel", c.command.wz_accel},
      {"command.decel_ratio", c.command.decel_ratio}, {"command.timeout_s", c.command.timeout_s},
      {"safety.feedback_hold_ticks", double(c.safety.feedback_hold_ticks)},
      {"safety.feedback_age_limit_ticks", double(c.safety.feedback_age_limit_ticks)},
      {"safety.imu_stale_s", c.safety.imu_stale_s},
      {"safety.policy_late_limit", double(c.safety.policy_late_limit)},
      {"safety.loop_overrun_limit", double(c.safety.loop_overrun_limit)},
      {"safety.joint_velocity_limit_ticks", double(c.safety.joint_velocity_limit_ticks)},
      {"safety.clear_velocity_threshold", c.safety.clear_velocity_threshold},
      {"safety.settle_window_s", c.safety.settle_window_s}};
  for (const auto& [name, value] : must_be_positive)
    if (!positive(value)) return std::string(name) + " must be positive";

  if (!(c.stand_shift_x >= 0 && c.stand_shift_y >= 0)) return "stand_shift_x and stand_shift_y must be >= 0";
  if (c.safety.feedback_hold_ticks > c.safety.feedback_age_limit_ticks)
    return "safety.feedback_hold_ticks must be at most safety.feedback_age_limit_ticks";
  if (!(c.safety.feedback_hold_release_s >= 0 && std::isfinite(c.safety.feedback_hold_release_s)))
    return "safety.feedback_hold_release_s must be >= 0";
  if (!(c.safety.settle_window_s / c.dt <= kSettleWindowMaxTicks))
    return "safety.settle_window_s must be at most " + std::to_string(kSettleWindowMaxTicks) + " ticks";
  if (!(-1 <= c.safety.tilt_gravity_z_max && c.safety.tilt_gravity_z_max <= 1))
    return "safety.tilt_gravity_z_max must be within [-1, 1]";
  if (c.policy.enabled && !(1 <= c.policy.apply_delay_ticks && c.policy.apply_delay_ticks < c.policy.period_ticks))
    return "policy needs 1 <= apply_delay_ticks < period_ticks";
  return std::nullopt;
}

}  // namespace quad_core
