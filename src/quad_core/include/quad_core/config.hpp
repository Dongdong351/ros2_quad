#pragma once

#include <optional>
#include <string>

#include "quad_core/types.hpp"

namespace quad_core {

// Gain ranges the motors accept (RobStride private protocol, DESIGN.md 14.4). A larger gain is an error, never clamped.
inline constexpr double kKpMax = 5000, kKdMax = 100;

struct LegGeometry { Vec3 roll_origin{Vec3::Zero()}, roll_axis{Vec3::Zero()}, pitch_origin{Vec3::Zero()},
                     pitch_axis{Vec3::Zero()}, knee_origin{Vec3::Zero()}, knee_axis{Vec3::Zero()},
                     foot_offset{Vec3::Zero()}; int knee_sign{}; };
struct CommandLimits { double vx_max{0.4}, vy_max{0.4}, wz_max{0.5235987756};
                       double vx_accel{0.66}, vy_accel{0.33}, wz_accel{1.5}; double decel_ratio{2.0}; double timeout_s{0.5}; };
struct SafetyLimits { uint32_t feedback_age_limit_ticks{10}; double joint_limit_margin{0.1}; double imu_stale_s{0.1};
                      double tilt_gravity_z_max{-0.5}; uint32_t policy_late_limit{3}; uint32_t loop_overrun_limit{5};
                      uint32_t joint_velocity_limit_ticks{10};
                      double clear_velocity_threshold{0.1}; };
struct PolicyConfig { bool enabled{false}; int period_ticks{10}; int apply_delay_ticks{1};
                      JointArray default_pose{}, kp{}, kd{}; };
struct Config {
  double dt{0.002};
  std::array<LegGeometry, kNumLegs> legs{};
  JointArray joint_lower{}, joint_upper{}, joint_velocity_limit{};
  JointArray stand_kp{}, stand_kd{}, damping_kd{};
  JointArray ready_pose{};
  double stand_drop{0.25};
  double ready_max_velocity{0.1}, ready_max_acceleration{1.0};
  double align_max_velocity{0.5}, align_max_acceleration{0.5};
  double gain_ramp_s{0.5}, rise_s{3.0}, sit_s{3.0}, join_s{1.0}, return_s{2.0};
  // Walk is left for Return only after the filtered velocity command has been exactly zero this long, so the
  // policy brings the feet down first (blending to the stand pose from mid-stride tipped the robot over).
  double walk_settle_s{0.5};
  CommandLimits command; SafetyLimits safety; PolicyConfig policy;
};
Config default_config();
std::optional<std::string> validate(const Config& config);   // 문제가 없으면 nullopt

}  // namespace quad_core
