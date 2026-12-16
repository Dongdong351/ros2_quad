#include "quad_core/kinematics.hpp"

#include <cmath>
#include <complex>
#include <numbers>

namespace quad_core {

namespace {
using Eigen::AngleAxisd;
using Planar = std::complex<double>;   // (z, x) in a pitch plane; a rotation about +y by a is a multiplication by e^{ia}

double wrap(double angle) { return std::remainder(angle, 2 * std::numbers::pi); }
}  // namespace

Vec3 foot_position(const LegGeometry& leg, const Vec3& q) {
  return leg.roll_origin + AngleAxisd(q[0], leg.roll_axis) *
         (leg.pitch_origin + AngleAxisd(q[1], leg.pitch_axis) *
          (leg.knee_origin + AngleAxisd(q[2], leg.knee_axis) * leg.foot_offset));
}

// Assumes the default_geometry() structure: roll axis = ±x, pitch and knee axes = ±y.
std::optional<Vec3> leg_ik(const LegGeometry& leg, const Vec3& foot) {
  if (!foot.allFinite()) return std::nullopt;
  const Vec3 p = foot - leg.roll_origin;

  // Roll: the chain below the roll joint has a fixed y offset d and a free height h, |(d, h)| = |(p.y, p.z)|.
  const double d = leg.pitch_origin.y() + leg.knee_origin.y() + leg.foot_offset.y();
  const double h2 = p.y() * p.y() + p.z() * p.z() - d * d;
  if (!(h2 >= 0)) return std::nullopt;
  const double h = std::sqrt(h2);
  const double toward = std::atan2(p.z(), p.y());
  const double roll_low = wrap(toward - std::atan2(-h, d));
  const double roll_high = wrap(toward - std::atan2(h, d));
  // Take the roll nearer zero; the other only fits the roll limits when |h| < ~5 cm, where the foot cannot identify q.
  const bool low = std::abs(roll_low) <= std::abs(roll_high);
  const double roll = low ? roll_low : roll_high;
  const double height = low ? -h : h;

  // Thigh and shank in the pitch plane.
  const Planar thigh(leg.knee_origin.z(), leg.knee_origin.x());
  const Planar shank(leg.foot_offset.z(), leg.foot_offset.x());
  const Planar target(height - leg.pitch_origin.z(), p.x() - leg.pitch_origin.x());
  const double l1 = std::abs(thigh), l2 = std::abs(shank);
  const double cos_bend = (std::norm(target) - l1 * l1 - l2 * l2) / (2 * l1 * l2);
  if (!(std::abs(cos_bend) <= 1)) return std::nullopt;
  const double shank_zero = std::arg(shank) - std::arg(thigh);
  const double knee_turn = leg.knee_axis.y();
  const double knee = wrap(-knee_turn * shank_zero + leg.knee_sign * std::acos(cos_bend));
  const Planar chain = thigh + std::polar(1.0, knee_turn * knee) * shank;
  const double pitch = wrap(leg.pitch_axis.y() * (std::arg(target) - std::arg(chain)));

  return Vec3(leg.roll_axis.x() * roll, pitch, knee);
}

Vec3 projected_gravity(const Eigen::Quaterniond& world_from_base) {
  return world_from_base.conjugate() * Vec3(0, 0, -1);
}

std::array<LegGeometry, 4> default_geometry() {
  // URDF values in body coordinates at zero joint angles.
  const Vec3 foot(0.164634, 0, -0.158830);
  return {{
      {{0.2605, 0.1, 0},   {-1, 0, 0}, {0.078, 0.0195, 0},   {0, -1, 0}, {0, 0.0845, -0.24},  {0, -1, 0}, foot, +1},   // FL
      {{0.2605, -0.1, 0},  {-1, 0, 0}, {0.078, -0.0195, 0},  {0, 1, 0},  {0, -0.0845, -0.24}, {0, 1, 0},  foot, -1},   // FR
      {{-0.2605, 0.1, 0},  {1, 0, 0},  {-0.078, 0.0195, 0},  {0, -1, 0}, {0, 0.0845, -0.24},  {0, -1, 0}, foot, +1},   // RL
      {{-0.2605, -0.1, 0}, {1, 0, 0},  {-0.078, -0.0195, 0}, {0, 1, 0},  {0, -0.0845, -0.24}, {0, 1, 0},  foot, -1},   // RR
  }};
}

}  // namespace quad_core
