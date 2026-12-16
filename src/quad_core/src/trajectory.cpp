#include "quad_core/trajectory.hpp"

#include <algorithm>
#include <cmath>

namespace quad_core {

double min_jerk(double tau) {
  const double t = std::clamp(tau, 0.0, 1.0);
  return t * t * t * (10 + t * (-15 + 6 * t));
}

// Peak velocity of a min-jerk move is 1.875·Δ/T and peak acceleration 5.7735·Δ/T².
double min_jerk_duration(double delta, double v_max, double a_max) {
  const double d = std::abs(delta);
  return std::max(1.875 * d / v_max, std::sqrt(5.7735 * d / a_max));
}

double blend_kp(double start, double target, double s) {
  // Endpoints are returned as given: the formula below is not exact there in floating point.
  if (s <= 0) return start;
  if (s >= 1) return target;
  if (start <= 0 || target <= 0) return lerp(start, target, s);
  const double r = 1 - s;
  return target + (start - target) * r * target / (r * target + s * start);
}

double lerp(double a, double b, double s) { return std::lerp(a, b, s); }

}  // namespace quad_core
