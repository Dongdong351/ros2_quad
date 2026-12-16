#pragma once

#include <array>
#include <optional>

#include "quad_core/config.hpp"

namespace quad_core {

// Real-time safe: no allocation, no exceptions, no locks.
Vec3 foot_position(const LegGeometry& leg, const Vec3& q);                  // 몸체 좌표의 발 위치
std::optional<Vec3> leg_ik(const LegGeometry& leg, const Vec3& foot);       // 닿지 않거나 비유한값이면 nullopt
Vec3 projected_gravity(const Eigen::Quaterniond& world_from_base);          // 몸체 좌표의 중력 방향 단위벡터
std::array<LegGeometry, 4> default_geometry();

}  // namespace quad_core
