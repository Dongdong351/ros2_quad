#pragma once

#include <cstdint>

#include "quad_core/config.hpp"

namespace quad_core {

struct Detection { Fault fault{Fault::None}; int joint{-1}; };   // IMU·루프 고장이면 joint = -1

// Checks one tick's input against the safety table and returns the first fault found.
// Rows are checked in table order, each over all joints (lowest index first) before the next row.
// Real-time safe: no allocation, no exceptions, no locks, no clocks.
class SafetyMonitor {
 public:
  explicit SafetyMonitor(const Config& config);
  Detection check(const TickInput& input, State state);
  void reset();   // 루프 초과 연속 횟수를 지운다

 private:
  Config config_;
  uint32_t overrun_count_{};
};

}  // namespace quad_core
