#pragma once

#include <array>
#include <cstdint>

#include "quad_core/config.hpp"

namespace quad_core {

struct Detection { Fault fault{Fault::None}; int joint{-1}; };   // IMU·루프·버스 고장이면 joint = -1

// Shared by the safety check and the state machine. Written so that NaN fails.
bool imu_ok(const ImuSample& imu, const SafetyLimits& limits);   // age <= imu_stale_s, quaternion norm 0.9–1.1
bool joint_arrived(const JointFeedback& joint, const SafetyLimits& limits);   // age <= hold limit, finite q and dq

// Checks one tick's input against the safety table and returns the first fault found.
// Rows are checked in table order, each over all joints (lowest index first) before the next row.
// Which state checks which fault: ACCEPTANCE.md 2.4. In Init a joint that has not arrived is not judged at all.
// Real-time safe: no allocation, no exceptions, no locks, no clocks.
class SafetyMonitor {
 public:
  explicit SafetyMonitor(const Config& config);
  // Call once per tick: it also records the velocities. joining: Align·Join is in its join (phase ②).
  Detection check(const TickInput& input, State state, bool joining = false);
  bool still() const;   // every joint's mean velocity over a full settle window is within the clear threshold
  void restart_window() { recorded_ = 0; }   // still() then needs a whole new window of samples
  void reset();   // 루프 초과와 관절 속도 초과의 연속 횟수를 지운다

 private:
  Config config_;
  uint32_t overrun_count_{};
  std::array<uint32_t, kNumJoints> velocity_over_{};   // consecutive ticks over joint_velocity_limit
  std::array<JointArray, kSettleWindowMaxTicks> dq_{};   // ring buffer of the latest velocities
  uint32_t window_{}, recorded_{}, next_{};              // window length, samples so far (saturates), next slot
};

}  // namespace quad_core
