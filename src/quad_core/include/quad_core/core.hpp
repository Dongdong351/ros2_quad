#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "quad_core/command_filter.hpp"
#include "quad_core/config.hpp"
#include "quad_core/safety_monitor.hpp"

namespace quad_core {

// The controller state machine. One tick: safety check → transition → policy result → motion → output synthesis
// → policy request.
// The constructor throws std::invalid_argument (not real-time). tick() is real-time safe:
// no allocation, no exceptions, no locks, no clocks.
class Core {
 public:
  explicit Core(const Config& config);
  TickOutput tick(const TickInput& input);
  const JointArray& stand_pose() const { return stand_pose_; }

 private:
  // A transition state is a fixed list of phases; time inside it is counted in ticks of config.dt.
  // Move: joint-space min_jerk from start_q_ to move_goal_ with stand gains.
  // Join: join_s / dt + 1 ticks, s = 0 … 1, after the first policy result is applied.
  enum class Phase : uint8_t { GainUp, Move, Rise, Sit, GainDown, Join, Return };
  struct Segment { Phase phase{}; uint32_t ticks{}; };
  struct Command { JointArray q{}, kp{}, kd{}; };

  void transition(const TickInput& input);
  void enter(State state, const TickInput& input);
  void enter_error(Fault fault, int joint);
  void update_feedback_hold(const TickInput& input);
  void cancel(Mode stay);   // drop the goal request, back to the goal of the state the robot stays in
  void abort_align();
  uint32_t move_ticks(double max_velocity, double max_acceleration) const;   // start_q_ → move_goal_
  Fault apply_policy(const TickInput& input);   // Fault::None, PolicyLate or PolicyInvalid
  void request_policy(const TickInput& input, TickOutput& output);
  Fault motion(const TickInput& input, Command& command);   // Fault::None, or why it failed
  Fault phase_motion(Phase phase, double s, Command& command) const;
  void damping(const TickInput& input, Command& command) const;
  uint8_t init_waiting(const TickInput& input) const;   // Status::InitWait bits
  bool done() const { return elapsed_ == total_; }
  bool aligning() const { return state_ == State::AlignJoin && segments_[1].phase == Phase::Join; }   // not aborted
  bool joining() const { return aligning() && elapsed_ >= segments_[0].ticks; }   // the next motion is in phase ②

  Config config_;
  SafetyMonitor monitor_;
  CommandFilter filter_;
  std::array<double, 3> velocity_{};   // filtered velocity command
  uint32_t still_ticks_{};             // consecutive Walk ticks with every |velocity_| <= 1e-6 (saturates)
  JointArray stand_pose_{};
  std::array<Vec3, kNumLegs> ready_feet_{};
  std::array<Vec3, kNumLegs> rise_offset_{};   // ready feet → stand feet (stand_drop, stand_shift_x/y)

  State state_{State::Init};
  Mode goal_{Mode::Passive};
  uint32_t last_sequence_{};
  uint32_t cancelled_{};   // Status::cancelled_request_count
  Fault fault_{Fault::None}, last_stop_{Fault::None};
  int fault_joint_{-1}, last_stop_joint_{-1};
  uint32_t hold_ticks_{};   // ticks the feedback hold still lasts; 0: the user's command passes
  uint32_t holds_{};        // Status::feedback_hold_count

  std::array<Segment, 3> segments_{};
  uint32_t elapsed_{}, total_{};   // ticks output in this state, ticks the state lasts (0: no end)
  uint8_t waiting_{};              // init_waiting() of this tick's input
  uint32_t init_ok_ticks_{};       // consecutive Init ticks with nothing to wait for
  JointArray start_q_{};           // where the state's trajectory starts
  JointArray move_goal_{};         // where a Move phase ends
  double progress_from_{};         // progress already reported when an align is aborted, so it never falls
  JointArray last_q_{};            // last commanded target, always finite

  // Policy. At most one request is outstanding: validate() ensures apply_delay_ticks < period_ticks.
  bool requested_{}, first_request_{};
  uint64_t request_tick_{};
  std::optional<PolicyOutput> pending_;   // result for the outstanding request, kept until its apply tick
  PolicyOutput applied_{};                // last applied result: Walk follows it, Return starts from its gains
  bool has_applied_{};                    // since entering AlignJoin
  uint32_t misses_{}, consecutive_misses_{};
};

}  // namespace quad_core
