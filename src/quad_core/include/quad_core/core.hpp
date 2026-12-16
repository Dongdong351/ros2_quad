#pragma once

#include <array>
#include <cstdint>

#include "quad_core/config.hpp"
#include "quad_core/safety_monitor.hpp"

namespace quad_core {

// The controller state machine. One tick: safety check → transition → motion → output synthesis.
// The constructor throws std::invalid_argument (not real-time). tick() is real-time safe:
// no allocation, no exceptions, no locks, no clocks.
class Core {
 public:
  explicit Core(const Config& config);
  TickOutput tick(const TickInput& input);
  const JointArray& stand_pose() const { return stand_pose_; }

 private:
  // A transition state is a fixed list of phases; time inside it is counted in ticks of config.dt.
  enum class Phase : uint8_t { GainUp, ToReady, Rise, Sit, GainDown };
  struct Segment { Phase phase{}; uint32_t ticks{}; };
  struct Command { JointArray q{}, kp{}, kd{}; };

  void transition(const TickInput& input);
  void enter(State state, const TickInput& input);
  void enter_error(Fault fault, int joint);
  Fault motion(const TickInput& input, Command& command);   // Fault::None, or why it failed
  Fault phase_motion(Phase phase, double s, Command& command) const;
  void damping(const TickInput& input, Command& command) const;
  bool done() const { return elapsed_ == total_; }

  Config config_;
  SafetyMonitor monitor_;
  JointArray stand_pose_{};
  std::array<Vec3, kNumLegs> ready_feet_{};

  State state_{State::Passive};
  Mode goal_{Mode::Passive};
  uint32_t last_sequence_{};
  Fault fault_{Fault::None}, last_stop_{Fault::None};
  int fault_joint_{-1};

  std::array<Segment, 3> segments_{};
  uint32_t elapsed_{}, total_{};   // ticks output in this state, ticks the state lasts (0: no end)
  JointArray start_q_{};           // where the state's trajectory starts
  JointArray last_q_{};            // last commanded target, always finite
};

}  // namespace quad_core
