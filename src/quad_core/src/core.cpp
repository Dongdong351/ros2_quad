#include "quad_core/core.hpp"
#include "quad_core/kinematics.hpp"
#include "quad_core/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace quad_core {

namespace {
Vec3 leg_q(const JointArray& q, int leg) {
  return {q[leg * kJointsPerLeg], q[leg * kJointsPerLeg + 1], q[leg * kJointsPerLeg + 2]};
}
void set_leg(JointArray& q, int leg, const Vec3& v) {
  for (int j = 0; j < kJointsPerLeg; ++j) q[leg * kJointsPerLeg + j] = v[j];
}
// Whole ticks of dt, rounded up so that a time derived from a limit never ends early. A whole multiple
// stays exact (division noise must not add a tick). A positive time lasts at least one tick; zero skips the phase.
uint32_t ticks(double seconds, double dt) {
  if (!(seconds > 0)) return 0;
  const double n = seconds / dt, whole = std::round(n);
  return std::max<uint32_t>(1, static_cast<uint32_t>(std::abs(n - whole) <= 1e-9 * whole ? whole : std::ceil(n)));
}
// Before any member is built: the command filter's RateLimiter would throw its own, vaguer message.
const Config& validated(const Config& config) {
  if (const auto error = validate(config)) throw std::invalid_argument("quad_core config: " + *error);
  return config;
}
}  // namespace

Core::Core(const Config& config) : config_(validated(config)), monitor_(config), filter_(config.command) {
  for (int leg = 0; leg < kNumLegs; ++leg) {
    ready_feet_[leg] = foot_position(config.legs[leg], leg_q(config.ready_pose, leg));
    // The rise starts from the IK solution of the ready feet; any other solution would jump on its first tick.
    const auto ready = leg_ik(config.legs[leg], ready_feet_[leg]);
    if (!ready || !(((*ready) - leg_q(config.ready_pose, leg)).cwiseAbs().maxCoeff() <= 1e-6))
      throw std::invalid_argument("quad_core config: IK does not reproduce the ready pose of leg " + std::to_string(leg));
    rise_offset_[leg] = Vec3(-config.stand_shift_x, -std::copysign(config.stand_shift_y, ready_feet_[leg].y()),
                             -config.stand_drop);
    const auto q = leg_ik(config.legs[leg], ready_feet_[leg] + rise_offset_[leg]);
    if (!q) throw std::invalid_argument("quad_core config: no stand pose for leg " + std::to_string(leg));
    set_leg(stand_pose_, leg, *q);
  }
  // Clamping a stand pose outside the limits at the output would silently bend the posture.
  for (int i = 0; i < kNumJoints; ++i)
    if (!(config.joint_lower[i] <= stand_pose_[i] && stand_pose_[i] <= config.joint_upper[i]))
      throw std::invalid_argument("quad_core config: stand pose outside joint limits at joint " + std::to_string(i));
  last_q_ = config.ready_pose;
}

TickOutput Core::tick(const TickInput& input) {
  // 1. Safety. 2. Transition: a fault or a soft stop wins over any other transition in the same tick.
  const Detection detection = monitor_.check(input, state_, joining());
  waiting_ = init_waiting(input);
  const UserCommand& user = input.command;
  const bool new_goal = user.goal_sequence != last_sequence_;
  last_sequence_ = user.goal_sequence;   // read in every state, so requests in Error are dropped
  if (detection.fault != Fault::None) {
    enter_error(detection.fault, detection.joint);
  } else if (user.damping_request) {
    enter_error(Fault::OperatorStop, -1);
  } else if (state_ == State::Error) {
    // A clear is not kept: one made while the joints still move is dropped and has to be made again.
    // Feedback too old for the hold limit is not a fault yet, but it proves neither stillness nor health.
    if (user.clear_request && monitor_.still() && !(waiting_ & Status::kWaitJoints)) {
      fault_ = Fault::None;
      fault_joint_ = -1;
      enter(State::Init, input);   // the checks must pass again before Passive
    }
  } else {
    if (new_goal && state_ != State::Init) goal_ = user.goal;   // a request made in Init is dropped
    transition(input);
  }

  update_feedback_hold(input);
  // The filter runs every tick and passes the user's command only in Walk with the goal Walk and no feedback hold;
  // otherwise it ramps to 0.
  velocity_ = filter_.update(user, state_ == State::Walk && goal_ == Mode::Walk && hold_ticks_ == 0, config_.dt);
  // "명령 0" of ACCEPTANCE.md 2.1: RateLimiter may land a rounding error away from its goal.
  const bool still = state_ == State::Walk && std::abs(velocity_[0]) <= 1e-6 && std::abs(velocity_[1]) <= 1e-6 &&
                     std::abs(velocity_[2]) <= 1e-6;
  still_ticks_ = still ? still_ticks_ + (still_ticks_ < UINT32_MAX) : 0;

  // 3. Policy result. 4. Motion. 5. Output synthesis: clamp to the machine limits; anything non-finite becomes damping.
  const bool join_motion = joining();   // after the transition: this tick's motion is in phase ②
  Command command;
  Fault failed = apply_policy(input);
  if (failed == Fault::None) failed = motion(input, command);
  for (int i = 0; i < kNumJoints && failed == Fault::None; ++i) {
    command.q[i] = std::clamp(command.q[i], config_.machine_lower[i], config_.machine_upper[i]);
    if (!std::isfinite(command.q[i]) || !std::isfinite(command.kp[i]) || !std::isfinite(command.kd[i]))
      failed = Fault::InputInvalid;
  }
  if (failed != Fault::None) {
    enter_error(failed, -1);
    damping(input, command);
  }

  TickOutput output;
  for (int i = 0; i < kNumJoints; ++i) {
    output.joints[i].q = command.q[i];
    output.joints[i].kp = command.kp[i];
    output.joints[i].kd = command.kd[i];
  }
  last_q_ = command.q;
  Status& status = output.status;
  status.state = state_;
  status.goal = goal_;
  status.fault = fault_;
  status.last_stop = last_stop_;
  status.fault_joint = fault_joint_;
  status.last_stop_joint = last_stop_joint_;
  status.progress = total_ > 0 ? progress_from_ + (1 - progress_from_) * elapsed_ / total_ : 0.0;
  status.velocity_command = velocity_;
  status.policy_deadline_miss_count = misses_;
  status.applied_policy_tick = applied_.request_tick;
  status.init_waiting = state_ == State::Init ? waiting_ : 0;
  status.cancelled_request_count = cancelled_;
  status.feedback_hold_count = holds_;

  // 6. Policy request, built from this tick's input. A tick that ended in Error asks for nothing.
  if ((state_ == State::Walk || (join_motion && state_ == State::AlignJoin)) &&
      input.tick % static_cast<uint64_t>(config_.policy.period_ticks) == 0)
    request_policy(input, output);
  return output;
}

void Core::transition(const TickInput& input) {
  // Transition states are only interrupted by Error; when one ends, the goal at that time decides.
  switch (state_) {
    case State::Init:
      // T-01: every check passes for init_hold_s in a row (a fault has already gone to Error). T-02 ends the wait.
      init_ok_ticks_ = waiting_ == 0 ? init_ok_ticks_ + 1 : 0;
      ++elapsed_;
      if (init_ok_ticks_ >= ticks(config_.init_hold_s, config_.dt)) enter(State::Passive, input);
      else if (elapsed_ >= ticks(config_.init_timeout_s, config_.dt)) enter_error(Fault::InitTimeout, -1);
      break;
    // A request whose conditions do not hold is cancelled, not kept: kept, it would start the robot moving the
    // moment the missing input came back (FSM-25).
    case State::Passive:
      if (goal_ == Mode::Passive) break;
      // The path starts from the measured angles: none while feedback is too old or a hold still runs. The hold is
      // updated after this, so a loss that begins on this very tick shows only in waiting_.
      if (imu_ok(input.imu, config_.safety) && hold_ticks_ == 0 && !(waiting_ & Status::kWaitJoints))
        enter(State::StandUp, input);
      else cancel(Mode::Passive);
      break;
    case State::StandUp:
      if (done()) {
        // FSM-26: compare the last tick's targets with the angles measured after it; report the worst joint.
        int worst = -1;
        double error = config_.stand_error_max;
        for (int i = 0; i < kNumJoints; ++i) {
          const double e = std::abs(input.joints[i].q - last_q_[i]);
          if (e > error) {
            error = e;
            worst = i;
          }
        }
        if (worst >= 0) enter_error(Fault::StandUpFailed, worst);
        else enter(State::Stand, input);
      }
      break;
    case State::Stand:
      if (goal_ == Mode::Passive) enter(State::SitDown, input);
      else if (goal_ != Mode::Walk) break;
      else if (config_.policy.enabled && input.policy_ready && imu_ok(input.imu, config_.safety))
        enter(State::AlignJoin, input);
      else cancel(Mode::Stand);
      break;
    case State::AlignJoin:
      // Only the pose move (phase ①) can be turned back; once phase ② has begun the join runs to the end.
      if (!aligning()) {
        if (done()) enter(State::Stand, input);
      } else if (goal_ != Mode::Walk && elapsed_ < segments_[0].ticks) {
        abort_align();
      } else if (done()) {
        enter(State::Walk, input);
      }
      break;
    case State::Walk:
      // Leaving mid-stride and blending to the stand pose can tip the robot over: the policy first walks the
      // velocity command down to zero and keeps stepping in place for walk_settle_s.
      if (goal_ != Mode::Walk && still_ticks_ >= ticks(config_.walk_settle_s, config_.dt)) enter(State::Return, input);
      break;
    case State::Return:
      if (done()) enter(State::Stand, input);
      break;
    case State::SitDown:
      if (done()) enter(State::Passive, input);
      break;
    default:
      break;
  }
}

void Core::enter(State state, const TickInput& input) {
  const Config& c = config_;
  state_ = state;
  elapsed_ = 0;
  init_ok_ticks_ = 0;
  progress_from_ = 0;
  segments_ = {};
  if (state != State::Walk) {   // Walk keeps the request made while joining
    requested_ = false;
    pending_.reset();
  }
  if (state == State::StandUp) {
    // Leaving Passive: start from this tick's measured angles, which may lie outside the operating limits (FSM-18).
    for (int i = 0; i < kNumJoints; ++i) start_q_[i] = std::clamp(input.joints[i].q, c.machine_lower[i], c.machine_upper[i]);
    move_goal_ = c.ready_pose;
    segments_ = {{{Phase::GainUp, ticks(c.gain_ramp_s, c.dt)},
                  {Phase::Move, move_ticks(c.ready_max_velocity, c.ready_max_acceleration)},
                  {Phase::Rise, ticks(c.rise_s, c.dt)}}};
  } else if (state == State::SitDown) {
    segments_ = {{{Phase::Sit, ticks(c.sit_s, c.dt)}, {Phase::GainDown, ticks(c.gain_ramp_s, c.dt)}}};
  } else if (state == State::AlignJoin) {
    start_q_ = last_q_;
    move_goal_ = c.policy.default_pose;
    segments_ = {{{Phase::Move, move_ticks(c.align_max_velocity, c.align_max_acceleration)},
                  {Phase::Join, ticks(c.join_s, c.dt) + 1}}};
    has_applied_ = false;
    first_request_ = true;
    consecutive_misses_ = 0;
  } else if (state == State::Return) {
    start_q_ = last_q_;
    segments_ = {{{Phase::Return, ticks(c.return_s, c.dt)}}};
  }
  total_ = 0;
  for (const Segment& segment : segments_) total_ += segment.ticks;
}

void Core::enter_error(Fault fault, int joint) {
  goal_ = Mode::Passive;   // a new request is needed to stand up again after clearing
  requested_ = false;
  pending_.reset();
  if (state_ == State::Error) return;   // keep the fault that caused it
  // Samples from before the fault would let a robot that only now starts moving count as still.
  monitor_.restart_window();
  state_ = State::Error;
  fault_ = last_stop_ = fault;
  fault_joint_ = last_stop_joint_ = joint;
  elapsed_ = total_ = 0;
  progress_from_ = 0;
}

void Core::update_feedback_hold(const TickInput& input) {
  if (hold_ticks_ > 0) --hold_ticks_;
  // Init waits for missing feedback by its own rules (FSM-22), and Error keeps the fault that caused it.
  if (state_ == State::Init || state_ == State::Error) return;
  for (int i = 0; i < kNumJoints; ++i) {
    if (input.joints[i].age_ticks <= config_.safety.feedback_hold_ticks) continue;
    if (hold_ticks_ == 0) {   // a new hold: report it like a stop, without Error
      last_stop_ = Fault::JointFeedbackLost;
      last_stop_joint_ = i;
      ++holds_;
    }
    hold_ticks_ = ticks(config_.safety.feedback_hold_release_s, config_.dt) + 1;   // + 1: this tick
    return;
  }
}

void Core::cancel(Mode stay) {
  goal_ = stay;
  ++cancelled_;
}

void Core::abort_align() {
  // Back to the stand pose from the last target, still reported as AlignJoin; progress goes on from where it was.
  progress_from_ = double(elapsed_) / total_;
  start_q_ = last_q_;
  move_goal_ = stand_pose_;
  const uint32_t back = move_ticks(config_.align_max_velocity, config_.align_max_acceleration);
  segments_ = {{{Phase::Move, std::max<uint32_t>(1, back)}}};
  elapsed_ = 0;
  total_ = segments_[0].ticks;
}

uint32_t Core::move_ticks(double max_velocity, double max_acceleration) const {
  double seconds = 0;   // the slowest joint sets the time
  for (int i = 0; i < kNumJoints; ++i)
    seconds = std::max(seconds, min_jerk_duration(move_goal_[i] - start_q_[i], max_velocity, max_acceleration));
  return ticks(seconds, config_.dt);
}

Fault Core::apply_policy(const TickInput& input) {
  if (!requested_) return Fault::None;
  // Only the result for the outstanding request is kept; any other (stale, from an earlier walk) is ignored.
  if (input.policy && input.policy->request_tick == request_tick_) pending_ = input.policy;
  if (input.tick < request_tick_ + static_cast<uint64_t>(config_.policy.apply_delay_ticks)) return Fault::None;
  requested_ = false;   // from here on a late result no longer matches and is dropped
  if (!pending_) {
    ++misses_;
    return ++consecutive_misses_ >= config_.safety.policy_late_limit ? Fault::PolicyLate : Fault::None;
  }
  const PolicyOutput& result = *pending_;
  // Written so that NaN fails; a gain beyond the motor range means the policy output is wrong.
  const auto gain = [](double g, double max) { return 0 <= g && g <= max; };
  bool valid = result.valid;
  for (int i = 0; i < kNumJoints; ++i)
    valid = valid && std::isfinite(result.q_target[i]) && std::isfinite(result.action_raw[i]) &&
            gain(result.kp[i], kKpMax) && gain(result.kd[i], kKdMax);
  if (valid) {
    applied_ = result;
    has_applied_ = true;
    consecutive_misses_ = 0;
  }
  pending_.reset();
  return valid ? Fault::None : Fault::PolicyInvalid;
}

void Core::request_policy(const TickInput& input, TickOutput& output) {
  PolicyRequest& request = output.policy_request.emplace();
  request.tick = input.tick;
  request.reset = first_request_;
  request.angular_velocity = input.imu.angular_velocity;
  // Normalised: the safety check accepts norms 0.9–1.1, which would otherwise scale the gravity direction.
  request.projected_gravity = projected_gravity(input.imu.orientation.normalized());
  request.velocity_command = velocity_;
  for (int i = 0; i < kNumJoints; ++i) {
    request.q[i] = input.joints[i].q;
    request.dq[i] = input.joints[i].dq;
  }
  first_request_ = false;
  requested_ = true;
  request_tick_ = input.tick;
  pending_.reset();   // a result kept for an earlier request must not count for this one
}

Fault Core::motion(const TickInput& input, Command& command) {
  if (state_ == State::Init || state_ == State::Passive || state_ == State::Error) {
    damping(input, command);
    return Fault::None;
  }
  if (state_ == State::Stand) {
    command = {stand_pose_, config_.stand_kp, config_.stand_kd};
    return Fault::None;
  }
  if (state_ == State::Walk) {   // the last applied result, held until the next one
    command = {applied_.q_target, applied_.kp, applied_.kd};
    return Fault::None;
  }
  // A transition state; transition() leaves it once done(), so a segment is always found.
  uint32_t t = elapsed_;
  for (const Segment& segment : segments_) {
    if (t >= segment.ticks) {
      t -= segment.ticks;
      continue;
    }
    if (segment.phase == Phase::Join) {
      // Hold the reference pose until the first result is applied; on that tick the blend starts at s = 0.
      if (!has_applied_) {
        command = {config_.policy.default_pose, config_.stand_kp, config_.stand_kd};
        return Fault::None;
      }
      ++elapsed_;
      return phase_motion(segment.phase, double(t) / (segment.ticks - 1), command);
    }
    ++elapsed_;
    return phase_motion(segment.phase, double(t + 1) / segment.ticks, command);
  }
  return Fault::InputInvalid;   // unreachable; a fault, so the caller damps in Error rather than here
}

Fault Core::phase_motion(Phase phase, double s, Command& command) const {
  const Config& c = config_;
  command.kp = c.stand_kp;
  command.kd = c.stand_kd;
  switch (phase) {
    case Phase::GainUp:
      command.q = start_q_;
      for (int i = 0; i < kNumJoints; ++i) {
        command.kp[i] = lerp(0, c.stand_kp[i], s);
        command.kd[i] = lerp(c.damping_kd[i], c.stand_kd[i], s);
      }
      break;
    case Phase::Move:
      for (int i = 0; i < kNumJoints; ++i) command.q[i] = lerp(start_q_[i], move_goal_[i], min_jerk(s));
      break;
    case Phase::Rise:
    case Phase::Sit: {
      // The foot moves along rise_offset_ in the body frame between the ready pose and the stand pose.
      const double down = phase == Phase::Rise ? min_jerk(s) : 1 - min_jerk(s);
      for (int leg = 0; leg < kNumLegs; ++leg) {
        const auto q = leg_ik(c.legs[leg], ready_feet_[leg] + rise_offset_[leg] * down);
        if (!q) return Fault::IkFailed;
        set_leg(command.q, leg, *q);
      }
      break;
    }
    case Phase::GainDown:
      command.q = c.ready_pose;
      for (int i = 0; i < kNumJoints; ++i) {
        command.kp[i] = lerp(c.stand_kp[i], 0, s);
        command.kd[i] = lerp(c.stand_kd[i], c.damping_kd[i], s);
      }
      break;
    case Phase::Join:   // (1 − s)·reference pose + s·policy target; gains stand → policy
      for (int i = 0; i < kNumJoints; ++i) {
        const double b = min_jerk(s);
        command.q[i] = lerp(c.policy.default_pose[i], applied_.q_target[i], b);
        command.kp[i] = blend_kp(c.stand_kp[i], applied_.kp[i], b);
        command.kd[i] = lerp(c.stand_kd[i], applied_.kd[i], b);
      }
      break;
    case Phase::Return:   // from the target and policy gains on entry to the stand pose and stand gains
      for (int i = 0; i < kNumJoints; ++i) {
        const double b = min_jerk(s);
        command.q[i] = lerp(start_q_[i], stand_pose_[i], b);
        command.kp[i] = blend_kp(applied_.kp[i], c.stand_kp[i], b);
        command.kd[i] = lerp(applied_.kd[i], c.stand_kd[i], b);
      }
      break;
  }
  return Fault::None;
}

void Core::damping(const TickInput& input, Command& command) const {
  // The target angle does not matter at kp = 0, but it must be finite.
  for (int i = 0; i < kNumJoints; ++i) {
    const double q = std::isfinite(input.joints[i].q) ? input.joints[i].q : last_q_[i];
    command.q[i] = std::clamp(q, config_.machine_lower[i], config_.machine_upper[i]);
    command.kp[i] = 0;
    command.kd[i] = config_.damping_kd[i];
  }
}

uint8_t Core::init_waiting(const TickInput& input) const {
  // Bus errors and joint faults are not waited for: the safety check has already sent them to Error.
  const SafetyLimits& s = config_.safety;
  uint8_t waiting = 0;
  for (const JointFeedback& joint : input.joints) {
    if (!joint_arrived(joint, s)) waiting |= Status::kWaitJoints;
    if (joint.mode != 2) waiting |= Status::kWaitMotorMode;
  }
  if (!imu_ok(input.imu, s)) waiting |= Status::kWaitImu;
  if (config_.policy.enabled && !input.policy_ready) waiting |= Status::kWaitPolicy;
  return waiting;
}

}  // namespace quad_core
