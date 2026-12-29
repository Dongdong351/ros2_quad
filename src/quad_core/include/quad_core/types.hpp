#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace quad_core {

inline constexpr int kNumLegs = 4;
inline constexpr int kJointsPerLeg = 3;
inline constexpr int kNumJoints = 12;
using JointArray = std::array<double, kNumJoints>;
using Vec3 = Eigen::Vector3d;

enum class State : uint8_t { Passive = 0, StandUp, Stand, AlignJoin, Walk, Return, SitDown, Error, Init };
enum class Mode  : uint8_t { Passive = 0, Stand = 1, Walk = 2 };
enum class Fault : uint16_t {
  None = 0, JointFeedbackLost, MotorFault, MotorNotRunning, JointLimit, JointVelocity,
  ImuStale, Tilt, PolicyInvalid, PolicyLate, LoopOverrun, InputInvalid, OperatorStop, IkFailed,
  CanBusError, InitTimeout, StandUpFailed };

struct JointFeedback { double q{}, dq{}, tau{}, temperature{}; uint8_t fault{}; uint8_t mode{2}; uint32_t age_ticks{}; };
struct ImuSample { Eigen::Quaterniond orientation{1, 0, 0, 0}; Vec3 angular_velocity{Vec3::Zero()};
                   Vec3 linear_acceleration{Vec3::Zero()}; double age_s{}; };
struct UserCommand { Mode goal{Mode::Passive}; uint32_t goal_sequence{};   // 목표 요청을 받을 때마다 1 증가
                     bool damping_request{}; bool clear_request{};
                     double vx{}, vy{}, wz{}; double velocity_age_s{1e9}; };

struct PolicyRequest { uint64_t tick{}; bool reset{}; Vec3 angular_velocity; Vec3 projected_gravity;
                       std::array<double, 3> velocity_command{}; JointArray q{}, dq{}; };
struct PolicyOutput  { uint64_t request_tick{}; JointArray q_target{}, kp{}, kd{}, action_raw{}; bool valid{}; };

struct JointCommand { double q{}, dq{}, tau_ff{}, kp{}, kd{}; };

struct TickInput { uint64_t tick{}; double dt{0.002}; std::array<JointFeedback, kNumJoints> joints{};
                   ImuSample imu{}; UserCommand command{}; std::optional<PolicyOutput> policy{}; bool loop_overrun{};
                   std::array<bool, kNumLegs> bus_fault{};   // one CAN bus per leg
                   bool policy_ready{true}; };

struct Status { enum InitWait : uint8_t { kWaitJoints = 1, kWaitMotorMode = 2, kWaitImu = 4, kWaitPolicy = 8 };
                State state{State::Passive}; Mode goal{Mode::Passive}; Fault fault{Fault::None};
                Fault last_stop{Fault::None};   // last fault, or JointFeedbackLost for a feedback hold (no Error)
                int fault_joint{-1}, last_stop_joint{-1}; double progress{};
                std::array<double, 3> velocity_command{}; uint32_t policy_deadline_miss_count{};
                uint64_t applied_policy_tick{};
                uint8_t init_waiting{};   // InitWait bits Init is waiting for; 0 outside Init
                uint32_t cancelled_request_count{};   // goal requests cancelled since start (FSM-25)
                uint32_t feedback_hold_count{}; };    // feedback holds since start (SAF-09)

struct TickOutput { std::array<JointCommand, kNumJoints> joints{}; std::optional<PolicyRequest> policy_request{}; Status status{}; };

}  // namespace quad_core
