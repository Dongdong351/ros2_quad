#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

#include "quad_core/safety_monitor.hpp"
#include "support.hpp"

using namespace quad_core;

namespace {
constexpr std::array<State, 9> kAllStates = {State::Passive, State::StandUp, State::Stand,  State::AlignJoin,
                                             State::Walk,    State::Return,  State::SitDown, State::Error,
                                             State::Init};
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

bool imu_checked(State s) { return s != State::Passive && s != State::Error && s != State::Init; }   // 표의 8·9행
bool imu_required(State s) { return s == State::AlignJoin || s == State::Walk; }  // 표의 7행

void expect_detection(const Detection& d, Fault fault, int joint, State state = State::Passive) {
  EXPECT_EQ(d.fault, fault) << "state " << int(state);
  EXPECT_EQ(d.joint, joint) << "state " << int(state);
}
// 한 값만 바꾼 입력을 새 감시기에 넣어 모든 상태에서 기대값을 본다.
template <class Expected>
void expect_in_all_states(const TickInput& input, Expected expected) {
  const Config c = default_config();
  for (State s : kAllStates) {
    SafetyMonitor m(c);
    const auto [fault, joint] = expected(s);
    expect_detection(m.check(input, s), fault, joint, s);
  }
}
Eigen::Quaterniond roll(double angle) { return Eigen::Quaterniond(Eigen::AngleAxisd(angle, Vec3::UnitX())); }
}  // namespace

// ---- 표의 각 행 ----
TEST(SafetyMonitor, DetectsInputInvalidJoint) {   // 1행
  // Init에서 비유한값인 관절은 "아직 안 옴"이다(ACCEPTANCE 2.4).
  const auto invalid = [](int joint) {
    return [joint](State s) { return s == State::Init ? Detection{} : Detection{Fault::InputInvalid, joint}; };
  };
  auto in = healthy_input(default_config(), 0); in.joints[7].dq = kNaN;
  expect_in_all_states(in, invalid(7));
  in = healthy_input(default_config(), 0); in.joints[3].q = std::numeric_limits<double>::infinity();
  expect_in_all_states(in, invalid(3));
  in = healthy_input(default_config(), 0); in.joints[10].q = kNaN;
  expect_in_all_states(in, invalid(10));
}
TEST(SafetyMonitor, DetectsMotorFault) {   // 2행
  auto in = healthy_input(default_config(), 0); in.joints[4].fault = 1;
  expect_in_all_states(in, [](State) { return Detection{Fault::MotorFault, 4}; });
}
TEST(SafetyMonitor, DetectsMotorNotRunning) {   // 3행
  auto in = healthy_input(default_config(), 0); in.joints[11].mode = 0;
  expect_in_all_states(in, [](State s) { return s == State::Init ? Detection{} : Detection{Fault::MotorNotRunning, 11}; });
}
TEST(SafetyMonitor, DetectsJointFeedbackLost) {   // 4행
  const Config c = default_config();
  auto in = healthy_input(c, 0); in.joints[2].age_ticks = c.safety.feedback_age_limit_ticks;
  expect_in_all_states(in, [](State) { return Detection{}; });
  in.joints[2].age_ticks = c.safety.feedback_age_limit_ticks + 1;
  expect_in_all_states(in, [](State s) { return s == State::Init ? Detection{} : Detection{Fault::JointFeedbackLost, 2}; });
}
TEST(SafetyMonitor, DetectsJointLimit) {   // 5행: 기계 한계
  const Config c = default_config();
  auto in = healthy_input(c, 0); in.joints[9].q = c.machine_lower[9];
  expect_in_all_states(in, [](State) { return Detection{}; });
  in.joints[9].q = std::nextafter(c.machine_lower[9], -10.0);
  expect_in_all_states(in, [](State) { return Detection{Fault::JointLimit, 9}; });
  in = healthy_input(c, 0); in.joints[2].q = std::nextafter(c.machine_upper[2], 10.0);
  expect_in_all_states(in, [](State) { return Detection{Fault::JointLimit, 2}; });
}
TEST(SafetyMonitor, DetectsCanBusError) {   // 모든 상태
  for (int bus = 0; bus < kNumLegs; ++bus) {
    auto in = healthy_input(default_config(), 0); in.bus_fault[bus] = true;
    expect_in_all_states(in, [](State) { return Detection{Fault::CanBusError, -1}; });
  }
}
TEST(SafetyMonitor, CanBusErrorComesBeforeJointRows) {   // 끊긴 버스가 그 관절들의 다른 이상의 원인이다
  const Config c = default_config();
  SafetyMonitor m(c);
  auto in = healthy_input(c, 0);
  in.bus_fault[1] = true; in.joints[3].q = kNaN; in.joints[4].fault = 1; in.joints[5].age_ticks = 100;
  expect_detection(m.check(in, State::Walk), Fault::CanBusError, -1);
}
TEST(SafetyMonitor, DetectsJointVelocity) {   // 6행: 한계를 넘은 채 joint_velocity_limit_ticks틱 연속. Walk에서는 보지 않는다
  const Config c = default_config();
  auto in = healthy_input(c, 0); in.joints[6].dq = -c.joint_velocity_limit[6];
  expect_in_all_states(in, [](State) { return Detection{}; });
  in.joints[6].dq = -c.joint_velocity_limit[6] - 0.01;
  for (State s : kAllStates) {   // Align·Join은 여기서 자세 이동(① 단계)이다
    SafetyMonitor m(c);
    for (uint32_t i = 1; i < c.safety.joint_velocity_limit_ticks; ++i) expect_detection(m.check(in, s), Fault::None, -1, s);
    const Detection want = s == State::Walk ? Detection{} : Detection{Fault::JointVelocity, 6};
    expect_detection(m.check(in, s), want.fault, want.joint, s);
  }
}
TEST(SafetyMonitor, JointVelocityNotJudgedWhilePolicyDrives) {   // Align·Join 합류 중(② 단계)과 Walk
  const Config c = default_config();
  auto in = healthy_input(c, 0); in.joints[2].dq = 25.0; in.joints[0].dq = -25.0;
  SafetyMonitor m(c);
  for (int k = 0; k < 1000; ++k) expect_detection(m.check(in, State::AlignJoin, true), Fault::None, -1, State::AlignJoin);
  for (int k = 0; k < 1000; ++k) expect_detection(m.check(in, State::Walk), Fault::None, -1, State::Walk);
}
TEST(SafetyMonitor, JointVelocityCountStartsAgainAfterPolicy) {
  // 보지 않는 동안 연속 횟수도 세지 않는다: 다시 보는 첫 틱(Return)부터 새로 10틱이 필요하다.
  const Config c = default_config();
  auto in = healthy_input(c, 0); in.joints[11].dq = -16.0;
  SafetyMonitor m(c);
  for (uint32_t k = 1; k < c.safety.joint_velocity_limit_ticks; ++k)   // 자세 이동에서 9틱
    expect_detection(m.check(in, State::AlignJoin), Fault::None, -1, State::AlignJoin);
  for (int k = 0; k < 50; ++k) expect_detection(m.check(in, State::AlignJoin, true), Fault::None, -1, State::AlignJoin);
  for (int k = 0; k < 50; ++k) expect_detection(m.check(in, State::Walk), Fault::None, -1, State::Walk);
  for (uint32_t k = 1; k < c.safety.joint_velocity_limit_ticks; ++k)
    expect_detection(m.check(in, State::Return), Fault::None, -1, State::Return);
  expect_detection(m.check(in, State::Return), Fault::JointVelocity, 11, State::Return);
}
TEST(SafetyMonitor, NonFiniteJointIsInputInvalidWhilePolicyDrives) {   // 1행은 합류 중에도 그대로다
  const Config c = default_config();
  auto in = healthy_input(c, 0); in.joints[7].dq = kNaN;
  SafetyMonitor m(c);
  expect_detection(m.check(in, State::AlignJoin, true), Fault::InputInvalid, 7, State::AlignJoin);
  in = healthy_input(c, 0); in.joints[3].dq = -std::numeric_limits<double>::infinity();
  expect_detection(m.check(in, State::AlignJoin, true), Fault::InputInvalid, 3, State::AlignJoin);
}
TEST(SafetyMonitor, SaturatedMotorFeedbackIsJointVelocity) {
  // RS03 (hip roll) reports at most ±20 rad/s, RS04 ±15: a joint running away reads exactly that, held.
  // Only where the velocity is judged: in Walk such a joint is not caught by this row.
  const Config c = default_config();
  for (int i = 0; i < kNumJoints; ++i) {
    for (const double sign : {1.0, -1.0}) {
      auto in = healthy_input(c, 0);
      in.joints[i].dq = sign * (i % kJointsPerLeg == 0 ? 20.0 : 15.0);
      SafetyMonitor m(c);
      Detection d;
      for (uint32_t n = 0; n < c.safety.joint_velocity_limit_ticks; ++n) d = m.check(in, State::Return);
      expect_detection(d, Fault::JointVelocity, i, State::Return);
    }
  }
}
TEST(SafetyMonitor, JointVelocityNeedsConsecutiveTicks) {
  const Config c = default_config();
  ASSERT_EQ(c.safety.joint_velocity_limit_ticks, 10u);
  SafetyMonitor m(c);
  auto fast = healthy_input(c, 0); fast.joints[10].dq = 16.0;
  const auto healthy = healthy_input(c, 0);
  for (int i = 0; i < 9; ++i) expect_detection(m.check(fast, State::Stand), Fault::None, -1);
  expect_detection(m.check(healthy, State::Stand), Fault::None, -1);   // a gap restarts the count
  for (int i = 0; i < 9; ++i) expect_detection(m.check(fast, State::Stand), Fault::None, -1);
  expect_detection(m.check(fast, State::Stand), Fault::JointVelocity, 10);
  expect_detection(m.check(fast, State::Stand), Fault::JointVelocity, 10);   // still over: still a fault
  m.reset();
  expect_detection(m.check(fast, State::Stand), Fault::None, -1);   // reset() clears the count
}
TEST(SafetyMonitor, JointVelocityCountsPerJoint) {
  // Two joints taking turns over the limit never add up.
  const Config c = default_config();
  SafetyMonitor m(c);
  auto a = healthy_input(c, 0); a.joints[1].dq = 16.0;
  auto b = healthy_input(c, 0); b.joints[5].dq = -16.0;
  for (int i = 0; i < 40; ++i) expect_detection(m.check(i % 2 ? a : b, State::Stand), Fault::None, -1);
}
TEST(SafetyMonitor, JointVelocityCountsWhileOtherFaultsReturn) {
  const Config c = default_config();
  SafetyMonitor m(c);
  auto in = healthy_input(c, 0); in.joints[0].fault = 1; in.joints[3].dq = 25.0;
  for (uint32_t i = 0; i < c.safety.joint_velocity_limit_ticks; ++i)
    expect_detection(m.check(in, State::Stand), Fault::MotorFault, 0);
  in.joints[0].fault = 0;
  expect_detection(m.check(in, State::Stand), Fault::JointVelocity, 3);
}
TEST(SafetyMonitor, DetectsImuStale) {   // 7행
  const Config c = default_config();
  auto in = healthy_input(c, 0); in.imu.age_s = c.safety.imu_stale_s;
  expect_in_all_states(in, [](State) { return Detection{}; });
  in.imu.age_s = c.safety.imu_stale_s + 0.01;
  expect_in_all_states(in, [](State s) { return imu_required(s) ? Detection{Fault::ImuStale, -1} : Detection{}; });
}
TEST(SafetyMonitor, DetectsInputInvalidQuaternion) {   // 8행
  auto in = healthy_input(default_config(), 0); in.imu.orientation = Eigen::Quaterniond(1.12, 0, 0, 0);
  expect_in_all_states(in, [](State s) { return imu_checked(s) ? Detection{Fault::InputInvalid, -1} : Detection{}; });
  in.imu.orientation = Eigen::Quaterniond(1.08, 0, 0, 0);   // 노름 1.08은 허용 범위 안
  expect_in_all_states(in, [](State) { return Detection{}; });
  in.imu.orientation = Eigen::Quaterniond(0.88, 0, 0, 0);
  expect_in_all_states(in, [](State s) { return imu_checked(s) ? Detection{Fault::InputInvalid, -1} : Detection{}; });
  in.imu.orientation = Eigen::Quaterniond(0.92, 0, 0, 0);
  expect_in_all_states(in, [](State) { return Detection{}; });
  in.imu.orientation = Eigen::Quaterniond(kNaN, 0, 0, 0);
  expect_in_all_states(in, [](State s) { return imu_checked(s) ? Detection{Fault::InputInvalid, -1} : Detection{}; });
}
TEST(SafetyMonitor, DetectsTilt) {   // 9행
  auto in = healthy_input(default_config(), 0); in.imu.orientation = roll(-1.2);
  expect_in_all_states(in, [](State s) { return imu_checked(s) ? Detection{Fault::Tilt, -1} : Detection{}; });
  in.imu.orientation = roll(1.0);   // 57°, 중력 z = −0.540
  expect_in_all_states(in, [](State) { return Detection{}; });
}
TEST(SafetyMonitor, TiltUsesNormalizedQuaternion) {
  // 63°, 중력 z = −0.454. 계수 ×0.9를 정규화하지 않으면 z = −(1 − 0.81) − 0.81 · 0.454 = −0.558로 통과한다.
  SafetyMonitor m(default_config());
  auto in = healthy_input(default_config(), 0); in.imu.orientation.coeffs() = roll(1.1).coeffs() * 0.9;
  expect_detection(m.check(in, State::Stand), Fault::Tilt, -1);
}
TEST(SafetyMonitor, DetectsLoopOverrun) {   // 10행
  const Config c = default_config();
  auto in = healthy_input(c, 0); in.loop_overrun = true;
  for (State s : kAllStates) {
    SafetyMonitor m(c);
    for (uint32_t i = 1; i < c.safety.loop_overrun_limit; ++i) expect_detection(m.check(in, s), Fault::None, -1, s);
    expect_detection(m.check(in, s), Fault::LoopOverrun, -1, s);
  }
}

// ---- 브리프의 이름 있는 시험 ----
TEST(SafetyMonitor, HealthyInputHasNoFault) {
  expect_in_all_states(healthy_input(default_config(), 0), [](State) { return Detection{}; });
}
TEST(SafetyMonitor, ImuStaleIgnoredInPassive) {
  SafetyMonitor m(default_config());
  auto in = healthy_input(default_config(), 0); in.imu.age_s = 1.0;
  expect_detection(m.check(in, State::Passive), Fault::None, -1);
}
TEST(SafetyMonitor, ZeroQuaternionIsInputInvalidInStand) {
  SafetyMonitor m(default_config());
  auto in = healthy_input(default_config(), 0); in.imu.orientation = Eigen::Quaterniond(0, 0, 0, 0);
  expect_detection(m.check(in, State::Stand), Fault::InputInvalid, -1);
}
TEST(SafetyMonitor, ZeroQuaternionIgnoredInPassive) {
  SafetyMonitor m(default_config());
  auto in = healthy_input(default_config(), 0); in.imu.orientation = Eigen::Quaterniond(0, 0, 0, 0);
  expect_detection(m.check(in, State::Passive), Fault::None, -1);
}
TEST(SafetyMonitor, TiltBeyondSixtyDegrees) {
  SafetyMonitor m(default_config());
  auto in = healthy_input(default_config(), 0); in.imu.orientation = roll(1.2);   // 중력 z = −cos 1.2 = −0.362
  expect_detection(m.check(in, State::Stand), Fault::Tilt, -1);
}
TEST(SafetyMonitor, LoopOverrunNeedsConsecutiveTicks) {
  SafetyMonitor m(default_config());
  auto in = healthy_input(default_config(), 0);
  in.loop_overrun = true;
  for (int i = 0; i < 4; ++i) expect_detection(m.check(in, State::Stand), Fault::None, -1);
  in.loop_overrun = false;
  expect_detection(m.check(in, State::Stand), Fault::None, -1);
  in.loop_overrun = true;
  for (int i = 0; i < 4; ++i) expect_detection(m.check(in, State::Stand), Fault::None, -1);
  expect_detection(m.check(in, State::Stand), Fault::LoopOverrun, -1);
  expect_detection(m.check(in, State::Stand), Fault::LoopOverrun, -1);   // 계속 넘치면 계속 고장
}
TEST(SafetyMonitor, JointLimitUsesMachineLimits) {   // 운용 한계 밖이어도 기계 한계 안이면 고장이 아니다(SAF-06)
  const Config c = default_config();
  SafetyMonitor m(c);
  auto in = healthy_input(c, 0);
  in.joints[2].q = 1.97;   // 엎드린 무릎: 운용 한계 1.7453 밖, 기계 한계 2.10 안
  ASSERT_GT(in.joints[2].q, c.joint_upper[2]);
  for (State s : kAllStates) expect_detection(m.check(in, s), Fault::None, -1, s);
  in.joints[2].q = c.machine_upper[2] + 0.01;
  expect_detection(m.check(in, State::Passive), Fault::JointLimit, 2);
  in = healthy_input(c, 0); in.joints[4].q = c.joint_lower[4] - 0.05;
  expect_detection(m.check(in, State::Stand), Fault::None, -1);
}
TEST(SafetyMonitor, InitSkipsJointsNotArrived) {   // 2.4절: 오지 않은 관절은 다른 고장도 판정하지 않는다
  const Config c = default_config();
  auto in = healthy_input(c, 0);
  in.joints[1].age_ticks = c.safety.feedback_age_limit_ticks + 1; in.joints[1].fault = 1;
  in.joints[6].q = kNaN; in.joints[6].fault = 2;
  in.joints[8].dq = kNaN; in.joints[8].q = 9.0;
  in.joints[10].age_ticks = c.safety.feedback_age_limit_ticks + 1; in.joints[10].q = -9.0;
  SafetyMonitor m(c);
  for (int k = 0; k < 50; ++k) expect_detection(m.check(in, State::Init), Fault::None, -1, State::Init);
  in.joints[3].fault = 1;   // 온 관절의 고장은 그대로다
  expect_detection(m.check(in, State::Init), Fault::MotorFault, 3, State::Init);
}
TEST(SafetyMonitor, InitDropsVelocityCountOfJointNotArrived) {
  const Config c = default_config();
  SafetyMonitor m(c);
  auto in = healthy_input(c, 0);
  in.joints[5].age_ticks = c.safety.feedback_age_limit_ticks + 1; in.joints[5].dq = 50.0;
  for (int k = 0; k < 30; ++k) expect_detection(m.check(in, State::Init), Fault::None, -1, State::Init);
  in.joints[5].dq = kNaN;   // 비유한값도 "아직 안 옴"이고, 초과로 세지 않는다
  for (int k = 0; k < 30; ++k) expect_detection(m.check(in, State::Init), Fault::None, -1, State::Init);
  in.joints[5].age_ticks = 0; in.joints[5].dq = 50.0;   // 이제 왔다: 연속 횟수는 여기서부터
  for (uint32_t k = 1; k < c.safety.joint_velocity_limit_ticks; ++k)
    expect_detection(m.check(in, State::Init), Fault::None, -1, State::Init);
  expect_detection(m.check(in, State::Init), Fault::JointVelocity, 5, State::Init);
}
TEST(SafetyMonitor, ImuOk) {   // 나이 <= imu_stale_s, 사원수 크기 0.9~1.1
  const SafetyLimits s = default_config().safety;
  ImuSample imu;
  EXPECT_TRUE(imu_ok(imu, s));
  imu.age_s = s.imu_stale_s;
  EXPECT_TRUE(imu_ok(imu, s));
  imu.age_s = std::nextafter(s.imu_stale_s, 1.0);
  EXPECT_FALSE(imu_ok(imu, s));
  imu.age_s = kNaN;
  EXPECT_FALSE(imu_ok(imu, s));
  imu.age_s = 0;
  for (const double w : {0.91, 1.09}) {
    imu.orientation = Eigen::Quaterniond(w, 0, 0, 0);
    EXPECT_TRUE(imu_ok(imu, s)) << w;
  }
  for (const double w : {0.0, 0.89, 1.11, kNaN}) {
    imu.orientation = Eigen::Quaterniond(w, 0, 0, 0);
    EXPECT_FALSE(imu_ok(imu, s)) << w;
  }
}

// ---- 감독이 정한 규칙 ----
TEST(SafetyMonitor, RowOrderComesBeforeJointOrder) {
  const Config c = default_config();
  SafetyMonitor m(c);
  auto in = healthy_input(c, 0);
  in.joints[1].q = c.joint_upper[1] + 1.0;   // 5행, 관절 1
  in.joints[8].fault = 3;                     // 2행, 관절 8
  in.joints[5].fault = 1;                     // 2행, 관절 5
  in.imu.orientation = roll(2.0);             // 9행
  expect_detection(m.check(in, State::Walk), Fault::MotorFault, 5);
}
TEST(SafetyMonitor, RowOrderAmongJointRowsAndLoopOverrun) {
  const Config c = default_config();
  SafetyMonitor m(c);
  auto in = healthy_input(c, 0);
  in.loop_overrun = true;
  for (uint32_t i = 0; i < c.safety.loop_overrun_limit; ++i) m.check(in, State::Stand);   // 10행이 포화
  in.joints[6].fault = 1;
  expect_detection(m.check(in, State::Stand), Fault::MotorFault, 6);
  in = healthy_input(c, 0);
  in.joints[2].mode = 0; in.joints[7].fault = 1;   // 3행이 더 낮은 관절에 있어도 2행
  expect_detection(m.check(in, State::Stand), Fault::MotorFault, 7);
  in = healthy_input(c, 0);
  in.joints[1].age_ticks = c.safety.feedback_age_limit_ticks + 1; in.joints[9].mode = 0;   // 4행보다 3행
  expect_detection(m.check(in, State::Stand), Fault::MotorNotRunning, 9);
}
TEST(SafetyMonitor, ImuStaleComesBeforeQuaternion) {
  SafetyMonitor m(default_config());
  auto in = healthy_input(default_config(), 0);
  in.imu.age_s = 1.0; in.imu.orientation = Eigen::Quaterniond(0, 0, 0, 0);
  expect_detection(m.check(in, State::Walk), Fault::ImuStale, -1);
}
TEST(SafetyMonitor, NanImuAgeIsStale) {
  auto in = healthy_input(default_config(), 0);
  in.imu.age_s = kNaN; in.imu.orientation = Eigen::Quaterniond(0, 0, 0, 0);   // 신선하지 않으므로 8·9행은 건너뛴다
  expect_in_all_states(in, [](State s) { return imu_required(s) ? Detection{Fault::ImuStale, -1} : Detection{}; });
}
TEST(SafetyMonitor, StaleImuSkipsQuaternionAndTilt) {
  auto in = healthy_input(default_config(), 0);
  in.imu.age_s = 0.5; in.imu.orientation = roll(1.2);
  expect_in_all_states(in, [](State s) { return imu_required(s) ? Detection{Fault::ImuStale, -1} : Detection{}; });
}
TEST(SafetyMonitor, LoopOverrunCountsWhileOtherFaultsReturn) {
  SafetyMonitor m(default_config());
  auto in = healthy_input(default_config(), 0);
  in.loop_overrun = true; in.joints[0].fault = 1;
  for (int i = 0; i < 4; ++i) expect_detection(m.check(in, State::Error), Fault::MotorFault, 0);
  in.joints[0].fault = 0;
  expect_detection(m.check(in, State::Error), Fault::LoopOverrun, -1);
}
TEST(SafetyMonitor, ResetClearsLoopOverrunCount) {
  SafetyMonitor m(default_config());
  auto in = healthy_input(default_config(), 0);
  in.loop_overrun = true;
  for (int i = 0; i < 4; ++i) m.check(in, State::Stand);
  m.reset();
  expect_detection(m.check(in, State::Stand), Fault::None, -1);
}
