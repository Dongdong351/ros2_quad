#include <gtest/gtest.h>

#include <linux/can/error.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <set>
#include <sstream>

#include "fake_motors.hpp"
#include "hardware_interface/component_parser.hpp"
#include "pluginlib/class_loader.hpp"
#include "quad_hardware/quad_system.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;
using hardware_interface::CallbackReturn;
using quad_hardware::QuadSystem;
namespace rs = quad_hardware::robstride;

namespace {
using Clock = std::chrono::steady_clock;
constexpr double kInf = std::numeric_limits<double>::infinity();

// quad_controller.cpp의 kStates, kCommands, kImuStates와 같다(DESIGN 10).
const std::vector<std::string> kStates = {"position", "velocity", "effort", "temperature", "fault", "mode", "age"};
const std::vector<std::string> kCommands = {"position", "velocity", "effort", "kp", "kd"};
const std::vector<std::string> kImu = {"orientation.x", "orientation.y", "orientation.z", "orientation.w",
                                       "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
                                       "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z", "age"};
const std::vector<std::string> kLegs = {"FL", "FR", "RL", "RR"};
const std::vector<std::string> kVcan = {fake::only_vcan("vcan0"), fake::only_vcan("vcan1"), fake::only_vcan("vcan2"),
                                        fake::only_vcan("vcan3")};

struct JointSpec { std::string name, bus, id, model; };
struct Spec {
  std::vector<std::pair<std::string, std::string>> buses;  // gpio 이름, interface
  std::vector<JointSpec> joints;
  std::string damping_kd{"5.0"};
  std::vector<std::string> joint_states{kStates}, joint_commands{kCommands}, imu_states{kImu}, bus_states{"fault"};
  std::string extra;  // <ros2_control> 안에 덧붙일 것
};

// 다리별 버스 vcan0~3, 모터 id 1~12, hip_roll RS03, 나머지 RS04(HARDWARE.md와 같은 배치).
Spec normal_spec() {
  Spec s;
  int id = 1;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    s.buses.push_back({"bus_" + kLegs[leg], kVcan[leg]});
    for (const char* j : {"hip_roll", "hip_pitch", "knee_pitch"})
      s.joints.push_back({kLegs[leg] + "_" + j, "bus_" + kLegs[leg], std::to_string(id++),
                          std::string(j) == "hip_roll" ? "RS03" : "RS04"});
  }
  return s;
}

std::string urdf(const Spec& s) {
  std::ostringstream o;
  o << "<?xml version=\"1.0\"?><robot name=\"quad\"><link name=\"base_link\"/>";
  for (const auto& j : s.joints)
    o << "<link name=\"" << j.name << "_link\"/><joint name=\"" << j.name << "\" type=\"revolute\"><parent link=\"base_link\"/>"
      << "<child link=\"" << j.name << "_link\"/><axis xyz=\"1 0 0\"/>"
      << "<limit lower=\"-12\" upper=\"12\" effort=\"120\" velocity=\"20\"/></joint>";
  o << "<ros2_control name=\"quad\" type=\"system\"><hardware><plugin>quad_hardware/QuadSystem</plugin>";
  if (!s.damping_kd.empty()) o << "<param name=\"damping_kd\">" << s.damping_kd << "</param>";
  o << "</hardware>";
  for (const auto& j : s.joints) {
    o << "<joint name=\"" << j.name << "\">";
    if (!j.bus.empty()) o << "<param name=\"bus\">" << j.bus << "</param>";
    if (!j.id.empty()) o << "<param name=\"motor_id\">" << j.id << "</param>";
    if (!j.model.empty()) o << "<param name=\"model\">" << j.model << "</param>";
    for (const auto& c : s.joint_commands) o << "<command_interface name=\"" << c << "\"/>";
    for (const auto& c : s.joint_states) o << "<state_interface name=\"" << c << "\"/>";
    o << "</joint>";
  }
  o << "<sensor name=\"imu\">";
  for (const auto& c : s.imu_states) o << "<state_interface name=\"" << c << "\"/>";
  o << "</sensor>";
  for (const auto& [name, interface] : s.buses) {
    o << "<gpio name=\"" << name << "\">";
    if (!interface.empty()) o << "<param name=\"interface\">" << interface << "</param>";
    for (const auto& c : s.bus_states) o << "<state_interface name=\"" << c << "\"/>";
    o << "</gpio>";
  }
  o << s.extra << "</ros2_control></robot>";
  return o.str();
}

// controller manager 없이 resource manager가 하는 순서를 그대로 부른다: 파서 → init → 내보내기.
struct Plugin {
  std::unique_ptr<QuadSystem> sys = std::make_unique<QuadSystem>();
  std::map<std::string, hardware_interface::StateInterface::ConstSharedPtr> states;
  std::map<std::string, hardware_interface::CommandInterface::SharedPtr> commands;

  CallbackReturn init(const Spec& spec) {
    hardware_interface::HardwareComponentParams p;
    p.hardware_info = hardware_interface::parse_control_resources_from_urdf(urdf(spec)).at(0);
    p.clock = std::make_shared<rclcpp::Clock>();
    p.logger = rclcpp::get_logger("test_quad_system");
    const CallbackReturn r = sys->init(p);
    if (r != CallbackReturn::SUCCESS) return r;
    for (const auto& h : sys->on_export_state_interfaces()) states[h->get_name()] = h;
    for (const auto& h : sys->on_export_command_interfaces()) commands[h->get_name()] = h;
    return r;
  }
  double state(const std::string& name) const { return states.at(name)->get_optional<double>().value(); }
  void command(const std::string& joint, std::array<double, 5> v) {
    for (int k = 0; k < 5; ++k) ASSERT_TRUE(commands.at(joint + "/" + kCommands[k])->set_value(v[k]));
  }
  CallbackReturn configure() { return sys->on_configure(rclcpp_lifecycle::State()); }
  void read() { ASSERT_EQ(sys->read(rclcpp::Time(), rclcpp::Duration(0, 2000000)), hardware_interface::return_type::OK); }
  void write() { ASSERT_EQ(sys->write(rclcpp::Time(), rclcpp::Duration(0, 2000000)), hardware_interface::return_type::OK); }
};

bool wait_until(const std::function<bool()>& done, std::chrono::milliseconds limit = 1000ms) {
  const auto deadline = Clock::now() + limit;
  while (!done()) {
    if (Clock::now() > deadline) return false;
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

// 상대 소켓이 보내는 오류 프레임으로 버스 오류를 흉내 낸다(test_can_bus와 같은 방법).
can_frame bus_off() {
  can_frame cf{};
  cf.can_id = CAN_ERR_FLAG | CAN_ERR_BUSOFF;
  cf.len = 8;
  return cf;
}

uint32_t eff_id(const can_frame& cf) { return cf.can_id & CAN_EFF_MASK; }
rs::Frame to_frame(const can_frame& cf) {
  rs::Frame f{eff_id(cf), cf.len, {}};
  std::memcpy(f.data.data(), cf.data, 8);
  return f;
}

// ---- vcan 위의 시험 ----

class QuadSystemVcan : public ::testing::Test {
 protected:
  void SetUp() override {
    for (const auto& bus : kVcan)
      if (if_nametoindex(bus.c_str()) == 0)
        GTEST_SKIP() << bus << " 없음. sudo modprobe vcan && sudo ip link add " << bus << " type vcan && sudo ip link set "
                     << bus << " up";
    for (std::size_t leg = 0; leg < 4; ++leg) {
      std::map<uint8_t, fake::Motor> m;
      for (int k = 1; k <= 3; ++k) m[uint8_t(3 * leg + k)] = {};
      motors.push_back(std::make_unique<fake::FakeMotors>(kVcan[leg], m));
      ASSERT_TRUE(motors.back()->ok());
    }
    ASSERT_EQ(plugin.init(normal_spec()), CallbackReturn::SUCCESS);
    ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
    for (const auto& j : normal_spec().joints) plugin.command(j.name, {0, 0, 0, 0, 1});
  }

  // 13. 안전 고정: 플러그인이 낸 프레임은 유형 1(이 버스의 모터에게)과 유형 4(Byte0 = 0, 고장 해제 없음)뿐이다.
  void TearDown() override {
    for (std::size_t leg = 0; leg < motors.size(); ++leg) {
      motors[leg]->stop();
      for (const auto& cf : motors[leg]->received()) {
        EXPECT_TRUE(cf.can_id & CAN_EFF_FLAG);
        EXPECT_FALSE(cf.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG));
        EXPECT_EQ(cf.len, 8);
        const uint32_t id = eff_id(cf);
        const uint32_t type = id >> 24;
        EXPECT_TRUE(type == 1 || type == 4) << "유형 " << type;
        if (type == 4) {
          EXPECT_EQ(cf.data[0], 0) << "고장 해제";
        }
        const uint32_t target = id & 0xFF;
        EXPECT_TRUE(target >= 3 * leg + 1 && target <= 3 * leg + 3) << "다른 버스의 모터 " << target;
      }
    }
  }

  std::vector<can_frame> frames(std::size_t leg) { return motors[leg]->received(); }
  std::size_t replies() {
    std::size_t n = 0;
    for (const auto& m : motors) n += m->replies();
    return n;
  }
  // 보내고, 응답할 모터가 모두 응답한 뒤, 배달을 기다려 읽는다.
  void tick(std::size_t replying = 12) {
    const std::size_t before = replies();
    plugin.write();
    ASSERT_TRUE(wait_until([&] { return replies() >= before + replying; }));
    std::this_thread::sleep_for(5ms);
    plugin.read();
  }
  void silence(uint8_t id) { motors[(id - 1) / 3]->set(id, {.reply = false}); }

  std::vector<std::unique_ptr<fake::FakeMotors>> motors;
  Plugin plugin;
};

// 3. 다시 설정하면 소켓을 새로 열고 래치와 상태를 지운다
TEST_F(QuadSystemVcan, ReconfigureSucceeds) {
  tick();
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), 0);
  EXPECT_EQ(plugin.sys->on_cleanup(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), kInf);
  tick();
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), 0);
}

// 피드백 전: 도착하지 않은 관절(age +무한대, 값 NaN), IMU는 가짜 자세 없이 NaN, 버스 정상
TEST_F(QuadSystemVcan, InitialStateIsNotArrived) {
  for (const auto& j : normal_spec().joints) {
    EXPECT_EQ(plugin.state(j.name + "/age"), kInf);
    EXPECT_EQ(plugin.state(j.name + "/fault"), 0);
    for (const char* k : {"position", "velocity", "effort", "temperature", "mode"})
      EXPECT_TRUE(std::isnan(plugin.state(j.name + "/" + k))) << j.name << "/" << k;
  }
  for (std::size_t k = 0; k + 1 < kImu.size(); ++k) EXPECT_TRUE(std::isnan(plugin.state("imu/" + kImu[k])));
  EXPECT_EQ(plugin.state("imu/age"), kInf);
  for (const auto& leg : kLegs) EXPECT_EQ(plugin.state("bus_" + leg + "/fault"), 0);
  // 읽어도 IMU는 그대로다
  plugin.read();
  EXPECT_EQ(plugin.state("imu/age"), kInf);
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), kInf);
}

// 4. 피드백 값, age 0, 없으면 1씩, 다시 오면 0
TEST_F(QuadSystemVcan, FeedbackUpdatesStateAndAge) {
  const fake::Motor m{.reply = true, .position = 0x9000, .velocity = 0x7000, .torque = 0x8100, .temperature = 345,
                      .mode = 2, .fault = 0x05};
  motors[3]->set(12, m);  // RR_knee_pitch, RS04
  tick();
  rs::Feedback fb;
  ASSERT_EQ(rs::decode_feedback(to_frame(fake::feedback_frame(12, m)), rs::Model::RS04, fb), rs::DecodeStatus::Ok);
  EXPECT_EQ(plugin.state("RR_knee_pitch/position"), fb.position);
  EXPECT_EQ(plugin.state("RR_knee_pitch/velocity"), fb.velocity);
  EXPECT_EQ(plugin.state("RR_knee_pitch/effort"), fb.torque);
  EXPECT_EQ(plugin.state("RR_knee_pitch/temperature"), 34.5);
  EXPECT_EQ(plugin.state("RR_knee_pitch/mode"), 2);
  EXPECT_EQ(plugin.state("RR_knee_pitch/fault"), 0x05);
  for (const auto& j : normal_spec().joints) EXPECT_EQ(plugin.state(j.name + "/age"), 0) << j.name;
  EXPECT_EQ(plugin.sys->joint_stats(11).feedback, 1u);

  silence(12);
  for (int t = 1; t <= 3; ++t) {
    tick(11);
    EXPECT_EQ(plugin.state("RR_knee_pitch/age"), t);
    EXPECT_EQ(plugin.state("RR_knee_pitch/position"), fb.position);  // 마지막 값을 지킨다
    EXPECT_EQ(plugin.state("RR_hip_pitch/age"), 0);
  }
  motors[3]->set(12, m);
  tick();
  EXPECT_EQ(plugin.state("RR_knee_pitch/age"), 0);
}

// 5. 다른 버스의 모터 id와 없는 id는 반영하지 않고 센다
TEST_F(QuadSystemVcan, ForeignMotorIdIsCounted) {
  ASSERT_EQ(motors[0]->send(fake::feedback_frame(4, {})), 0);   // FR_hip_roll의 id가 bus_FL에
  ASSERT_EQ(motors[0]->send(fake::feedback_frame(99, {})), 0);
  ASSERT_EQ(motors[0]->send(fake::fault_report_frame(5, 1, 0)), 0);
  std::this_thread::sleep_for(5ms);
  plugin.read();
  EXPECT_EQ(plugin.sys->bus_stats(0).rx_unknown_motor, 3u);
  EXPECT_EQ(plugin.sys->bus_stats(0).rx_frames, 3u);
  EXPECT_EQ(plugin.state("FR_hip_roll/age"), kInf);
  EXPECT_EQ(plugin.state("FR_hip_pitch/fault"), 0);
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), kInf);
}

// 해석 실패(길이 3)와 호스트 명령은 버리고 센다
TEST_F(QuadSystemVcan, BadFramesAndHostCommandsAreCounted) {
  can_frame short_fb = fake::feedback_frame(1, {});
  short_fb.len = 3;
  ASSERT_EQ(motors[0]->send(short_fb), 0);
  ASSERT_EQ(motors[0]->send(fake::ext((1u << 24) | (0x8000u << 8) | 2)), 0);  // 다른 프로세스의 운전 제어
  std::this_thread::sleep_for(5ms);
  plugin.read();
  EXPECT_EQ(plugin.sys->bus_stats(0).rx_invalid, 1u);
  EXPECT_EQ(plugin.sys->bus_stats(0).host_commands, 1u);
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), kInf);
  EXPECT_EQ(plugin.state("bus_FL/fault"), 0);  // 이번에는 세기만 한다
}

// 6. 유형 21 고장은 0x40으로 래치, 경고는 fault를 바꾸지 않는다
TEST_F(QuadSystemVcan, FaultReportLatchesWarningsDoNot) {
  ASSERT_EQ(motors[1]->send(fake::fault_report_frame(5, 0x08, 0)), 0);           // FR_hip_pitch
  ASSERT_EQ(motors[3]->send(fake::fault_report_frame(12, 0, 0x20000000)), 0);    // RR_knee_pitch 상시 경고
  ASSERT_EQ(motors[3]->send(fake::fault_report_frame(11, 0, 0x00000001)), 0);    // RR_hip_pitch 다른 경고
  std::this_thread::sleep_for(5ms);
  plugin.read();
  EXPECT_EQ(plugin.state("FR_hip_pitch/fault"), 0x40);
  EXPECT_EQ(plugin.state("RR_knee_pitch/fault"), 0);
  EXPECT_EQ(plugin.state("RR_hip_pitch/fault"), 0);
  EXPECT_EQ(plugin.sys->joint_stats(4).fault_reports, 1u);
  EXPECT_EQ(plugin.sys->joint_stats(4).last_faults, 0x08u);
  EXPECT_EQ(plugin.sys->joint_stats(11).warning_reports, 1u);
  EXPECT_EQ(plugin.sys->joint_stats(11).last_warnings, 0x20000000u);
  EXPECT_EQ(plugin.sys->joint_stats(11).fault_reports, 0u);

  for (int t = 0; t < 3; ++t) {  // 피드백의 6비트가 0이어도 유지된다(HW-12)
    tick();
    EXPECT_EQ(plugin.state("FR_hip_pitch/fault"), 0x40);
    EXPECT_EQ(plugin.state("FR_hip_pitch/age"), 0);
    EXPECT_EQ(plugin.state("RR_knee_pitch/fault"), 0);
  }
  motors[1]->set(5, {.fault = 0x02});
  tick();
  EXPECT_EQ(plugin.state("FR_hip_pitch/fault"), 0x42);
}

// 7. 오류 프레임은 그 버스만 래치한다. 다시 설정하면 풀린다
TEST_F(QuadSystemVcan, ErrorFrameLatchesThatBus) {
  const int err = motors[2]->send(bus_off());
  if (err != 0) GTEST_SKIP() << "커널이 오류 프레임 송신을 막음(errno " << err << "). vcan으로 재현 못 함";
  std::this_thread::sleep_for(5ms);
  plugin.read();
  EXPECT_EQ(plugin.state("bus_RL/fault"), 1);
  for (const char* b : {"bus_FL/fault", "bus_FR/fault", "bus_RR/fault"}) EXPECT_EQ(plugin.state(b), 0) << b;
  EXPECT_EQ(plugin.sys->bus_stats(2).rx_error_frames, 1u);
  plugin.read();
  plugin.read();
  EXPECT_EQ(plugin.state("bus_RL/fault"), 1);
  plugin.sys->on_cleanup(rclcpp_lifecycle::State());
  ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(plugin.state("bus_RL/fault"), 0);
}

// 8. 유형 1 프레임이 encode_operation과 바이트 단위로 같고 올바른 버스로 간다
TEST_F(QuadSystemVcan, WriteMatchesEncoder) {
  const auto spec = normal_spec();
  std::map<uint32_t, rs::Frame> expect;
  for (std::size_t i = 0; i < spec.joints.size(); ++i) {
    const double x = static_cast<double>(i);
    const std::array<double, 5> c{0.1 * x - 0.5, 0.5 - 0.1 * x, 1.0 + x, 10.0 + 7 * x, 1.0 + 0.3 * x};
    plugin.command(spec.joints[i].name, c);
    rs::Frame f;
    ASSERT_EQ(rs::encode_operation(spec.joints[i].model == "RS03" ? rs::Model::RS03 : rs::Model::RS04,
                                   uint8_t(i + 1), {c[0], c[1], c[2], c[3], c[4]}, f),
              rs::EncodeStatus::Ok);
    expect[i + 1] = f;
  }
  plugin.write();
  for (std::size_t leg = 0; leg < 4; ++leg) {
    ASSERT_TRUE(wait_until([&] { return frames(leg).size() >= 3; })) << leg;
    const auto got = frames(leg);
    ASSERT_EQ(got.size(), 3u);
    for (const auto& cf : got) {
      const rs::Frame& e = expect.at(eff_id(cf) & 0xFF);
      EXPECT_EQ(eff_id(cf), e.id);
      EXPECT_EQ(std::memcmp(cf.data, e.data.data(), 8), 0);
      EXPECT_GE(eff_id(cf) & 0xFF, 3 * leg + 1);
      EXPECT_LE(eff_id(cf) & 0xFF, 3 * leg + 3);
    }
  }
  for (std::size_t i = 0; i < 12; ++i) EXPECT_EQ(plugin.sys->joint_stats(i).rejected_commands, 0u);
  for (std::size_t b = 0; b < 4; ++b) EXPECT_EQ(plugin.sys->bus_stats(b).tx_frames, 3u);
}

// 9. 비유한값과 범위 밖 명령은 그 관절만 댐핑(kp 0, kd = damping_kd)
TEST_F(QuadSystemVcan, BadCommandBecomesDamping) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  plugin.command("FL_hip_roll", {nan, 0, 0, 10, 1});       // id 1, RS03
  plugin.command("FR_knee_pitch", {0, 0, 0, 6000, 1});     // id 6, kp 범위 밖
  plugin.command("RL_hip_pitch", {0, 18, 0, 10, 1});       // id 8, RS04 속도 ±15 밖(RS03이면 안)
  plugin.command("RR_hip_roll", {0, 18, 0, 10, 1});        // id 10, RS03 속도 ±20 안
  plugin.write();
  std::map<uint32_t, rs::Frame> got;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    ASSERT_TRUE(wait_until([&] { return frames(leg).size() >= 3; }));
    for (const auto& cf : frames(leg)) got[eff_id(cf) & 0xFF] = to_frame(cf);
  }
  const auto damping = [](rs::Model m, uint8_t id) {
    rs::Frame f;
    EXPECT_EQ(rs::encode_operation(m, id, {0, 0, 0, 0, 5.0}, f), rs::EncodeStatus::Ok);
    return f;
  };
  for (const auto& [id, model] : {std::pair{1, rs::Model::RS03}, {6, rs::Model::RS04}, {8, rs::Model::RS04}}) {
    EXPECT_EQ(got.at(id).id, damping(model, id).id) << id;
    EXPECT_EQ(got.at(id).data, damping(model, id).data) << id;
  }
  rs::Frame ok;
  ASSERT_EQ(rs::encode_operation(rs::Model::RS03, 10, {0, 18, 0, 10, 1}, ok), rs::EncodeStatus::Ok);
  EXPECT_EQ(got.at(10).data, ok.data);
  for (std::size_t i = 0; i < 12; ++i)
    EXPECT_EQ(plugin.sys->joint_stats(i).rejected_commands, (i == 0 || i == 5 || i == 7) ? 1u : 0u) << i;
}

// 10. 고장 래치된 버스의 모터에는 정지(유형 4, Byte0 = 0)만, 나머지 버스에는 유형 1
TEST_F(QuadSystemVcan, LatchedBusGetsStopOnly) {
  if (const int err = motors[2]->send(bus_off()); err != 0) GTEST_SKIP() << "오류 프레임 송신 불가(errno " << err << ")";
  std::this_thread::sleep_for(5ms);
  plugin.read();
  ASSERT_EQ(plugin.state("bus_RL/fault"), 1);
  plugin.write();
  plugin.write();
  for (std::size_t leg = 0; leg < 4; ++leg) {
    ASSERT_TRUE(wait_until([&] { return frames(leg).size() >= 6; }));
    for (const auto& f : frames(leg)) {
      if (leg == 2) {
        const rs::Frame stop = rs::encode_stop(eff_id(f) & 0xFF);
        EXPECT_EQ(eff_id(f), stop.id);
        EXPECT_EQ(std::memcmp(f.data, stop.data.data(), 8), 0);
      } else {
        EXPECT_EQ(eff_id(f) >> 24, 1u);
      }
    }
  }
  EXPECT_EQ(plugin.sys->bus_stats(2).tx_frames, 6u);
}

// 송신 실패 → 그 버스 래치, 같은 버스의 남은 모터는 정지로. vcan은 송신이 실패하지 않으므로 닫힌 소켓(EBADF)으로
// 흉내 낸다. ENOBUFS(송신 버퍼 참)는 재현하지 못한다.
TEST_F(QuadSystemVcan, SendFailureLatchesBus) {
  ASSERT_EQ(plugin.sys->on_cleanup(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  plugin.write();
  for (std::size_t b = 0; b < 4; ++b) {
    EXPECT_EQ(plugin.sys->bus_stats(b).tx_failed, 1u) << b;    // 첫 모터의 유형 1
    EXPECT_EQ(plugin.sys->bus_stats(b).stop_failed, 2u) << b;  // 남은 두 모터는 정지
    EXPECT_EQ(plugin.sys->bus_stats(b).last_errno, EBADF) << b;
  }
  plugin.write();
  EXPECT_EQ(plugin.sys->bus_stats(0).tx_failed, 1u);  // 래치된 버스에는 유형 1을 더 보내지 않는다
  EXPECT_EQ(plugin.sys->bus_stats(0).stop_failed, 5u);
  plugin.read();
  for (const auto& leg : kLegs) EXPECT_EQ(plugin.state("bus_" + leg + "/fault"), 1) << leg;
}

// 11. 한 번의 read()는 버스당 상한까지만 꺼낸다
TEST_F(QuadSystemVcan, ReadStopsAtPerBusCap) {
  constexpr int kExtra = 10;
  for (int i = 0; i < QuadSystem::kMaxFramesPerBusPerTick + kExtra; ++i)
    ASSERT_EQ(motors[0]->send(fake::feedback_frame(1, {})), 0);
  ASSERT_EQ(motors[1]->send(fake::feedback_frame(4, {})), 0);
  std::this_thread::sleep_for(20ms);
  plugin.read();
  EXPECT_EQ(plugin.sys->bus_stats(0).rx_frames, uint64_t(QuadSystem::kMaxFramesPerBusPerTick));
  EXPECT_EQ(plugin.sys->bus_stats(0).read_capped, 1u);
  EXPECT_EQ(plugin.sys->bus_stats(1).rx_frames, 1u);  // 다른 버스는 그대로 읽는다
  EXPECT_EQ(plugin.state("FR_hip_roll/age"), 0);
  plugin.read();
  EXPECT_EQ(plugin.sys->bus_stats(0).rx_frames, uint64_t(QuadSystem::kMaxFramesPerBusPerTick + kExtra));
  EXPECT_EQ(plugin.sys->bus_stats(0).read_capped, 1u);
}

// 12. 기동 순서가 없으니 활성화는 실패하고 아무것도 보내지 않는다
TEST_F(QuadSystemVcan, ActivateRefusesAndSendsNothing) {
  EXPECT_EQ(plugin.sys->on_activate(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
  EXPECT_EQ(plugin.sys->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_EQ(plugin.sys->on_error(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  std::this_thread::sleep_for(20ms);
  for (std::size_t leg = 0; leg < 4; ++leg) EXPECT_TRUE(frames(leg).empty()) << leg;
}

}  // namespace

// ---- vcan 없이 도는 시험 ----

// 1. on_init 검증
TEST(QuadSystemInit, NormalPasses) {
  Plugin p;
  EXPECT_EQ(p.init(normal_spec()), CallbackReturn::SUCCESS);
}

TEST(QuadSystemInit, SameIdOnDifferentBusesPasses) {
  Spec s = normal_spec();
  s.joints[3].id = "1";  // bus_FR의 1
  Plugin p;
  EXPECT_EQ(p.init(s), CallbackReturn::SUCCESS);
}

TEST(QuadSystemInit, RejectsBadParameters) {
  const std::vector<std::pair<std::string, std::function<void(Spec&)>>> cases = {
      {"없는 버스", [](Spec& s) { s.joints[0].bus = "bus_XX"; }},
      {"bus 없음", [](Spec& s) { s.joints[0].bus = ""; }},
      {"id 0", [](Spec& s) { s.joints[0].id = "0"; }},
      {"id 128", [](Spec& s) { s.joints[0].id = "128"; }},
      {"id 소수", [](Spec& s) { s.joints[0].id = "1.5"; }},
      {"id 글자", [](Spec& s) { s.joints[0].id = "x1"; }},
      {"id 없음", [](Spec& s) { s.joints[0].id = ""; }},
      {"같은 버스 같은 id", [](Spec& s) { s.joints[1].id = "1"; }},
      {"모델", [](Spec& s) { s.joints[0].model = "RS02"; }},
      {"모델 없음", [](Spec& s) { s.joints[0].model = ""; }},
      {"관절 상태 6개", [](Spec& s) { s.joint_states.pop_back(); }},
      {"관절 상태 중복", [](Spec& s) { s.joint_states.back() = "mode"; }},
      {"관절 상태 더", [](Spec& s) { s.joint_states.push_back("current"); }},
      {"관절 명령 4개", [](Spec& s) { s.joint_commands.pop_back(); }},
      {"관절 명령 이름", [](Spec& s) { s.joint_commands.back() = "damping"; }},
      {"IMU age 없음", [](Spec& s) { s.imu_states.pop_back(); }},
      {"버스 상태 없음", [](Spec& s) { s.bus_states.clear(); }},
      {"버스 상태 더", [](Spec& s) { s.bus_states.push_back("errno"); }},
      {"interface 없는 gpio", [](Spec& s) { s.buses[0].second = ""; }},
      {"같은 interface", [](Spec& s) { s.buses[1].second = s.buses[0].second; }},
      {"damping_kd 없음", [](Spec& s) { s.damping_kd = ""; }},
      {"damping_kd 음수", [](Spec& s) { s.damping_kd = "-1"; }},
      {"damping_kd 101", [](Spec& s) { s.damping_kd = "101"; }},
      {"damping_kd nan", [](Spec& s) { s.damping_kd = "nan"; }},
      {"damping_kd inf", [](Spec& s) { s.damping_kd = "inf"; }},
      {"damping_kd 글자", [](Spec& s) { s.damping_kd = "5x"; }},
      {"IMU 둘", [](Spec& s) { s.extra = "<sensor name=\"imu2\"><state_interface name=\"age\"/></sensor>"; }},
      {"double 아닌 형",
       [](Spec& s) {
         s.extra = "<gpio name=\"bus_X\"><param name=\"interface\">vcan_x</param>"
                   "<state_interface name=\"fault\" data_type=\"uint8\"/></gpio>";
       }},
  };
  for (const auto& [what, change] : cases) {
    Spec s = normal_spec();
    change(s);
    Plugin p;
    CallbackReturn r = CallbackReturn::SUCCESS;
    try {
      r = p.init(s);
    } catch (const std::exception& e) {
      ADD_FAILURE() << what << ": 파서가 거부함(시험 URDF 문제): " << e.what();
      continue;
    }
    EXPECT_EQ(r, CallbackReturn::ERROR) << what;
  }
}

// 2. 내보낸 이름 전체가 DESIGN 10절, quad_controller가 잡는 이름과 같다
TEST(QuadSystemInit, ExportsDesignInterfaces) {
  Plugin p;
  ASSERT_EQ(p.init(normal_spec()), CallbackReturn::SUCCESS);
  std::set<std::string> states, commands;
  for (const auto& j : normal_spec().joints) {
    for (const auto& k : kStates) states.insert(j.name + "/" + k);
    for (const auto& k : kCommands) commands.insert(j.name + "/" + k);
  }
  for (const auto& k : kImu) states.insert("imu/" + k);
  for (const auto& leg : kLegs) states.insert("bus_" + leg + "/fault");
  std::set<std::string> got_states, got_commands;
  for (const auto& [name, h] : p.states) got_states.insert(name);
  for (const auto& [name, h] : p.commands) got_commands.insert(name);
  EXPECT_EQ(got_states.size(), 12u * 7 + 11 + 4);
  EXPECT_EQ(got_commands.size(), 12u * 5);
  EXPECT_EQ(got_states, states);
  EXPECT_EQ(got_commands, commands);
}

// 3. 없는 인터페이스면 설정이 실패하고 소켓이 남지 않는다
TEST(QuadSystemInit, ConfigureFailsOnMissingInterface) {
  Spec s = normal_spec();
  s.buses[2].second = fake::only_vcan("vcan_none_q7");
  Plugin p;
  ASSERT_EQ(p.init(s), CallbackReturn::SUCCESS);
  EXPECT_EQ(p.configure(), CallbackReturn::ERROR);
  EXPECT_EQ(p.sys->on_cleanup(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_EQ(p.configure(), CallbackReturn::ERROR);
}

// 14. pluginlib로 찾아 만든다
TEST(QuadSystemPlugin, LoadsByName) {
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader("hardware_interface",
                                                                     "hardware_interface::SystemInterface");
  ASSERT_TRUE(loader.isClassAvailable("quad_hardware/QuadSystem"));
  EXPECT_TRUE(loader.createSharedInstance("quad_hardware/QuadSystem"));
}
