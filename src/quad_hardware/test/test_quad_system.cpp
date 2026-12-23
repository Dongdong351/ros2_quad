#include <gtest/gtest.h>

#include <linux/can/error.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/wait.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <mutex>
#include <set>
#include <sstream>
#include <thread>

#include "fake_imu.hpp"
#include "fake_motors.hpp"
#include "hardware_interface/component_parser.hpp"
#include "pluginlib/class_loader.hpp"
#include "quad_hardware/can_watchdog.hpp"
#include "quad_hardware/quad_system.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"

using namespace std::chrono_literals;
using hardware_interface::CallbackReturn;
using quad_hardware::QuadSystem;
namespace rs = quad_hardware::robstride;

namespace {
using Clock = std::chrono::steady_clock;
constexpr double kInf = std::numeric_limits<double>::infinity();
const rclcpp_lifecycle::State kState;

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
  std::string can_timeout{"20000"};
  std::string other_names;  // 비면 파라미터를 넣지 않는다
  std::string imu_device{"/dev/pts/quad_test_none"};  // 비면 파라미터를 넣지 않는다. 기본값은 없는 경로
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
rs::Model model_of(uint8_t id) { return (id - 1) % 3 == 0 ? rs::Model::RS03 : rs::Model::RS04; }

std::string urdf(const Spec& s) {
  std::ostringstream o;
  o << "<?xml version=\"1.0\"?><robot name=\"quad\"><link name=\"base_link\"/>";
  for (const auto& j : s.joints)
    o << "<link name=\"" << j.name << "_link\"/><joint name=\"" << j.name << "\" type=\"revolute\"><parent link=\"base_link\"/>"
      << "<child link=\"" << j.name << "_link\"/><axis xyz=\"1 0 0\"/>"
      << "<limit lower=\"-12\" upper=\"12\" effort=\"120\" velocity=\"20\"/></joint>";
  o << "<ros2_control name=\"quad\" type=\"system\"><hardware><plugin>quad_hardware/QuadSystem</plugin>";
  if (!s.damping_kd.empty()) o << "<param name=\"damping_kd\">" << s.damping_kd << "</param>";
  if (!s.can_timeout.empty()) o << "<param name=\"can_timeout\">" << s.can_timeout << "</param>";
  if (!s.other_names.empty()) o << "<param name=\"other_controller_names\">" << s.other_names << "</param>";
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
  if (!s.imu_device.empty()) o << "<param name=\"device\">" << fake::only_pts(s.imu_device) << "</param>";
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
  double command(const std::string& name) const { return commands.at(name)->get_optional<double>().value(); }
  void command(const std::string& joint, std::array<double, 5> v) {
    for (int k = 0; k < 5; ++k) ASSERT_TRUE(commands.at(joint + "/" + kCommands[k])->set_value(v[k]));
  }
  CallbackReturn configure() { return sys->on_configure(kState); }
  CallbackReturn activate() { return sys->on_activate(kState); }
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
// 다른 프로세스가 모터 1에게 보내는 운전 제어(목적지가 호스트가 아니다)
can_frame host_command(uint8_t target) { return fake::ext((1u << 24) | (0x8000u << 8) | target); }

uint32_t eff_id(const can_frame& cf) { return cf.can_id & CAN_EFF_MASK; }
uint32_t type_of(const can_frame& cf) { return eff_id(cf) >> 24; }
uint8_t target_of(const can_frame& cf) { return eff_id(cf) & 0xFF; }
rs::Frame to_frame(const can_frame& cf) {
  rs::Frame f{eff_id(cf), cf.len, {}};
  std::memcpy(f.data.data(), cf.data, 8);
  return f;
}
bool same(const can_frame& cf, const rs::Frame& f) {
  return eff_id(cf) == f.id && std::memcmp(cf.data, f.data.data(), 8) == 0;
}
rs::Frame damping_frame(uint8_t id, double q, double kd = 5.0) {
  rs::Frame f;
  EXPECT_EQ(rs::encode_operation(model_of(id), id, {q, 0, 0, 0, kd}, f), rs::EncodeStatus::Ok);
  return f;
}

// rclcpp 로그를 가로채 문구를 확인한다. 원래 출력기도 그대로 부른다.
std::mutex g_log_mutex;
std::string g_log;
rcutils_logging_output_handler_t g_old_handler = nullptr;
void capture_log(const rcutils_log_location_t* location, int severity, const char* name,
                 rcutils_time_point_value_t timestamp, const char* format, va_list* args) {
  va_list copy;
  va_copy(copy, *args);
  char text[16384];
  std::vsnprintf(text, sizeof(text), format, copy);
  va_end(copy);
  {
    std::lock_guard lock(g_log_mutex);
    g_log += text;
    g_log += "\n";
  }
  if (g_old_handler) g_old_handler(location, severity, name, timestamp, format, args);
}
struct LogCapture {
  LogCapture() {
    std::ignore = rcutils_logging_initialize();
    g_old_handler = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(capture_log);
    std::lock_guard lock(g_log_mutex);
    g_log.clear();
  }
  ~LogCapture() { rcutils_logging_set_output_handler(g_old_handler); }
  std::string text() const {
    std::lock_guard lock(g_log_mutex);
    return g_log;
  }
};

// ---- vcan 위의 시험 ----

// 가짜 모터 12개(버스당 3개)와 init만 한 플러그인. 설정은 시험이 한다.
class VcanBase : public ::testing::Test {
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
    base.assign(4, 0);
    ASSERT_TRUE(imu.ok());
    spec.imu_device = imu.path();
    ASSERT_EQ(plugin.init(spec), CallbackReturn::SUCCESS);
  }

  // 안전 고정(HW-09): 플러그인이 낸 프레임은 표의 다섯 가지뿐이고, 유형 3은 기동 검사를 통과한 모터에게만 갔다.
  void TearDown() override {
    plugin.sys.reset();  // 소멸자의 끄기도 기록에 남게 가짜 모터보다 먼저 없앤다
    for (std::size_t leg = 0; leg < motors.size(); ++leg) {
      motors[leg]->stop();
      for (const auto& cf : motors[leg]->frames()) {
        EXPECT_TRUE(cf.can_id & CAN_EFF_FLAG);
        EXPECT_FALSE(cf.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG));
        EXPECT_EQ(cf.len, 8);
        const uint8_t target = target_of(cf);
        ASSERT_TRUE(target >= 3 * leg + 1 && target <= 3 * leg + 3) << "다른 버스의 모터 " << int{target};
        switch (type_of(cf)) {
          case 1: break;
          case 3: EXPECT_TRUE(same(cf, rs::encode_enable(target))); break;
          case 4: EXPECT_TRUE(same(cf, rs::encode_stop(target))) << "정지의 데이터가 0이 아니다(고장 해제)"; break;
          case 17: EXPECT_TRUE(same(cf, rs::encode_read_can_timeout(target))) << "0x7028 아닌 읽기"; break;
          case 18: EXPECT_TRUE(same(cf, rs::encode_run_mode_operation(target))) << "run_mode = 0 아닌 쓰기"; break;
          default: ADD_FAILURE() << "허용되지 않은 유형 " << type_of(cf);
        }
      }
      EXPECT_TRUE(motors[leg]->bad_enables().empty()) << "기동 검사를 통과하지 않은 모터에 enable";
    }
    // IMU-03: IMU에 간 바이트는 접속 명령뿐이다.
    EXPECT_TRUE(fake::only_connect_commands(imu.received())) << imu.received();
  }

  // 이 프로세스에서 가짜 IMU의 종 쪽을 연 파일 기술자 수. 가짜 IMU가 하나를 쥐고 있다.
  std::size_t imu_fds() {
    std::size_t n = 0;
    std::error_code ec;
    for (const auto& e : std::filesystem::directory_iterator("/proc/self/fd"))
      n += std::filesystem::read_symlink(e.path(), ec) == imu.path();
    return n;
  }
  bool imu_connected() {
    return wait_until([&] { return plugin.sys->imu_stats().connected.load(); }, 2000ms);
  }

  void every_way_out();
  void delay_replies(std::chrono::microseconds d) {
    for (auto& m : motors) m->set_reply_delay(d);
  }
  fake::FakeMotors& bus_of(uint8_t id) { return *motors[(id - 1) / 3]; }
  void set(uint8_t id, const fake::Motor& m) { bus_of(id).set(id, m); }
  // 기준점(mark) 뒤에 그 버스가 받은 프레임
  void mark() {
    for (std::size_t leg = 0; leg < 4; ++leg) base[leg] = motors[leg]->frames().size();
  }
  std::vector<can_frame> frames(std::size_t leg) {
    auto all = motors[leg]->frames();
    return {all.begin() + static_cast<std::ptrdiff_t>(std::min(base[leg], all.size())), all.end()};
  }
  std::vector<can_frame> frames_to(uint8_t id) {
    std::vector<can_frame> out;
    for (const auto& cf : frames((id - 1) / 3))
      if (target_of(cf) == id) out.push_back(cf);
    return out;
  }
  std::vector<uint32_t> types_to(uint8_t id) {
    std::vector<uint32_t> out;
    for (const auto& cf : frames_to(id)) out.push_back(type_of(cf));
    return out;
  }
  std::size_t count_type_to(uint8_t id, uint32_t type) {
    const auto t = types_to(id);
    return static_cast<std::size_t>(std::count(t.begin(), t.end(), type));
  }
  std::size_t count_type(uint32_t type) {
    std::size_t n = 0;
    for (std::size_t leg = 0; leg < 4; ++leg)
      for (const auto& cf : frames(leg)) n += type_of(cf) == type;
    return n;
  }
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

  Spec spec = normal_spec();
  std::vector<std::unique_ptr<fake::FakeMotors>> motors;
  std::vector<std::size_t> base;
  fake::FakeImu imu;  // 플러그인보다 늦게 사라진다
  Plugin plugin;
};

// 설정을 마친 상태에서 시작한다. read()·write() 시험용.
class QuadSystemVcan : public VcanBase {
 protected:
  void SetUp() override {
    VcanBase::SetUp();
    if (IsSkipped() || HasFatalFailure()) return;
    ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
    for (const auto& j : spec.joints) plugin.command(j.name, {0, 0, 0, 0, 1});
    mark();
  }
  void silence(uint8_t id) { set(id, {.reply = false}); }
};

// 3. 다시 설정하면 소켓을 새로 열고 버스 고장과 상태를 지운다
TEST_F(QuadSystemVcan, ReconfigureSucceeds) {
  tick();
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), 0);
  EXPECT_EQ(plugin.sys->on_cleanup(kState), CallbackReturn::SUCCESS);
  EXPECT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), 0);
  tick();
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), 0);
}

// 설정이 끝나면 피드백이 반영되어 있다(모드 Reset). IMU는 가짜 자세 없이 NaN, 버스 정상
TEST_F(QuadSystemVcan, StateAfterConfigure) {
  for (const auto& j : spec.joints) {
    EXPECT_EQ(plugin.state(j.name + "/age"), 0) << j.name;
    EXPECT_EQ(plugin.state(j.name + "/fault"), 0) << j.name;
    EXPECT_EQ(plugin.state(j.name + "/mode"), 0) << j.name;
    EXPECT_NEAR(plugin.state(j.name + "/position"), 0.0, 1e-3) << j.name;
    EXPECT_EQ(plugin.state(j.name + "/temperature"), 25.0) << j.name;
  }
  for (std::size_t k = 0; k + 1 < kImu.size(); ++k) EXPECT_TRUE(std::isnan(plugin.state("imu/" + kImu[k])));
  EXPECT_EQ(plugin.state("imu/age"), kInf);
  for (const auto& leg : kLegs) EXPECT_EQ(plugin.state("bus_" + leg + "/fault"), 0);
  plugin.read();
  EXPECT_EQ(plugin.state("imu/age"), kInf);
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), 1);
}

// 피드백을 한 번도 받지 못하면 "아직 도착하지 않음"(age +무한대, 값 NaN)
TEST_F(VcanBase, NotArrivedBeforeFeedback) {
  for (uint8_t id = 1; id <= 12; ++id) set(id, {.reply = false});
  EXPECT_EQ(plugin.configure(), CallbackReturn::ERROR);
  for (const auto& j : spec.joints) {
    EXPECT_EQ(plugin.state(j.name + "/age"), kInf);
    EXPECT_EQ(plugin.state(j.name + "/fault"), 0);
    for (const char* k : {"position", "velocity", "effort", "temperature", "mode"})
      EXPECT_TRUE(std::isnan(plugin.state(j.name + "/" + k))) << j.name << "/" << k;
  }
  EXPECT_EQ(plugin.state("imu/age"), kInf);
}

// 4. 피드백 값, age 0, 없으면 1씩, 다시 오면 0
TEST_F(QuadSystemVcan, FeedbackUpdatesStateAndAge) {
  const fake::Motor m{.reply = true, .position = 0x9000, .velocity = 0x7000, .torque = 0x8100, .temperature = 345,
                      .mode = 2, .fault = 0x05};
  set(12, m);  // RR_knee_pitch, RS04
  const uint64_t before = plugin.sys->joint_stats(11).feedback;
  tick();
  rs::Feedback fb;
  ASSERT_EQ(rs::decode_feedback(to_frame(fake::feedback_frame(12, m)), rs::Model::RS04, fb), rs::DecodeStatus::Ok);
  EXPECT_EQ(plugin.state("RR_knee_pitch/position"), fb.position);
  EXPECT_EQ(plugin.state("RR_knee_pitch/velocity"), fb.velocity);
  EXPECT_EQ(plugin.state("RR_knee_pitch/effort"), fb.torque);
  EXPECT_EQ(plugin.state("RR_knee_pitch/temperature"), 34.5);
  EXPECT_EQ(plugin.state("RR_knee_pitch/mode"), 2);
  EXPECT_EQ(plugin.state("RR_knee_pitch/fault"), 0x05);
  for (const auto& j : spec.joints) EXPECT_EQ(plugin.state(j.name + "/age"), 0) << j.name;
  EXPECT_EQ(plugin.sys->joint_stats(11).feedback, before + 1);

  silence(12);
  for (int t = 1; t <= 3; ++t) {
    tick(11);
    EXPECT_EQ(plugin.state("RR_knee_pitch/age"), t);
    EXPECT_EQ(plugin.state("RR_knee_pitch/position"), fb.position);  // 마지막 값을 지킨다
    EXPECT_EQ(plugin.state("RR_hip_pitch/age"), 0);
  }
  set(12, m);
  tick();
  EXPECT_EQ(plugin.state("RR_knee_pitch/age"), 0);
}

// 5. 다른 버스의 모터 id와 없는 id는 반영하지 않고 센다
TEST_F(QuadSystemVcan, ForeignMotorIdIsCounted) {
  const uint64_t rx = plugin.sys->bus_stats(0).rx_frames;
  ASSERT_EQ(motors[0]->send(fake::feedback_frame(4, {})), 0);   // FR_hip_roll의 id가 bus_FL에
  ASSERT_EQ(motors[0]->send(fake::feedback_frame(99, {})), 0);
  ASSERT_EQ(motors[0]->send(fake::fault_report_frame(5, 1, 0)), 0);
  std::this_thread::sleep_for(5ms);
  plugin.read();
  EXPECT_EQ(plugin.sys->bus_stats(0).rx_unknown_motor, 3u);
  EXPECT_EQ(plugin.sys->bus_stats(0).rx_frames, rx + 3);
  EXPECT_EQ(plugin.state("FR_hip_roll/age"), 1);
  EXPECT_EQ(plugin.state("FR_hip_pitch/fault"), 0);
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), 1);
}

// 해석 실패(길이 3)와 호스트 명령은 버리고 센다. 실행 중에는 세기만 한다
TEST_F(QuadSystemVcan, BadFramesAndHostCommandsAreCounted) {
  const uint64_t invalid = plugin.sys->bus_stats(0).rx_invalid;
  can_frame short_fb = fake::feedback_frame(1, {});
  short_fb.len = 3;
  ASSERT_EQ(motors[0]->send(short_fb), 0);
  ASSERT_EQ(motors[0]->send(host_command(2)), 0);
  std::this_thread::sleep_for(5ms);
  plugin.read();
  EXPECT_EQ(plugin.sys->bus_stats(0).rx_invalid, invalid + 1);
  EXPECT_EQ(plugin.sys->bus_stats(0).host_commands, 1u);
  EXPECT_EQ(plugin.state("FL_hip_roll/age"), 1);
  EXPECT_EQ(plugin.state("bus_FL/fault"), 0);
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
  set(5, {.fault = 0x02});
  tick();
  EXPECT_EQ(plugin.state("FR_hip_pitch/fault"), 0x42);
}

// 7. 복구되는 오류 프레임(CRC 등)은 세기만 한다. bus-off는 그 버스만 고장으로 하고, 모터가 답하지 않으면
// 유지되며, 다시 설정하면 풀린다(2026-12-23)
TEST_F(QuadSystemVcan, OnlyBusOffFaultsThatBus) {
  // 2026-12-23 실기체(can5)에서 본 것: 프로토콜 위반(CRC 순서), 수신 오류 계수 1
  can_frame crc{};
  crc.can_id = CAN_ERR_FLAG | CAN_ERR_PROT | CAN_ERR_CNT;
  crc.len = 8;
  crc.data[3] = CAN_ERR_PROT_LOC_CRC_SEQ;
  crc.data[7] = 1;
  const int err = motors[2]->send(crc);
  if (err != 0) GTEST_SKIP() << "커널이 오류 프레임 송신을 막음(errno " << err << "). vcan으로 재현 못 함";
  std::this_thread::sleep_for(5ms);
  plugin.read();
  for (const auto& leg : kLegs) EXPECT_EQ(plugin.state("bus_" + leg + "/fault"), 0) << leg;
  EXPECT_EQ(plugin.sys->bus_stats(2).rx_error_frames, 1u);
  EXPECT_EQ(plugin.sys->bus_stats(2).last_error_class, CAN_ERR_PROT | CAN_ERR_CNT);
  ASSERT_EQ(plugin.activate(), CallbackReturn::SUCCESS);  // 버스 고장이 없으니 켤 수 있다
  {
    LogCapture log;
    EXPECT_EQ(plugin.sys->on_deactivate(kState), CallbackReturn::SUCCESS);
    EXPECT_NE(log.text().find("버스 bus_RL(vcan2): "), std::string::npos) << log.text();
    EXPECT_NE(log.text().find("rx_error_frames 1, last_error_class 0x00000208, last_errno 0, faulted 0"),
              std::string::npos)
        << log.text();
  }

  ASSERT_EQ(motors[2]->send(bus_off()), 0);
  std::this_thread::sleep_for(5ms);
  plugin.read();
  EXPECT_EQ(plugin.state("bus_RL/fault"), 1);
  for (const char* b : {"bus_FL/fault", "bus_FR/fault", "bus_RR/fault"}) EXPECT_EQ(plugin.state(b), 0) << b;
  EXPECT_EQ(plugin.sys->bus_stats(2).rx_error_frames, 2u);
  EXPECT_EQ(plugin.sys->bus_stats(2).last_error_class, CAN_ERR_BUSOFF);
  plugin.read();  // 피드백이 없으면 유지된다
  plugin.read();
  EXPECT_EQ(plugin.state("bus_RL/fault"), 1);
  mark();
  EXPECT_EQ(plugin.activate(), CallbackReturn::ERROR);  // 고장 난 버스가 있으면 켜지 않는다
  EXPECT_EQ(count_type(3), 0u);
  plugin.sys->on_cleanup(kState);
  ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(plugin.state("bus_RL/fault"), 0);
}

// 8. 유형 1 프레임이 encode_operation과 바이트 단위로 같고 올바른 버스로 간다
TEST_F(QuadSystemVcan, WriteMatchesEncoder) {
  std::map<uint32_t, rs::Frame> expect;
  std::vector<uint64_t> tx;
  for (std::size_t b = 0; b < 4; ++b) tx.push_back(plugin.sys->bus_stats(b).tx_frames);
  for (std::size_t i = 0; i < spec.joints.size(); ++i) {
    const double x = static_cast<double>(i);
    const std::array<double, 5> c{0.1 * x - 0.5, 0.5 - 0.1 * x, 1.0 + x, 10.0 + 7 * x, 1.0 + 0.3 * x};
    plugin.command(spec.joints[i].name, c);
    rs::Frame f;
    ASSERT_EQ(rs::encode_operation(model_of(uint8_t(i + 1)), uint8_t(i + 1), {c[0], c[1], c[2], c[3], c[4]}, f),
              rs::EncodeStatus::Ok);
    expect[i + 1] = f;
  }
  plugin.write();
  for (std::size_t leg = 0; leg < 4; ++leg) {
    ASSERT_TRUE(wait_until([&] { return frames(leg).size() >= 3; })) << leg;
    const auto got = frames(leg);
    ASSERT_EQ(got.size(), 3u);
    for (const auto& cf : got) EXPECT_TRUE(same(cf, expect.at(target_of(cf))));
  }
  for (std::size_t i = 0; i < 12; ++i) EXPECT_EQ(plugin.sys->joint_stats(i).rejected_commands, 0u);
  for (std::size_t b = 0; b < 4; ++b) EXPECT_EQ(plugin.sys->bus_stats(b).tx_frames, tx[b] + 3);
}

// 9. 비유한값과 범위 밖 명령은 그 관절만 댐핑(kp 0, kd = damping_kd)
TEST_F(QuadSystemVcan, BadCommandBecomesDamping) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  plugin.command("FL_hip_roll", {nan, 0, 0, 10, 1});       // id 1, RS03
  plugin.command("FR_knee_pitch", {0, 0, 0, 6000, 1});     // id 6, kp 범위 밖
  plugin.command("RL_hip_pitch", {0, 18, 0, 10, 1});       // id 8, RS04 속도 ±15 밖(RS03이면 안)
  plugin.command("RR_hip_roll", {0, 18, 0, 10, 1});        // id 10, RS03 속도 ±20 안
  plugin.write();
  std::map<uint32_t, can_frame> got;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    ASSERT_TRUE(wait_until([&] { return frames(leg).size() >= 3; }));
    for (const auto& cf : frames(leg)) got[target_of(cf)] = cf;
  }
  for (const uint8_t id : {1, 6, 8}) EXPECT_TRUE(same(got.at(id), damping_frame(id, 0.0))) << int{id};
  rs::Frame ok;
  ASSERT_EQ(rs::encode_operation(rs::Model::RS03, 10, {0, 18, 0, 10, 1}, ok), rs::EncodeStatus::Ok);
  EXPECT_TRUE(same(got.at(10), ok));
  for (std::size_t i = 0; i < 12; ++i)
    EXPECT_EQ(plugin.sys->joint_stats(i).rejected_commands, (i == 0 || i == 5 || i == 7) ? 1u : 0u) << i;
}

// 10. bus-off 버스의 모터도 다른 버스와 똑같이 제어기 명령을 받는다. 끄지 않는다(유형 4 없음).
// 같은 틱의 피드백, 다른 모터·잘못된 프레임·고장 보고·호스트 명령은 고장을 풀지 않는다.
// 다음 틱에 그 버스의 모터가 답하면 풀린다(2026-12-23)
TEST_F(QuadSystemVcan, FaultedBusKeepsCommandsAndClearsWhenMotorAnswers) {
  if (const int err = motors[2]->send(bus_off()); err != 0) GTEST_SKIP() << "오류 프레임 송신 불가(errno " << err << ")";
  ASSERT_EQ(motors[2]->send(fake::feedback_frame(7, {})), 0);  // bus-off와 같은 틱의 피드백
  std::this_thread::sleep_for(5ms);
  plugin.read();
  ASSERT_EQ(plugin.state("bus_RL/fault"), 1);
  EXPECT_EQ(plugin.state("RL_hip_roll/age"), 0);  // 값은 반영한다
  for (const char* b : {"bus_FL/fault", "bus_FR/fault", "bus_RR/fault"}) EXPECT_EQ(plugin.state(b), 0) << b;

  can_frame short_fb = fake::feedback_frame(7, {});
  short_fb.len = 3;
  for (const can_frame& cf : {fake::feedback_frame(1, {}), fake::feedback_frame(99, {}), short_fb,
                              fake::fault_report_frame(8, 0, 0x20000000), host_command(8)})
    ASSERT_EQ(motors[2]->send(cf), 0);
  std::this_thread::sleep_for(5ms);
  plugin.read();
  EXPECT_EQ(plugin.state("bus_RL/fault"), 1);

  // 제어기 명령은 SetUp의 {0, 0, 0, 0, 1}이라 damping_frame(id, 0, 1)과 같다(플러그인의 댐핑은 kd 5)
  const std::size_t before = replies();
  plugin.write();
  plugin.write();
  for (std::size_t leg = 0; leg < 4; ++leg) {
    ASSERT_TRUE(wait_until([&] { return frames(leg).size() >= 6; }));
    for (const auto& f : frames(leg)) {
      const uint8_t id = target_of(f);
      EXPECT_TRUE(same(f, damping_frame(id, 0.0, 1.0))) << int{id};
    }
  }
  EXPECT_EQ(count_type(4), 0u);

  // 모터가 명령에 답했다: 버스가 살아났다
  ASSERT_TRUE(wait_until([&] { return replies() >= before + 24; }));
  std::this_thread::sleep_for(5ms);
  plugin.read();
  EXPECT_EQ(plugin.state("bus_RL/fault"), 0);
}

// 송신 실패는 세기만 한다(2026-12-23). vcan은 송신이 실패하지 않으므로 닫힌 소켓(EBADF)으로 흉내 낸다.
// ENOBUFS(송신 버퍼 참)는 재현하지 못한다. 버스 고장이 되지 않는 것 자체는 여기서 볼 수 없다: 닫힌 소켓에서는
// 남은 모터의 유형 1도 실패해 수가 같고, read()가 읽기 오류로 버스 고장을 낸다.
TEST_F(QuadSystemVcan, SendFailureIsCounted) {
  ASSERT_EQ(plugin.sys->on_cleanup(kState), CallbackReturn::SUCCESS);
  plugin.write();
  for (std::size_t b = 0; b < 4; ++b) {
    EXPECT_EQ(plugin.sys->bus_stats(b).tx_failed, 3u) << b;  // 모터 셋의 유형 1
    EXPECT_EQ(plugin.sys->bus_stats(b).last_errno, EBADF) << b;
  }
  plugin.write();
  EXPECT_EQ(plugin.sys->bus_stats(0).tx_failed, 6u);
  plugin.read();  // 소켓 읽기 오류는 여전히 버스 고장이다
  for (const auto& leg : kLegs) EXPECT_EQ(plugin.state("bus_" + leg + "/fault"), 1) << leg;
  for (std::size_t leg = 0; leg < 4; ++leg) EXPECT_TRUE(frames(leg).empty());
}

// 11. 한 번의 read()는 버스당 상한까지만 꺼낸다
TEST_F(QuadSystemVcan, ReadStopsAtPerBusCap) {
  constexpr int kExtra = 10;
  const uint64_t rx0 = plugin.sys->bus_stats(0).rx_frames, rx1 = plugin.sys->bus_stats(1).rx_frames;
  for (int i = 0; i < QuadSystem::kMaxFramesPerBusPerTick + kExtra; ++i)
    ASSERT_EQ(motors[0]->send(fake::feedback_frame(1, {})), 0);
  ASSERT_EQ(motors[1]->send(fake::feedback_frame(4, {})), 0);
  std::this_thread::sleep_for(20ms);
  plugin.read();
  EXPECT_EQ(plugin.sys->bus_stats(0).rx_frames, rx0 + QuadSystem::kMaxFramesPerBusPerTick);
  EXPECT_EQ(plugin.sys->bus_stats(0).read_capped, 1u);
  EXPECT_EQ(plugin.sys->bus_stats(1).rx_frames, rx1 + 1);  // 다른 버스는 그대로 읽는다
  EXPECT_EQ(plugin.state("FR_hip_roll/age"), 0);
  plugin.read();
  EXPECT_EQ(plugin.sys->bus_stats(0).rx_frames, rx0 + QuadSystem::kMaxFramesPerBusPerTick + kExtra);
  EXPECT_EQ(plugin.sys->bus_stats(0).read_capped, 1u);
}

// IMU 레코드가 read() 뒤 상태 10개와 age(초)로 나온다. 축과 순서는 바꾸지 않는다(W-11은 실기체에서)
TEST_F(QuadSystemVcan, ImuSampleReachesStates) {
  ASSERT_TRUE(imu_connected());
  ASSERT_TRUE(imu.send(fake::imu_record(1000)));
  ASSERT_TRUE(wait_until([&] { return plugin.sys->imu_stats().received == 1; }));
  plugin.read();
  constexpr double g = 9.80665, pi = std::numbers::pi;
  const std::vector<double> want = {0.1, 0.2, 0.3, 0.5, pi, 0, -pi / 2, g, 0.5 * g, g};
  for (std::size_t k = 0; k < want.size(); ++k) EXPECT_DOUBLE_EQ(plugin.state("imu/" + kImu[k]), want[k]) << kImu[k];
  const double age = plugin.state("imu/age");
  EXPECT_GE(age, 0.0);
  EXPECT_LT(age, 0.1);
  std::this_thread::sleep_for(50ms);  // 새 표본이 없으면 값은 그대로, age만 는다
  plugin.read();
  EXPECT_GE(plugin.state("imu/age"), age + 0.05);
  EXPECT_DOUBLE_EQ(plugin.state("imu/orientation.w"), 0.5);
  EXPECT_EQ(plugin.sys->imu_stats().malformed, 0u);
}

// 다시 설정해도 수신기는 하나다(DESIGN 14.1). 정리하면 장치를 닫는다
TEST_F(QuadSystemVcan, ReconfigureKeepsOneImuReader) {
  ASSERT_TRUE(imu_connected());
  EXPECT_EQ(imu_fds(), 2u);
  const auto threads = std::distance(std::filesystem::directory_iterator("/proc/self/task"), {});
  ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);  // 정리 없이 다시
  ASSERT_TRUE(imu_connected());
  EXPECT_EQ(imu_fds(), 2u);
  EXPECT_EQ(std::distance(std::filesystem::directory_iterator("/proc/self/task"), {}), threads);
  EXPECT_EQ(plugin.sys->on_cleanup(kState), CallbackReturn::SUCCESS);
  EXPECT_EQ(imu_fds(), 1u);
  EXPECT_FALSE(plugin.sys->imu_stats().connected);
  ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(imu_connected());
  EXPECT_EQ(imu_fds(), 2u);
  EXPECT_EQ(plugin.state("imu/age"), kInf);  // 새 실행은 표본 없이 시작한다
}

// CAN 기동 검사가 실패하면 IMU를 열지 않는다
TEST_F(VcanBase, ImuNotOpenedWhenStartupCheckFails) {
  set(5, {.reply = false});
  EXPECT_EQ(plugin.configure(), CallbackReturn::ERROR);
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(imu.received().empty());
  EXPECT_EQ(imu_fds(), 1u);
  EXPECT_EQ(plugin.sys->imu_stats().connects, 0u);
  EXPECT_EQ(plugin.sys->imu_stats().connect_failures, 0u);
}

// ---- 수명주기 ----

// L1. 정상 경로. 모터마다 4 → 18 → 17 → 4 → 1(kp 0) → 3 → 1(kp 0)
TEST_F(VcanBase, NormalStartup) {
  set(7, {.position = 0x9000});  // RL_hip_roll은 0이 아닌 각도에 있다
  auto t0 = Clock::now();
  ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  const auto configure_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  t0 = Clock::now();
  ASSERT_EQ(plugin.activate(), CallbackReturn::SUCCESS);
  const auto activate_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  std::printf("[시간] 설정 %.1f ms, 활성화 %.1f ms\n", configure_ms, activate_ms);

  for (uint8_t id = 1; id <= 12; ++id) {
    const auto& j = spec.joints[id - 1].name;
    EXPECT_EQ(types_to(id), (std::vector<uint32_t>{4, 18, 17, 4, 1, 3, 1})) << int{id};
    const double q = plugin.state(j + "/position");
    // HW-14: 명령 = 실측각 댐핑
    EXPECT_EQ(plugin.command(j + "/position"), q);
    EXPECT_EQ(plugin.command(j + "/velocity"), 0);
    EXPECT_EQ(plugin.command(j + "/effort"), 0);
    EXPECT_EQ(plugin.command(j + "/kp"), 0);
    EXPECT_EQ(plugin.command(j + "/kd"), 5.0);
    const auto f = frames_to(id);
    ASSERT_EQ(f.size(), 7u);
    EXPECT_TRUE(same(f[4], damping_frame(id, q))) << int{id};  // enable 전: kp 0
    EXPECT_TRUE(same(f[6], damping_frame(id, q))) << int{id};  // enable 직후: kp 0
  }
  rs::Feedback fb;
  ASSERT_EQ(rs::decode_feedback(to_frame(fake::feedback_frame(7, {.position = 0x9000})), rs::Model::RS03, fb),
            rs::DecodeStatus::Ok);
  EXPECT_EQ(plugin.state("RL_hip_roll/position"), fb.position);
  EXPECT_EQ(plugin.command("RL_hip_roll/position"), fb.position);

  // 제어기가 아무것도 쓰지 않으면 write()는 그 댐핑을 보낸다
  mark();
  tick();
  for (uint8_t id = 1; id <= 12; ++id) {
    const auto f = frames_to(id);
    ASSERT_EQ(f.size(), 1u);
    EXPECT_TRUE(same(f[0], damping_frame(id, plugin.command(spec.joints[id - 1].name + "/position"))));
    EXPECT_EQ(plugin.state(spec.joints[id - 1].name + "/mode"), 2);
  }

  mark();
  t0 = Clock::now();
  EXPECT_EQ(plugin.sys->on_deactivate(kState), CallbackReturn::SUCCESS);
  std::printf("[시간] 끄기 %.1f ms\n", std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
}

// L2 ① 무응답 모터 하나: 그 모터에 정지 요청 정확히 3개, run_mode·enable 없음, 이름이 로그에
TEST_F(VcanBase, RefusesSilentMotor) {
  set(5, {.reply = false});
  LogCapture log;
  EXPECT_EQ(plugin.configure(), CallbackReturn::ERROR);
  EXPECT_EQ(types_to(5), (std::vector<uint32_t>{4, 4, 4}));
  EXPECT_EQ(count_type(3), 0u);
  EXPECT_EQ(count_type(18), 0u);
  EXPECT_NE(log.text().find("FR_hip_pitch(bus_FR vcan1 id 5)"), std::string::npos) << log.text();
}

// L2 ② 남은 고장: 피드백 6비트, 유형 21 고장 각각
TEST_F(VcanBase, RefusesFeedbackFault) {
  set(7, {.fault = 0x04});
  LogCapture log;
  EXPECT_EQ(plugin.configure(), CallbackReturn::ERROR);
  EXPECT_EQ(count_type(3), 0u);
  EXPECT_EQ(count_type(17), 0u);
  EXPECT_NE(log.text().find("RL_hip_roll(bus_RL vcan2 id 7) 피드백 고장 0x04"), std::string::npos) << log.text();
}

TEST_F(VcanBase, RefusesFaultReport) {
  set(8, {.report_faults = 0x10});
  LogCapture log;
  EXPECT_EQ(plugin.configure(), CallbackReturn::ERROR);
  EXPECT_EQ(count_type(3), 0u);
  EXPECT_NE(log.text().find("RL_hip_pitch(bus_RL vcan2 id 8) 유형 21 고장 0x00000010"), std::string::npos) << log.text();
}

// L3. 경고만 있는 유형 21(무릎 상시 경고)은 거부 사유가 아니다
TEST_F(VcanBase, WarningOnlyReportIsAccepted) {
  for (const uint8_t id : {3, 6, 9, 12}) set(id, {.report_warnings = 0x20000000});
  ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(plugin.activate(), CallbackReturn::SUCCESS);
  EXPECT_GE(plugin.sys->joint_stats(11).warning_reports, 1u);
}

// L2 ③ canTimeout: 0, 기준과 다름, 읽기 실패. 무엇이 틀렸는지 값과 함께 알린다
TEST_F(VcanBase, RefusesCanTimeout) {
  const std::vector<std::pair<fake::Motor, std::string>> cases = {
      {{.can_timeout = 0}, "FL_hip_pitch(bus_FL vcan0 id 2) 0(꺼짐)"},
      {{.can_timeout = 12345}, "FL_hip_pitch(bus_FL vcan0 id 2) 12345"},
      {{.read_status = 1}, "FL_hip_pitch(bus_FL vcan0 id 2) 읽기 실패(상태 1)"},
  };
  for (const auto& [m, text] : cases) {
    set(2, m);
    LogCapture log;
    EXPECT_EQ(plugin.configure(), CallbackReturn::ERROR) << text;
    EXPECT_NE(log.text().find(text), std::string::npos) << log.text();
    EXPECT_EQ(plugin.sys->on_error(kState), CallbackReturn::SUCCESS);
  }
  EXPECT_EQ(count_type(3), 0u);
  set(2, {});
  EXPECT_EQ(plugin.configure(), CallbackReturn::SUCCESS);  // L8. 실패 뒤 다시 설정하면 된다
}

// L2 ④ 다른 프로세스가 호스트 명령을 보내는 중: 아무것도 보내지 않는다
TEST_F(VcanBase, RefusesWhileAnotherProcessCommands) {
  std::atomic<bool> done{false};
  std::thread intruder([&] {
    while (!done) {
      motors[2]->send(host_command(7));
      std::this_thread::sleep_for(5ms);
    }
  });
  LogCapture log;
  EXPECT_EQ(plugin.configure(), CallbackReturn::ERROR);
  done = true;
  intruder.join();
  for (std::size_t leg = 0; leg < 4; ++leg) EXPECT_TRUE(frames(leg).empty()) << leg;
  EXPECT_NE(log.text().find("버스: bus_RL(vcan2)"), std::string::npos) << log.text();
  EXPECT_NE(log.text().find("이름을 찾지 못했다"), std::string::npos) << log.text();
  EXPECT_EQ(plugin.sys->on_error(kState), CallbackReturn::SUCCESS);  // 켠 적이 없으니 on_error도 보내지 않는다
  std::this_thread::sleep_for(20ms);
  for (std::size_t leg = 0; leg < 4; ++leg) EXPECT_TRUE(frames(leg).empty()) << leg;
}

// L10. 이름 후보에 있는 프로세스가 돌고 있으면 이름과 pid를 알린다. 그 프로세스를 끄지 않는다
TEST_F(VcanBase, NamesTheOtherProcess) {
  struct Child {  // 시험이 띄운 자식만, 시험이 끝낸다
    pid_t pid = fork();
    ~Child() {
      if (pid > 0) {
        ::kill(pid, SIGKILL);
        ::waitpid(pid, nullptr, 0);
      }
    }
  } c;
  const pid_t child = c.pid;
  ASSERT_GE(child, 0);
  if (child == 0) {
    prctl(PR_SET_NAME, "quadfakectl");
    for (;;) pause();
  }
  std::this_thread::sleep_for(50ms);  // 자식이 이름을 바꾼다
  spec.other_names = "nothere, quadfakectl";
  Plugin p;
  ASSERT_EQ(p.init(spec), CallbackReturn::SUCCESS);
  std::atomic<bool> done{false};
  std::thread intruder([&] {
    while (!done) {
      motors[0]->send(host_command(1));
      std::this_thread::sleep_for(5ms);
    }
  });
  LogCapture log;
  EXPECT_EQ(p.configure(), CallbackReturn::ERROR);
  done = true;
  intruder.join();
  EXPECT_EQ(::kill(child, 0), 0) << "플러그인이 그 프로세스를 끄면 안 된다";
  EXPECT_NE(log.text().find("quadfakectl(pid " + std::to_string(child) + ")"), std::string::npos) << log.text();
}

// L4. 정지해도 모드 2에 머무는 모터(누가 켜 두었다)
TEST_F(VcanBase, RefusesMotorThatStaysRunning) {
  set(3, {.stop_works = false});
  LogCapture log;
  EXPECT_EQ(plugin.configure(), CallbackReturn::ERROR);
  EXPECT_EQ(count_type(3), 0u);
  EXPECT_NE(log.text().find("FL_knee_pitch(bus_FL vcan0 id 3) 모드 2(기대 0)"), std::string::npos) << log.text();
}

// L5. enable 뒤 모드가 2가 아니거나 고장이 뜨면 실패하고, 이미 켠 모터를 포함해 모두 댐핑 뒤 정지를 받는다
TEST_F(VcanBase, EnableFailureTurnsAllOff) {
  for (const auto& [failing, motor] : {std::pair<uint8_t, fake::Motor>{9, {.enable_works = false}},
                                       std::pair<uint8_t, fake::Motor>{4, {.fault_on_enable = 0x08}}}) {
    SCOPED_TRACE(int{failing});
    set(failing, motor);
    ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
    mark();
    LogCapture log;
    EXPECT_EQ(plugin.activate(), CallbackReturn::ERROR);
    EXPECT_NE(log.text().find("enable 뒤 확인 실패"), std::string::npos) << log.text();
    for (uint8_t id = 1; id <= 12; ++id) {
      const auto types = types_to(id);
      const bool enabled = std::count(types.begin(), types.end(), 3u) == 1;
      EXPECT_EQ(enabled, id <= failing) << int{id};  // 실패한 모터 뒤로는 enable이 없다
      // 끝은 댐핑(kp 0) 다음 정지
      ASSERT_GE(types.size(), 2u) << int{id};
      const auto f = frames_to(id);
      const auto stop = std::find_if(f.rbegin(), f.rend(), [](const can_frame& c) { return type_of(c) != 4; });
      ASSERT_NE(stop, f.rend());
      EXPECT_EQ(type_of(*stop), 1u) << int{id};
      EXPECT_EQ(stop->data[4] | stop->data[5], 0) << "kp가 0이 아니다 " << int{id};
      EXPECT_EQ(type_of(f.back()), 4u) << int{id};
    }
    EXPECT_EQ(plugin.sys->on_error(kState), CallbackReturn::SUCCESS);
    set(failing, {});
  }
}

// L6. 설정 뒤 활성화 전에 호스트 명령이 나타나면 거부, enable 없음
TEST_F(VcanBase, RefusesActivateAfterIntrusion) {
  ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  mark();
  ASSERT_EQ(motors[1]->send(host_command(4)), 0);
  std::this_thread::sleep_for(5ms);
  LogCapture log;
  EXPECT_EQ(plugin.activate(), CallbackReturn::ERROR);
  EXPECT_EQ(count_type(3), 0u);
  for (std::size_t leg = 0; leg < 4; ++leg) EXPECT_TRUE(frames(leg).empty()) << leg;
  EXPECT_NE(log.text().find("bus_FR(vcan1)"), std::string::npos) << log.text();
}

// 활성화 직전 조회에서 고장이 보이면 거부, enable 없음
TEST_F(VcanBase, RefusesActivateWithNewFault) {
  ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  set(11, {.fault = 0x01});
  mark();
  EXPECT_EQ(plugin.activate(), CallbackReturn::ERROR);
  EXPECT_EQ(count_type(3), 0u);
  for (uint8_t id = 1; id <= 12; ++id) EXPECT_EQ(types_to(id), (std::vector<uint32_t>{4})) << int{id};
}

// L7. 끄기: 모터마다 댐핑(kp 0) 다음 정지. on_deactivate, on_error, on_shutdown, on_cleanup, 소멸자 모두.
// L8. 비활성화 뒤 다시 활성화도 된다.
TEST_F(VcanBase, EveryWayOutTurnsMotorsOff) { every_way_out(); }

// 응답이 늦어 다음 요청 뒤로 밀려도(실기체 USB-CAN) 끄기는 모터마다 댐핑 하나, 정지 하나다.
TEST_F(VcanBase, EveryWayOutTurnsMotorsOffWithSlowReplies) {
  delay_replies(1500us);
  every_way_out();
}

// 응답이 늦어 뒤따르는 요청 뒤로 밀려도 켜고 끄는 순서는 정확히 그대로다(모터마다 4 → 18 → 17 → 4 → 1 → 3 → 1,
// 끄기 1 → 4). 가짜 모터의 실제 모드가 판정과 같다.
TEST_F(VcanBase, SlowRepliesKeepStartupExact) {
  for (const auto delay : {500us, 2000us}) {
    SCOPED_TRACE(delay.count());
    delay_replies(delay);
    mark();
    ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
    ASSERT_EQ(plugin.activate(), CallbackReturn::SUCCESS);
    for (uint8_t id = 1; id <= 12; ++id) {
      EXPECT_EQ(types_to(id), (std::vector<uint32_t>{4, 18, 17, 4, 1, 3, 1})) << int{id};
      EXPECT_EQ(bus_of(id).get(id).mode, 2) << int{id};
    }
    mark();
    EXPECT_EQ(plugin.sys->on_deactivate(kState), CallbackReturn::SUCCESS);
    for (uint8_t id = 1; id <= 12; ++id) {
      EXPECT_EQ(types_to(id), (std::vector<uint32_t>{1, 4})) << int{id};
      EXPECT_EQ(bus_of(id).get(id).mode, 0) << int{id};
    }
    EXPECT_EQ(plugin.sys->on_cleanup(kState), CallbackReturn::SUCCESS);
  }
}

// SAF-29, HW-20: 진짜 플러그인과 진짜 can_watchdog(기본 시간, 실제 시계)를 같은 vcan 4개에서 같이 돌린다.
// 감시 프로그램은 설정·활성화·끄기 동안 보내지 않는다. 플러그인이 write()를 멈추면 플러그인이 마지막에 보낸 댐핑을
// 바이트 그대로 대신 보내고, write()가 돌아오면 멈춘다. 정지(유형 4)를 보면 무장을 푼다.
// 가짜 모터는 canTimeout을 흉내 내지 않는다. 모드가 2로 남는 것은 정지가 오지 않았다는 뜻뿐이다.
TEST_F(VcanBase, WatchdogSilentThroughLifecycleAndCoversSilence) {
  struct Watchdog {
    // shortcut: 스레드 사이의 volatile 플래그다(실행 파일에서는 신호 처리기가 쓴다). 시험에서만 이렇게 쓴다.
    volatile std::sig_atomic_t stop = 0;
    std::ostringstream out;  // 감시 스레드가 쓴다. join 뒤에만 읽는다
    int code = -1;
    std::thread thread;
    void join() {
      stop = 1;
      if (thread.joinable()) thread.join();
    }
    ~Watchdog() { join(); }  // 중간에 ASSERT로 끝나도 스레드를 남기지 않는다
  } watchdog;
  watchdog.thread = std::thread([&w = watchdog] { w.code = quad_hardware::tools::can_watchdog(kVcan, w.out, w.stop); });
  std::this_thread::sleep_for(100ms);  // 소켓을 열 시간

  const auto host_commands = [&](std::size_t b) { return plugin.sys->bus_stats(b).host_commands.load(); };
  const auto loop = [&](std::chrono::milliseconds duration) {  // 제어 루프처럼 약 2 ms마다 read()·write()
    for (const auto end = Clock::now() + duration; Clock::now() < end;) {
      plugin.write();
      std::this_thread::sleep_for(2ms);
      plugin.read();
    }
  };

  // 1. 감시 프로그램이 도는 중에 설정과 활성화가 된다(HW-20 거부 없음).
  ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  ASSERT_EQ(plugin.activate(), CallbackReturn::SUCCESS);
  for (std::size_t b = 0; b < 4; ++b) EXPECT_EQ(host_commands(b), 0u) << kVcan[b];

  // 2. 제어 루프가 도는 동안(무장에 충분한 시간) 감시 프로그램은 보내지 않는다.
  loop(800ms);
  for (std::size_t b = 0; b < 4; ++b) EXPECT_EQ(host_commands(b), 0u) << kVcan[b];

  // 3. write()를 멈춘다. 다른 것도 돌리지 않는다. 여기서 모터에 오는 프레임은 모두 감시 프로그램의 것이다.
  std::map<uint8_t, can_frame> last;  // 플러그인이 모터마다 마지막으로 보낸 유형 1
  for (std::size_t leg = 0; leg < 4; ++leg)
    for (const auto& cf : motors[leg]->frames())
      if (type_of(cf) == 1) last[target_of(cf)] = cf;
  ASSERT_EQ(last.size(), 12u);
  mark();
  EXPECT_TRUE(wait_until([&] {
    for (uint8_t id = 1; id <= 12; ++id)
      if (count_type_to(id, 1) < 3) return false;
    return true;
  }, 2000ms)) << "감시 프로그램이 대신 보내지 않았다";
  for (uint8_t id = 1; id <= 12; ++id) {
    for (const auto& cf : frames_to(id)) {
      EXPECT_EQ(type_of(cf), 1u) << int{id};  // 유형 3·4·17·18 없음
      EXPECT_EQ(cf.data[4] | cf.data[5], 0) << "kp가 0이 아니다 " << int{id};
      EXPECT_TRUE(eff_id(cf) == eff_id(last[id]) && std::memcmp(cf.data, last[id].data, 8) == 0)
          << "플러그인이 보낸 댐핑과 바이트가 다르다 " << int{id};
    }
    EXPECT_EQ(bus_of(id).get(id).mode, 2) << int{id};
  }
  plugin.read();
  for (std::size_t b = 0; b < 4; ++b) EXPECT_GT(host_commands(b), 0u) << kVcan[b];

  // 4. write()가 돌아오면 감시 프로그램은 멈춘다. 쌓인 프레임을 다 읽은 뒤에는 호스트 명령이 늘지 않는다.
  loop(100ms);
  std::array<uint64_t, 4> before{};
  for (std::size_t b = 0; b < 4; ++b) before[b] = host_commands(b);
  loop(50ms);
  for (std::size_t b = 0; b < 4; ++b) EXPECT_EQ(host_commands(b), before[b]) << kVcan[b];

  // 5. 끄기(댐핑 → 정지)는 그대로 된다. 정지로 무장이 풀려, 그 뒤 조용해도 아무것도 보내지 않는다.
  EXPECT_EQ(plugin.sys->on_deactivate(kState), CallbackReturn::SUCCESS);
  for (uint8_t id = 1; id <= 12; ++id) EXPECT_EQ(bus_of(id).get(id).mode, 0) << int{id};
  mark();
  std::this_thread::sleep_for(300ms);
  for (std::size_t leg = 0; leg < 4; ++leg) EXPECT_TRUE(frames(leg).empty()) << kVcan[leg];

  // 6. 끝낸다. 출력은 이제 읽어도 된다. 버스마다 무장·대신 보내기·멈춤·무장 해제가 한 번씩이다.
  // 대신 보내기가 한 번뿐이므로 설정·활성화·끄기 중에는 보내지 않았다.
  watchdog.join();
  EXPECT_EQ(watchdog.code, 0);
  const std::string text = watchdog.out.str();
  const auto count = [&](const std::string& s) {
    std::size_t n = 0;
    for (auto p = text.find(s); p != std::string::npos; p = text.find(s, p + 1)) ++n;
    return n;
  };
  for (const auto& bus : kVcan) {
    const std::string tag = "[" + bus + "] ";
    EXPECT_EQ(count(tag + "무장:"), 1u) << text;
    EXPECT_EQ(count(tag + "대신 보내기 시작"), 1u) << text;
    EXPECT_EQ(count(tag + "대신 보내기 멈춤"), 1u) << text;
    EXPECT_EQ(count(tag + "무장 해제"), 1u) << text;
  }
}

// 늦은 응답(제한 시간 100 ms를 넘어 다음 요청의 응답으로 세어지는 것 포함)이 확인을 속이지 못한다. 정지해도 Reset이
// 되지 않는 모터, enable해도 Motor가 되지 않는 모터는 어떤 지연에서도 통과하지 못하고, 그 뒤로는 enable이 없다.
// 시간을 줄이려고 지연은 그 모터의 버스에만 둔다.
TEST_F(VcanBase, SlowRepliesDoNotFoolChecks) {
  const auto settle = [&](std::chrono::microseconds delay) {  // 쌓인 요청을 지연 없이 다 처리하게 한다
    delay_replies(0us);
    std::this_thread::sleep_for(delay + 50ms);
    for (uint8_t k = 1; k <= 12; ++k) set(k, {});
  };
  for (const auto delay : {500us, 2000us, 150000us}) {
    SCOPED_TRACE(delay.count());
    // 설정: 정지 뒤에도 모드 2인 모터 → 거부, enable 없음
    mark();
    set(3, {.stop_works = false});
    bus_of(3).set_reply_delay(delay);
    EXPECT_EQ(plugin.configure(), CallbackReturn::ERROR);
    EXPECT_EQ(count_type(3), 0u);
    EXPECT_EQ(plugin.sys->on_error(kState), CallbackReturn::SUCCESS);
    settle(delay);

    // 활성화 직전 조회: 설정 뒤 누가 켜 두어 정지해도 모드 2에 머무는 모터 → 거부, enable 없음
    ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
    mark();
    set(5, {.stop_works = false});
    bus_of(5).set_reply_delay(delay);
    EXPECT_EQ(plugin.activate(), CallbackReturn::ERROR);
    EXPECT_EQ(count_type(3), 0u);
    EXPECT_EQ(plugin.sys->on_error(kState), CallbackReturn::SUCCESS);
    settle(delay);

    // 활성화: enable해도 모드 0에 머무는 모터 → 실패, 그 뒤의 모터는 enable을 받지 않는다
    ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
    mark();
    set(9, {.enable_works = false});
    bus_of(9).set_reply_delay(delay);
    EXPECT_EQ(plugin.activate(), CallbackReturn::ERROR);
    for (uint8_t k = 10; k <= 12; ++k) EXPECT_EQ(count_type_to(k, 3), 0u) << int{k};
    EXPECT_EQ(plugin.sys->on_error(kState), CallbackReturn::SUCCESS);
    settle(delay);
  }
}

void VcanBase::every_way_out() {
  const std::vector<std::pair<std::string, std::function<void()>>> ways = {
      {"on_deactivate", [&] { EXPECT_EQ(plugin.sys->on_deactivate(kState), CallbackReturn::SUCCESS); }},
      {"on_error", [&] { EXPECT_EQ(plugin.sys->on_error(kState), CallbackReturn::SUCCESS); }},
      {"on_shutdown", [&] { EXPECT_EQ(plugin.sys->on_shutdown(kState), CallbackReturn::SUCCESS); }},
      {"on_cleanup", [&] { EXPECT_EQ(plugin.sys->on_cleanup(kState), CallbackReturn::SUCCESS); }},
      {"소멸자", [&] { plugin.sys.reset(); }},
  };
  ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
  for (const auto& [name, way] : ways) {
    SCOPED_TRACE(name);
    ASSERT_EQ(plugin.activate(), CallbackReturn::SUCCESS);
    mark();
    way();
    for (uint8_t id = 1; id <= 12; ++id) {
      const auto f = frames_to(id);
      ASSERT_EQ(types_to(id), (std::vector<uint32_t>{1, 4})) << int{id};
      EXPECT_TRUE(same(f[0], damping_frame(id, 0.0))) << int{id};
    }
    // on_deactivate 뒤에는 INACTIVE라 그대로 다시 활성화한다. 버스를 닫은 뒤에는 다시 설정한다.
    if (name != "on_deactivate") {
      EXPECT_EQ(imu_fds(), 1u) << "IMU 수신기가 장치를 닫지 않았다";
    }
    if (name != "on_deactivate" && name != "소멸자") {
      ASSERT_EQ(plugin.configure(), CallbackReturn::SUCCESS);
    }
  }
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
      {"IMU device 없음", [](Spec& s) { s.imu_device = ""; }},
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
      {"can_timeout 없음", [](Spec& s) { s.can_timeout = ""; }},
      {"can_timeout 0", [](Spec& s) { s.can_timeout = "0"; }},
      {"can_timeout 음수", [](Spec& s) { s.can_timeout = "-1"; }},
      {"can_timeout 글자", [](Spec& s) { s.can_timeout = "1s"; }},
      {"can_timeout 32비트 밖", [](Spec& s) { s.can_timeout = "4294967296"; }},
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
  EXPECT_EQ(p.sys->on_cleanup(kState), CallbackReturn::SUCCESS);
  EXPECT_EQ(p.configure(), CallbackReturn::ERROR);
}

// 14. pluginlib로 찾아 만든다
TEST(QuadSystemPlugin, LoadsByName) {
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader("hardware_interface",
                                                                     "hardware_interface::SystemInterface");
  ASSERT_TRUE(loader.isClassAvailable("quad_hardware/QuadSystem"));
  EXPECT_TRUE(loader.createSharedInstance("quad_hardware/QuadSystem"));
}
