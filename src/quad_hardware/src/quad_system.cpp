#include "quad_hardware/quad_system.hpp"

#include <linux/can/error.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <string_view>
#include <thread>
#include <tuple>

#include "pluginlib/class_list_macros.hpp"

namespace quad_hardware {
namespace {

using hardware_interface::InterfaceInfo;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr std::array<std::string_view, 7> kJointStates = {"position", "velocity", "effort", "temperature",
                                                          "fault", "mode", "age"};
constexpr std::array<std::string_view, 5> kJointCommands = {"position", "velocity", "effort", "kp", "kd"};
constexpr std::array<std::string_view, 11> kImuStates = {
    "orientation.x", "orientation.y", "orientation.z", "orientation.w", "angular_velocity.x", "angular_velocity.y",
    "angular_velocity.z", "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z", "age"};
constexpr std::array<std::string_view, 1> kBusStates = {"fault"};
// 유형 21 고장 래치가 서면 피드백 6비트(0x3F) 위에 얹는 비트. quad_core는 0이 아닌 fault를 고장으로 본다.
constexpr uint8_t kReportFaultBit = 0x40;

// 설정·활성화·끄기의 기다림. 요청 하나에 100 ms, 최대 3번(Rust can/mod.rs와 같은 값).
using namespace std::chrono_literals;
constexpr auto kReplyTimeout = 100ms;
constexpr int kAttempts = 3;
constexpr auto kListenBeforeSending = 300ms;  // HW-20: 아무것도 보내기 전에 듣는 시간
// enable 응답 뒤 모드가 바뀔 시간. Rust(protocol.rs safe_reenable_motor)가 실기체에서 쓴 값이다.
constexpr auto kEnableSettle = 10ms;
constexpr int kDrainLimit = 1000;             // 설정 중 한 번에 버스 하나에서 꺼내는 최대 수. 무한 루프 방지
constexpr uint8_t kModeReset = 0, kModeMotor = 2;

// 이름과 개수가 모두 같아야 한다. 형이 double이 아니면 set_value<double>이 실시간 경로에서 예외를 던진다.
template <std::size_t N>
bool same_interfaces(const std::vector<InterfaceInfo>& got, const std::array<std::string_view, N>& want) {
  std::set<std::string_view> names;
  for (const auto& i : got) {
    if (i.data_type != "double" || std::find(want.begin(), want.end(), i.name) == want.end()) return false;
    names.insert(i.name);
  }
  return names.size() == N && got.size() == N;
}

const std::string* param(const std::unordered_map<std::string, std::string>& params, const std::string& key) {
  const auto it = params.find(key);
  return it == params.end() ? nullptr : &it->second;
}

template <typename T>
bool parse(const std::string& text, T& out) {
  const auto [end, ec] = std::from_chars(text.data(), text.data() + text.size(), out);
  return ec == std::errc{} && end == text.data() + text.size() && !text.empty();
}

}  // namespace

QuadSystem::~QuadSystem() {
  // 프로세스가 끝날 때 모터가 켜진 채 남지 않게 한다(HW-16).
  if (enabled_) turn_off();
  imu_reader_.stop();  // 수신 스레드가 이 객체의 로거를 쓰므로 멤버가 사라지기 전에 멈춘다
}

QuadSystem::CallbackReturn QuadSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  const auto log = get_logger();
  const auto fail = [&](const std::string& what) {
    RCLCPP_ERROR(log, "URDF 검증 실패: %s", what.c_str());
    return CallbackReturn::ERROR;
  };
  joints_.clear();
  buses_.clear();

  // 플러그인이 스스로 내는 댐핑 명령의 kd. 통신 범위는 두 모델 모두 0~100이다.
  double damping_kd = kNaN;
  const std::string* kd_text = param(info_.hardware_parameters, "damping_kd");
  if (!kd_text || !parse(*kd_text, damping_kd) || !std::isfinite(damping_kd) || damping_kd < 0 ||
      damping_kd > robstride::ranges(robstride::Model::RS03).kd.max)
    return fail("<hardware>의 damping_kd가 없거나 0~100의 유한한 값이 아니다");
  damping_kd_ = damping_kd;

  // SAF-26: 꺼진 값(0)은 기준이 될 수 없다. 기준값(W-3)이 정해지지 않았으므로 기본값을 두지 않는다.
  const std::string* timeout_text = param(info_.hardware_parameters, "can_timeout");
  if (!timeout_text || !parse(*timeout_text, can_timeout_) || can_timeout_ == 0)
    return fail("<hardware>의 can_timeout이 없거나 0보다 큰 정수(20000 = 1초)가 아니다");

  other_names_.clear();
  if (const std::string* names = param(info_.hardware_parameters, "other_controller_names")) {
    std::size_t start = 0;
    while (start <= names->size()) {
      const std::size_t comma = std::min(names->find(',', start), names->size());
      std::string name = names->substr(start, comma - start);
      name.erase(0, name.find_first_not_of(' '));
      name.erase(name.find_last_not_of(' ') + 1);
      if (!name.empty()) other_names_.push_back(name);
      start = comma + 1;
    }
  }

  // HW-02: 버스는 interface 파라미터가 있는 <gpio>다.
  for (const auto& gpio : info_.gpios) {
    const std::string* interface = param(gpio.parameters, "interface");
    if (!interface || interface->empty()) return fail("gpio " + gpio.name + ": interface 파라미터가 없다");
    if (!gpio.command_interfaces.empty() || !same_interfaces(gpio.state_interfaces, kBusStates))
      return fail("gpio " + gpio.name + ": 상태 인터페이스가 fault(double) 하나가 아니다");
    for (const auto& other : buses_)
      if (other.interface == *interface) return fail("gpio " + gpio.name + ": " + *interface + "를 두 버스가 쓴다");
    Bus bus;
    bus.name = gpio.name;
    bus.interface = *interface;
    bus.joint_of_motor.fill(-1);
    buses_.push_back(std::move(bus));
  }
  if (buses_.empty()) return fail("버스(<gpio>)가 없다");

  if (info_.sensors.size() != 1 || !info_.sensors[0].command_interfaces.empty() ||
      !same_interfaces(info_.sensors[0].state_interfaces, kImuStates))
    return fail("<sensor>가 하나가 아니거나 IMU 상태 인터페이스가 DESIGN 10절과 다르다");
  const std::string* device = param(info_.sensors[0].parameters, "device");
  if (!device || device->empty()) return fail("<sensor>에 device 파라미터(IMU 시리얼 경로)가 없다");
  imu_device_ = *device;

  if (info_.joints.empty()) return fail("관절이 없다");
  for (const auto& j : info_.joints) {
    const auto bad = [&](const std::string& what) { return fail("관절 " + j.name + ": " + what); };
    if (!same_interfaces(j.state_interfaces, kJointStates)) return bad("상태 인터페이스가 DESIGN 10절의 7개와 다르다");
    if (!same_interfaces(j.command_interfaces, kJointCommands)) return bad("명령 인터페이스가 DESIGN 10절의 5개와 다르다");
    const std::string* bus_name = param(j.parameters, "bus");
    const auto bus = bus_name ? std::find_if(buses_.begin(), buses_.end(), [&](const Bus& b) { return b.name == *bus_name; })
                              : buses_.end();
    if (bus == buses_.end()) return bad("bus 파라미터가 없거나 그런 버스(<gpio>)가 없다");
    const std::string* id_text = param(j.parameters, "motor_id");
    int id = 0;
    if (!id_text || !parse(*id_text, id) || id < 1 || id > 127) return bad("motor_id가 1~127의 정수가 아니다");
    const std::string* model_text = param(j.parameters, "model");
    if (!model_text || (*model_text != "RS03" && *model_text != "RS04")) return bad("model이 RS03이나 RS04가 아니다");
    if (bus->joint_of_motor[id] >= 0)
      return bad(bus->name + "에 motor_id " + std::to_string(id) + "가 이미 있다(" +
                 joints_[bus->joint_of_motor[id]].name + ")");

    Joint joint;
    joint.name = j.name;
    joint.bus = static_cast<std::size_t>(bus - buses_.begin());
    joint.motor_id = static_cast<uint8_t>(id);
    joint.model = *model_text == "RS03" ? robstride::Model::RS03 : robstride::Model::RS04;
    // 목표각은 kp 0이라 쓰이지 않는다. 범위 안의 0을 둔다. kd를 위에서 검사했으니 늘 Ok다.
    if (robstride::encode_operation(joint.model, joint.motor_id, {0, 0, 0, 0, damping_kd}, joint.damping) !=
        robstride::EncodeStatus::Ok)
      return bad("댐핑 명령을 만들 수 없다");
    bus->joint_of_motor[id] = static_cast<int16_t>(joints_.size());
    joints_.push_back(std::move(joint));
  }
  bus_stats_ = std::vector<BusStats>(buses_.size());
  joint_stats_ = std::vector<JointStats>(joints_.size());
  host_commands_seen_.assign(buses_.size(), 0);
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_configure(const rclcpp_lifecycle::State&) {
  imu_reader_.stop();
  close_buses();
  // 내보낸 핸들을 한 번만 이름으로 찾아 둔다. 틱 경로는 색인으로만 접근한다.
  try {
    const auto state = [this](const std::string& name) {
      auto handle = get_state_interface_handle(name);
      if (!handle) throw std::runtime_error("상태 인터페이스 " + name + " 없음");
      return handle;
    };
    const auto command = [this](const std::string& name) {
      auto handle = get_command_interface_handle(name);
      if (!handle) throw std::runtime_error("명령 인터페이스 " + name + " 없음");
      return handle;
    };
    for (auto& j : joints_) {
      for (int k = 0; k < kNumStates; ++k) j.state[k] = state(j.name + "/" + std::string(kJointStates[k]));
      for (int k = 0; k < kNumCommands; ++k) j.command[k] = command(j.name + "/" + std::string(kJointCommands[k]));
    }
    for (auto& b : buses_) b.fault = state(b.name + "/fault");
    imu_.clear();
    for (const auto name : kImuStates) imu_.push_back(state(info_.sensors[0].name + "/" + std::string(name)));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "설정 실패: %s", e.what());
    return CallbackReturn::ERROR;
  }

  for (auto& b : buses_) {
    if (const int err = b.can.open(b.interface.c_str()); err != 0) {
      RCLCPP_ERROR(get_logger(), "설정 실패: %s(%s)를 열 수 없다: %s", b.name.c_str(), b.interface.c_str(),
                   std::strerror(err));
      close_buses();
      return CallbackReturn::ERROR;
    }
  }
  reset_state();
  remember_host_commands();

  // 기동 검사(DESIGN 14.1 설정). 여기서 나가는 것은 정지(유형 4), run_mode 쓰기(18), canTimeout 읽기(17)뿐이다.
  // 실패하면 enable을 보내지 않은 채 버스를 닫는다.
  const auto refuse = [this](const std::string& why) {
    RCLCPP_ERROR(get_logger(), "설정 거부: %s", why.c_str());
    close_buses();
    return CallbackReturn::ERROR;
  };
  const auto intruded = [this] { return !intruders().empty(); };
  const auto intruder_message = [this] { return "다른 프로세스가 버스에 명령을 보내고 있다(HW-20). " + intruders(); };

  // 1. 아무것도 보내기 전에 듣는다(HW-20).
  wait_until(Clock::now() + kListenBeforeSending, nullptr);
  if (intruded()) return refuse(intruder_message());

  // 2. 정지(고장 해제 없음). 모두 응답해야 한다(HW-10).
  std::string missing = ask_all([](const Joint& j) { return robstride::encode_stop(j.motor_id); }, false, kAttempts);
  if (intruded()) return refuse(intruder_message());
  if (!missing.empty()) return refuse("정지(유형 4)에 응답하지 않은 모터:" + missing);

  // 3. run_mode = 운전 제어(HW-11).
  missing = ask_all([](const Joint& j) { return robstride::encode_run_mode_operation(j.motor_id); }, false, kAttempts);
  if (intruded()) return refuse(intruder_message());
  if (!missing.empty()) return refuse("run_mode 쓰기(유형 18)에 응답하지 않은 모터:" + missing);

  // 4. 가장 새 피드백의 고장과 모드, 설정 중 받은 유형 21 고장(HW-11, HW-12). 고장을 해제하지 않는다.
  if (const std::string bad = bad_motors(kModeReset); !bad.empty())
    return refuse("고장이 있거나 정지 뒤 Reset이 아닌 모터(고장을 해제하지 않는다):" + bad);

  // 5. canTimeout 확인(SAF-26, DESIGN 14.5). 플러그인은 이 값을 쓰지 않는다.
  missing = ask_all([](const Joint& j) { return robstride::encode_read_can_timeout(j.motor_id); }, true, kAttempts);
  if (intruded()) return refuse(intruder_message());
  std::string wrong;
  for (const Joint& j : joints_) {
    if (j.can_timeout_replies == 0) continue;  // missing에 이미 있다
    if (!j.can_timeout.read_ok())
      wrong += " " + who(j) + " 읽기 실패(상태 " + std::to_string(int{j.can_timeout.id_bits_23_16}) + ")";
    else if (j.can_timeout.value != can_timeout_)
      wrong += " " + who(j) + " " + std::to_string(j.can_timeout.value) + (j.can_timeout.value == 0 ? "(꺼짐)" : "");
  }
  if (!missing.empty() || !wrong.empty())
    return refuse("canTimeout이 기준 " + std::to_string(can_timeout_) + "과 다르다. 무응답:" +
                  (missing.empty() ? " 없음" : missing) + ", 값:" + (wrong.empty() ? " 없음" : wrong));

  for (auto& j : joints_) j.value[kAge] = 0;  // 방금 모두 응답했다
  publish(true);
  remember_host_commands();
  // 기동 검사를 통과한 뒤에만 IMU를 연다. 지금 붙지 않아도 실패하지 않는다. 수신 스레드가 계속 시도하고,
  // 그동안 age가 +무한대라 quad_core가 낡은 IMU로 본다(DESIGN 14.6).
  imu_reader_.start(imu_device_);
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_cleanup(const rclcpp_lifecycle::State&) {
  if (enabled_) turn_off();
  close_buses();
  imu_reader_.stop();
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_shutdown(const rclcpp_lifecycle::State&) {
  // controller manager는 종료 요청(SIGINT 포함) 때 상태와 관계없이 이것을 부른다.
  if (enabled_) turn_off();
  close_buses();
  imu_reader_.stop();
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_activate(const rclcpp_lifecycle::State&) {
  const auto refuse = [this](const std::string& why) {
    RCLCPP_ERROR(get_logger(), "활성화 거부: %s", why.c_str());
    return CallbackReturn::ERROR;
  };
  drain();
  if (!intruders().empty()) return refuse("설정 뒤 다른 프로세스의 명령을 봤다(HW-20). " + intruders());
  for (const Bus& b : buses_)
    if (b.faulted)
      return refuse(b.name + "(" + b.interface + ")에 버스 고장이 있다. 그 버스의 모터가 다시 응답하거나 다시 설정해야 한다");

  // HW-13 기계 한계 검사는 넣지 않는다. 실측 한계(W-1)가 없어 실기체에서 켜지 않기로 했다.

  // 지금의 피드백을 다시 받는다. 설정 뒤 시간이 흘렀다.
  std::string missing = ask_all([](const Joint& j) { return robstride::encode_stop(j.motor_id); }, false, kAttempts);
  if (!intruders().empty()) return refuse("다른 프로세스의 명령을 봤다(HW-20). " + intruders());
  if (!missing.empty()) return refuse("정지(유형 4)에 응답하지 않은 모터:" + missing);
  if (const std::string bad = bad_motors(kModeReset); !bad.empty())
    return refuse("고장이 있거나 Reset이 아닌 모터:" + bad);

  // HW-14: 명령을 실측각 댐핑으로 덮어쓴다. 제어기가 쓰기 전까지 write()는 이것을 보낸다.
  std::vector<robstride::Frame> damping(joints_.size());
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    Joint& j = joints_[i];
    const std::array<double, kNumCommands> c{j.value[kPosition], 0.0, 0.0, 0.0, damping_kd_};
    for (int k = 0; k < kNumCommands; ++k) std::ignore = j.command[k]->set_value(c[k], true);
    if (robstride::encode_operation(j.model, j.motor_id, {c[0], c[1], c[2], c[3], c[4]}, damping[i]) !=
        robstride::EncodeStatus::Ok)
      return refuse(who(j) + "의 실측각 " + std::to_string(c[0]) + "로 댐핑 명령을 만들 수 없다");
  }

  // 모터마다: 댐핑 → enable → 댐핑. enable 전에 댐핑을 먼저 보내, 토크가 켜지는 순간 모터가 가진 마지막
  // 운전 명령이 kp 0이게 한다(이전 실행의 명령이 남아 있을 수 있다). 하나라도 실패하면 전부 끈다(HW-10).
  enabled_ = true;
  std::string failed;
  for (std::size_t i = 0; i < joints_.size() && failed.empty(); ++i) {
    const Joint& j = joints_[i];
    if (!transact(i, damping[i], false, kAttempts)) {
      failed = who(j) + ": enable 전 댐핑(유형 1)에 응답 없음";
      break;
    }
    // 재전송하지 않는다. 늦은 응답이 다음 요청의 응답과 섞인다(Rust protocol.rs).
    if (!transact(i, robstride::encode_enable(j.motor_id), false, 1)) {
      failed = who(j) + ": enable(유형 3)에 응답 없음";
      break;
    }
    std::this_thread::sleep_for(kEnableSettle);
    if (!transact(i, damping[i], false, kAttempts)) {
      failed = who(j) + ": enable 뒤 댐핑(유형 1)에 응답 없음";
      break;
    }
    // HW-15: 모드 Motor, 고장 0.
    if (std::string bad = bad_motor(i, kModeMotor); !bad.empty()) failed = "enable 뒤 확인 실패:" + bad;
    if (!intruders().empty()) failed = "다른 프로세스의 명령을 봤다(HW-20). " + intruders();
  }
  if (!failed.empty()) {
    RCLCPP_ERROR(get_logger(), "활성화 실패: %s. 모든 모터에 댐핑 뒤 정지를 보낸다", failed.c_str());
    turn_off();
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_deactivate(const rclcpp_lifecycle::State&) {
  if (enabled_) turn_off();  // 끄는 길은 막지 않는다. 확인 실패는 로그만 남긴다
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_error(const rclcpp_lifecycle::State&) {
  // 켠 적이 없으면 보내지 않는다. 설정이 다른 프로세스 때문에 실패했을 때 그 버스에 끼어들지 않는다.
  if (enabled_) turn_off();
  close_buses();
  imu_reader_.stop();
  return CallbackReturn::SUCCESS;
}

// HW-16: 모두에게 댐핑(kp 0)을 보낸 뒤 모터마다 정지. Reset이 될 때까지 최대 3번 보낸다.
void QuadSystem::turn_off() {
  for (std::size_t i = 0; i < joints_.size(); ++i)
    if (buses_[joints_[i].bus].can.is_open()) send(joints_[i].bus, joints_[i].damping);
  std::string not_reset;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const Joint& j = joints_[i];
    if (!buses_[j.bus].can.is_open()) continue;
    // 앞서 보낸 댐핑이나 write()의 늦은 응답(모드 2)이 정지보다 늦게 올 수 있다. 그것은 정지의 응답이 아니므로
    // 넘기고, 정지를 보낸 뒤 모드 Reset이 보일 때까지 기다린다.
    if (!transact(i, robstride::encode_stop(j.motor_id), false, kAttempts, [&] { return j.value[kMode] == kModeReset; }))
      not_reset += " " + who(j);
  }
  enabled_ = false;
  if (!not_reset.empty())
    RCLCPP_ERROR(get_logger(), "정지 확인 실패(응답 없음 또는 Reset이 아님). canTimeout에 맡긴다:%s", not_reset.c_str());
  // 어느 조건이 버스 고장을 냈는지 알 수 있게 버스 계수(init 뒤 누적)를 남긴다. 켠 뒤 끄는 길은 모두 여기를 지난다.
  for (std::size_t b = 0; b < buses_.size(); ++b) {
    const BusStats& s = bus_stats_[b];
    const bool bad = s.tx_failed.load() != 0 || s.rx_error_frames.load() != 0 || buses_[b].faulted;
    char text[256];
    std::snprintf(text, sizeof(text),
                  "버스 %s(%s): tx_frames %llu, tx_failed %llu, rx_frames %llu, rx_error_frames %llu, "
                  "last_error_class 0x%08X, last_errno %d, faulted %d",
                  buses_[b].name.c_str(), buses_[b].interface.c_str(),
                  static_cast<unsigned long long>(s.tx_frames.load()), static_cast<unsigned long long>(s.tx_failed.load()),
                  static_cast<unsigned long long>(s.rx_frames.load()),
                  static_cast<unsigned long long>(s.rx_error_frames.load()), s.last_error_class.load(),
                  s.last_errno.load(), buses_[b].faulted ? 1 : 0);
    if (bad) RCLCPP_WARN(get_logger(), "%s", text);
    else RCLCPP_INFO(get_logger(), "%s", text);
  }
}

std::string QuadSystem::who(const Joint& j) const {
  const Bus& b = buses_[j.bus];
  return j.name + "(" + b.name + " " + b.interface + " id " + std::to_string(j.motor_id) + ")";
}

void QuadSystem::drain() {
  for (std::size_t b = 0; b < buses_.size(); ++b) drain_bus(b, kDrainLimit);
}

bool QuadSystem::wait_until(Clock::time_point deadline, const std::function<bool()>& done) {
  for (;;) {
    drain();
    if (done && done()) return true;
    if (Clock::now() >= deadline) return false;
    std::this_thread::sleep_for(1ms);
  }
}

// 요청 하나를 보내고 그 모터의 응답(유형 2, 또는 canTimeout 읽기 응답)을 기다린다. 응답에는 짝이 없으므로
// 보낸 뒤 온 그 모터의 응답을 모두 후보로 본다. accept가 있으면 그것이 참인 응답이 올 때까지 기다린다.
bool QuadSystem::transact(std::size_t i, const robstride::Frame& request, bool can_timeout_reply, int attempts,
                          const std::function<bool()>& accept) {
  const auto replies = [&] {
    return can_timeout_reply ? joints_[i].can_timeout_replies : joint_stats_[i].feedback.load(std::memory_order_relaxed);
  };
  for (int a = 0; a < attempts; ++a) {
    drain();  // 이전 요청의 늦은 응답을 이 요청의 것으로 세지 않는다
    const uint64_t before = replies();
    if (!send(joints_[i].bus, request)) return false;
    if (wait_until(Clock::now() + kReplyTimeout, [&] { return replies() > before && (!accept || accept()); }))
      return true;
    if (!intruders().empty()) return false;
  }
  return false;
}

// 모터마다 요청한다. 응답이 없는 모터를 " 이름(버스 id)" 목록으로 돌려준다. 다른 프로세스가 보이면 멈춘다.
std::string QuadSystem::ask_all(const std::function<robstride::Frame(const Joint&)>& request, bool can_timeout_reply,
                                int attempts) {
  std::string missing;
  for (std::size_t i = 0; i < joints_.size() && intruders().empty(); ++i)
    if (!transact(i, request(joints_[i]), can_timeout_reply, attempts)) missing += " " + who(joints_[i]);
  return missing;
}

// 마지막 피드백의 고장 6비트, 유형 21 고장 래치, 모드를 본다. 문제가 있으면 " 이름(버스 id) 이유;".
std::string QuadSystem::bad_motor(std::size_t i, uint8_t expected_mode) const {
  const Joint& j = joints_[i];
  std::string why;
  char text[96];
  if (j.feedback_fault != 0) {
    std::snprintf(text, sizeof(text), " 피드백 고장 0x%02X", j.feedback_fault);
    why += text;
  }
  if (j.report_fault) {
    std::snprintf(text, sizeof(text), " 유형 21 고장 0x%08X", joint_stats_[i].last_faults.load());
    why += text;
  }
  if (j.value[kMode] != expected_mode) {
    std::snprintf(text, sizeof(text), " 모드 %g(기대 %d)", j.value[kMode], expected_mode);
    why += text;
  }
  return why.empty() ? "" : " " + who(j) + why + ";";
}

std::string QuadSystem::bad_motors(uint8_t expected_mode) const {
  std::string bad;
  for (std::size_t i = 0; i < joints_.size(); ++i) bad += bad_motor(i, expected_mode);
  return bad;
}

void QuadSystem::remember_host_commands() {
  for (std::size_t b = 0; b < buses_.size(); ++b) host_commands_seen_[b] = bus_stats_[b].host_commands.load();
}

// 마지막 확인 뒤 호스트 명령이 보인 버스와, 이름 후보 중 지금 돌고 있는 프로세스. 없으면 빈 문자열.
// 그 프로세스를 끄지 않는다(HW-20).
std::string QuadSystem::intruders() const {
  std::string buses;
  for (std::size_t b = 0; b < buses_.size(); ++b)
    if (bus_stats_[b].host_commands.load() != host_commands_seen_[b]) buses += " " + buses_[b].name + "(" + buses_[b].interface + ")";
  if (buses.empty()) return "";
  std::string found;
  std::error_code ec;
  for (auto it = std::filesystem::directory_iterator("/proc", ec); !ec && it != std::filesystem::directory_iterator();
       it.increment(ec)) {
    const std::string pid = it->path().filename().string();
    if (pid.find_first_not_of("0123456789") != std::string::npos) continue;
    std::string comm;
    std::getline(std::ifstream(it->path() / "comm"), comm);
    for (const auto& name : other_names_)
      if (!comm.empty() && comm == name.substr(0, 15)) found += " " + comm + "(pid " + pid + ")";  // comm은 15자로 잘린다
  }
  return "버스:" + buses + ", 프로세스:" + (found.empty() ? " 이름을 찾지 못했다" : found);
}

void QuadSystem::close_buses() {
  for (auto& b : buses_) b.can.close();
}

// 피드백 전에는 "아직 도착하지 않음": quad_core의 joint_arrived는 age가 한도 안이고 q·dq가 유한해야 참이다.
// +무한대 age는 quad_controller의 to_age에서 uint32 최댓값이 된다. 가짜 IMU 자세도 내지 않는다.
void QuadSystem::reset_state() {
  for (auto& j : joints_) {
    j.value = {kNaN, kNaN, kNaN, kNaN, 0.0, kNaN, kInf};
    j.feedback_fault = 0;
    j.report_fault = false;
    j.fresh = false;
    j.can_timeout_replies = 0;
    j.can_timeout = {};
    for (int k = 0; k < kNumStates; ++k) std::ignore = j.state[k]->set_value(j.value[k], true);
  }
  for (auto& b : buses_) {
    b.faulted = false;
    std::ignore = b.fault->set_value(0.0, true);
  }
  imu_value_.fill(kNaN);
  imu_value_.back() = kInf;
  imu_received_ = {};
  for (std::size_t k = 0; k < imu_.size(); ++k) std::ignore = imu_[k]->set_value(imu_value_[k], true);
}

// 이 버스의 모터에게서 온 피드백(유형 2)을 반영했으면 참. 버스 고장을 푸는 근거다.
bool QuadSystem::receive(Bus& bus, BusStats& stats, const robstride::Frame& f) {
  using robstride::CommType;
  if (robstride::is_host_command(f.id)) {
    stats.host_commands.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  const CommType type = robstride::comm_type(f.id);
  if (type != CommType::Feedback && type != CommType::FaultReport && type != CommType::ParamRead) {
    stats.rx_invalid.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  const int16_t index = bus.joint_of_motor[robstride::source_motor_id(f.id)];
  if (index < 0) {
    stats.rx_unknown_motor.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  Joint& j = joints_[index];
  JointStats& js = joint_stats_[index];

  if (type == CommType::Feedback) {
    robstride::Feedback fb;
    if (robstride::decode_feedback(f, j.model, fb) != robstride::DecodeStatus::Ok) {
      stats.rx_invalid.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    j.value[kPosition] = fb.position;
    j.value[kVelocity] = fb.velocity;
    j.value[kEffort] = fb.torque;
    j.value[kTemperature] = fb.temperature_c;
    j.value[kMode] = fb.mode;
    j.feedback_fault = fb.fault_bits;
    j.fresh = true;
    js.feedback.fetch_add(1, std::memory_order_relaxed);
    return true;
  }
  if (type == CommType::ParamRead) {  // 설정의 canTimeout 확인(SAF-26). 다른 인덱스는 묻지 않으므로 버린다
    robstride::ParamReadReply reply;
    if (robstride::decode_param_read(f, reply) != robstride::DecodeStatus::Ok ||
        reply.index != robstride::kParamCanTimeout) {
      stats.rx_invalid.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    j.can_timeout = reply;
    ++j.can_timeout_replies;
    return false;
  }
  robstride::FaultReport report;
  if (robstride::decode_fault_report(f, report) != robstride::DecodeStatus::Ok) {
    stats.rx_invalid.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  // 경고(무릎 상시 경고 0x20000000 포함)는 고장이 아니다(HW-08, HW-19). 다음 작업의 /diagnostics가 낸다.
  if (report.warnings != 0) {
    js.last_warnings.store(report.warnings, std::memory_order_relaxed);
    js.warning_reports.fetch_add(1, std::memory_order_relaxed);
  }
  if (report.has_fault()) {
    j.report_fault = true;
    js.last_faults.store(report.faults, std::memory_order_relaxed);
    js.fault_reports.fetch_add(1, std::memory_order_relaxed);
  }
  return false;
}

// DESIGN 14.2. 할당, 잠금 대기, 로그, 예외가 없다. 오류를 돌려주지 않는다(HW-17).
QuadSystem::return_type QuadSystem::read(const rclcpp::Time&, const rclcpp::Duration&) {
  for (auto& j : joints_) j.fresh = false;
  for (std::size_t b = 0; b < buses_.size(); ++b)
    if (drain_bus(b, kMaxFramesPerBusPerTick) == kMaxFramesPerBusPerTick)
      bus_stats_[b].read_capped.fetch_add(1, std::memory_order_relaxed);
  for (auto& j : joints_) j.value[kAge] = j.fresh ? 0.0 : j.value[kAge] + 1.0;

  // IMU-02: 수신 스레드가 쓰는 중이면 직전 표본을 그대로 두고 나이만 늘린다. 끊긴 뒤에도 같다.
  iahrs::Sample s;
  if (imu_reader_.latest(s, imu_received_)) {
    for (int k = 0; k < 4; ++k) imu_value_[k] = s.orientation_xyzw[k];
    for (int k = 0; k < 3; ++k) {
      imu_value_[4 + k] = s.angular_velocity[k];
      imu_value_[7 + k] = s.linear_acceleration[k];
    }
  }
  if (imu_received_ != Clock::time_point{})
    imu_value_.back() = std::chrono::duration<double>(Clock::now() - imu_received_).count();
  publish(false);
  return return_type::OK;
}

// 도착한 프레임을 max_frames까지 꺼내 반영한다. 꺼낸 수를 돌려준다. 기다리지 않는다.
int QuadSystem::drain_bus(std::size_t b, int max_frames) {
  Bus& bus = buses_[b];
  BusStats& stats = bus_stats_[b];
  robstride::Frame f;
  int n = 0;
  bool fault = false, answered = false;
  for (; n < max_frames; ++n) {
    const RxStatus s = bus.can.receive(f);
    if (s == RxStatus::Empty) break;
    if (s == RxStatus::Frame) {
      stats.rx_frames.fetch_add(1, std::memory_order_relaxed);
      answered = receive(bus, stats, f) || answered;
    } else if (s == RxStatus::Invalid) {
      stats.rx_invalid.fetch_add(1, std::memory_order_relaxed);
    } else if (s == RxStatus::ErrorFrame) {
      // CRC 같은 복구되는 오류는 CAN이 스스로 재전송하므로 세기만 한다. bus-off만 버스 고장이다(2026-12-23).
      stats.rx_error_frames.fetch_add(1, std::memory_order_relaxed);
      stats.last_error_class.store(f.id, std::memory_order_relaxed);
      if (f.id & CAN_ERR_BUSOFF) fault = true;
    } else {  // SocketError: 같은 오류가 되풀이되므로 그만 읽는다
      stats.last_errno.store(bus.can.stats().last_errno, std::memory_order_relaxed);
      fault = true;
      break;
    }
  }
  // 고장이 난 틱에는 피드백이 와도 고장을 유지해 제어기가 반드시 본다. 다음 틱부터 모터가 답하면 푼다(DESIGN 14.7).
  if (fault) bus.faulted = true;
  else if (answered) bus.faulted = false;
  return n;
}

// wait가 거짓이면 try_lock이라 기다리지 않는다. 못 쓴 값은 다음 틱에 다시 쓴다(내부 값이 원본이다).
void QuadSystem::publish(bool wait) {
  for (auto& j : joints_) {
    j.value[kFault] = (j.feedback_fault & 0x3F) | (j.report_fault ? kReportFaultBit : 0);
    for (int k = 0; k < kNumStates; ++k) std::ignore = j.state[k]->set_value(j.value[k], wait);
  }
  for (auto& b : buses_) std::ignore = b.fault->set_value(b.faulted ? 1.0 : 0.0, wait);
  for (std::size_t k = 0; k < imu_.size(); ++k) std::ignore = imu_[k]->set_value(imu_value_[k], wait);
}

// 플러그인의 유일한 송신 지점. 실패는 세기만 하고 버스 고장으로 보지 않는다(DESIGN 14.3, 2026-12-23). 모터를 정말 잃으면
// 피드백 age가 잡는다(quad_core JOINT_FEEDBACK_LOST). 설정·활성화는 false를 보고 거부한다. 할당·로그 없음.
bool QuadSystem::send(std::size_t b, const robstride::Frame& frame) {
  BusStats& stats = bus_stats_[b];
  if (buses_[b].can.send(frame)) {
    stats.tx_frames.fetch_add(1, std::memory_order_relaxed);
    return true;
  }
  stats.tx_failed.fetch_add(1, std::memory_order_relaxed);
  stats.last_errno.store(buses_[b].can.stats().last_errno, std::memory_order_relaxed);
  return false;
}

// DESIGN 14.3, 14.7. 내는 프레임은 유형 1뿐이다(HW-09).
QuadSystem::return_type QuadSystem::write(const rclcpp::Time&, const rclcpp::Duration&) {
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    Joint& j = joints_[i];
    // 고장 난 버스도 제어기 명령을 그대로 받는다. quad_core가 Error(CAN_BUS_ERROR)라 관절별 kd의 댐핑이다. 끄지 않는다(14.7의 4).
    // 핸들을 못 읽은 값은 NaN으로 두어 댐핑으로 간다.
    const auto cmd = [&](int k) { return j.command[k]->get_optional<double>().value_or(kNaN); };
    robstride::Frame frame;
    if (robstride::encode_operation(j.model, j.motor_id,
                                    {cmd(kCmdPosition), cmd(kCmdVelocity), cmd(kCmdEffort), cmd(kCmdKp), cmd(kCmdKd)},
                                    frame) != robstride::EncodeStatus::Ok) {
      frame = j.damping;  // 잘라서 보내지 않는다
      joint_stats_[i].rejected_commands.fetch_add(1, std::memory_order_relaxed);
    }
    send(j.bus, frame);
  }
  return return_type::OK;
}

}  // namespace quad_hardware

PLUGINLIB_EXPORT_CLASS(quad_hardware::QuadSystem, hardware_interface::SystemInterface)
