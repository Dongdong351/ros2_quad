#include "quad_hardware/quad_system.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstring>
#include <exception>
#include <limits>
#include <set>
#include <string_view>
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
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_configure(const rclcpp_lifecycle::State&) {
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
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_cleanup(const rclcpp_lifecycle::State&) {
  close_buses();
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_shutdown(const rclcpp_lifecycle::State&) {
  close_buses();
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_activate(const rclcpp_lifecycle::State&) {
  // 기동 검사와 enable(DESIGN 14.1)이 들어오기 전에는 모터를 켜지 않는다. 프레임을 하나도 보내지 않는다.
  RCLCPP_ERROR(get_logger(), "활성화 거부: 기동 순서(기동 검사, disable → run_mode → enable)가 아직 구현되지 않았다");
  return CallbackReturn::ERROR;
}

QuadSystem::CallbackReturn QuadSystem::on_deactivate(const rclcpp_lifecycle::State&) {
  // shortcut: 프레임을 보내지 않는다. 기동 순서를 넣을 때 댐핑 뒤 정지(유형 4)를 넣는다(HW-16).
  return CallbackReturn::SUCCESS;
}

QuadSystem::CallbackReturn QuadSystem::on_error(const rclcpp_lifecycle::State&) {
  close_buses();
  return CallbackReturn::SUCCESS;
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
    for (int k = 0; k < kNumStates; ++k) std::ignore = j.state[k]->set_value(j.value[k], true);
  }
  for (auto& b : buses_) {
    b.fault_latched = false;
    std::ignore = b.fault->set_value(0.0, true);
  }
  for (std::size_t k = 0; k < imu_.size(); ++k)
    std::ignore = imu_[k]->set_value(k + 1 == imu_.size() ? kInf : kNaN, true);
}

void QuadSystem::receive(Bus& bus, BusStats& stats, const robstride::Frame& f) {
  using robstride::CommType;
  if (robstride::is_host_command(f.id)) {
    stats.host_commands.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  const CommType type = robstride::comm_type(f.id);
  if (type != CommType::Feedback && type != CommType::FaultReport) {
    stats.rx_invalid.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  const int16_t index = bus.joint_of_motor[robstride::source_motor_id(f.id)];
  if (index < 0) {
    stats.rx_unknown_motor.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  Joint& j = joints_[index];
  JointStats& js = joint_stats_[index];

  if (type == CommType::Feedback) {
    robstride::Feedback fb;
    if (robstride::decode_feedback(f, j.model, fb) != robstride::DecodeStatus::Ok) {
      stats.rx_invalid.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    j.value[kPosition] = fb.position;
    j.value[kVelocity] = fb.velocity;
    j.value[kEffort] = fb.torque;
    j.value[kTemperature] = fb.temperature_c;
    j.value[kMode] = fb.mode;
    j.feedback_fault = fb.fault_bits;
    j.fresh = true;
    js.feedback.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  robstride::FaultReport report;
  if (robstride::decode_fault_report(f, report) != robstride::DecodeStatus::Ok) {
    stats.rx_invalid.fetch_add(1, std::memory_order_relaxed);
    return;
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
}

// DESIGN 14.2. 할당, 잠금 대기, 로그, 예외가 없다. 오류를 돌려주지 않는다(HW-17).
QuadSystem::return_type QuadSystem::read(const rclcpp::Time&, const rclcpp::Duration&) {
  for (auto& j : joints_) j.fresh = false;
  for (std::size_t b = 0; b < buses_.size(); ++b) {
    Bus& bus = buses_[b];
    BusStats& stats = bus_stats_[b];
    robstride::Frame f;
    int n = 0;
    for (; n < kMaxFramesPerBusPerTick; ++n) {
      const RxStatus s = bus.can.receive(f);
      if (s == RxStatus::Empty) break;
      if (s == RxStatus::Frame) {
        stats.rx_frames.fetch_add(1, std::memory_order_relaxed);
        receive(bus, stats, f);
      } else if (s == RxStatus::Invalid) {
        stats.rx_invalid.fetch_add(1, std::memory_order_relaxed);
      } else if (s == RxStatus::ErrorFrame) {
        stats.rx_error_frames.fetch_add(1, std::memory_order_relaxed);
        bus.fault_latched = true;
      } else {  // SocketError: 같은 오류가 되풀이되므로 이 틱은 그만 읽는다
        stats.last_errno.store(bus.can.stats().last_errno, std::memory_order_relaxed);
        bus.fault_latched = true;
        break;
      }
    }
    if (n == kMaxFramesPerBusPerTick) stats.read_capped.fetch_add(1, std::memory_order_relaxed);
  }

  // try_lock이라 기다리지 않는다. 다른 스레드가 잡고 있어 못 쓴 값은 다음 틱에 다시 쓴다(내부 값이 원본이다).
  for (auto& j : joints_) {
    j.value[kAge] = j.fresh ? 0.0 : j.value[kAge] + 1.0;
    j.value[kFault] = (j.feedback_fault & 0x3F) | (j.report_fault ? kReportFaultBit : 0);
    for (int k = 0; k < kNumStates; ++k) std::ignore = j.state[k]->set_value(j.value[k], false);
  }
  for (auto& b : buses_) std::ignore = b.fault->set_value(b.fault_latched ? 1.0 : 0.0, false);
  return return_type::OK;
}

// DESIGN 14.3, 14.7. 내는 프레임은 유형 1과 유형 4(고장 해제 없음)뿐이다(HW-09).
QuadSystem::return_type QuadSystem::write(const rclcpp::Time&, const rclcpp::Duration&) {
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    Joint& j = joints_[i];
    Bus& bus = buses_[j.bus];
    BusStats& stats = bus_stats_[j.bus];
    // 고장 난 버스는 다시 설정할 때까지 토크 명령을 받지 못한다. 버스가 살아나면 정지가 닿는다(14.7의 4).
    if (bus.fault_latched) {
      if (bus.can.send(robstride::encode_stop(j.motor_id))) stats.tx_frames.fetch_add(1, std::memory_order_relaxed);
      else stats.stop_failed.fetch_add(1, std::memory_order_relaxed);
      continue;
    }
    // 핸들을 못 읽은 값은 NaN으로 두어 댐핑으로 간다.
    const auto cmd = [&](int k) { return j.command[k]->get_optional<double>().value_or(kNaN); };
    robstride::Frame frame;
    if (robstride::encode_operation(j.model, j.motor_id,
                                    {cmd(kCmdPosition), cmd(kCmdVelocity), cmd(kCmdEffort), cmd(kCmdKp), cmd(kCmdKd)},
                                    frame) != robstride::EncodeStatus::Ok) {
      frame = j.damping;  // 잘라서 보내지 않는다
      joint_stats_[i].rejected_commands.fetch_add(1, std::memory_order_relaxed);
    }
    if (bus.can.send(frame)) {
      stats.tx_frames.fetch_add(1, std::memory_order_relaxed);
    } else {
      stats.tx_failed.fetch_add(1, std::memory_order_relaxed);
      stats.last_errno.store(bus.can.stats().last_errno, std::memory_order_relaxed);
      bus.fault_latched = true;  // 이 버스의 남은 모터는 이번 틱부터 정지를 받는다
    }
  }
  return return_type::OK;
}

}  // namespace quad_hardware

PLUGINLIB_EXPORT_CLASS(quad_hardware::QuadSystem, hardware_interface::SystemInterface)
