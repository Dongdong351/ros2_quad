#include "quad_hardware/can_tools.hpp"

#include <array>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <optional>
#include <thread>

#include "quad_hardware/can_bus.hpp"
#include "quad_hardware/robstride.hpp"

namespace quad_hardware::tools {
namespace {
namespace rs = robstride;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr const char* kListenUsage =
    "사용법: can_listen <초> <인터페이스>...\n"
    "  예: can_listen 5 can2 can3 can4 can5\n"
    "  버스를 듣기만 하고 아무것도 보내지 않는다. <초>는 0보다 크고 3600 이하.\n"
    "  종료 코드: 0 호스트 명령 없음, 1 호스트 명령 감지, 2 사용법·열기 실패\n";
constexpr const char* kTimeoutUsage =
    "사용법: can_timeout_read <인터페이스>:<모터id>,<모터id>,... ...\n"
    "  예: can_timeout_read can2:1,2,3 can3:4,5,6 can4:7,8,9 can5:10,11,12\n"
    "  canTimeout(0x7028) 읽기 요청(유형 17)만 보낸다. 모터 id는 1~127. 인터페이스는 한 번씩만.\n"
    "  종료 코드: 0 전부 응답, 1 읽기 실패·무응답·송신 실패 있음, 2 사용법·열기 실패, 3 다른 프로세스 감지로 거부\n";

bool wants_help(const std::vector<std::string>& args) {
  for (const auto& a : args) if (a == "--help" || a == "-h") return true;
  return false;
}

std::string hex(uint32_t v, int digits) {
  char b[16];
  std::snprintf(b, sizeof(b), "0x%0*X", digits, v);
  return b;
}

std::string os_error(int err) { return std::string(std::strerror(err)) + ", errno " + std::to_string(err); }

// 모두 열지 못하면 false. 아무것도 보내지 않은 상태다.
bool open_all(const std::vector<std::string>& names, std::vector<CanBus>& buses, std::ostream& out) {
  buses.resize(names.size());
  for (size_t i = 0; i < names.size(); ++i)
    if (const int err = buses[i].open(names[i].c_str()); err != 0) {
      out << names[i] << " 열기 실패: " << os_error(err) << "\n";
      return false;
    }
  return true;
}

// 도착한 데이터 프레임을 모두 꺼낸다. 오류 프레임과 잘못된 프레임은 CanBus 통계에 남는다.
template <class F>
void drain(CanBus& bus, F&& on_frame) {
  rs::Frame f;
  for (RxStatus s; (s = bus.receive(f)) != RxStatus::Empty && s != RxStatus::SocketError;)
    if (s == RxStatus::Frame) on_frame(f);
}

void print_bus_errors(std::ostream& out, const std::string& name, const CanBusStats& s, uint64_t bad_decode) {
  out << "[" << name << "] 잘못된 프레임 " << s.rx_invalid + bad_decode << ", 버스 오류 프레임 " << s.rx_error_frames
      << "\n";
  if (s.last_errno != 0) out << "[" << name << "] 마지막 OS 오류: " << os_error(s.last_errno) << "\n";
}

// ---- can_listen ----

struct ListenCounts {
  std::array<uint64_t, 32> motor_by_type{}, host_by_type{};
  std::map<uint8_t, uint64_t> feedback_by_motor;
  std::map<uint32_t, uint64_t> faults, warnings;
  uint64_t host_total{}, bad_decode{};
};

void count(ListenCounts& c, const rs::Frame& f) {
  const auto type = static_cast<uint8_t>(rs::comm_type(f.id));
  if (rs::is_host_command(f.id)) {
    ++c.host_total;
    ++c.host_by_type[type];
    return;
  }
  ++c.motor_by_type[type];
  if (rs::comm_type(f.id) == rs::CommType::Feedback) ++c.feedback_by_motor[rs::source_motor_id(f.id)];
  if (rs::comm_type(f.id) == rs::CommType::FaultReport) {
    rs::FaultReport r;
    if (rs::decode_fault_report(f, r) != rs::DecodeStatus::Ok) { ++c.bad_decode; return; }
    if (r.faults != 0) ++c.faults[r.faults];
    if (r.warnings != 0) ++c.warnings[r.warnings];
  }
}

std::string by_type(const std::array<uint64_t, 32>& n) {
  std::string s;
  for (size_t t = 0; t < n.size(); ++t)
    if (n[t] != 0) s += " " + std::to_string(t) + "=" + std::to_string(n[t]);
  return s.empty() ? " 없음" : s;
}

std::string values(const std::map<uint32_t, uint64_t>& m) {
  std::string s;
  for (const auto& [v, n] : m)
    s += " " + hex(v, 8) + (v == rs::kKneeConstantWarning ? "(무릎 상시 경고)" : "") + "=" + std::to_string(n);
  return s.empty() ? " 없음" : s;
}

// ---- can_timeout_read ----

struct BusPlan { std::string name; std::vector<uint8_t> motors; };

bool parse_plan(const std::string& arg, BusPlan& out) {
  const size_t colon = arg.find(':');
  if (colon == std::string::npos || colon == 0) return false;
  out.name = arg.substr(0, colon);
  const char* p = arg.data() + colon + 1;
  const char* const end = arg.data() + arg.size();
  for (;;) {
    int id = 0;
    const auto [next, ec] = std::from_chars(p, end, id);
    if (ec != std::errc{} || id < 1 || id > 127) return false;
    out.motors.push_back(static_cast<uint8_t>(id));
    if (next == end) return true;
    if (*next != ',') return false;
    p = next + 1;
  }
}

// 안전: 이 도구가 버스에 내는 프레임은 이 함수가 보내는 것뿐이다(유형 17, canTimeout 읽기). 쓰기·enable·stop·운전 제어 없음.
bool request_can_timeout(CanBus& bus, uint8_t motor_id) { return bus.send(rs::encode_read_can_timeout(motor_id)); }

}  // namespace

int can_listen(const std::vector<std::string>& args, std::ostream& out) {
  if (wants_help(args)) { out << kListenUsage; return 0; }
  char* end = nullptr;
  const double seconds = args.empty() ? 0.0 : std::strtod(args[0].c_str(), &end);
  if (args.size() < 2 || end == args[0].c_str() || *end != '\0' || !(seconds > 0.0 && seconds <= 3600.0)) {
    out << kListenUsage;
    return 2;
  }
  const std::vector<std::string> names(args.begin() + 1, args.end());
  std::vector<CanBus> buses;
  if (!open_all(names, buses, out)) return 2;

  out << args[0] << "초 듣는다. 아무것도 보내지 않는다:";
  for (const auto& n : names) out << " " << n;
  out << "\n";
  std::vector<ListenCounts> counts(names.size());
  const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
  while (Clock::now() < deadline) {
    for (size_t b = 0; b < buses.size(); ++b)
      drain(buses[b], [&](const rs::Frame& f) {
        // 전원이 끊겨도 남도록 처음 본 호스트 명령은 바로 낸다.
        if (rs::is_host_command(f.id) && counts[b].host_total == 0)
          out << "[" << names[b] << "] 호스트 명령 감지: id " << hex(f.id, 8) << "\n";
        count(counts[b], f);
      });
    std::this_thread::sleep_for(1ms);  // 실시간 경로가 아니다. CPU를 태우지 않는다.
  }

  int code = 0;
  for (size_t b = 0; b < buses.size(); ++b) {
    const std::string tag = "[" + names[b] + "] ";
    const ListenCounts& c = counts[b];
    out << tag << "전체 프레임 " << buses[b].stats().rx_frames << "\n";
    print_bus_errors(out, names[b], buses[b].stats(), c.bad_decode);
    out << tag << "모터가 보낸 프레임(유형=수):" << by_type(c.motor_by_type) << "\n";
    std::string fb;
    for (const auto& [id, n] : c.feedback_by_motor) fb += " " + std::to_string(id) + "=" + std::to_string(n);
    out << tag << "유형 2 모터별(id=수):" << (fb.empty() ? " 없음" : fb) << "\n";
    out << tag << "유형 21 고장(값=수):" << values(c.faults) << "\n";
    out << tag << "유형 21 경고(값=수):" << values(c.warnings) << "\n";
    out << tag << "호스트 명령(유형=수):" << by_type(c.host_by_type) << "\n";
    out << tag << "판정: " << (c.host_total ? "다른 프로세스가 이 버스에 명령을 보내고 있다" : "호스트 명령 없음") << "\n";
    if (c.host_total) code = 1;
  }
  return code;
}

int can_timeout_read(const std::vector<std::string>& args, std::ostream& out, const TimeoutReadTiming& timing) {
  if (wants_help(args)) { out << kTimeoutUsage; return 0; }
  std::vector<BusPlan> plans(args.size());
  std::vector<std::string> names;
  for (size_t i = 0; i < args.size(); ++i) {
    bool ok = parse_plan(args[i], plans[i]);
    for (const auto& n : names) ok = ok && n != plans[i].name;  // 같은 버스를 두 소켓으로 열면 서로를 호스트 명령으로 본다
    if (!ok) {
      out << "인자 오류: " << args[i] << "\n" << kTimeoutUsage;
      return 2;
    }
    names.push_back(plans[i].name);
  }
  if (plans.empty()) { out << kTimeoutUsage; return 2; }
  std::vector<CanBus> buses;
  if (!open_all(names, buses, out)) return 2;

  // 모든 버스를 한 번 비운다. 호스트 명령을 알린다. target 버스의 motor 응답(인덱스 0x7028)만 reply에 넣는다.
  std::vector<bool> intruded(buses.size(), false);
  bool any_intruder = false;
  const auto sweep = [&](size_t target, uint8_t motor, std::optional<rs::ParamReadReply>& reply) {
    for (size_t b = 0; b < buses.size(); ++b)
      drain(buses[b], [&](const rs::Frame& f) {
        rs::ParamReadReply r;
        if (rs::is_host_command(f.id)) {
          if (!intruded[b])
            out << "[" << names[b] << "] 호스트 명령 감지(id " << hex(f.id, 8) << "): 다른 프로세스가 이 버스를 쓰고 있다\n";
          intruded[b] = any_intruder = true;
        } else if (b == target && rs::decode_param_read(f, r) == rs::DecodeStatus::Ok && r.motor_id == motor &&
                   r.index == rs::kParamCanTimeout) {
          reply = r;
        }
      });
  };

  out << "보내기 전에 " << timing.pre_listen.count() << " ms 듣는다\n";
  std::optional<rs::ParamReadReply> none;
  for (const auto until = Clock::now() + timing.pre_listen; Clock::now() < until;) {
    sweep(buses.size(), 0, none);
    std::this_thread::sleep_for(1ms);
  }
  sweep(buses.size(), 0, none);
  if (any_intruder) { out << "아무것도 보내지 않고 끝낸다\n"; return 3; }

  out << "버스  모터  값(원시)  초  bit23~16  판정\n";
  int replied = 0, off = 0, read_failed = 0, silent = 0, send_failed = 0;
  Clock::time_point last_send{};
  for (size_t b = 0; b < buses.size(); ++b) {
    for (const uint8_t motor : plans[b].motors) {
      std::optional<rs::ParamReadReply> reply;
      int send_errno = 0;
      for (int attempt = 0; attempt < 3 && !reply; ++attempt) {  // 모터당 최대 3프레임
        std::this_thread::sleep_until(last_send + timing.gap);
        sweep(b, motor, reply);  // 보내기 직전에도 확인한다
        if (any_intruder) { out << "멈춘다\n"; return 3; }
        if (reply) break;
        if (!request_can_timeout(buses[b], motor)) { send_errno = buses[b].stats().last_errno; break; }
        last_send = Clock::now();
        while (!reply && !any_intruder && Clock::now() < last_send + timing.reply_wait) {
          std::this_thread::sleep_for(1ms);
          sweep(b, motor, reply);
        }
        if (any_intruder) { out << "멈춘다\n"; return 3; }
      }
      out << names[b] << "  " << int{motor} << "  ";
      if (reply && !reply->read_ok()) {  // 응답은 왔지만 모터가 읽기에 실패했다. 값을 믿지 않는다(매뉴얼 4.1.6)
        out << "-  -  " << hex(reply->id_bits_23_16, 2) << "  읽기 실패(상태 " << hex(reply->id_bits_23_16, 2) << ")\n";
        ++read_failed;
      } else if (reply) {
        char sec[32];
        std::snprintf(sec, sizeof(sec), "%.3f", reply->value / 20000.0);  // 20000 = 1초(DESIGN 14.5)
        out << reply->value << "  " << sec << "  " << hex(reply->id_bits_23_16, 2) << "  "
            << (reply->value == 0 ? "꺼짐(0)" : "켜짐") << "\n";
        ++replied;
        if (reply->value == 0) ++off;
      } else if (send_errno != 0) {
        out << "-  -  -  송신 실패(" << os_error(send_errno) << ")\n";
        ++send_failed;
      } else {
        out << "-  -  -  무응답\n";
        ++silent;
      }
    }
  }
  out << "요약: 응답 " << replied << ", 꺼짐 " << off << ", 읽기 실패 " << read_failed << ", 무응답 " << silent
      << ", 송신 실패 " << send_failed << "\n";
  for (size_t b = 0; b < buses.size(); ++b) print_bus_errors(out, names[b], buses[b].stats(), 0);
  return read_failed + silent + send_failed > 0 ? 1 : 0;
}

}  // namespace quad_hardware::tools
