#include "quad_hardware/can_tools.hpp"

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <map>
#include <numbers>
#include <optional>
#include <span>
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
constexpr const char* kRecordUsage =
    "사용법: joint_record <출력 파일> <인터페이스>:<모터id>,<모터id>,... ...\n"
    "  예: joint_record ~/joint_record.txt can2:1,2,3 can3:4,5,6 can4:7,8,9 can5:10,11,12\n"
    "  토크 없이 손으로 관절을 양 끝까지 움직여 한계를 잰다(CAL-01). 정지 프레임(유형 4, 고장 해제 없음)만 보낸다.\n"
    "  화면: 시작 때 모터별 시작 각도, 그 뒤 0.5초마다 버스마다 한 줄 '모터id: 지금 각도 [최소 ~ 최대]' rad.\n"
    "  Enter: 끝내고 한계 표를 저장. 글자 + Enter: 그 순간의 각도를 이름표와 함께 기록. q + Enter, 입력 끝도 끝.\n"
    "  Ctrl+C로 끝내면 한계 표가 저장되지 않는다(최소·최대가 바뀌면 5초마다 파일에 중간 저장한다).\n"
    "  출력 파일이 이미 있으면 덮어쓰지 않는다. 모터 id는 1~127. 인터페이스는 한 번씩만.\n"
    "  종료 코드: 0 정상, 1 무응답·송신 실패 있음, 2 사용법·열기 실패·파일 있음, 3 다른 프로세스 감지\n";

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

// 보내는 도구(can_timeout_read, joint_record)의 호스트 명령 감시(HW-20). 버스마다 처음 한 번만 알린다.
struct Intruders { std::vector<bool> seen; bool any{false}; };

// 모든 버스를 한 번 비운다. 호스트 명령은 알리고 in.any를 세운다. 나머지 프레임은 on_frame(버스 번호, 프레임).
template <class F>
void sweep(std::vector<CanBus>& buses, const std::vector<std::string>& names, Intruders& in, std::ostream& out,
           F&& on_frame) {
  for (size_t b = 0; b < buses.size(); ++b)
    drain(buses[b], [&](const rs::Frame& f) {
      if (!rs::is_host_command(f.id)) { on_frame(b, f); return; }
      if (!in.seen[b])
        out << "[" << names[b] << "] 호스트 명령 감지(id " << hex(f.id, 8) << "): 다른 프로세스가 이 버스를 쓰고 있다\n";
      in.seen[b] = in.any = true;
    });
}

// 보내기 전에 듣는다. 호스트 명령이 보이면 알리고 false. 그때까지 아무것도 보내지 않았다.
bool listen_before_send(std::vector<CanBus>& buses, const std::vector<std::string>& names, Intruders& in,
                        std::chrono::milliseconds duration, std::ostream& out) {
  out << "보내기 전에 " << duration.count() << " ms 듣는다\n";
  const auto ignore = [](size_t, const rs::Frame&) {};
  for (const auto until = Clock::now() + duration; Clock::now() < until;) {
    sweep(buses, names, in, out, ignore);
    std::this_thread::sleep_for(1ms);
  }
  sweep(buses, names, in, out, ignore);
  if (in.any) out << "아무것도 보내지 않고 끝낸다\n";
  return !in.any;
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

// ---- can_timeout_read, joint_record ----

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

// <인터페이스>:<모터id>,... 인자들을 푼다. 틀리면 사용법을 내고 false.
bool parse_plans(std::span<const std::string> args, std::vector<BusPlan>& plans, std::vector<std::string>& names,
                 std::ostream& out, const char* usage) {
  if (args.empty()) { out << usage; return false; }
  plans.assign(args.size(), {});
  for (size_t i = 0; i < args.size(); ++i) {
    bool ok = parse_plan(args[i], plans[i]);
    for (const auto& n : names) ok = ok && n != plans[i].name;  // 같은 버스를 두 소켓으로 열면 서로를 호스트 명령으로 본다
    if (!ok) {
      out << "인자 오류: " << args[i] << "\n" << usage;
      return false;
    }
    names.push_back(plans[i].name);
  }
  return true;
}

// 안전: can_timeout_read가 버스에 내는 프레임은 이 함수가 보내는 것뿐이다(유형 17, canTimeout 읽기). 쓰기·enable·stop·운전 제어 없음.
// 이 파일의 송신 호출은 이 함수와 request_feedback 두 곳뿐이다. can_listen은 보내지 않는다.
bool request_can_timeout(CanBus& bus, uint8_t motor_id) { return bus.send(rs::encode_read_can_timeout(motor_id)); }

// 안전: joint_record가 버스에 내는 프레임은 이 함수가 보내는 것뿐이다. 정지(유형 4, 데이터 0 = 고장 해제 없음).
// 꺼진 모터는 정지에 유형 2 피드백으로 답한다(매뉴얼 4.1.4). 운전 제어·enable·파라미터 읽기·쓰기 없음.
bool request_feedback(CanBus& bus, uint8_t motor_id) { return bus.send(rs::encode_stop(motor_id)); }

std::string num(const char* format, double v) {
  char b[32];
  std::snprintf(b, sizeof(b), format, v);
  return b;
}

// 비상정지가 컴퓨터 전원까지 끊는다. 한 번 쓸 때마다 fsync한다.
void write_synced(int fd, const std::string& s, std::ostream& out) {
  for (size_t done = 0; done < s.size();) {
    const ssize_t n = ::write(fd, s.data() + done, s.size() - done);
    if (n < 0 && errno == EINTR) continue;
    if (n < 0) { out << "파일 쓰기 실패: " << os_error(errno) << "\n"; return; }
    done += static_cast<size_t>(n);
  }
  if (::fsync(fd) != 0) out << "파일 fsync 실패: " << os_error(errno) << "\n";
}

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
  std::vector<BusPlan> plans;
  std::vector<std::string> names;
  if (!parse_plans(args, plans, names, out, kTimeoutUsage)) return 2;
  std::vector<CanBus> buses;
  if (!open_all(names, buses, out)) return 2;
  Intruders in{std::vector<bool>(buses.size(), false)};
  if (!listen_before_send(buses, names, in, timing.pre_listen, out)) return 3;

  // 모든 버스를 한 번 비운다. target 버스의 motor 응답(인덱스 0x7028)만 reply에 넣는다.
  const auto sweep_for = [&](size_t target, uint8_t motor, std::optional<rs::ParamReadReply>& reply) {
    sweep(buses, names, in, out, [&](size_t b, const rs::Frame& f) {
      rs::ParamReadReply r;
      if (b == target && rs::decode_param_read(f, r) == rs::DecodeStatus::Ok && r.motor_id == motor &&
          r.index == rs::kParamCanTimeout)
        reply = r;
    });
  };

  out << "버스  모터  값(원시)  초  bit23~16  판정\n";
  int replied = 0, off = 0, read_failed = 0, silent = 0, send_failed = 0;
  Clock::time_point last_send{};
  for (size_t b = 0; b < buses.size(); ++b) {
    for (const uint8_t motor : plans[b].motors) {
      std::optional<rs::ParamReadReply> reply;
      int send_errno = 0;
      for (int attempt = 0; attempt < 3 && !reply; ++attempt) {  // 모터당 최대 3프레임
        std::this_thread::sleep_until(last_send + timing.gap);
        sweep_for(b, motor, reply);  // 보내기 직전에도 확인한다
        if (in.any) { out << "멈춘다\n"; return 3; }
        if (reply) break;
        if (!request_can_timeout(buses[b], motor)) { send_errno = buses[b].stats().last_errno; break; }
        last_send = Clock::now();
        while (!reply && !in.any && Clock::now() < last_send + timing.reply_wait) {
          std::this_thread::sleep_for(1ms);
          sweep_for(b, motor, reply);
        }
        if (in.any) { out << "멈춘다\n"; return 3; }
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

int joint_record(const std::vector<std::string>& args, std::ostream& out, int input_fd,
                 const JointRecordTiming& timing) {
  if (wants_help(args)) { out << kRecordUsage; return 0; }
  if (args.size() < 2) { out << kRecordUsage; return 2; }
  std::vector<BusPlan> plans;
  std::vector<std::string> names;
  if (!parse_plans(std::span(args).subspan(1), plans, names, out, kRecordUsage)) return 2;
  std::vector<CanBus> buses;
  if (!open_all(names, buses, out)) return 2;
  Intruders in{std::vector<bool>(buses.size(), false)};
  if (!listen_before_send(buses, names, in, timing.pre_listen, out)) return 3;

  // 기록을 덮어쓰지 않는다(O_EXCL).
  const int file = ::open(args[0].c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
  if (file < 0) { out << args[0] << " 만들기 실패(덮어쓰지 않는다): " << os_error(errno) << "\n"; return 2; }
  struct Closer { int fd; ~Closer() { ::close(fd); } } closer{file};

  struct Joint {
    size_t bus; uint8_t id;
    bool seen{false}; double start{}, now{}, min{}, max{}; uint8_t mode{}, fault{};
    Clock::time_point last{};
    bool was_silent{false};
  };
  std::vector<Joint> joints;
  for (size_t b = 0; b < plans.size(); ++b)
    for (const uint8_t id : plans[b].motors) joints.push_back({b, id});
  const auto label_of = [&](const Joint& j) { return names[j.bus] + ":" + std::to_string(j.id); };

  {
    char when[32];
    const std::time_t t = std::time(nullptr);
    std::tm local{};
    std::strftime(when, sizeof(when), "%Y-%m-%d %H:%M:%S", localtime_r(&t, &local));
    std::string head = std::string("# joint_record 시작 ") + when + "\n# 배치:";
    for (size_t i = 1; i < args.size(); ++i) head += " " + args[i];
    head += "\n# 각도는 rad, 모터 보고값 그대로(영점·부호 보정 없음). '-'는 무응답\n번호\t경과초\t이름표";
    for (const Joint& j : joints) head += "\t" + label_of(j);
    write_synced(file, head + "\n", out);
  }

  out << "모터 " << joints.size() << "개. 모터마다 " << timing.poll_period.count()
      << " ms에 한 번 정지 프레임(유형 4)을 보내 각도를 읽는다. 토크를 켜지 않는다.\n"
      << "관절을 하나씩 양 끝까지 손으로 움직인다. 화면의 [최소 ~ 최대]가 넓어진다.\n"
      << "Enter: 끝내고 한계를 저장 / 글자 + Enter: 그 순간을 이름표와 함께 기록 / (q + Enter도 끝)\n"
      << "Ctrl+C로 끝내면 한계 표가 저장되지 않는다\n";

  const auto start = Clock::now();
  const auto fresh = [&](const Joint& j, Clock::time_point now) { return j.seen && now - j.last <= timing.display_period; };
  int records = 0;
  const auto record = [&](std::string label) {
    std::replace(label.begin(), label.end(), '\t', ' ');  // 파일은 탭 구분이다
    const auto now = Clock::now();
    std::string line = std::to_string(++records) + "\t" +
                       num("%.3f", std::chrono::duration<double>(now - start).count()) + "\t" + label;
    for (const Joint& j : joints) line += "\t" + (fresh(j, now) ? num("%.3f", j.now) : std::string("-"));
    write_synced(file, line + "\n", out);
    out << "기록 " << records << ": " << label << "\n";
  };
  size_t name_width = 0;
  for (const auto& n : names) name_width = std::max(name_width, n.size());
  const auto bus_name = [&](size_t b) { return names[b] + std::string(name_width - names[b].size(), ' '); };
  const auto abnormal = [](const Joint& j) { return j.mode != 0 || j.fault != 0; };
  const auto state = [](const Joint& j) {
    static constexpr const char* kModes[4] = {"Reset", "Cali", "Motor", "3(매뉴얼에 없음)"};
    return std::string("모드 ") + kModes[j.mode & 3] + " 고장 " + hex(j.fault, 2);
  };
  // 시작 때 한 번, 모터마다 한 줄: 시작 각도와 모드·고장. 사람이 시작 상태를 확인한다.
  const auto show_start = [&] {
    out << "시작 상태(모터별 시작 각도):\n";
    std::string silent;
    for (Joint& j : joints) {
      char cell[32];
      std::snprintf(cell, sizeof(cell), "%3d: ", j.id);
      out << bus_name(j.bus) << "  " << cell;
      if (!j.seen) {
        j.was_silent = true;
        silent += " " + label_of(j);
        out << "무응답 !!\n";
        continue;
      }
      out << num("%+7.3f", j.start) << "  " << state(j) << (abnormal(j) ? "  !!" : "") << "\n";
    }
    if (!silent.empty()) out << "!! 응답 없는 모터:" << silent << "\n";
  };
  // 0.5초마다 버스(다리)마다 한 줄: 지금 각도 [최소 ~ 최대]. 칸 폭을 고정해 줄이 흔들리지 않게 한다.
  // 모드·고장은 정상이 아닐 때만 줄 끝에 붙인다.
  const auto display = [&](Clock::time_point now) {
    for (size_t b = 0; b < names.size(); ++b) {
      std::string line = bus_name(b), alarms;
      for (Joint& j : joints) {
        if (j.bus != b) continue;
        char cell[64];
        if (fresh(j, now)) {
          std::snprintf(cell, sizeof(cell), "%3d: %+7.3f [%+7.3f ~ %+7.3f]", j.id, j.now, j.min, j.max);
          if (abnormal(j)) alarms += "  !! " + std::to_string(j.id) + ": " + state(j);
        } else {
          j.was_silent = true;
          std::snprintf(cell, sizeof(cell), "%3d: 무응답%21s", j.id, "");  // "무응답"은 화면 6칸. 다른 칸과 폭을 맞춘다
        }
        line += std::string("  ") + cell;
      }
      out << line << alarms << "\n";
    }
  };

  // 모터마다 poll_period에 한 번. 몰아 보내지 않도록 모터 사이를 고르게 띄운다.
  const Clock::duration step =
      std::chrono::duration_cast<Clock::duration>(timing.poll_period) / static_cast<Clock::rep>(joints.size());
  auto next_send = start;
  auto next_display = start + timing.display_period;
  auto next_checkpoint = start + timing.checkpoint_period;
  bool started = false, limits_changed = false;
  size_t next_joint = 0;
  uint64_t send_failed = 0, shown_failed = 0;
  int last_send_errno = 0;
  std::string pending;
  for (bool done = false; !done && !in.any;) {
    const auto now = Clock::now();
    if (now >= next_send) {
      const Joint& j = joints[next_joint];
      if (!request_feedback(buses[j.bus], j.id)) { ++send_failed; last_send_errno = buses[j.bus].stats().last_errno; }
      next_joint = (next_joint + 1) % joints.size();
      next_send = std::max(next_send, now) + step;  // 밀렸을 때 따라잡으려고 몰아 보내지 않는다
    }
    sweep(buses, names, in, out, [&](size_t b, const rs::Frame& f) {
      rs::Feedback fb;
      // 위치 범위(±12.57 rad)는 RS03·RS04가 같다. 모델은 속도·토크 환산에만 쓰이고 그 값은 쓰지 않는다.
      if (rs::decode_feedback(f, rs::Model::RS04, fb) != rs::DecodeStatus::Ok) return;
      for (Joint& j : joints) {
        if (j.bus != b || j.id != fb.motor_id) continue;
        if (!j.seen) j.start = j.min = j.max = fb.position;
        limits_changed = limits_changed || !j.seen || fb.position < j.min || fb.position > j.max;
        j.seen = true;
        j.now = fb.position;
        j.min = std::min(j.min, fb.position);
        j.max = std::max(j.max, fb.position);
        j.mode = fb.mode;
        j.fault = fb.fault_bits;
        j.last = Clock::now();
      }
    });
    if (in.any) break;
    // 첫 응답을 다 받았거나 화면 주기 두 번(1초)이 지나면 시작 상태를 낸다. 그 뒤로 화면 묶음을 낸다.
    if (!started && (std::all_of(joints.begin(), joints.end(), [](const Joint& j) { return j.seen; }) ||
                     now - start >= 2 * timing.display_period)) {
      show_start();
      started = true;
    }
    if (started && now >= next_display) {
      display(now);
      if (send_failed > shown_failed)
        out << "송신 실패 누계 " << send_failed << " (마지막: " << os_error(last_send_errno) << ")\n";
      shown_failed = send_failed;
      next_display = now + timing.display_period;
    }
    // 전원이 갑자기 끊겨도 한계가 남도록, 바뀐 것이 있으면 중간 저장한다. 화면에는 내지 않는다.
    if (now >= next_checkpoint) {
      if (limits_changed) {
        std::string block = "# 중간 저장 경과 " + num("%.1f", std::chrono::duration<double>(now - start).count()) +
                            "초 (모터, 최소, 최대 rad)\n";
        for (const Joint& j : joints)
          block += "# " + label_of(j) + "\t" + (j.seen ? num("%+.3f", j.min) + "\t" + num("%+.3f", j.max) : "-\t-") + "\n";
        write_synced(file, block, out);
        limits_changed = false;
      }
      next_checkpoint = now + timing.checkpoint_period;
    }
    // 입력을 기다리는 1 ms가 루프의 쉼이다. 실시간 경로가 아니다.
    pollfd p{input_fd, POLLIN, 0};
    if (::poll(&p, 1, 1) <= 0) continue;
    char buf[256];
    const ssize_t n = ::read(input_fd, buf, sizeof(buf));
    if (n <= 0) break;  // 입력 끝. Enter 없이 남은 글자는 기록하지 않는다
    pending.append(buf, static_cast<size_t>(n));
    for (size_t nl; !done && (nl = pending.find('\n')) != std::string::npos;) {
      std::string line = pending.substr(0, nl);
      pending.erase(0, nl + 1);
      if (!line.empty() && line.back() == '\r') line.pop_back();
      if (line.empty() || line == "q") done = true;  // 빈 Enter = 끝내고 한계를 저장
      else record(std::move(line));
    }
  }
  if (in.any) out << "멈춘다\n";

  // 끝: 사람이 양 끝까지 움직였다면 최소·최대가 기계 한계다(CAL-01). 다른 프로세스 감지로 멈춰도 낸다.
  const auto end = Clock::now();
  std::string summary = "한계(이번 실행의 최소·최대)\n버스\t모터\t시작\t최소\t최대\t범위(rad)\t범위(도)\n";
  std::string silent;
  for (Joint& j : joints) {
    if (!fresh(j, end)) j.was_silent = true;
    summary += names[j.bus] + "\t" + std::to_string(j.id) + "\t";
    summary += j.seen ? num("%+.3f", j.start) + "\t" + num("%+.3f", j.min) + "\t" + num("%+.3f", j.max) + "\t" +
                            num("%.3f", j.max - j.min) + "\t" + num("%.1f", (j.max - j.min) * 180.0 / std::numbers::pi)
                      : std::string("-\t-\t-\t-\t-\t피드백 없음");
    summary += "\n";
    if (j.was_silent) silent += " " + label_of(j);
  }
  summary += "기록 " + std::to_string(records) + "개, 무응답이 있던 모터:" + (silent.empty() ? " 없음" : silent) +
             ", 송신 실패 " + std::to_string(send_failed) + "\n";
  out << summary;
  write_synced(file, summary, out);
  for (size_t b = 0; b < buses.size(); ++b) print_bus_errors(out, names[b], buses[b].stats(), 0);
  if (in.any) return 3;
  return silent.empty() && send_failed == 0 ? 0 : 1;
}

}  // namespace quad_hardware::tools
