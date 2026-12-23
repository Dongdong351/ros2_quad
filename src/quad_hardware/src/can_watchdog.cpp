#include "quad_hardware/can_watchdog.hpp"

#include <algorithm>
#include <cstring>
#include <thread>

namespace quad_hardware::tools {
namespace {
namespace rs = robstride;

constexpr int kMaxFramesPerStep = 512;  // 버스 하나에 초당 약 3000프레임. 10 ms면 30개다

constexpr const char* kUsage =
    "사용법: can_watchdog <인터페이스>...\n"
    "  예: can_watchdog can2 can3 can4 can5\n"
    "  제어 프로세스가 모터를 돌리다 100 ms 넘게 조용해지면, 그 버스에 제어 프로세스가 보냈던 댐핑(kp 0)을 대신 보낸다.\n"
    "  옵션 없음. 인터페이스는 한 번씩만. 종료 코드: 0 신호로 끝남, 2 사용법·열기 실패\n";

uint16_t be16(const rs::Frame& f, int i) { return static_cast<uint16_t>((f.data[i] << 8) | f.data[i + 1]); }

// 규칙 3. 속도·토크의 0은 두 모델 모두 0x8000이다(범위가 0을 가운데로 대칭, robstride.cpp to_u16).
bool is_damping(const rs::Frame& f) {
  return f.len == 8 && rs::comm_type(f.id) == rs::CommType::OperationControl && be16(f, 4) == 0 && be16(f, 6) != 0 &&
         be16(f, 2) == 0x8000 && ((f.id >> 8) & 0xFFFF) == 0x8000;
}

long long ms(CanWatchdog::Clock::duration d) {
  return std::chrono::duration_cast<std::chrono::milliseconds>(d).count();
}

}  // namespace

CanWatchdog::CanWatchdog(std::ostream& out, const WatchdogTiming& timing) : out_(out), timing_(timing) {}

bool CanWatchdog::open(const std::vector<std::string>& interfaces) {
  buses_.clear();
  buses_.resize(interfaces.size());
  for (size_t i = 0; i < interfaces.size(); ++i) {
    buses_[i].name = interfaces[i];
    if (const int err = buses_[i].can.open(interfaces[i].c_str()); err != 0) {
      out_ << interfaces[i] << " 열기 실패: " << std::strerror(err) << ", errno " << err << "\n";
      return false;
    }
  }
  return true;
}

void CanWatchdog::on_host_frame(Bus& b, const rs::Frame& f, Clock::time_point now) {
  b.last_host = now;
  const rs::CommType type = rs::comm_type(f.id);
  if (type == rs::CommType::Stop) {  // 규칙 5
    if (b.armed)
      out_ << "[" << b.name << "] 무장 해제: 제어 프로세스가 정지(유형 4)를 보냈다"
           << (b.taking_over ? ". 대신 보내기를 멈춘다" : "") << "\n";
    b.armed = b.taking_over = b.in_run = false;
    return;
  }
  if (type != rs::CommType::OperationControl) return;
  if (is_damping(f)) b.templates[f.id & 0xFF] = f;  // 규칙 3
  if (!b.in_run || now - b.last_op > timing_.arm_gap) b.run_start = now;  // 규칙 4
  b.in_run = true;
  b.last_op = now;
  if (!b.armed && now - b.run_start >= timing_.arm_time) {
    b.armed = true;
    out_ << "[" << b.name << "] 무장: 제어 프로세스가 모터를 돌리고 있다. 댐핑 템플릿이 있는 모터:";
    int n = 0;
    for (size_t id = 0; id < b.templates.size(); ++id)
      if (b.templates[id]) { out_ << " " << id; ++n; }
    out_ << (n == 0 ? " 없음" : "") << "\n";
  }
}

void CanWatchdog::step(Clock::time_point now) {
  for (Bus& b : buses_) {
    // 규칙 1: 먼저 비운다. 오류 프레임·잘못된 프레임은 CanBus 통계에만 남는다. 소켓 오류면 이 step은 그만 읽는다.
    rs::Frame f;
    for (int n = 0; n < kMaxFramesPerStep; ++n) {
      const RxStatus s = b.can.receive(f);
      if (s == RxStatus::Empty || s == RxStatus::SocketError) break;
      if (s == RxStatus::Frame && rs::is_host_command(f.id)) on_host_frame(b, f, now);  // 규칙 2
    }

    const Clock::duration silent = now - b.last_host;
    if (b.armed && silent > timing_.silence) {  // 규칙 6
      if (!b.taking_over) {
        const auto n = std::count_if(b.templates.begin(), b.templates.end(), [](const auto& t) { return t.has_value(); });
        out_ << "[" << b.name << "] 대신 보내기 시작: 제어 프로세스가 " << ms(silent) << " ms 조용하다. 댐핑 모터 " << n
             << "개\n";
        b.taking_over = true;
      }
      // 불변식: 보내는 것은 저장한 템플릿(제어 프로세스가 보낸 kp 0 유형 1)뿐이다. 실패는 CanBus가 센다.
      for (const auto& t : b.templates)
        if (t) b.can.send(*t);
    } else if (b.taking_over) {
      out_ << "[" << b.name << "] 대신 보내기 멈춤: 제어 프로세스의 명령이 다시 보인다\n";
      b.taking_over = false;
    }
  }
}

int can_watchdog(const std::vector<std::string>& args, std::ostream& out, const volatile std::sig_atomic_t& stop,
                 const WatchdogTiming& timing) {
  if (args.empty()) { out << kUsage; return 2; }
  for (const auto& a : args)
    // 같은 버스를 두 소켓으로 열면 내가 보낸 것을 호스트 명령으로 본다.
    if (a.empty() || a[0] == '-' || std::count(args.begin(), args.end(), a) > 1) {
      out << "인자 오류: " << a << "\n" << kUsage;
      return 2;
    }
  CanWatchdog watchdog(out, timing);
  if (!watchdog.open(args)) return 2;

  out << "감시 시작:";
  for (const auto& a : args) out << " " << a;
  out << ". 무장하기 전에는 아무것도 보내지 않는다\n";
  while (!stop) {
    watchdog.step(CanWatchdog::Clock::now());
    std::this_thread::sleep_for(timing.period);  // 실시간 경로가 아니다. CPU를 태우지 않는다
  }
  out << "신호를 받아 끝낸다. 아무것도 보내지 않는다\n";
  return 0;
}

}  // namespace quad_hardware::tools
