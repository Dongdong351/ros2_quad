#pragma once

#include <linux/can.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <vector>

// 시험용 가짜 모터. vcan 하나에 raw 소켓 하나와 스레드 하나. 플러그인 시험과 수명주기 시험이 같이 쓴다.
// 응답 규칙(매뉴얼 4.1): 유형 1·3·4·18 → 유형 2 피드백, 유형 17 → 유형 17 응답.
namespace fake {

using Clock = std::chrono::steady_clock;

// 안전: 실제 모터 버스(can2~can6)를 열면 모터가 움직일 수 있다. vcan이 아니면 시험을 바로 끝낸다.
inline const std::string& only_vcan(const std::string& name) {
  if (std::string_view(name).substr(0, 4) != "vcan") {
    std::fprintf(stderr, "vcan이 아닌 인터페이스 %s: 시험 중단\n", name.c_str());
    std::abort();
  }
  return name;
}

inline can_frame ext(uint32_t id, std::array<uint8_t, 8> data = {}) {
  can_frame cf{};
  cf.can_id = id | CAN_EFF_FLAG;
  cf.len = 8;
  std::memcpy(cf.data, data.data(), 8);
  return cf;
}

// 모터 하나의 상태와 행동. 피드백 값은 원시 16비트 그대로다(위치·속도·토크는 0x8000이 0).
struct Motor {
  bool reply{true};  // false면 아무것에도 응답하지 않는다
  uint16_t position{0x8000}, velocity{0x8000}, torque{0x8000}, temperature{250};  // 온도 °C × 10
  uint8_t mode{2}, fault{0};  // 2 Motor, 고장 6비트
  uint32_t can_timeout{20000};
  uint8_t read_status{0};     // 유형 17 응답 ID bit 23~16. 0 성공, 1 실패
  bool enable_works{true};    // false면 유형 3을 받아도 모드가 그대로다
  bool stop_works{true};      // false면 유형 4를 받아도 모드가 그대로다
  uint8_t fault_on_enable{0};  // 0이 아니면 유형 3을 받을 때 이 고장 6비트가 선다
  uint32_t report_faults{0}, report_warnings{0};  // 둘 중 하나라도 0이 아니면 유형 4 응답 뒤에 유형 21을 낸다
};

// 모터 id → 호스트. ID: 유형 2, bit 23~22 모드, 21~16 고장, 15~8 모터 id, 7~0 호스트(0xFD).
inline can_frame feedback_frame(uint8_t id, const Motor& m) {
  const uint32_t can_id = (2u << 24) | (uint32_t(m.mode & 0x3) << 22) | (uint32_t(m.fault & 0x3F) << 16) |
                          (uint32_t(id) << 8) | 0xFD;
  return ext(can_id, {uint8_t(m.position >> 8), uint8_t(m.position), uint8_t(m.velocity >> 8), uint8_t(m.velocity),
                      uint8_t(m.torque >> 8), uint8_t(m.torque), uint8_t(m.temperature >> 8), uint8_t(m.temperature)});
}

// 유형 21. 고장 Byte0~3, 경고 Byte4~7, 리틀엔디언.
inline can_frame fault_report_frame(uint8_t id, uint32_t faults, uint32_t warnings) {
  return ext((21u << 24) | (uint32_t(id) << 8) | 0xFD,
             {uint8_t(faults), uint8_t(faults >> 8), uint8_t(faults >> 16), uint8_t(faults >> 24), uint8_t(warnings),
              uint8_t(warnings >> 8), uint8_t(warnings >> 16), uint8_t(warnings >> 24)});
}

// 유형 17 응답. ID bit 23~16 상태, 15~8 모터 id. 데이터: 인덱스 Byte0~1, 값 Byte4~7, 리틀엔디언.
inline can_frame param_reply_frame(uint8_t id, uint8_t status, uint16_t index, uint32_t value) {
  return ext((17u << 24) | (uint32_t(status) << 16) | (uint32_t(id) << 8) | 0xFD,
             {uint8_t(index), uint8_t(index >> 8), 0, 0, uint8_t(value), uint8_t(value >> 8), uint8_t(value >> 16),
              uint8_t(value >> 24)});
}

struct Received { can_frame cf; Clock::time_point at; };

// 이 버스에 온 프레임은 모두 순서·시각과 함께 기록한다. 자기 소켓이 보낸 것은 자기에게 돌아오지 않으므로
// 기록에는 남이 보낸 프레임만 남는다.
// 안전 고정: 유형 3을 받았을 때, 그 모터가 그 전에 정지(모드 0, 고장 0), run_mode(고장 0), canTimeout(상태 0,
// 값 = expected_can_timeout) 응답을 모두 정상으로 보냈고 유형 21 고장을 낸 적이 없는지 본다. 아니면 bad_enables에 남긴다.
class FakeMotors {
 public:
  FakeMotors(const std::string& bus, std::map<uint8_t, Motor> motors, uint32_t expected_can_timeout = 20000)
      : motors_(std::move(motors)), expected_can_timeout_(expected_can_timeout) {
    fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    timeval tv{0, 1000};
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = static_cast<int>(if_nametoindex(only_vcan(bus).c_str()));
    if (fd_ < 0 || addr.can_ifindex <= 0 || ::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
      if (fd_ >= 0) ::close(fd_);
      fd_ = -1;
      return;
    }
    thread_ = std::thread([this] { loop(); });
  }
  ~FakeMotors() {
    stop();
    if (fd_ >= 0) ::close(fd_);
  }
  FakeMotors(const FakeMotors&) = delete;
  FakeMotors& operator=(const FakeMotors&) = delete;

  bool ok() const { return fd_ >= 0; }
  void stop() {
    done_ = true;
    if (thread_.joinable()) thread_.join();
  }
  // 응답 전에 이만큼 쉰다. 그동안 온 요청은 소켓에 쌓이므로 응답이 뒤따르는 요청보다 늦게 나간다
  // (실기체 USB-CAN의 왕복 지연을 흉내 낸다).
  void set_reply_delay(std::chrono::microseconds delay) { reply_delay_us_ = delay.count(); }
  void set(uint8_t id, const Motor& m) {
    std::lock_guard lock(mutex_);
    motors_[id] = m;
  }
  Motor get(uint8_t id) {
    std::lock_guard lock(mutex_);
    return motors_[id];
  }
  // 모터 쪽에서 아무 프레임이나 낸다(유형 21, 오류 프레임, 남의 id, 호스트 명령 등). 성공이면 0, 실패면 errno.
  int send(const can_frame& cf) {
    if ((cf.can_id & CAN_EFF_FLAG) && ((cf.can_id & CAN_EFF_MASK) >> 24) == 21 && fault_bytes(cf)) {
      std::lock_guard lock(mutex_);
      faulted_.insert((cf.can_id >> 8) & 0xFF);
    }
    return ::write(fd_, &cf, sizeof(cf)) == static_cast<ssize_t>(sizeof(cf)) ? 0 : errno;
  }
  std::vector<Received> received() {
    std::lock_guard lock(mutex_);
    return received_;
  }
  std::vector<can_frame> frames() {
    std::vector<can_frame> out;
    for (const auto& r : received()) out.push_back(r.cf);
    return out;
  }
  std::size_t replies() const { return replies_; }
  std::vector<uint8_t> bad_enables() {
    std::lock_guard lock(mutex_);
    return bad_enables_;
  }

 private:
  static void mark(std::set<uint8_t>& s, uint8_t motor, bool good) {
    if (good) s.insert(motor);
    else s.erase(motor);
  }
  static bool fault_bytes(const can_frame& cf) { return cf.data[0] | cf.data[1] | cf.data[2] | cf.data[3]; }

  void loop() {
    while (!done_) {
      can_frame cf{};
      if (::read(fd_, &cf, sizeof(cf)) != static_cast<ssize_t>(sizeof(cf))) continue;
      std::lock_guard lock(mutex_);
      received_.push_back({cf, Clock::now()});
      const uint32_t id = cf.can_id & CAN_EFF_MASK;
      if (!(cf.can_id & CAN_EFF_FLAG)) continue;
      const auto it = motors_.find(id & 0xFF);
      if (it == motors_.end()) continue;
      const uint8_t motor = it->first;
      Motor& m = it->second;
      const uint32_t type = id >> 24;
      const uint16_t index = uint16_t(cf.data[0] | (cf.data[1] << 8));
      if (type == 3) {
        if (!(stop_ok_.count(motor) && run_mode_ok_.count(motor) && can_timeout_ok_.count(motor)) ||
            faulted_.count(motor))
          bad_enables_.push_back(motor);
        if (m.enable_works) m.mode = 2;
        if (m.fault_on_enable) m.fault = m.fault_on_enable;
      }
      if (type == 4 && m.stop_works) m.mode = 0;
      if (!m.reply) continue;
      can_frame out{};
      if (type == 1 || type == 3 || type == 4 || (type == 18 && index == 0x7005)) {
        out = feedback_frame(motor, m);
        if (type == 4) mark(stop_ok_, motor, m.mode == 0 && m.fault == 0);
        if (type == 18) mark(run_mode_ok_, motor, m.fault == 0);
      } else if (type == 17 && index == 0x7028) {
        out = param_reply_frame(motor, m.read_status, 0x7028, m.can_timeout);
        mark(can_timeout_ok_, motor, m.read_status == 0 && m.can_timeout == expected_can_timeout_);
      } else {
        continue;
      }
      if (const long delay = reply_delay_us_; delay > 0) std::this_thread::sleep_for(std::chrono::microseconds(delay));
      if (::write(fd_, &out, sizeof(out)) == static_cast<ssize_t>(sizeof(out))) ++replies_;
      if (type == 4 && (m.report_faults || m.report_warnings)) {
        const can_frame report = fault_report_frame(motor, m.report_faults, m.report_warnings);
        if (m.report_faults) faulted_.insert(motor);
        std::ignore = ::write(fd_, &report, sizeof(report));
      }
    }
  }

  int fd_{-1};
  std::map<uint8_t, Motor> motors_;
  uint32_t expected_can_timeout_;
  std::atomic<bool> done_{false};
  std::atomic<std::size_t> replies_{0};
  std::atomic<long> reply_delay_us_{0};
  std::mutex mutex_;
  std::vector<Received> received_;
  std::set<uint8_t> stop_ok_, run_mode_ok_, can_timeout_ok_, faulted_;
  std::vector<uint8_t> bad_enables_;
  std::thread thread_;
};

}  // namespace fake
