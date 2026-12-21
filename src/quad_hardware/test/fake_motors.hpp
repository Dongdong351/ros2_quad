#pragma once

#include <linux/can.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

// 시험용 가짜 모터. vcan 하나에 raw 소켓 하나와 스레드 하나. 플러그인 시험과 다음 작업(수명주기 시험)이 같이 쓴다.
namespace fake {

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

// 유형 2에 싣는 값. 원시 16비트 그대로다(위치·속도·토크는 0x8000이 0). 시험이 decode_feedback으로 기대값을 만든다.
struct Motor {
  bool reply{true};  // false면 침묵
  uint16_t position{0x8000}, velocity{0x8000}, torque{0x8000}, temperature{250};  // 온도 °C × 10
  uint8_t mode{2}, fault{0};  // 2 Motor, 고장 6비트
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

// 유형 1을 받으면 그 모터의 값으로 유형 2를 돌려준다. 이 버스에 온 프레임은 모두 기록한다.
// 자기 소켓이 보낸 것은 자기에게 돌아오지 않으므로 기록에는 남이 보낸 프레임만 남는다.
class FakeMotors {
 public:
  FakeMotors(const std::string& bus, std::map<uint8_t, Motor> motors) : motors_(std::move(motors)) {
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
  void set(uint8_t id, const Motor& m) {
    std::lock_guard lock(mutex_);
    motors_[id] = m;
  }
  // 모터 쪽에서 아무 프레임이나 낸다(유형 21, 오류 프레임, 남의 id 등). 성공이면 0, 실패면 errno.
  int send(const can_frame& cf) {
    return ::write(fd_, &cf, sizeof(cf)) == static_cast<ssize_t>(sizeof(cf)) ? 0 : errno;
  }
  std::vector<can_frame> received() {
    std::lock_guard lock(mutex_);
    return received_;
  }
  std::size_t replies() const { return replies_; }

 private:
  void loop() {
    while (!done_) {
      can_frame cf{};
      if (::read(fd_, &cf, sizeof(cf)) != static_cast<ssize_t>(sizeof(cf))) continue;
      std::lock_guard lock(mutex_);
      received_.push_back(cf);
      const uint32_t id = cf.can_id & CAN_EFF_MASK;
      if (!(cf.can_id & CAN_EFF_FLAG) || (id >> 24) != 1) continue;
      const auto it = motors_.find(id & 0xFF);
      if (it == motors_.end() || !it->second.reply) continue;
      if (send(feedback_frame(it->first, it->second)) == 0) ++replies_;
    }
  }

  int fd_{-1};
  std::map<uint8_t, Motor> motors_;
  std::atomic<bool> done_{false};
  std::atomic<std::size_t> replies_{0};
  std::mutex mutex_;
  std::vector<can_frame> received_;
  std::thread thread_;
};

}  // namespace fake
