#pragma once

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "quad_hardware/iahrs.hpp"

// 시험용 가짜 IMU. 가상 터미널(pty) 한 쌍의 주인 쪽을 시험이 쥐고, 수신기는 종 쪽 경로를 연다.
// 수신기 시험과 플러그인 시험이 같이 쓴다.
namespace fake {

// 안전: 실제 IMU(/dev/iahrs, /dev/ttyUSB* 등)를 열면 장치 설정을 바꿀 수 있다. pty가 아니면 시험을 바로 끝낸다.
inline const std::string& only_pts(const std::string& path) {
  if (std::string_view(path).substr(0, 9) != "/dev/pts/") {
    std::fprintf(stderr, "pty가 아닌 IMU 장치 %s: 시험 중단\n", path.c_str());
    std::abort();
  }
  return path;
}

// 시각, 온도, 가속도 g, 각속도 deg/s, 전역 가속도, 사원수 w x y z, 전역 속도(test_iahrs.cpp와 같은 꼴).
// 가속도 x를 시각/1000 g로 두어, 한 표본의 값이 서로 어긋났는지(찢어진 읽기) 볼 수 있다.
inline std::string imu_record(int time_ms, const char* quat = "0.5,0.1,0.2,0.3") {
  return std::to_string(time_ms) + ",25.5," + std::to_string(time_ms / 1000.0) + ",0.5,1,180,0,-90,0.1,0.2,0.3," +
         quat + ",4,5,6\r\n";
}

// 접속 한 번에 수신기가 보내야 하는 바이트 전부
inline std::string connect_bytes() {
  std::string s;
  for (const auto c : quad_hardware::iahrs::kConnectCommands) (s += c) += '\n';
  return s;
}

// 수신기가 보낸 바이트가 접속 명령뿐인가: 접속마다 첫 명령부터 순서대로, 줄 단위로.
// 멈춤으로 접속 도중에 끊긴 묶음은 앞부분만 있어도 된다.
inline bool only_connect_commands(const std::string& got) {
  const auto& commands = quad_hardware::iahrs::kConnectCommands;
  std::size_t next = 0;
  for (std::size_t start = 0; start < got.size();) {
    const std::size_t end = got.find('\n', start);
    if (end == std::string::npos) return false;
    const std::string_view line(got.data() + start, end - start);
    if (line == commands[0]) next = 1;
    else if (next < commands.size() && line == commands[next]) ++next;
    else return false;
    start = end + 1;
  }
  return true;
}

class FakeImu {
 public:
  FakeImu() {
    master_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (master_ < 0 || ::grantpt(master_) != 0 || ::unlockpt(master_) != 0) return;
    path_ = only_pts(::ptsname(master_));
    // 종 쪽 하나를 쥐어 둔다. 수신기가 닫았다 열어도 주인 쪽 읽기가 EIO가 되지 않고, termios를 읽을 수 있다.
    slave_ = ::open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    termios t{};
    if (slave_ < 0 || ::tcgetattr(slave_, &t) != 0) return;
    ::cfmakeraw(&t);  // 수신기가 설정하기 전에 보낸 바이트가 에코로 되돌아오지 않게 한다
    ::tcsetattr(slave_, TCSANOW, &t);
  }
  ~FakeImu() { close(); }
  FakeImu(const FakeImu&) = delete;
  FakeImu& operator=(const FakeImu&) = delete;

  bool ok() const { return slave_ >= 0; }
  const std::string& path() const { return path_; }
  int slave() const { return slave_; }

  bool send(const std::string& bytes) const {
    return ::write(master_, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size());
  }
  // 지금까지 수신기가 보낸 바이트 전부
  std::string received() {
    std::lock_guard lock(mutex_);
    read_master();
    return received_;
  }

  // 실제 장치처럼 스스로 낸다: sd=0x1AF를 받고 start_delay가 지난 뒤부터 4 ms(250 Hz)마다
  // 장치 시각 + record_tail 레코드. sd=0을 받으면 멈추고 다음 sd=0x1AF부터 다시 센다.
  // 실기체는 출력 시작에 약 2초 걸리고, 포트를 닫아도 계속 낸다(2026-12-21).
  void run_device(std::chrono::milliseconds start_delay, std::string record_tail) {
    set_device(start_delay, std::move(record_tail));
    device_ = std::thread([this] {
      using Clock = std::chrono::steady_clock;
      std::optional<Clock::time_point> start;
      std::size_t scanned = 0;
      for (int t = 1000; !stop_; t += 4) {
        {
          std::lock_guard lock(mutex_);
          read_master();
          for (std::size_t nl; (nl = received_.find('\n', scanned)) != std::string::npos; scanned = nl + 1) {
            const std::string_view line(received_.data() + scanned, nl - scanned);
            if (line == "sd=0") start.reset();
            else if (line == "sd=0x1AF") start = Clock::now() + start_delay_;
          }
          if (start && Clock::now() >= *start) send(std::to_string(t) + record_tail_ + "\r\n");  // 버퍼가 차면 버린다
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
      }
    });
  }
  // 다음 sd=0x1AF부터의 시작 지연과, 지금부터 낼 레코드
  void set_device(std::chrono::milliseconds start_delay, std::string record_tail) {
    std::lock_guard lock(mutex_);
    start_delay_ = start_delay;
    record_tail_ = std::move(record_tail);
  }

  // 장치가 사라진 것처럼. 열린 종 쪽은 끊김(POLLHUP)을 본다.
  void close() {
    stop_ = true;
    if (device_.joinable()) device_.join();
    std::lock_guard lock(mutex_);
    read_master();
    for (int* fd : {&slave_, &master_})
      if (*fd >= 0) ::close(std::exchange(*fd, -1));
  }

 private:
  void read_master() {  // mutex_를 쥐고 부른다
    char b[256];
    for (ssize_t n; master_ >= 0 && (n = ::read(master_, b, sizeof(b))) > 0;) received_.append(b, static_cast<size_t>(n));
  }

  int master_{-1}, slave_{-1};
  std::string path_;
  std::mutex mutex_;
  std::string received_, record_tail_;
  std::chrono::milliseconds start_delay_{};
  std::atomic<bool> stop_{false};
  std::thread device_;
};

}  // namespace fake
