#include "quad_hardware/imu_reader.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <string_view>

namespace quad_hardware {

void ImuReader::start(const std::string& device) {
  stop();  // DESIGN 14.1: 이전 실행의 스레드를 남기지 않는다
  stop_ = false;
  last_log_.reset();
  {
    std::lock_guard lock(sample_mutex_);
    has_sample_ = false;
  }
  thread_ = std::thread([this, device] { run(device); });
}

void ImuReader::stop() {
  {
    std::lock_guard lock(stop_mutex_);
    stop_ = true;
  }
  stop_cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

bool ImuReader::latest(iahrs::Sample& sample, Clock::time_point& received) noexcept {
  std::unique_lock lock(sample_mutex_, std::try_to_lock);
  if (!lock.owns_lock() || !has_sample_) return false;
  sample = sample_;
  received = received_;
  return true;
}

bool ImuReader::sleep_for(Clock::duration d) {
  std::unique_lock lock(stop_mutex_);
  return !stop_cv_.wait_for(lock, d, [this] { return stop_.load(); });
}

// IMU-06: 끊기면 닫고 kRetryInterval 뒤 다시 연다. 실패 로그는 다시 붙을 때까지 한 번만.
void ImuReader::run(const std::string& device) {
  while (!stop_) {
    std::string why;
    const int fd = connect(device, why);
    if (fd >= 0) {
      stats_.connects.fetch_add(1);
      stats_.connected = true;
      why = receive(fd, device);
      stats_.connected = false;
      ::close(fd);
    } else if (!why.empty()) {
      stats_.connect_failures.fetch_add(1);
    }
    if (stop_) break;
    if (last_log_ != false && log_) log_(false, "IMU " + device + ": " + why + ". 1초마다 다시 연결한다");
    last_log_ = false;
    if (!sleep_for(kRetryInterval)) break;
  }
}

// 열고 921600 8-N-1 raw로 맞춘 뒤 접속 명령을 보낸다. 멈춤 요청이나 실패면 -1(멈춤이면 why는 비어 있다).
int ImuReader::connect(const std::string& device, std::string& why) {
  const int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    why = std::string("열 수 없다: ") + std::strerror(errno);
    return -1;
  }
  const auto fail = [&](const char* what) {
    why = std::string(what) + ": " + std::strerror(errno);
    ::close(fd);
    return -1;
  };
  const auto stopped = [&] {
    ::close(fd);
    return -1;
  };
  termios t{};
  if (::tcgetattr(fd, &t) != 0) return fail("시리얼 설정을 읽을 수 없다");
  ::cfmakeraw(&t);  // 8비트, 패리티 없음, 에코·줄 편집·XON 없음
  t.c_iflag &= ~(IXOFF | IXANY);
  t.c_cflag &= ~(CSTOPB | CRTSCTS);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cc[VMIN] = 0;
  t.c_cc[VTIME] = 0;
  if (::cfsetispeed(&t, B921600) != 0 || ::cfsetospeed(&t, B921600) != 0 || ::tcsetattr(fd, TCSANOW, &t) != 0)
    return fail("시리얼 설정 실패");

  // IMU-03: IMU에 보내는 바이트는 이것뿐이다. 이 플러그인의 유일한 시리얼 송신 지점.
  for (const std::string_view command : iahrs::kConnectCommands) {
    const std::string line = std::string(command) + '\n';
    if (::write(fd, line.data(), line.size()) != static_cast<ssize_t>(line.size())) return fail("접속 명령 송신 실패");
    if (!sleep_for(kCommandGap)) return stopped();
  }
  // 명령 응답과 출력이 바뀌는 사이의 바이트를 버린다(Rust의 drain). 줄 중간부터 오면 한 줄이 잘못된 레코드로 세진다.
  if (!sleep_for(kSettle)) return stopped();
  ::tcflush(fd, TCIFLUSH);
  parser_.reset_stream();
  return fd;
}

// 끊길 때까지 읽는다. 끊긴 이유를 돌려준다. 멈춤 요청이면 빈 문자열.
std::string ImuReader::receive(int fd, const std::string& device) {
  constexpr int kPollMs = 50;  // 멈춤 요청에 늦어도 이만큼만 늦게 답한다
  char buffer[1024];
  Clock::time_point last_sample = Clock::now();
  while (!stop_) {
    pollfd p{fd, POLLIN, 0};
    const int ready = ::poll(&p, 1, kPollMs);
    const Clock::time_point now = Clock::now();
    if (ready < 0 && errno != EINTR) return std::string("poll 실패: ") + std::strerror(errno);
    if (ready > 0) {
      if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) return "장치가 끊겼다";
      const ssize_t n = ::read(fd, buffer, sizeof(buffer));
      if (n == 0) return "EOF";
      if (n < 0 && errno != EAGAIN && errno != EINTR) return std::string("읽기 실패: ") + std::strerror(errno);
      if (n > 0 && parser_.feed(buffer, static_cast<size_t>(n)) > 0) {
        {
          std::lock_guard lock(sample_mutex_);
          sample_ = parser_.latest();
          received_ = now;
          has_sample_ = true;
        }
        last_sample = now;
        if (last_log_ != true && log_) log_(true, "IMU " + device + " 수신 시작");
        last_log_ = true;
      }
      stats_.received.store(parser_.received(), std::memory_order_relaxed);
      stats_.malformed.store(parser_.malformed(), std::memory_order_relaxed);
      stats_.missing.store(parser_.missing(), std::memory_order_relaxed);
    }
    // 장치가 붙어 있어도 출력이 멈췄거나 마스크가 풀렸으면(장치 재시작) 다시 접속해 명령을 다시 보낸다.
    if (now - last_sample > kSilenceLimit) return "1초 동안 유효한 레코드가 없다";
  }
  return {};
}

}  // namespace quad_hardware
