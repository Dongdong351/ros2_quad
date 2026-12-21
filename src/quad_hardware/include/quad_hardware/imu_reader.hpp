#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "quad_hardware/iahrs.hpp"

// iAHRS 수신 스레드(DESIGN 14.6). 500 Hz 루프 밖에서 시리얼을 읽고(IMU-01) 최신 표본 하나를 둔다.
// 끊기면 닫고 다시 연결한다(IMU-06). ROS 의존 없음. 로그는 생성자에 준 함수로 낸다.
namespace quad_hardware {

class ImuReader {
 public:
  using Clock = std::chrono::steady_clock;  // RT-07
  // ok가 참이면 수신 시작, 거짓이면 실패. 같은 쪽을 연달아 부르지 않는다(IMU-06). 수신 스레드에서 불린다.
  using Log = std::function<void(bool ok, const std::string& text)>;

  // 명령 사이 20 ms, 마지막 명령 뒤 100 ms 버림, 재접속 2초는 Rust imu/mod.rs가 실기체에서 쓴 값이다.
  // 재접속은 1초로 줄였다(지시). 유효한 레코드가 1초(250 표본) 없으면 끊긴 것으로 본다.
  static constexpr std::chrono::milliseconds kCommandGap{20}, kSettle{100}, kRetryInterval{1000}, kSilenceLimit{1000};

  // 다른 스레드(다음 작업의 /diagnostics)가 읽는다(IMU-07).
  struct Stats {
    std::atomic<uint64_t> received{}, missing{}, malformed{};  // iahrs::Parser의 값
    std::atomic<uint64_t> connects{};          // 열고 접속 명령을 다 보낸 횟수
    std::atomic<uint64_t> connect_failures{};  // 열기·설정·송신 실패
    std::atomic<bool> connected{};
  };

  explicit ImuReader(Log log) : log_(std::move(log)) {}
  ~ImuReader() { stop(); }
  ImuReader(const ImuReader&) = delete;
  ImuReader& operator=(const ImuReader&) = delete;

  // 돌고 있으면 먼저 멈춘다. 장치가 지금 없어도 스레드는 계속 시도한다.
  void start(const std::string& device);
  void stop();

  // 실시간 경로용(IMU-02). try_lock이라 기다리지 않는다. 표본이 없거나 수신 스레드가 쓰는 중이면 false.
  bool latest(iahrs::Sample& sample, Clock::time_point& received) noexcept;
  const Stats& stats() const noexcept { return stats_; }

 private:
  void run(const std::string& device);
  int connect(const std::string& device, std::string& why);
  std::string receive(int fd, const std::string& device);
  bool sleep_for(Clock::duration d);  // 멈춤 요청이면 false

  Log log_;
  std::thread thread_;
  std::mutex stop_mutex_;
  std::condition_variable stop_cv_;
  std::atomic<bool> stop_{};
  std::mutex sample_mutex_;  // 수신 스레드는 lock, 실시간 쪽은 try_lock
  iahrs::Sample sample_{};
  Clock::time_point received_{};
  bool has_sample_{};
  iahrs::Parser parser_;           // 수신 스레드 전용
  std::optional<bool> last_log_;  // 마지막으로 알린 쪽. 수신 스레드 전용
  Stats stats_;
};

}  // namespace quad_hardware
