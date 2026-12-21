#pragma once

#include <cstdint>

#include "quad_hardware/robstride.hpp"

// SocketCAN 버스 하나(CAN_RAW, 비차단). 플러그인과 진단 도구가 같이 쓴다. ROS에 의존하지 않는다.
// receive()와 send()는 할당, 잠금, 로그, 예외 없이 끝난다(HW-04, HW-06, ARCH-08).
// 루프백은 커널 기본값이다: 같은 인터페이스의 다른 소켓이 보낸 프레임은 들어오고(HW-20 감지),
// 이 소켓이 보낸 프레임은 되돌아오지 않는다.
namespace quad_hardware {

struct CanBusStats {
  uint64_t rx_frames{};        // 넘긴 29비트 데이터 프레임
  uint64_t rx_invalid{};       // 표준 ID, RTR, 길이가 틀린 읽기
  uint64_t rx_error_frames{};  // CAN_ERR_FLAG 프레임(bus-off 등)
  uint64_t tx_frames{};
  uint64_t tx_failed{};
  int last_errno{};            // 마지막 OS 오류. 0이면 없음(HW-18)
};

enum class RxStatus : uint8_t {
  Frame,        // out에 데이터 프레임 하나
  Empty,        // 도착한 프레임이 없다. 기다리지 않는다(HW-04)
  Invalid,      // 표준 ID나 RTR 프레임을 버렸다. out은 그대로다. 다음 프레임을 계속 꺼내면 된다
  ErrorFrame,   // 버스 오류. out.id = 오류 클래스 비트(CAN_ERR_*), out.data = 오류 프레임 데이터
  SocketError,  // 읽기 실패. 원인은 stats().last_errno
};

class CanBus {
 public:
  CanBus() = default;
  ~CanBus();
  CanBus(const CanBus&) = delete;
  CanBus& operator=(const CanBus&) = delete;
  CanBus(CanBus&& other) noexcept;
  CanBus& operator=(CanBus&& other) noexcept;

  // 열려 있으면 먼저 닫는다(DESIGN 14.1 설정). 성공이면 0, 실패면 errno이고 닫힌 상태로 남는다.
  // 통계는 지우지 않는다.
  int open(const char* interface_name) noexcept;
  void close() noexcept;
  bool is_open() const noexcept { return fd_ >= 0; }

  RxStatus receive(robstride::Frame& out) noexcept;
  // 실패(ENOBUFS, EAGAIN, ENETDOWN 등)는 false. 재시도하지 않는다. 호출자가 버스 고장으로 올린다(DESIGN 14.3).
  bool send(const robstride::Frame& frame) noexcept;

  const CanBusStats& stats() const noexcept { return stats_; }

 private:
  int fd_{-1};
  CanBusStats stats_{};
};

}  // namespace quad_hardware
