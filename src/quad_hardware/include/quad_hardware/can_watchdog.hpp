#pragma once

#include <array>
#include <chrono>
#include <csignal>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

#include "quad_hardware/can_bus.hpp"
#include "quad_hardware/robstride.hpp"

// can_watchdog: 제어 프로세스가 죽거나 멈춰도 모터가 꺼지지 않게 하는 작은 별도 프로세스(DESIGN 14.8).
// 제어 프로세스(ros2_control_node + QuadSystem)의 명령이 끊기면 모터는 canTimeout(1초) 뒤 스스로 꺼진다.
// 이 프로그램은 버스를 듣다가, 모터를 돌리던 버스가 100 ms 넘게 조용하면 그 버스에 댐핑을 대신 보낸다.
// 로봇은 꺼지지 않고 천천히 주저앉는다. ROS에 의존하지 않는다. 스레드를 쓰지 않는다.
//
// 불변식: 이 프로그램이 보내는 프레임은 제어 프로세스가 앞서 직접 보낸 kp 0 프레임(유형 1)을 바이트 그대로
// 다시 보낸 것뿐이다. 명령을 만들지 않는다. enable, 정지, 파라미터 프레임을 보내지 않는다.
// SIGINT, SIGTERM에는 아무것도 보내지 않고 끝난다. 그 뒤는 모터의 1초 타임아웃이 끈다.
//
// 버스마다 규칙(step마다 판단한다):
// 1. 먼저 버스를 비운다(step당 최대 512프레임). 그다음 판단한다. 오래 못 돌았어도 쌓인 프레임이 "살아 있음"이다.
// 2. 호스트 명령(is_host_command)이 하나라도 오면 그 버스의 마지막 호스트 시각을 now로 둔다.
// 3. 유형 1 중 kp 0, kd 0 아님, 속도 0(0x8000), 토크 0(0x8000)인 것만 그 모터의 템플릿이다. 새것이 옛것을 바꾼다.
// 4. 유형 1이 끊김 없이(간격 arm_gap 이하) arm_time 이상 이어지면 무장한다. 시작·활성화의 짧은 묶음은 무장하지 않는다.
// 5. 유형 4(정지)가 오면 무장을 푼다. 제어 프로세스가 일부러 끄는 중이다. 다시 무장하려면 새로 이어져야 한다.
// 6. 무장했고 silence보다 오래 조용하면 step마다 그 버스의 템플릿을 모두 보낸다. 호스트 명령이 다시 보이면
//    그 step부터 멈춘다(유형 4면 무장도 푼다).
// 받기 오류와 송신 실패는 상태를 바꾸지 않는다. 수는 CanBus 통계에 남는다.
namespace quad_hardware::tools {

// 기본값을 쓴다. 바꾸는 명령행 옵션은 없다.
struct WatchdogTiming {
  std::chrono::milliseconds silence{100};  // 무장한 버스가 이보다 오래 조용하면 대신 보낸다
  std::chrono::milliseconds arm_time{500};  // 유형 1이 이만큼 이어지면 무장
  std::chrono::milliseconds arm_gap{50};   // 유형 1 사이가 이보다 길면 이어짐을 새로 센다
  std::chrono::milliseconds period{10};    // step 주기(can_watchdog의 루프)
};

class CanWatchdog {
 public:
  using Clock = std::chrono::steady_clock;

  explicit CanWatchdog(std::ostream& out, const WatchdogTiming& timing = {});

  // 버스를 연다. 하나라도 못 열면 그 이름과 errno 글을 내고 false. 아무것도 보내지 않은 상태다.
  bool open(const std::vector<std::string>& interfaces);

  // 모든 버스를 비우고 판단한다. 시각은 호출자가 준다(시험은 가짜 시각을 쓴다). 상태가 바뀔 때만 한 줄 낸다.
  void step(Clock::time_point now);

 private:
  struct Bus {
    std::string name;
    CanBus can;
    std::array<std::optional<robstride::Frame>, 256> templates{};  // 목적지 모터 id(bit 7~0) → 댐핑 프레임
    Clock::time_point last_host{};  // 마지막 호스트 명령
    Clock::time_point run_start{}, last_op{};  // 지금 이어지는 유형 1의 처음과 마지막
    bool in_run{false};
    bool armed{false};
    bool taking_over{false};
  };

  void on_host_frame(Bus& bus, const robstride::Frame& frame, Clock::time_point now);

  std::ostream& out_;
  WatchdogTiming timing_;
  std::vector<Bus> buses_;
};

// can_watchdog <인터페이스>...  예: can_watchdog can2 can3 can4 can5
// stop이 0이 아니게 될 때까지 period마다 step한다. 0 = 신호로 끝남, 2 = 사용법·열기 실패.
int can_watchdog(const std::vector<std::string>& args, std::ostream& out, const volatile std::sig_atomic_t& stop,
                 const WatchdogTiming& timing = {});

}  // namespace quad_hardware::tools
