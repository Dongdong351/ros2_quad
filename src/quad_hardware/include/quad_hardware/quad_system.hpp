#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "quad_hardware/can_bus.hpp"
#include "quad_hardware/robstride.hpp"

// 실기체 하드웨어 플러그인(DESIGN 14). 관절과 IMU를 한 플러그인이 맡는다(HW-01).
// 이번 범위: 인터페이스, URDF 파라미터, 버스 열기·닫기, 정상 상태의 read()·write().
// 모터를 켜는 기동 순서는 아직 없다. on_activate는 늘 실패한다.
namespace quad_hardware {

class QuadSystem : public hardware_interface::SystemInterface {
 public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using return_type = hardware_interface::return_type;

  // 1 Mbit/s에서 29비트·8바이트 프레임은 비트 스터핑을 넣어 130~160비트다. 한 틱(2 ms)에 버스가 나르는 것은
  // 많아야 15개 정도다. 그 두 배를 상한으로 두어, 버스가 꽉 차도 밀린 프레임은 줄어들고, 소켓에 쌓인 것이
  // 아무리 많아도 한 틱의 읽기는 버스 4개 × 32번에서 끝난다(HW-04).
  static constexpr int kMaxFramesPerBusPerTick = 32;

  // 다음 작업의 /diagnostics가 다른 스레드에서 읽는다(HW-18, HW-19). 실시간 경로는 relaxed로 쓰기만 한다.
  struct BusStats {
    std::atomic<uint64_t> rx_frames{};       // 꺼낸 29비트 데이터 프레임
    std::atomic<uint64_t> rx_invalid{};      // 표준 ID·RTR(CanBus가 버림), 해석 실패, 쓰지 않는 유형
    std::atomic<uint64_t> rx_unknown_motor{};  // 이 버스에 없는 모터 id의 유형 2·21
    std::atomic<uint64_t> rx_error_frames{};
    std::atomic<uint64_t> host_commands{};   // 우리가 보내지 않은 호스트 명령(HW-20). 이번에는 세기만 한다
    std::atomic<uint64_t> tx_frames{};
    std::atomic<uint64_t> tx_failed{};       // 유형 1 송신 실패. 버스 고장을 래치한다
    std::atomic<uint64_t> stop_failed{};     // 고장 버스로 보낸 유형 4의 송신 실패. 세기만 한다
    std::atomic<uint64_t> read_capped{};     // 상한에 걸려 남기고 돌아온 틱 수
    std::atomic<int> last_errno{};           // 0이면 없음
  };
  struct JointStats {
    std::atomic<uint64_t> feedback{};        // 반영한 유형 2
    std::atomic<uint64_t> rejected_commands{};  // 비유한값·범위 밖이라 댐핑으로 바꾼 틱 수(DESIGN 14.3)
    std::atomic<uint64_t> fault_reports{};   // 고장 비트가 있는 유형 21
    std::atomic<uint32_t> last_faults{};
    std::atomic<uint64_t> warning_reports{};  // 경고 비트가 있는 유형 21. 무릎 상시 경고 포함(HW-19)
    std::atomic<uint32_t> last_warnings{};
  };

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams& params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;
  return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  // 색인은 URDF의 <joint>, <gpio>(버스) 순서다.
  const BusStats& bus_stats(std::size_t bus) const { return bus_stats_[bus]; }
  const JointStats& joint_stats(std::size_t joint) const { return joint_stats_[joint]; }

 private:
  // 관절 상태 7개와 명령 5개의 순서. DESIGN 10, quad_controller.cpp의 kStates·kCommands와 같다.
  enum State { kPosition, kVelocity, kEffort, kTemperature, kFault, kMode, kAge, kNumStates };
  enum Command { kCmdPosition, kCmdVelocity, kCmdEffort, kCmdKp, kCmdKd, kNumCommands };

  struct Joint {
    std::string name;
    std::size_t bus{};
    uint8_t motor_id{};
    robstride::Model model{};
    robstride::Frame damping{};  // kp 0, kd = damping_kd, 속도 0, 전향 0
    std::array<hardware_interface::StateInterface::SharedPtr, kNumStates> state;
    std::array<hardware_interface::CommandInterface::SharedPtr, kNumCommands> command;
    std::array<double, kNumStates> value{};
    uint8_t feedback_fault{};  // 피드백의 6비트
    bool report_fault{};       // 유형 21 고장 래치(HW-12: 자동으로 풀지 않는다)
    bool fresh{};              // 이번 틱에 피드백을 받았다
  };
  struct Bus {
    std::string name;       // <gpio> 이름
    std::string interface;  // can2 등
    CanBus can;
    hardware_interface::StateInterface::SharedPtr fault;
    bool fault_latched{};   // 다시 설정할 때까지 유지(DESIGN 14.7)
    std::array<int16_t, 256> joint_of_motor{};  // 모터 id → 관절 색인, 없으면 -1
  };

  void close_buses();
  void reset_state();
  void receive(Bus& bus, BusStats& stats, const robstride::Frame& frame);

  std::vector<Joint> joints_;
  std::vector<Bus> buses_;
  std::vector<hardware_interface::StateInterface::SharedPtr> imu_;
  std::vector<BusStats> bus_stats_;
  std::vector<JointStats> joint_stats_;
};

}  // namespace quad_hardware
