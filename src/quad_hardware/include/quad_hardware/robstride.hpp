#pragma once

#include <array>
#include <cstdint>

// RobStride RS03/RS04 사설 프로토콜(29비트 확장 ID, 데이터 8바이트)의 프레임 변환.
// 출처: MOTOR_SPEC_RS03_RS04.md(제조사 매뉴얼 정리) 5~8절, DESIGN 14.4.
// 소켓을 모르고 ROS에 의존하지 않는다. 모든 함수가 할당, 잠금, 로그, 예외 없이 끝난다(ARCH-08).
namespace quad_hardware::robstride {

inline constexpr uint8_t kHostId = 0xFD;
inline constexpr uint32_t kMaxExtendedId = 0x1FFFFFFF;

enum class Model : uint8_t { RS03, RS04 };

// ID bit 28~24. 보내는 것은 1, 3, 4, 17, 18뿐이다(HW-09). 2, 21은 받기만 한다.
enum class CommType : uint8_t {
  OperationControl = 1, Feedback = 2, Enable = 3, Stop = 4, ParamRead = 17, ParamWrite = 18, FaultReport = 21 };

// id는 플래그를 뗀 29비트 식별자다. 표준·RTR·오류 프레임은 소켓 쪽에서 거른다.
struct Frame { uint32_t id{}; uint8_t len{8}; std::array<uint8_t, 8> data{}; };

// 통신 범위(매뉴얼 5절). 값은 이 범위를 0~65535에 선형으로 싣는다.
struct Range { double min, max; };
struct ModelRanges { Range position, velocity, torque, kp, kd; };
ModelRanges ranges(Model model) noexcept;

// ---- 보내기 ----

// 운전 제어 명령. 단위 rad, rad/s, N·m, N·m/rad, N·m·s/rad.
struct OperationCommand { double position{}, velocity{}, torque{}, kp{}, kd{}; };

// 실패하면 out은 그대로다. 잘라서 보내지 않는다. 호출자가 그 틱을 댐핑으로 바꾸고 센다(DESIGN 14.3).
enum class EncodeStatus : uint8_t { Ok, NonFinite, OutOfRange };
EncodeStatus encode_operation(Model model, uint8_t motor_id, const OperationCommand& command, Frame& out) noexcept;

Frame encode_enable(uint8_t motor_id) noexcept;            // 유형 3
Frame encode_stop(uint8_t motor_id) noexcept;              // 유형 4, Byte0 = 0(고장 해제 없음)
Frame encode_run_mode_operation(uint8_t motor_id) noexcept;  // 유형 18, run_mode(0x7005) = 0(운전 제어)
Frame encode_read_can_timeout(uint8_t motor_id) noexcept;  // 유형 17, canTimeout(0x7028)

inline constexpr uint16_t kParamRunMode = 0x7005;
inline constexpr uint16_t kParamCanTimeout = 0x7028;

// ---- 받기 ----

enum class DecodeStatus : uint8_t {
  Ok,
  BadLength,   // DLC가 8이 아니다
  BadId,       // 29비트를 넘는다
  WrongType,   // 이 함수가 푸는 유형이 아니다
  WrongTarget, // 목적지(bit 7~0)가 호스트가 아니다
};

inline constexpr CommType comm_type(uint32_t id) noexcept { return static_cast<CommType>((id >> 24) & 0x1F); }
// 모터가 보낸 프레임(유형 2, 17, 21)의 보낸 모터 id. bit 15~8.
inline constexpr uint8_t source_motor_id(uint32_t id) noexcept { return static_cast<uint8_t>((id >> 8) & 0xFF); }
// 목적지(bit 7~0)가 호스트가 아니면 누군가 모터에게 보낸 명령이다. 내가 보내지 않은 것이 보이면 다른 프로세스다(HW-20).
inline constexpr bool is_host_command(uint32_t id) noexcept { return (id & 0xFF) != kHostId; }

// 유형 2. mode는 0 Reset, 1 Cali, 2 Motor. 3은 매뉴얼에 없지만 그대로 넘긴다(Motor가 아니므로 안전 감시가 잡는다).
struct Feedback {
  uint8_t motor_id{}; uint8_t fault_bits{}; uint8_t mode{};
  double position{}, velocity{}, torque{}, temperature_c{}; };
DecodeStatus decode_feedback(const Frame& frame, Model model, Feedback& out) noexcept;

// 유형 21. 고장은 Byte0~3, 경고는 Byte4~7, 둘 다 리틀엔디언(REQUIREMENTS 하드웨어 표 "고장 보고 비트").
// 고장 비트가 하나라도 서면 고장이다(매뉴얼에 없는 비트 포함). 경고는 고장이 아니다(HW-08).
struct FaultReport {
  uint8_t motor_id{}; uint32_t faults{}; uint32_t warnings{};
  bool has_fault() const noexcept { return faults != 0; } };
DecodeStatus decode_fault_report(const Frame& frame, FaultReport& out) noexcept;

// RS04 무릎 4개가 늘 보내는 경고. 뜻은 매뉴얼에 없다. 고장이 아니고 반복되면 묶어서 낸다(HW-19, W-9).
inline constexpr uint32_t kKneeConstantWarning = 0x20000000;

// 유형 17 응답. 인덱스는 Byte0~1, 값은 Byte4~7, 둘 다 리틀엔디언. 값은 해석하지 않은 32비트다
// (canTimeout은 uint32). id_bits_23_16은 응답 ID의 bit 23~16, 읽기 상태다: 0x00 성공, 0x01 실패(매뉴얼 4.1.6
// Reply frame). 0이 아니면 value를 믿지 않는다.
struct ParamReadReply {
  uint8_t motor_id{}; uint8_t id_bits_23_16{}; uint16_t index{}; uint32_t value{};
  bool read_ok() const noexcept { return id_bits_23_16 == 0; } };
DecodeStatus decode_param_read(const Frame& frame, ParamReadReply& out) noexcept;

}  // namespace quad_hardware::robstride
