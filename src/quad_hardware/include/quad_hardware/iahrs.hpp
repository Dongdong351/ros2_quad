#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

// iAHRS(INTH iAHRSv1) 동기 ASCII 출력의 해석과 접속 때 보내는 설정 명령.
// 레코드 형식, 단위, 명령은 rust/src/imu/README.md·protocol.rs와 REQUIREMENTS IMU 표에서 왔다.
// 장치 매뉴얼은 저장소에 없다.
namespace quad_hardware::iahrs {

inline constexpr int kPeriodMs = 4;     // sp=4, 250 Hz. 마스크 sd=0x1AF (REQUIREMENTS IMU 표, 확정)
inline constexpr int kFieldCount = 18;  // 이 마스크에서 한 레코드의 쉼표 구분 값 수 [측정]

// 접속할 때마다 순서대로 보낸다. 끝에 '\n'을 붙인다. 실행 중 설정만 바꾼다.
// 플래시 저장(fw), 보레이트, 필터, 보정 명령은 없다(IMU-03).
// 먼저 출력을 멈추고(sd=0) 설정을 마친 뒤 마스크를 켠다.
inline constexpr std::array<std::string_view, 5> kConnectCommands{"sd=0", "o=1", "so=1", "sp=4", "sd=0x1AF"};

// orientation은 world ← IMU, x y z w 순서(하드웨어 인터페이스의 순서).
// angular_velocity는 rad/s, linear_acceleration은 m/s²(중력 포함), IMU 축.
struct Sample {
  uint64_t device_time_ms{};
  std::array<double, 4> orientation_xyzw{0, 0, 0, 1};
  std::array<double, 3> angular_velocity{}, linear_acceleration{};
};

// 바이트 흐름을 아무 단위로 잘라 넣어도 된다. 레코드는 '\r' 또는 '\n'으로 끝난다.
// feed()는 할당, 잠금, 예외가 없다. 한 스레드(수신 스레드)에서만 쓴다.
class Parser {
 public:
  // 이번 조각에서 해석한 레코드 수. 마지막 것이 latest()에 남는다.
  int feed(const char* bytes, size_t size) noexcept;
  const Sample& latest() const noexcept { return latest_; }

  uint64_t received() const noexcept { return received_; }    // 해석한 레코드
  uint64_t malformed() const noexcept { return malformed_; }  // 버린 레코드(형식, 값, 너무 긴 줄)
  uint64_t missing() const noexcept { return missing_; }      // 장치 시각의 간격으로 추정한 누락 표본
  // 재접속 때 부른다. 줄 버퍼와 시각 기준을 비운다. 횟수는 남긴다.
  void reset_stream() noexcept;

 private:
  void finish_line() noexcept;

  static constexpr size_t kLineCapacity = 512;
  std::array<char, kLineCapacity> line_{};
  size_t line_size_{};
  bool overflow_{};
  bool has_previous_time_{};
  Sample latest_{};
  uint64_t received_{}, malformed_{}, missing_{};
};

// 레코드 한 줄(줄 끝 문자 없이)을 해석한다. 형식이 틀리거나 비유한값이 있으면 false.
bool parse_record(std::string_view line, Sample& out) noexcept;

}  // namespace quad_hardware::iahrs
