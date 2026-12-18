#include "quad_hardware/iahrs.hpp"

#include <charconv>
#include <cmath>
#include <numbers>

namespace quad_hardware::iahrs {
namespace {

constexpr double kStandardGravity = 9.80665;
constexpr double kDegToRad = std::numbers::pi / 180.0;

// 레코드의 값 자리(마스크 0x1AF, 비트 순서). Rust protocol.rs의 해석과 같다.
// 0 장치 시각 ms, 1 온도, 2~4 가속도 g, 5~7 각속도 deg/s, 8~10 중력 뺀 전역 가속도, 11~14 사원수, 15~17 전역 속도
constexpr int kTime = 0, kAccel = 2, kGyro = 5, kQuat = 11;

std::string_view trim(std::string_view s) {
  while (!s.empty() && (s.front() == ' ' || s.front() == '\t')) s.remove_prefix(1);
  while (!s.empty() && (s.back() == ' ' || s.back() == '\t')) s.remove_suffix(1);
  return s;
}

}  // namespace

bool parse_record(std::string_view line, Sample& out) noexcept {
  std::array<double, kFieldCount> v{};
  int count = 0;
  while (true) {
    const size_t comma = line.find(',');
    const std::string_view field = trim(line.substr(0, comma));
    if (count == kFieldCount || field.empty()) return false;
    const auto [end, ec] = std::from_chars(field.data(), field.data() + field.size(), v[count]);
    if (ec != std::errc{} || end != field.data() + field.size() || !std::isfinite(v[count])) return false;
    ++count;
    if (comma == std::string_view::npos) break;
    line.remove_prefix(comma + 1);
  }
  if (count != kFieldCount || v[kTime] < 0 || v[kTime] > 1e15) return false;

  out.device_time_ms = static_cast<uint64_t>(std::llround(v[kTime]));
  // W-11: 장치의 사원수 순서를 wxyz로 본다(Rust, REQUIREMENTS). 실기체를 기울여 확인하기 전까지 임시. 순서는 여기서만 정한다.
  const double w = v[kQuat], x = v[kQuat + 1], y = v[kQuat + 2], z = v[kQuat + 3];
  out.orientation_xyzw = {x, y, z, w};
  for (int i = 0; i < 3; ++i) {
    out.angular_velocity[i] = v[kGyro + i] * kDegToRad;
    out.linear_acceleration[i] = v[kAccel + i] * kStandardGravity;
  }
  return true;
}

int Parser::feed(const char* bytes, size_t size) noexcept {
  const uint64_t before = received_;
  for (size_t i = 0; i < size; ++i) {
    const char c = bytes[i];
    if (c == '\r' || c == '\n') { finish_line(); continue; }
    if (line_size_ < kLineCapacity) line_[line_size_++] = c;
    else overflow_ = true;
  }
  return static_cast<int>(received_ - before);
}

void Parser::finish_line() noexcept {
  const bool overflow = overflow_;
  const std::string_view line(line_.data(), line_size_);
  line_size_ = 0;
  overflow_ = false;
  if (!overflow && line.empty()) return;  // "\r\n"의 두 번째 끝 문자

  Sample sample;
  if (overflow || !parse_record(line, sample)) { ++malformed_; return; }
  if (has_previous_time_ && sample.device_time_ms > latest_.device_time_ms) {
    const uint64_t periods = (sample.device_time_ms - latest_.device_time_ms + kPeriodMs / 2) / kPeriodMs;
    if (periods > 1) missing_ += periods - 1;
  }
  // 시각이 그대로거나 되돌아가면(장치 재시작) 누락을 세지 않고 새 기준으로 삼는다.
  has_previous_time_ = true;
  latest_ = sample;
  ++received_;
}

void Parser::reset_stream() noexcept {
  line_size_ = 0;
  overflow_ = false;
  has_previous_time_ = false;
}

}  // namespace quad_hardware::iahrs
