#include "quad_hardware/robstride.hpp"

#include <cmath>

namespace quad_hardware::robstride {
namespace {

// 위치 범위는 매뉴얼 5절의 ±12.57이다. Rust 구현은 4π(12.566…)를 썼다.
constexpr ModelRanges kRs03{{-12.57, 12.57}, {-20.0, 20.0}, {-60.0, 60.0}, {0.0, 5000.0}, {0.0, 100.0}};
constexpr ModelRanges kRs04{{-12.57, 12.57}, {-15.0, 15.0}, {-120.0, 120.0}, {0.0, 5000.0}, {0.0, 100.0}};

constexpr uint32_t make_id(CommType type, uint16_t data_area, uint8_t target) {
  return (static_cast<uint32_t>(type) << 24) | (static_cast<uint32_t>(data_area) << 8) | target;
}

// 매뉴얼 61쪽 식 (x − min)·65535/(max − min). 예제 코드의 잘라내기 대신 가장 가까운 정수로 반올림한다
// (오차 ±½ LSB). 범위 검사는 호출 전에 끝나 있어야 한다.
uint16_t to_u16(double x, Range r) {
  return static_cast<uint16_t>((x - r.min) * 65535.0 / (r.max - r.min) + 0.5);
}
double from_u16(uint16_t u, Range r) { return r.min + u * (r.max - r.min) / 65535.0; }

uint16_t be16(const std::array<uint8_t, 8>& d, int i) { return static_cast<uint16_t>((d[i] << 8) | d[i + 1]); }
uint32_t le32(const std::array<uint8_t, 8>& d, int i) {
  return d[i] | (d[i + 1] << 8) | (d[i + 2] << 16) | (static_cast<uint32_t>(d[i + 3]) << 24);
}
void put_be16(std::array<uint8_t, 8>& d, int i, uint16_t v) { d[i] = v >> 8; d[i + 1] = v & 0xFF; }
void put_le16(std::array<uint8_t, 8>& d, int i, uint16_t v) { d[i] = v & 0xFF; d[i + 1] = v >> 8; }

// 호스트 id를 bit 15~8에 싣는 관리 프레임(유형 3, 4, 17, 18).
Frame host_frame(CommType type, uint8_t motor_id) { return Frame{make_id(type, kHostId, motor_id), 8, {}}; }

DecodeStatus check(const Frame& f, CommType type) {
  if (f.len != 8) return DecodeStatus::BadLength;
  if (f.id > kMaxExtendedId) return DecodeStatus::BadId;
  if (comm_type(f.id) != type) return DecodeStatus::WrongType;
  if ((f.id & 0xFF) != kHostId) return DecodeStatus::WrongTarget;
  return DecodeStatus::Ok;
}

}  // namespace

ModelRanges ranges(Model model) noexcept { return model == Model::RS03 ? kRs03 : kRs04; }

EncodeStatus encode_operation(Model model, uint8_t motor_id, const OperationCommand& c, Frame& out) noexcept {
  const ModelRanges r = ranges(model);
  const double values[5] = {c.position, c.velocity, c.torque, c.kp, c.kd};
  const Range limits[5] = {r.position, r.velocity, r.torque, r.kp, r.kd};
  for (int i = 0; i < 5; ++i) if (!std::isfinite(values[i])) return EncodeStatus::NonFinite;
  for (int i = 0; i < 5; ++i)
    if (!(limits[i].min <= values[i] && values[i] <= limits[i].max)) return EncodeStatus::OutOfRange;

  Frame f{make_id(CommType::OperationControl, to_u16(c.torque, r.torque), motor_id), 8, {}};
  put_be16(f.data, 0, to_u16(c.position, r.position));
  put_be16(f.data, 2, to_u16(c.velocity, r.velocity));
  put_be16(f.data, 4, to_u16(c.kp, r.kp));
  put_be16(f.data, 6, to_u16(c.kd, r.kd));
  out = f;
  return EncodeStatus::Ok;
}

Frame encode_enable(uint8_t motor_id) noexcept { return host_frame(CommType::Enable, motor_id); }
Frame encode_stop(uint8_t motor_id) noexcept { return host_frame(CommType::Stop, motor_id); }

Frame encode_run_mode_operation(uint8_t motor_id) noexcept {
  Frame f = host_frame(CommType::ParamWrite, motor_id);
  put_le16(f.data, 0, kParamRunMode);  // Byte4~7 값 0 = 운전 제어(매뉴얼 8절)
  return f;
}

Frame encode_read_can_timeout(uint8_t motor_id) noexcept {
  Frame f = host_frame(CommType::ParamRead, motor_id);
  put_le16(f.data, 0, kParamCanTimeout);
  return f;
}

DecodeStatus decode_feedback(const Frame& f, Model model, Feedback& out) noexcept {
  if (const DecodeStatus s = check(f, CommType::Feedback); s != DecodeStatus::Ok) return s;
  const ModelRanges r = ranges(model);
  out.motor_id = source_motor_id(f.id);
  out.fault_bits = (f.id >> 16) & 0x3F;
  out.mode = (f.id >> 22) & 0x03;
  out.position = from_u16(be16(f.data, 0), r.position);
  out.velocity = from_u16(be16(f.data, 2), r.velocity);
  out.torque = from_u16(be16(f.data, 4), r.torque);
  out.temperature_c = be16(f.data, 6) / 10.0;  // 바이트 순서는 매뉴얼 정리에 없다. 다른 값처럼 상위 먼저로 본다
  return DecodeStatus::Ok;
}

DecodeStatus decode_fault_report(const Frame& f, FaultReport& out) noexcept {
  if (const DecodeStatus s = check(f, CommType::FaultReport); s != DecodeStatus::Ok) return s;
  out.motor_id = source_motor_id(f.id);
  out.faults = le32(f.data, 0);
  out.warnings = le32(f.data, 4);
  return DecodeStatus::Ok;
}

DecodeStatus decode_param_read(const Frame& f, ParamReadReply& out) noexcept {
  if (const DecodeStatus s = check(f, CommType::ParamRead); s != DecodeStatus::Ok) return s;
  out.motor_id = source_motor_id(f.id);
  out.id_bits_23_16 = (f.id >> 16) & 0xFF;
  out.index = static_cast<uint16_t>(f.data[0] | (f.data[1] << 8));
  out.value = le32(f.data, 4);
  return DecodeStatus::Ok;
}

}  // namespace quad_hardware::robstride
