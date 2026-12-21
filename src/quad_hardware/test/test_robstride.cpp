#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <limits>
#include <vector>

#include "quad_hardware/robstride.hpp"

using namespace quad_hardware::robstride;

namespace {
using Bytes = std::array<uint8_t, 8>;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

Frame encode_ok(Model m, uint8_t id, const OperationCommand& c) {
  Frame f;
  EXPECT_EQ(encode_operation(m, id, c, f), EncodeStatus::Ok);
  return f;
}
// 유형 1 명령의 값을 유형 2 피드백 자리로 옮겨 디코더로 되읽는다.
Feedback echo(Model m, const Frame& cmd) {
  Frame fb{(2u << 24) | (2u << 22) | (cmd.id & 0xFF) << 8 | kHostId, 8, {}};
  fb.data[0] = cmd.data[0]; fb.data[1] = cmd.data[1]; fb.data[2] = cmd.data[2]; fb.data[3] = cmd.data[3];
  fb.data[4] = (cmd.id >> 16) & 0xFF; fb.data[5] = (cmd.id >> 8) & 0xFF;
  Feedback out;
  EXPECT_EQ(decode_feedback(fb, m, out), DecodeStatus::Ok);
  return out;
}
double lsb(Range r) { return (r.max - r.min) / 65535.0; }
}  // namespace

// ---- 보내기: 직접 계산한 예 ----

TEST(RobStrideEncode, ManagementFrameIds) {
  // bit 28~24 유형, bit 15~8 호스트 0xFD, bit 7~0 모터 id (매뉴얼 6절 표)
  EXPECT_EQ(encode_enable(1).id, 0x0300FD01u);
  EXPECT_EQ(encode_stop(12).id, 0x0400FD0Cu);
  EXPECT_EQ(encode_run_mode_operation(5).id, 0x1200FD05u);
  EXPECT_EQ(encode_read_can_timeout(3).id, 0x1100FD03u);
  EXPECT_EQ(encode_enable(1).data, Bytes{});
  EXPECT_EQ(encode_stop(12).data, Bytes{});                                  // Byte0 = 0, 고장 해제 없음
  EXPECT_EQ(encode_run_mode_operation(5).data, (Bytes{0x05, 0x70, 0, 0, 0, 0, 0, 0}));  // 0x7005 LE, 값 0
  EXPECT_EQ(encode_read_can_timeout(3).data, (Bytes{0x28, 0x70, 0, 0, 0, 0, 0, 0}));    // 0x7028 LE
  for (const Frame& f : {encode_enable(1), encode_stop(1), encode_run_mode_operation(1), encode_read_can_timeout(1)})
    EXPECT_EQ(f.len, 8);
}

TEST(RobStrideEncode, OperationZeroAndExtremes) {
  // 0은 32767.5 → 반올림 0x8000. kp·kd 0은 0.
  Frame f = encode_ok(Model::RS04, 3, {});
  EXPECT_EQ(f.id, 0x01800003u);
  EXPECT_EQ(f.data, (Bytes{0x80, 0x00, 0x80, 0x00, 0, 0, 0, 0}));

  f = encode_ok(Model::RS04, 12, {12.57, 15.0, 120.0, 5000.0, 100.0});
  EXPECT_EQ(f.id, 0x01FFFF0Cu);
  EXPECT_EQ(f.data, (Bytes{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}));

  f = encode_ok(Model::RS03, 1, {-12.57, -20.0, -60.0, 0.0, 0.0});
  EXPECT_EQ(f.id, 0x01000001u);
  EXPECT_EQ(f.data, Bytes{});
}

TEST(RobStrideEncode, OperationStandGains) {
  // kp 150 → 150·65535/5000 = 1966.05 → 1966 (0x07AE). kd 12 → 7864.2 → 7864 (0x1EB8).
  const Frame f = encode_ok(Model::RS03, 4, {0.0, 0.0, 0.0, 150.0, 12.0});
  EXPECT_EQ(f.data[4], 0x07); EXPECT_EQ(f.data[5], 0xAE);
  EXPECT_EQ(f.data[6], 0x1E); EXPECT_EQ(f.data[7], 0xB8);
  // RS03 토크 30 → 90·65535/120 = 49151.25 → 49151 (0xBFFF), ID bit 23~8
  EXPECT_EQ(encode_ok(Model::RS03, 4, {0, 0, 30.0, 0, 0}).id, 0x01BFFF04u);
}

TEST(RobStrideEncode, RoundTripWithinHalfLsbBothModels) {
  for (Model m : {Model::RS03, Model::RS04}) {
    const ModelRanges r = ranges(m);
    for (double t : {0.0, 0.123, 0.5, 0.77, 1.0}) {
      const auto at = [t](Range x) { return x.min + t * (x.max - x.min); };
      const Feedback fb = echo(m, encode_ok(m, 7, {at(r.position), at(r.velocity), at(r.torque), 0, 0}));
      EXPECT_NEAR(fb.position, at(r.position), lsb(r.position) / 2 + 1e-12);
      EXPECT_NEAR(fb.velocity, at(r.velocity), lsb(r.velocity) / 2 + 1e-12);
      EXPECT_NEAR(fb.torque, at(r.torque), lsb(r.torque) / 2 + 1e-12);
    }
  }
}

TEST(RobStrideEncode, ModelRangesMatchManual) {
  const ModelRanges a = ranges(Model::RS03), b = ranges(Model::RS04);
  EXPECT_EQ(a.position.max, 12.57); EXPECT_EQ(b.position.max, 12.57);
  EXPECT_EQ(a.velocity.max, 20.0); EXPECT_EQ(b.velocity.max, 15.0);
  EXPECT_EQ(a.torque.max, 60.0); EXPECT_EQ(b.torque.max, 120.0);
  EXPECT_EQ(a.kp.min, 0.0); EXPECT_EQ(a.kp.max, 5000.0); EXPECT_EQ(a.kd.max, 100.0);
}

// ---- 보내기: 거부 ----

TEST(RobStrideEncode, RejectsNonFiniteWithoutTouchingOutput) {
  for (int field = 0; field < 5; ++field)
    for (double bad : {kNan, kInf, -kInf}) {
      OperationCommand c;
      double* fields[5] = {&c.position, &c.velocity, &c.torque, &c.kp, &c.kd};
      *fields[field] = bad;
      Frame f{0x12345678, 3, {1, 2, 3, 4, 5, 6, 7, 8}};
      const Frame before = f;
      EXPECT_EQ(encode_operation(Model::RS04, 1, c, f), EncodeStatus::NonFinite);
      EXPECT_EQ(f.id, before.id); EXPECT_EQ(f.len, before.len); EXPECT_EQ(f.data, before.data);
    }
}

TEST(RobStrideEncode, RejectsOutOfRangeInsteadOfClamping) {
  const std::vector<OperationCommand> bad = {
    {12.5701, 0, 0, 0, 0}, {-12.5701, 0, 0, 0, 0}, {0, 15.001, 0, 0, 0}, {0, 0, -120.01, 0, 0},
    {0, 0, 0, -0.001, 0}, {0, 0, 0, 5000.1, 0}, {0, 0, 0, 0, -1e-9}, {0, 0, 0, 0, 100.01}};
  for (const auto& c : bad) {
    Frame f{0x1, 8, {}};
    EXPECT_EQ(encode_operation(Model::RS04, 2, c, f), EncodeStatus::OutOfRange);
    EXPECT_EQ(f.id, 0x1u);
  }
  // 모델마다 범위가 다르다: 속도 18은 RS04만, 토크 100은 RS03만 넘는다.
  Frame f;
  EXPECT_EQ(encode_operation(Model::RS03, 1, {0, 18.0, 0, 0, 0}, f), EncodeStatus::Ok);
  EXPECT_EQ(encode_operation(Model::RS04, 2, {0, 18.0, 0, 0, 0}, f), EncodeStatus::OutOfRange);
  EXPECT_EQ(encode_operation(Model::RS04, 2, {0, 0, 100.0, 0, 0}, f), EncodeStatus::Ok);
  EXPECT_EQ(encode_operation(Model::RS03, 1, {0, 0, 100.0, 0, 0}, f), EncodeStatus::OutOfRange);
}

// 공개 함수로 만들 수 있는 프레임은 유형 1, 3, 4(Byte0 0), 18(run_mode 0), 17(canTimeout)뿐이다(HW-09).
TEST(RobStrideEncode, NoForbiddenFrameFromPublicApi) {
  std::vector<Frame> frames;
  for (int id = 0; id <= 255; ++id) {
    const auto m = static_cast<uint8_t>(id);
    frames.push_back(encode_enable(m));
    frames.push_back(encode_stop(m));
    frames.push_back(encode_run_mode_operation(m));
    frames.push_back(encode_read_can_timeout(m));
    for (Model model : {Model::RS03, Model::RS04}) {
      const ModelRanges r = ranges(model);
      for (double t : {0.0, 0.25, 0.5, 1.0}) {
        const auto at = [t](Range x) { return x.min + t * (x.max - x.min); };
        Frame f;
        if (encode_operation(model, m, {at(r.position), at(r.velocity), at(r.torque), at(r.kp), at(r.kd)}, f)
            == EncodeStatus::Ok) frames.push_back(f);
      }
    }
  }
  for (const Frame& f : frames) {
    ASSERT_LE(f.id, kMaxExtendedId);
    ASSERT_EQ(f.len, 8);
    const uint32_t type = f.id >> 24;
    switch (type) {
      case 1: break;
      case 3: EXPECT_EQ(f.data, Bytes{}); break;
      case 4: EXPECT_EQ(f.data, Bytes{}); break;  // Byte0 = 1이면 고장 해제
      case 17: EXPECT_EQ(f.data, (Bytes{0x28, 0x70, 0, 0, 0, 0, 0, 0})); break;
      case 18: EXPECT_EQ(f.data, (Bytes{0x05, 0x70, 0, 0, 0, 0, 0, 0})); break;
      default: ADD_FAILURE() << "forbidden communication type " << type;  // 0, 6, 7, 22, 23, 24, 25 등
    }
    if (type != 1) { EXPECT_EQ((f.id >> 8) & 0xFFFF, kHostId); }
  }
}

// ---- 받기 ----

TEST(RobStrideDecode, FeedbackFieldsHandComputed) {
  // 모드 2(Motor), 고장 0x10(정지 과부하), 모터 12 → 0x02900CFD
  const Frame f{0x02900CFDu, 8, {0xFF, 0xFF, 0x00, 0x00, 0x80, 0x00, 0x01, 0x2C}};
  Feedback fb;
  ASSERT_EQ(decode_feedback(f, Model::RS04, fb), DecodeStatus::Ok);
  EXPECT_EQ(fb.motor_id, 12); EXPECT_EQ(fb.mode, 2); EXPECT_EQ(fb.fault_bits, 0x10);
  EXPECT_DOUBLE_EQ(fb.position, 12.57);
  EXPECT_DOUBLE_EQ(fb.velocity, -15.0);
  EXPECT_NEAR(fb.torque, 0.0, lsb(ranges(Model::RS04).torque));
  EXPECT_DOUBLE_EQ(fb.temperature_c, 30.0);  // 0x012C = 300
  // 같은 원시값을 RS03 범위로 읽으면 속도 −20
  ASSERT_EQ(decode_feedback(f, Model::RS03, fb), DecodeStatus::Ok);
  EXPECT_DOUBLE_EQ(fb.velocity, -20.0);
}

TEST(RobStrideDecode, FeedbackAllFaultBitsAndModes) {
  Feedback fb;
  ASSERT_EQ(decode_feedback({0x02FF01FDu, 8, {}}, Model::RS03, fb), DecodeStatus::Ok);  // bit 23~16 전부 1
  EXPECT_EQ(fb.mode, 3); EXPECT_EQ(fb.fault_bits, 0x3F); EXPECT_EQ(fb.motor_id, 1);
  ASSERT_EQ(decode_feedback({0x020001FDu, 8, {}}, Model::RS03, fb), DecodeStatus::Ok);
  EXPECT_EQ(fb.mode, 0); EXPECT_EQ(fb.fault_bits, 0);
}

TEST(RobStrideDecode, FaultReportSplitsFaultsAndWarnings) {
  // 2026-11 기록: 모터 12의 유형 21 고장 0x00004020(정지 과부하 + C상 과전류). LE.
  FaultReport r;
  ASSERT_EQ(decode_fault_report({0x15000CFDu, 8, {0x20, 0x40, 0, 0, 0, 0, 0, 0}}, r), DecodeStatus::Ok);
  EXPECT_EQ(r.motor_id, 12); EXPECT_EQ(r.faults, 0x00004020u); EXPECT_EQ(r.warnings, 0u);
  EXPECT_TRUE(r.has_fault());

  // 무릎 상시 경고 0x20000000은 경고이고 고장이 아니다.
  ASSERT_EQ(decode_fault_report({0x150003FDu, 8, {0, 0, 0, 0, 0, 0, 0, 0x20}}, r), DecodeStatus::Ok);
  EXPECT_EQ(r.faults, 0u); EXPECT_EQ(r.warnings, kKneeConstantWarning);
  EXPECT_FALSE(r.has_fault());

  // 매뉴얼에 없는 고장 비트도 고장이다.
  ASSERT_EQ(decode_fault_report({0x150003FDu, 8, {0, 0, 0, 0x80, 0x01, 0, 0, 0}}, r), DecodeStatus::Ok);
  EXPECT_EQ(r.faults, 0x80000000u); EXPECT_EQ(r.warnings, 1u);  // 경고 bit0 과열 경고
  EXPECT_TRUE(r.has_fault());
}

TEST(RobStrideDecode, ParamReadReplyManualExample) {
  // 매뉴얼 52쪽: loc_kp(0x701E) 읽기 응답 1E 70 00 00 00 00 F0 41 = 30.0f
  ParamReadReply p;
  ASSERT_EQ(decode_param_read({0x110005FDu, 8, {0x1E, 0x70, 0, 0, 0x00, 0x00, 0xF0, 0x41}}, p), DecodeStatus::Ok);
  EXPECT_EQ(p.motor_id, 5); EXPECT_EQ(p.index, 0x701E); EXPECT_EQ(p.id_bits_23_16, 0);
  EXPECT_EQ(std::bit_cast<float>(p.value), 30.0f);
  // canTimeout 20000(1초) = 0x00004E20
  ASSERT_EQ(decode_param_read({0x110009FDu, 8, {0x28, 0x70, 0, 0, 0x20, 0x4E, 0, 0}}, p), DecodeStatus::Ok);
  EXPECT_EQ(p.index, kParamCanTimeout); EXPECT_EQ(p.value, 20000u); EXPECT_EQ(p.motor_id, 9);
}

TEST(RobStrideDecode, MalformedFramesReportReason) {
  Feedback fb; FaultReport fr; ParamReadReply pr;
  const Frame good{0x02800CFDu, 8, {}};
  ASSERT_EQ(decode_feedback(good, Model::RS04, fb), DecodeStatus::Ok);
  for (uint8_t len : {0, 1, 7, 9, 64})
    EXPECT_EQ(decode_feedback({good.id, len, {}}, Model::RS04, fb), DecodeStatus::BadLength);
  EXPECT_EQ(decode_feedback({0x20000000u | good.id, 8, {}}, Model::RS04, fb), DecodeStatus::BadId);
  EXPECT_EQ(decode_feedback({0x80000000u | good.id, 8, {}}, Model::RS04, fb), DecodeStatus::BadId);  // 플래그를 안 뗐다
  EXPECT_EQ(decode_feedback({0x15000CFDu, 8, {}}, Model::RS04, fb), DecodeStatus::WrongType);
  EXPECT_EQ(decode_feedback({0x02800CFEu, 8, {}}, Model::RS04, fb), DecodeStatus::WrongTarget);
  EXPECT_EQ(decode_fault_report(good, fr), DecodeStatus::WrongType);
  EXPECT_EQ(decode_fault_report({0x15000C01u, 8, {}}, fr), DecodeStatus::WrongTarget);
  EXPECT_EQ(decode_param_read({0x110005FDu, 4, {}}, pr), DecodeStatus::BadLength);
  // 호스트가 모터에 보낸 명령(다른 프로세스의 것 포함)은 피드백이 아니다.
  EXPECT_EQ(decode_feedback(encode_enable(12), Model::RS04, fb), DecodeStatus::WrongType);
  EXPECT_EQ(comm_type(0x15000CFDu), CommType::FaultReport);
  EXPECT_EQ(source_motor_id(0x15000CFDu), 12);
}

TEST(RobStrideDecode, HostCommandDirection) {
  for (const Frame& f : {encode_enable(1), encode_stop(12), encode_run_mode_operation(5), encode_read_can_timeout(3),
                         encode_ok(Model::RS04, 7, {})})
    EXPECT_TRUE(is_host_command(f.id));
  EXPECT_FALSE(is_host_command(0x02800CFDu));  // 유형 2 피드백, 모터 12 → 호스트
  EXPECT_FALSE(is_host_command(0x15000CFDu));  // 유형 21
  EXPECT_FALSE(is_host_command(0x11000CFDu));  // 유형 17 응답
  EXPECT_TRUE(is_host_command(0x0100FDFEu));   // 목적지 0xFE: 호스트가 아니다
}
