#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <string>

#include "quad_hardware/iahrs.hpp"

using namespace quad_hardware::iahrs;

namespace {
// 시각, 온도, 가속도 g, 각속도 deg/s, 전역 가속도, 사원수 w x y z, 전역 속도
std::string record(int time_ms, const char* quat = "0.5,0.1,0.2,0.3") {
  return std::to_string(time_ms) + ",25.5,0,0.5,1,180,0,-90,0.1,0.2,0.3," + quat + ",4,5,6";
}
int feed(Parser& p, const std::string& s) { return p.feed(s.data(), s.size()); }
}  // namespace

TEST(Iahrs, ParsesRecordToSiUnits) {
  Sample s;
  ASSERT_TRUE(parse_record(record(1000), s));
  EXPECT_EQ(s.device_time_ms, 1000u);
  EXPECT_DOUBLE_EQ(s.linear_acceleration[0], 0.0);
  EXPECT_DOUBLE_EQ(s.linear_acceleration[1], 0.5 * 9.80665);
  EXPECT_DOUBLE_EQ(s.linear_acceleration[2], 9.80665);
  EXPECT_DOUBLE_EQ(s.angular_velocity[0], std::numbers::pi);
  EXPECT_DOUBLE_EQ(s.angular_velocity[1], 0.0);
  EXPECT_DOUBLE_EQ(s.angular_velocity[2], -std::numbers::pi / 2);
}

// 장치 순서 w x y z → 인터페이스 순서 x y z w (W-11, 실기체 미확인)
TEST(Iahrs, QuaternionDeviceWxyzBecomesXyzw) {
  Sample s;
  ASSERT_TRUE(parse_record(record(0, "0.5,0.1,0.2,0.3"), s));
  EXPECT_EQ(s.orientation_xyzw, (std::array<double, 4>{0.1, 0.2, 0.3, 0.5}));
  ASSERT_TRUE(parse_record(record(0, "1,0,0,0"), s));  // 장치의 항등 사원수
  EXPECT_EQ(s.orientation_xyzw, (std::array<double, 4>{0, 0, 0, 1}));
}

TEST(Iahrs, AcceptsSpacesAroundFields) {
  Sample s;
  EXPECT_TRUE(parse_record(" 4, 25 ,0,0,1,0,0,0,0,0,0,1,0,0,0,0,0,0 ", s));
}

TEST(Iahrs, RejectsMalformedRecords) {
  Sample s;
  const std::string ok = record(8);
  for (const std::string& bad : {
         std::string{}, std::string("1,2,3"), ok + ",7",                 // 값 수
         ok + ",", "," + ok,                                            // 빈 값
         record(8, "0.5,0.1,0.2,x"), record(8, "0.5,0.1,0.2,0.3abc"),    // 숫자 아님
         record(8, "nan,0,0,0"), record(8, "inf,0,0,0"),                 // 비유한값
         record(-4), std::string("!error"), std::string("sd=0x1AF"),   // 음수 시각, 장치 응답
         std::string("1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,,")}) {
    EXPECT_FALSE(parse_record(bad, s)) << bad;
  }
}

TEST(Iahrs, ParserJoinsRecordsSplitAcrossChunks) {
  Parser p;
  const std::string stream = record(0) + "\r\n" + record(4) + "\r\n" + record(8) + "\n";
  int total = 0;
  for (char c : stream) total += p.feed(&c, 1);  // 1바이트씩
  EXPECT_EQ(total, 3);
  EXPECT_EQ(p.received(), 3u);
  EXPECT_EQ(p.malformed(), 0u);
  EXPECT_EQ(p.missing(), 0u);
  EXPECT_EQ(p.latest().device_time_ms, 8u);

  Parser q;  // 레코드 중간에서 자른 두 조각, 한 조각에 여러 레코드
  const std::string a = record(0) + "\r\n" + record(4).substr(0, 10);
  const std::string b = record(4).substr(10) + "\r\n" + record(8) + "\r";
  EXPECT_EQ(feed(q, a), 1);
  EXPECT_EQ(feed(q, b), 2);
  EXPECT_EQ(q.latest().device_time_ms, 8u);
  EXPECT_EQ(feed(q, std::string{}), 0);
}

TEST(Iahrs, ParserCountsMalformedAndKeepsLastGood) {
  Parser p;
  feed(p, record(0) + "\r\n1,2,3\r\ngarbage\r\n" + record(4, "0.1,0,0,0.9") + "\r\n");
  EXPECT_EQ(p.received(), 2u);
  EXPECT_EQ(p.malformed(), 2u);
  feed(p, "1,2,nan\r\n");
  EXPECT_EQ(p.malformed(), 3u);
  EXPECT_EQ(p.latest().device_time_ms, 4u);
  EXPECT_DOUBLE_EQ(p.latest().orientation_xyzw[3], 0.1);
}

TEST(Iahrs, ParserDropsOverlongLineAndRecovers) {
  Parser p;
  feed(p, std::string(2000, '1'));
  EXPECT_EQ(p.malformed(), 0u);                      // 줄이 끝나야 센다
  EXPECT_EQ(feed(p, "\r\n" + record(0) + "\r\n"), 1);
  EXPECT_EQ(p.malformed(), 1u);
  EXPECT_EQ(p.received(), 1u);
}

TEST(Iahrs, ParserEstimatesMissingFromDeviceTime) {
  Parser p;
  feed(p, record(100) + "\n" + record(104) + "\n");
  EXPECT_EQ(p.missing(), 0u);
  feed(p, record(116) + "\n");  // 108, 112 빠짐
  EXPECT_EQ(p.missing(), 2u);
  feed(p, record(121) + "\n");  // 5 ms는 한 주기로 본다
  EXPECT_EQ(p.missing(), 2u);
  feed(p, record(50) + "\n" + record(54) + "\n");  // 시각이 되돌아감(장치 재시작): 세지 않고 새 기준
  EXPECT_EQ(p.missing(), 2u);
  p.reset_stream();
  feed(p, record(900) + "\n");  // 재접속 뒤 첫 표본은 기준만 잡는다
  EXPECT_EQ(p.missing(), 2u);
  EXPECT_EQ(p.received(), 7u);
}

TEST(Iahrs, ResetStreamDropsPartialLine) {
  Parser p;
  feed(p, record(0).substr(0, 20));
  p.reset_stream();
  EXPECT_EQ(feed(p, record(4) + "\n"), 1);
  EXPECT_EQ(p.malformed(), 0u);
}

// 실행 중 설정만 보낸다(IMU-03): 출력 마스크 sd, 주기 sp, 출력 켜기 o·so.
TEST(Iahrs, ConnectCommandsAreRuntimeOnly) {
  EXPECT_EQ(kConnectCommands.front(), "sd=0");
  EXPECT_EQ(kConnectCommands.back(), "sd=0x1AF");
  EXPECT_EQ(kConnectCommands[3], "sp=" + std::to_string(kPeriodMs));
  for (std::string_view c : kConnectCommands) {
    const std::string_view key = c.substr(0, c.find('='));
    EXPECT_TRUE(key == "sd" || key == "sp" || key == "o" || key == "so") << c;
  }
}
