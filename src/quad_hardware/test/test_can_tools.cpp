#include <gtest/gtest.h>

#include <linux/can.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string_view>
#include <thread>

#include "quad_hardware/can_tools.hpp"
#include "quad_hardware/robstride.hpp"

using namespace quad_hardware;
using namespace std::chrono_literals;

namespace {
using Clock = std::chrono::steady_clock;

// 안전: 실제 모터 버스(can2~can6)를 열면 모터가 응답한다. vcan이 아니면 시험을 바로 끝낸다.
const std::string& only_vcan(const std::string& name) {
  if (std::string_view(name).substr(0, 4) != "vcan") {
    std::fprintf(stderr, "vcan이 아닌 인터페이스 %s: 시험 중단\n", name.c_str());
    std::abort();
  }
  return name;
}
const std::string kBus = only_vcan("vcan1");  // test_can_bus는 vcan0을 쓴다
constexpr tools::TimeoutReadTiming kFast{30ms, 30ms, 10ms};

int run_listen(std::vector<std::string> args, std::string& text) {
  for (size_t i = 1; i < args.size(); ++i) if (args[i] != "--help") only_vcan(args[i]);
  std::ostringstream out;
  const int code = tools::can_listen(args, out);
  text = out.str();
  return code;
}
int run_read(std::vector<std::string> args, std::string& text, const tools::TimeoutReadTiming& t = kFast) {
  for (const auto& a : args) if (a != "--help") only_vcan(a);
  std::ostringstream out;
  const int code = tools::can_timeout_read(args, out, t);
  text = out.str();
  return code;
}

can_frame ext(uint32_t id, std::array<uint8_t, 8> data = {}) {
  can_frame cf{};
  cf.can_id = id | CAN_EFF_FLAG; cf.len = 8;
  std::memcpy(cf.data, data.data(), 8);
  return cf;
}
uint32_t mid(uint8_t type, uint8_t bits_23_16, uint8_t source, uint8_t target) {
  return (uint32_t{type} << 24) | (uint32_t{bits_23_16} << 16) | (uint32_t{source} << 8) | target;
}
// 유형 17 응답 데이터: 인덱스 Byte0~1, 값 Byte4~7, 리틀엔디언
std::array<uint8_t, 8> le(uint16_t index, uint32_t value) {
  return {uint8_t(index), uint8_t(index >> 8), 0, 0, uint8_t(value), uint8_t(value >> 8), uint8_t(value >> 16),
          uint8_t(value >> 24)};
}

// raw 소켓 하나. 차단, 받기 10 ms 제한.
struct Raw {
  int fd{-1};
  explicit Raw(const std::string& name) {
    fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    timeval tv{0, 10000};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = static_cast<int>(if_nametoindex(only_vcan(name).c_str()));
    if (addr.can_ifindex <= 0 || ::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) { ::close(fd); fd = -1; }
  }
  ~Raw() { if (fd >= 0) ::close(fd); }
  void send(const can_frame& cf) const { ASSERT_EQ(::write(fd, &cf, sizeof(cf)), static_cast<ssize_t>(sizeof(cf))); }
  bool receive(can_frame& cf) const { return ::read(fd, &cf, sizeof(cf)) == static_cast<ssize_t>(sizeof(cf)); }
};

enum class Act { Reply, Silent, Junk };
struct Motor { Act act{Act::Reply}; uint32_t value{20000}; uint8_t status{0}; };  // status: 응답 ID bit 23~16

// 가짜 모터들. 유형 17·0x7028 요청에 응답하고, 도구에게서 받은 프레임을 모두 기록한다.
// intrude_after가 있으면 그 뒤로 5 ms마다 호스트 명령(유형 1, 모터 1)을 보낸다. 자기 소켓이 보낸 것은
// 자기에게 돌아오지 않으므로 기록에는 도구의 프레임만 남는다.
class FakeMotors {
 public:
  FakeMotors(std::map<uint8_t, Motor> motors, std::optional<std::chrono::milliseconds> intrude_after = std::nullopt)
      : raw_(kBus), motors_(std::move(motors)), intrude_after_(intrude_after), thread_([this] { loop(); }) {}
  ~FakeMotors() { stop(); }
  bool ok() const { return raw_.fd >= 0; }
  void stop() { done_ = true; if (thread_.joinable()) thread_.join(); }
  std::vector<std::pair<can_frame, Clock::time_point>> received() {
    std::lock_guard lock(mutex_);
    return received_;
  }

 private:
  void loop() {
    const auto start = Clock::now();
    auto next_intrusion = start + intrude_after_.value_or(0ms);
    while (!done_) {
      if (intrude_after_ && Clock::now() >= next_intrusion) {
        raw_.send(ext(mid(1, 0x80, 0x00, 1)));
        next_intrusion += 5ms;
      }
      can_frame cf{};
      if (!raw_.receive(cf)) continue;
      { std::lock_guard lock(mutex_); received_.push_back({cf, Clock::now()}); }
      const uint32_t id = cf.can_id & CAN_EFF_MASK;
      const uint8_t target = id & 0xFF;
      const auto it = motors_.find(target);
      if (it == motors_.end() || (id >> 24) != 17 || cf.data[0] != 0x28 || cf.data[1] != 0x70) continue;
      if (it->second.act == Act::Reply) raw_.send(ext(mid(17, it->second.status, target, 0xFD), le(0x7028, it->second.value)));
      if (it->second.act == Act::Junk) {
        raw_.send(ext(mid(17, 0, target + 50, 0xFD), le(0x7028, 1)));  // 다른 모터 id
        raw_.send(ext(mid(17, 0, target, 0xFD), le(0x7005, 1)));        // 다른 인덱스
        raw_.send(ext(mid(2, 0x80, target, 0xFD), le(0x7028, 1)));      // 유형 2 피드백
      }
    }
  }
  Raw raw_;
  std::map<uint8_t, Motor> motors_;
  std::optional<std::chrono::milliseconds> intrude_after_;
  std::atomic<bool> done_{false};
  std::mutex mutex_;
  std::vector<std::pair<can_frame, Clock::time_point>> received_;
  std::thread thread_;
};

// 안전 고정: 도구가 낸 프레임은 모두 요청한 모터에게 가는 canTimeout 읽기(유형 17, 길이 8, 인덱스 0x7028)다.
std::map<uint8_t, int> requests_by_motor(const std::vector<std::pair<can_frame, Clock::time_point>>& frames,
                                         const std::set<uint8_t>& asked) {
  std::map<uint8_t, int> n;
  for (const auto& [cf, t] : frames) {
    EXPECT_TRUE(cf.can_id & CAN_EFF_FLAG);
    EXPECT_FALSE(cf.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG));
    const uint32_t id = cf.can_id & CAN_EFF_MASK;
    EXPECT_EQ(id >> 24, 17u);
    EXPECT_EQ(cf.len, 8);
    EXPECT_EQ(cf.data[0], 0x28); EXPECT_EQ(cf.data[1], 0x70);
    for (int i = 2; i < 8; ++i) EXPECT_EQ(cf.data[i], 0) << "값 자리가 0이 아니다";
    EXPECT_TRUE(asked.count(id & 0xFF)) << "요청하지 않은 목적지 " << (id & 0xFF);
    // 전체가 인코더 결과와 같다
    const robstride::Frame expect = robstride::encode_read_can_timeout(id & 0xFF);
    EXPECT_EQ(id, expect.id);
    EXPECT_EQ(std::memcmp(cf.data, expect.data.data(), 8), 0);
    ++n[id & 0xFF];
  }
  return n;
}

class CanToolsVcan : public ::testing::Test {
 protected:
  void SetUp() override {
    if (if_nametoindex(kBus.c_str()) == 0)
      GTEST_SKIP() << "vcan1 없음. sudo modprobe vcan && sudo ip link add vcan1 type vcan && sudo ip link set vcan1 up";
  }
  std::string text;
};
}  // namespace

// ---- 인자 해석 (vcan 없이 돈다) ----

TEST(CanToolsArgs, ListenUsageErrors) {
  std::string text;
  EXPECT_EQ(run_listen({}, text), 2);
  EXPECT_NE(text.find("사용법"), std::string::npos);
  EXPECT_EQ(run_listen({"5"}, text), 2);
  EXPECT_EQ(run_listen({"abc", "vcan1"}, text), 2);
  EXPECT_EQ(run_listen({"0", "vcan1"}, text), 2);
  EXPECT_EQ(run_listen({"-1", "vcan1"}, text), 2);
  EXPECT_EQ(run_listen({"5s", "vcan1"}, text), 2);
  EXPECT_EQ(run_listen({"3601", "vcan1"}, text), 2);
  EXPECT_EQ(run_listen({"0.05", "vcan_none_q7"}, text), 2);
  EXPECT_NE(text.find("열기 실패"), std::string::npos);
  EXPECT_EQ(run_listen({"--help"}, text), 0);
  EXPECT_NE(text.find("사용법"), std::string::npos);
}

TEST(CanToolsArgs, TimeoutReadUsageErrors) {
  std::string text;
  EXPECT_EQ(run_read({}, text), 2);
  for (const char* bad : {"vcan1", "vcan1:", "vcan1:0", "vcan1:128", "vcan1:1,,2", "vcan1:1,", "vcan1:x",
                          "vcan1:1,x", "vcan1:-1", "vcan1:1;2", "vcan1:+1", "vcan1:1 "})
    EXPECT_EQ(run_read({bad}, text), 2) << bad;
  EXPECT_EQ(run_read({"vcan1:1", "vcan1:2"}, text), 2);  // 같은 버스 두 번
  EXPECT_EQ(run_read({"vcan_none_q7:1"}, text), 2);
  EXPECT_NE(text.find("열기 실패"), std::string::npos);
  EXPECT_EQ(run_read({"--help"}, text), 0);
}

// ---- can_timeout_read ----

// 1. 모두 20000으로 응답
TEST_F(CanToolsVcan, AllReply) {
  FakeMotors motors({{1, {}}, {2, {}}, {3, {}}});
  ASSERT_TRUE(motors.ok());
  EXPECT_EQ(run_read({"vcan1:1,2,3"}, text), 0) << text;
  motors.stop();
  for (const char* row : {"vcan1  1  20000  1.000  0x00  켜짐", "vcan1  2  20000  1.000  0x00  켜짐",
                          "vcan1  3  20000  1.000  0x00  켜짐"})
    EXPECT_NE(text.find(row), std::string::npos) << text;
  EXPECT_NE(text.find("요약: 응답 3, 꺼짐 0, 읽기 실패 0, 무응답 0, 송신 실패 0"), std::string::npos) << text;
  const auto n = requests_by_motor(motors.received(), {1, 2, 3});
  EXPECT_EQ(n, (std::map<uint8_t, int>{{1, 1}, {2, 1}, {3, 1}}));
}

// 2. 꺼진 모터도 응답이다
TEST_F(CanToolsVcan, ZeroIsOffButAnswered) {
  FakeMotors motors({{4, {}}, {5, {Act::Reply, 0}}});
  ASSERT_TRUE(motors.ok());
  EXPECT_EQ(run_read({"vcan1:4,5"}, text), 0) << text;
  motors.stop();
  EXPECT_NE(text.find("vcan1  5  0  0.000  0x00  꺼짐(0)"), std::string::npos) << text;
  EXPECT_NE(text.find("요약: 응답 2, 꺼짐 1, 읽기 실패 0, 무응답 0"), std::string::npos) << text;
  requests_by_motor(motors.received(), {4, 5});
}

// 3. 무응답은 정확히 3번 묻고, 요청 사이를 띄운다
TEST_F(CanToolsVcan, SilentMotorGetsExactlyThreeRequests) {
  FakeMotors motors({{1, {}}, {2, {Act::Silent}}, {3, {}}});
  ASSERT_TRUE(motors.ok());
  EXPECT_EQ(run_read({"vcan1:1,2,3"}, text, {30ms, 30ms, 20ms}), 1) << text;
  motors.stop();
  EXPECT_NE(text.find("vcan1  2  -  -  -  무응답"), std::string::npos) << text;
  EXPECT_NE(text.find("요약: 응답 2, 꺼짐 0, 읽기 실패 0, 무응답 1"), std::string::npos) << text;
  const auto frames = motors.received();
  EXPECT_EQ(requests_by_motor(frames, {1, 2, 3}), (std::map<uint8_t, int>{{1, 1}, {2, 3}, {3, 1}}));
  for (size_t i = 1; i < frames.size(); ++i)  // 20 ms 간격. 받는 쪽 스레드 깨어남 지연만큼 여유를 둔다
    EXPECT_GE(frames[i].second - frames[i - 1].second, 15ms) << i;
}

// 읽기 실패 응답(bit 23~16 = 0x01)은 값으로 인정하지 않고, 다시 묻지 않는다(매뉴얼 4.1.6)
TEST_F(CanToolsVcan, ReadFailureIsNotAValue) {
  FakeMotors motors({{1, {}}, {2, {Act::Reply, 20000, 0x01}}});
  ASSERT_TRUE(motors.ok());
  EXPECT_EQ(run_read({"vcan1:1,2"}, text), 1) << text;
  motors.stop();
  EXPECT_NE(text.find("vcan1  2  -  -  0x01  읽기 실패(상태 0x01)"), std::string::npos) << text;
  EXPECT_EQ(text.find("vcan1  2  20000"), std::string::npos) << text;
  EXPECT_NE(text.find("요약: 응답 1, 꺼짐 0, 읽기 실패 1, 무응답 0, 송신 실패 0"), std::string::npos) << text;
  EXPECT_EQ(requests_by_motor(motors.received(), {1, 2}), (std::map<uint8_t, int>{{1, 1}, {2, 1}}));
}

// 6. 엉뚱한 응답은 인정하지 않는다
TEST_F(CanToolsVcan, WrongRepliesAreNotAccepted) {
  FakeMotors motors({{2, {Act::Junk}}});
  ASSERT_TRUE(motors.ok());
  EXPECT_EQ(run_read({"vcan1:2"}, text), 1) << text;
  motors.stop();
  EXPECT_NE(text.find("vcan1  2  -  -  -  무응답"), std::string::npos) << text;
  EXPECT_EQ(requests_by_motor(motors.received(), {2}), (std::map<uint8_t, int>{{2, 3}}));
}

// 4. 보내기 전에 호스트 명령이 보이면 아무것도 보내지 않는다
TEST_F(CanToolsVcan, RefusesWhenAnotherProcessCommands) {
  FakeMotors motors({{1, {}}, {2, {}}, {3, {}}}, 0ms);
  ASSERT_TRUE(motors.ok());
  EXPECT_EQ(run_read({"vcan1:1,2,3"}, text, {60ms, 30ms, 10ms}), 3) << text;
  std::this_thread::sleep_for(20ms);
  motors.stop();
  EXPECT_NE(text.find("[vcan1] 호스트 명령 감지"), std::string::npos) << text;
  EXPECT_NE(text.find("아무것도 보내지 않고 끝낸다"), std::string::npos) << text;
  EXPECT_TRUE(motors.received().empty());
}

// 3단계 중에 나타나도 바로 멈춘다
TEST_F(CanToolsVcan, StopsWhenAnotherProcessAppearsMidway) {
  FakeMotors motors({{1, {Act::Silent}}, {2, {Act::Silent}}, {3, {Act::Silent}}}, 150ms);
  ASSERT_TRUE(motors.ok());
  EXPECT_EQ(run_read({"vcan1:1,2,3"}, text, {30ms, 30ms, 10ms}), 3) << text;
  std::this_thread::sleep_for(20ms);
  motors.stop();
  EXPECT_NE(text.find("멈춘다"), std::string::npos) << text;
  const auto n = requests_by_motor(motors.received(), {1, 2, 3});
  int total = 0;
  for (const auto& [id, k] : n) total += k;
  EXPECT_GT(total, 0);
  EXPECT_LT(total, 9);
}

// ---- can_listen ----

// 7. 모터 프레임과 호스트 명령을 나눠 세고, 아무것도 보내지 않는다
TEST_F(CanToolsVcan, ListenCountsAndSendsNothing) {
  Raw other(kBus);
  ASSERT_GE(other.fd, 0);
  std::thread sender([&] {
    std::this_thread::sleep_for(80ms);  // 도구가 소켓을 연 뒤
    for (int i = 0; i < 3; ++i) other.send(ext(mid(2, 0x80, 1, 0xFD)));
    for (int i = 0; i < 2; ++i) other.send(ext(mid(2, 0x80, 2, 0xFD)));
    // 유형 21: 고장 Byte0~3, 경고 Byte4~7(리틀엔디언)
    for (int i = 0; i < 2; ++i) other.send(ext(mid(21, 0, 3, 0xFD), {0, 0, 0, 0, 0, 0, 0, 0x20}));  // 경고 0x20000000
    other.send(ext(mid(21, 0, 3, 0xFD), {0x04, 0, 0, 0, 0, 0, 0, 0}));  // 고장 0x04
    other.send(ext(mid(21, 0, 3, 0xFD)));                               // 둘 다 0
    other.send(ext(mid(1, 0x80, 0, 1)));   // 호스트 명령: 운전 제어
    other.send(ext(mid(1, 0x80, 0, 2)));
    other.send(ext(mid(18, 0, 0xFD, 3)));  // 호스트 명령: 파라미터 쓰기
  });
  const int code = run_listen({"0.4", kBus}, text);
  sender.join();
  EXPECT_EQ(code, 1) << text;
  for (const char* line : {"[vcan1] 호스트 명령 감지: id 0x01800001", "[vcan1] 전체 프레임 12",
                           "[vcan1] 잘못된 프레임 0, 버스 오류 프레임 0", "[vcan1] 모터가 보낸 프레임(유형=수): 2=5 21=4",
                           "[vcan1] 유형 2 모터별(id=수): 1=3 2=2", "[vcan1] 유형 21 고장(값=수): 0x00000004=1",
                           "[vcan1] 유형 21 경고(값=수): 0x20000000(무릎 상시 경고)=2",
                           "[vcan1] 호스트 명령(유형=수): 1=2 18=1",
                           "[vcan1] 판정: 다른 프로세스가 이 버스에 명령을 보내고 있다"})
    EXPECT_NE(text.find(line), std::string::npos) << line << "\n" << text;
  can_frame cf{};
  EXPECT_FALSE(other.receive(cf)) << "도구가 프레임을 보냈다";
}

TEST_F(CanToolsVcan, ListenMotorFramesOnlyIsClean) {
  Raw other(kBus);
  ASSERT_GE(other.fd, 0);
  std::thread sender([&] {
    std::this_thread::sleep_for(80ms);
    for (int i = 0; i < 4; ++i) other.send(ext(mid(2, 0x80, 7, 0xFD)));
  });
  const int code = run_listen({"0.3", kBus}, text);
  sender.join();
  EXPECT_EQ(code, 0) << text;
  EXPECT_NE(text.find("[vcan1] 유형 2 모터별(id=수): 7=4"), std::string::npos) << text;
  EXPECT_NE(text.find("[vcan1] 호스트 명령(유형=수): 없음"), std::string::npos) << text;
  EXPECT_NE(text.find("[vcan1] 판정: 호스트 명령 없음"), std::string::npos) << text;
  can_frame cf{};
  EXPECT_FALSE(other.receive(cf)) << "도구가 프레임을 보냈다";
}
