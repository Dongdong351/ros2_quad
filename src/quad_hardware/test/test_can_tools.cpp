#include <gtest/gtest.h>

#include <linux/can.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <numbers>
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
// status: 유형 17 응답 ID bit 23~16. position·mode·fault: 유형 4(정지)에 답하는 유형 2 피드백.
struct Motor {
  Act act{Act::Reply}; uint32_t value{20000}; uint8_t status{0};
  double position{0.0}; uint8_t mode{0}; uint8_t fault{0}; };

// 유형 2 피드백. 위치는 ±12.57 rad를 0~65535에 싣는다(두 모델 같음). 속도·토크는 가운데, 온도 25.0 °C.
can_frame feedback(uint8_t motor, double position, uint8_t mode, uint8_t fault) {
  const auto u = static_cast<uint16_t>(std::lround((position + 12.57) * 65535.0 / 25.14));
  return ext(mid(2, static_cast<uint8_t>(mode << 6 | fault), motor, 0xFD),
             {uint8_t(u >> 8), uint8_t(u), 0x80, 0x00, 0x80, 0x00, 0x00, 250});
}
// 도구가 보일 각도는 decode_feedback의 값이다.
double decoded(double position) {
  const can_frame cf = feedback(1, position, 0, 0);
  robstride::Frame f{cf.can_id & CAN_EFF_MASK, 8, {}};
  std::memcpy(f.data.data(), cf.data, 8);
  robstride::Feedback fb;
  EXPECT_EQ(robstride::decode_feedback(f, robstride::Model::RS04, fb), robstride::DecodeStatus::Ok);
  return fb.position;
}
std::string num(const char* format, double v) {
  char b[32];
  std::snprintf(b, sizeof(b), format, v);
  return b;
}

// 가짜 모터들. 유형 17·0x7028 요청과 유형 4(정지)에 응답하고, 도구에게서 받은 프레임을 모두 기록한다.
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
  void set_position(uint8_t id, double position) {
    std::lock_guard lock(mutex_);
    motors_.at(id).position = position;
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
      const uint32_t id = cf.can_id & CAN_EFF_MASK;
      const uint8_t target = id & 0xFF;
      Motor m;
      {
        std::lock_guard lock(mutex_);
        received_.push_back({cf, Clock::now()});
        const auto it = motors_.find(target);
        if (it == motors_.end()) continue;
        m = it->second;
      }
      if ((id >> 24) == 4 && m.act == Act::Reply) raw_.send(feedback(target, m.position, m.mode, m.fault));
      if ((id >> 24) != 17 || cf.data[0] != 0x28 || cf.data[1] != 0x70) continue;
      if (m.act == Act::Reply) raw_.send(ext(mid(17, m.status, target, 0xFD), le(0x7028, m.value)));
      if (m.act == Act::Junk) {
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

// ---- joint_record ----

namespace {
constexpr tools::JointRecordTiming kRecordFast{30ms, 20ms, 100ms};

std::string temp_path(const std::string& name) {
  const auto p = std::filesystem::temp_directory_path() /
                 ("quad_joint_record_" + std::to_string(::getpid()) + "_" + name + ".txt");
  std::filesystem::remove(p);
  return p.string();
}
std::vector<std::string> lines_of(const std::string& path) {
  std::ifstream f(path);
  std::vector<std::string> v;
  for (std::string l; std::getline(f, l);) v.push_back(l);
  return v;
}
std::vector<std::string> tabs(const std::string& s) {
  std::vector<std::string> v;
  std::istringstream in(s);
  for (std::string c; std::getline(in, c, '\t');) v.push_back(c);
  if (!s.empty() && s.back() == '\t') v.emplace_back();
  return v;
}

// 도구를 스레드에서 돌리고, 표준 입력 대신 파이프로 줄을 넣는다.
class RecordRun {
 public:
  explicit RecordRun(std::vector<std::string> args, const tools::JointRecordTiming& timing = kRecordFast) {
    for (size_t i = 1; i < args.size(); ++i) only_vcan(args[i]);
    EXPECT_EQ(::pipe(fds_), 0);
    thread_ = std::thread([this, args, timing] {
      code_ = tools::joint_record(args, out_, fds_[0], timing);
      ended_ = true;
    });
  }
  ~RecordRun() { finish(); }
  void type(const std::string& s) { EXPECT_EQ(::write(fds_[1], s.data(), s.size()), static_cast<ssize_t>(s.size())); }
  // 입력을 닫지 않고 도구가 스스로 끝나기를 기다린다.
  bool ends_within(std::chrono::milliseconds t) {
    for (const auto until = Clock::now() + t; !ended_ && Clock::now() < until;) std::this_thread::sleep_for(5ms);
    return ended_;
  }
  // 입력을 닫고(EOF) 끝나기를 기다린다.
  int finish() {
    if (fds_[1] >= 0) { ::close(fds_[1]); fds_[1] = -1; }
    if (thread_.joinable()) thread_.join();
    if (fds_[0] >= 0) { ::close(fds_[0]); fds_[0] = -1; }
    text = out_.str();
    return code_;
  }
  std::string text;

 private:
  int fds_[2]{-1, -1};
  std::ostringstream out_;
  std::atomic<int> code_{-1};
  std::atomic<bool> ended_{false};
  std::thread thread_;
};

// 안전 고정: 도구가 낸 프레임은 모두 요청한 모터에게 가는 정지이고 encode_stop과 바이트 단위로 같다.
std::map<uint8_t, std::vector<Clock::time_point>> stops_by_motor(
    const std::vector<std::pair<can_frame, Clock::time_point>>& frames, const std::set<uint8_t>& asked) {
  std::map<uint8_t, std::vector<Clock::time_point>> by;
  for (const auto& [cf, t] : frames) {
    EXPECT_TRUE(cf.can_id & CAN_EFF_FLAG);
    EXPECT_FALSE(cf.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG));
    EXPECT_EQ(cf.len, 8);
    const uint32_t id = cf.can_id & CAN_EFF_MASK;
    EXPECT_TRUE(asked.count(id & 0xFF)) << "요청하지 않은 목적지 " << (id & 0xFF);
    const robstride::Frame expect = robstride::encode_stop(id & 0xFF);
    EXPECT_EQ(id, expect.id) << "정지 프레임이 아니다";
    EXPECT_EQ(std::memcmp(cf.data, expect.data.data(), 8), 0) << "데이터가 0이 아니다(고장 해제?)";
    by[id & 0xFF].push_back(t);
  }
  return by;
}
// 화면 묶음의 모터 한 칸: "id: 지금 각도 [최소 ~ 최대]", 폭 고정
std::string cell(int id, double now, double min, double max) {
  char b[64];
  std::snprintf(b, sizeof(b), "%3d: %+7.3f [%+7.3f ~ %+7.3f]", id, now, min, max);
  return b;
}
const std::string kSilentCell = "  2: 무응답" + std::string(21, ' ');
// 끝의 한계 표 한 줄: 버스, 모터, 시작, 최소, 최대, 범위(rad), 범위(도)
std::string limit_row(int id, double start, double min, double max) {
  return "vcan1\t" + std::to_string(id) + "\t" + num("%+.3f", start) + "\t" + num("%+.3f", min) + "\t" +
         num("%+.3f", max) + "\t" + num("%.3f", max - min) + "\t" + num("%.1f", (max - min) * 180.0 / std::numbers::pi) + "\n";
}
// 시작 상태의 모터 한 줄
std::string start_line(int id, double start, const std::string& state) {
  char b[16];
  std::snprintf(b, sizeof(b), "%3d: ", id);
  return "vcan1  " + std::string(b) + num("%+7.3f", start) + "  " + state;
}
}  // namespace

TEST(CanToolsArgs, JointRecordUsageErrors) {
  const std::string path = temp_path("args");
  const auto run = [](std::vector<std::string> args) {
    for (size_t i = 1; i < args.size(); ++i) if (args[i] != "--help") only_vcan(args[i]);
    std::ostringstream out;
    return tools::joint_record(args, out, -1, kRecordFast);
  };
  EXPECT_EQ(run({}), 2);
  EXPECT_EQ(run({path}), 2);
  for (const char* bad : {"vcan1", "vcan1:", "vcan1:0", "vcan1:128", "vcan1:1,,2", "vcan1:x"})
    EXPECT_EQ(run({path, bad}), 2) << bad;
  EXPECT_EQ(run({path, "vcan1:1", "vcan1:2"}), 2);  // 같은 버스 두 번
  EXPECT_EQ(run({path, "vcan_none_q7:1"}), 2);
  EXPECT_EQ(run({"--help"}), 0);
  EXPECT_FALSE(std::filesystem::exists(path));
}

// 1~3. 화면의 최소 ~ 최대가 넓어진다. 글자 줄은 기록하고 계속 돈다. 중간 저장. 빈 Enter 한 번으로 끝나고 한계 표를 남긴다.
TEST_F(CanToolsVcan, JointRecordLimitsWidenAndEmptyEnterEnds) {
  const std::string path = temp_path("angles");
  FakeMotors motors({{1, {.position = 0.5}}, {2, {.position = -1.0}}, {3, {.position = 2.0}}});
  ASSERT_TRUE(motors.ok());
  RecordRun run({path, "vcan1:1,2,3"}, {30ms, 20ms, 100ms, 150ms});
  std::this_thread::sleep_for(250ms);
  run.type("FL_knee 접힘 끝\n");
  std::this_thread::sleep_for(50ms);  // 기록이 끝난 뒤에 각도를 바꾼다
  motors.set_position(1, 1.25);
  std::this_thread::sleep_for(300ms);
  // 끝내기 전에도 그때까지의 한계가 파일에 있다(입력을 열어 둔 채 읽는다)
  const double a = decoded(0.5), b = decoded(1.25), c = decoded(-0.75), m2 = decoded(-1.0), m3 = decoded(2.0);
  {
    const auto mid_lines = lines_of(path);
    EXPECT_NE(std::find(mid_lines.begin(), mid_lines.end(), "# vcan1:1\t" + num("%+.3f", a) + "\t" + num("%+.3f", b)),
              mid_lines.end());
    EXPECT_TRUE(std::any_of(mid_lines.begin(), mid_lines.end(),
                            [](const std::string& l) { return l.rfind("# 중간 저장 경과 ", 0) == 0; }));
  }
  motors.set_position(1, -0.75);
  std::this_thread::sleep_for(250ms);
  EXPECT_FALSE(run.ends_within(0ms)) << "기록 줄에서 끝났다";
  run.type("\n");
  ASSERT_TRUE(run.ends_within(1000ms)) << "빈 Enter로 끝나지 않았다";
  EXPECT_EQ(run.finish(), 0) << run.text;
  motors.stop();
  const std::string& out = run.text;

  EXPECT_NE(out.find("시작 상태(모터별 시작 각도):\n" + start_line(1, a, "모드 Reset 고장 0x00") + "\n" +
                     start_line(2, m2, "모드 Reset 고장 0x00") + "\n" + start_line(3, m3, "모드 Reset 고장 0x00") + "\n"),
            std::string::npos) << out;
  // 버스마다 한 줄. 최소 ~ 최대가 각도를 따라 넓어진다. 정상일 때는 모드·고장을 붙이지 않는다.
  const std::string rest = "  " + cell(2, m2, m2, m2) + "  " + cell(3, m3, m3, m3) + "\n";
  EXPECT_NE(out.find("\nvcan1  " + cell(1, a, a, a) + rest), std::string::npos) << out;
  EXPECT_NE(out.find("\nvcan1  " + cell(1, b, a, b) + rest), std::string::npos) << out;
  EXPECT_NE(out.find("\nvcan1  " + cell(1, c, c, b) + rest), std::string::npos) << out;
  EXPECT_EQ(out.find("!!"), std::string::npos) << out;
  EXPECT_NE(out.find("기록 1: FL_knee 접힘 끝"), std::string::npos) << out;
  const std::string table = "한계(이번 실행의 최소·최대)\n버스\t모터\t시작\t최소\t최대\t범위(rad)\t범위(도)\n" +
                            limit_row(1, a, c, b) + limit_row(2, m2, m2, m2) + limit_row(3, m3, m3, m3) +
                            "기록 1개, 무응답이 있던 모터: 없음, 송신 실패 0\n";
  EXPECT_NE(out.find(table), std::string::npos) << out;

  const auto lines = lines_of(path);
  ASSERT_GE(lines.size(), 5u);
  EXPECT_EQ(lines[0].rfind("# joint_record 시작 ", 0), 0u);
  EXPECT_EQ(lines[1], "# 배치: vcan1:1,2,3");
  EXPECT_EQ(lines[3], "번호\t경과초\t이름표\tvcan1:1\tvcan1:2\tvcan1:3");
  // 중간 저장 묶음이 기록 줄보다 먼저 올 수 있다. 기록 줄은 번호로 찾는다.
  const auto rec = std::find_if(lines.begin(), lines.end(), [](const std::string& l) { return l.rfind("1\t", 0) == 0; });
  ASSERT_NE(rec, lines.end());
  const auto r1 = tabs(*rec);
  ASSERT_EQ(r1.size(), 6u) << *rec;
  EXPECT_EQ(r1, (std::vector<std::string>{"1", r1[1], "FL_knee 접힘 끝", num("%.3f", a), num("%.3f", m2), num("%.3f", m3)}));
  EXPECT_EQ(std::count_if(lines.begin(), lines.end(), [](const std::string& l) { return l.rfind("2\t", 0) == 0; }), 0)
      << "빈 줄이 기록됐다";
  std::string file;
  for (const auto& l : lines) file += l + "\n";
  EXPECT_NE(file.find(table), std::string::npos) << file;  // 끝의 표가 파일에도 있다
  stops_by_motor(motors.received(), {1, 2, 3});
  std::filesystem::remove(path);
}

// 2. 입력 끝(EOF)으로도 끝난다. Enter 없이 남은 글자는 기록하지 않는다.
TEST_F(CanToolsVcan, JointRecordEndsAtEof) {
  const std::string path = temp_path("eof");
  FakeMotors motors({{1, {.position = 0.25}}});
  ASSERT_TRUE(motors.ok());
  RecordRun run({path, "vcan1:1"});
  std::this_thread::sleep_for(150ms);
  run.type("a\nb");
  std::this_thread::sleep_for(30ms);
  EXPECT_EQ(run.finish(), 0) << run.text;
  motors.stop();
  const auto lines = lines_of(path);
  ASSERT_GE(lines.size(), 6u);
  const auto r1 = tabs(lines[4]);
  ASSERT_EQ(r1.size(), 4u) << lines[4];
  EXPECT_EQ(r1, (std::vector<std::string>{"1", r1[1], "a", num("%.3f", decoded(0.25))}));
  EXPECT_EQ(lines[5].rfind("한계", 0), 0u) << "b가 기록됐다";
  stops_by_motor(motors.received(), {1});
  std::filesystem::remove(path);
}

// 4. 침묵하는 모터
TEST_F(CanToolsVcan, JointRecordSilentMotor) {
  const std::string path = temp_path("silent");
  FakeMotors motors({{1, {.position = 0.5}}, {2, {.act = Act::Silent}}});
  ASSERT_TRUE(motors.ok());
  RecordRun run({path, "vcan1:1,2"});
  std::this_thread::sleep_for(350ms);  // 시작 상태는 화면 주기 두 번(200 ms) 뒤에 나온다
  run.type("memo\n\n");
  ASSERT_TRUE(run.ends_within(1000ms));
  EXPECT_EQ(run.finish(), 1) << run.text;
  motors.stop();
  const double a = decoded(0.5);
  EXPECT_NE(run.text.find(start_line(1, a, "모드 Reset 고장 0x00") + "\nvcan1    2: 무응답 !!\n"
                                                                     "!! 응답 없는 모터: vcan1:2\n"),
            std::string::npos) << run.text;
  EXPECT_NE(run.text.find("\nvcan1  " + cell(1, a, a, a) + "  " + kSilentCell + "\n"), std::string::npos) << run.text;
  EXPECT_NE(run.text.find("vcan1\t2\t-\t-\t-\t-\t-\t피드백 없음"), std::string::npos) << run.text;
  EXPECT_NE(run.text.find("무응답이 있던 모터: vcan1:2,"), std::string::npos) << run.text;
  const auto lines = lines_of(path);
  ASSERT_GE(lines.size(), 5u);
  const auto r1 = tabs(lines[4]);
  ASSERT_EQ(r1.size(), 5u) << lines[4];
  EXPECT_EQ(r1, (std::vector<std::string>{"1", r1[1], "memo", num("%.3f", a), "-"}));
  const auto by = stops_by_motor(motors.received(), {1, 2});
  EXPECT_GT(by.at(2).size(), 3u);  // 답이 없어도 계속 묻는다
  std::filesystem::remove(path);
}

// 5. 시작 전에 다른 프로세스: 아무것도 보내지 않고 파일도 만들지 않는다
TEST_F(CanToolsVcan, JointRecordRefusesBeforeStart) {
  const std::string path = temp_path("intrude_before");
  FakeMotors motors({{1, {}}}, 0ms);
  ASSERT_TRUE(motors.ok());
  RecordRun run({path, "vcan1:1"}, {60ms, 20ms, 100ms});
  ASSERT_TRUE(run.ends_within(1000ms));
  EXPECT_EQ(run.finish(), 3) << run.text;
  std::this_thread::sleep_for(20ms);
  motors.stop();
  EXPECT_NE(run.text.find("아무것도 보내지 않고 끝낸다"), std::string::npos) << run.text;
  EXPECT_TRUE(motors.received().empty());
  EXPECT_FALSE(std::filesystem::exists(path));
}

// 5. 실행 중에 다른 프로세스: 바로 멈추고 요약은 남긴다
TEST_F(CanToolsVcan, JointRecordStopsWhenAnotherProcessAppears) {
  const std::string path = temp_path("intrude_mid");
  FakeMotors motors({{1, {}}, {2, {}}}, 250ms);
  ASSERT_TRUE(motors.ok());
  RecordRun run({path, "vcan1:1,2"});
  ASSERT_TRUE(run.ends_within(1500ms)) << "멈추지 않았다";
  EXPECT_EQ(run.finish(), 3) << run.text;
  std::this_thread::sleep_for(20ms);
  motors.stop();
  EXPECT_NE(run.text.find("[vcan1] 호스트 명령 감지"), std::string::npos) << run.text;
  EXPECT_NE(run.text.find("멈춘다"), std::string::npos) << run.text;
  const auto lines = lines_of(path);
  ASSERT_FALSE(lines.empty());
  EXPECT_NE(lines.back().find("기록 0개"), std::string::npos);
  EXPECT_FALSE(stops_by_motor(motors.received(), {1, 2}).empty());
  std::filesystem::remove(path);
}

// 6. 모터마다 대략 poll_period 간격. 몰아 보내지 않는다.
TEST_F(CanToolsVcan, JointRecordPacesStopFrames) {
  const std::string path = temp_path("pace");
  FakeMotors motors({{1, {}}, {2, {}}, {3, {}}});
  ASSERT_TRUE(motors.ok());
  const auto t0 = Clock::now();
  RecordRun run({path, "vcan1:1,2,3"}, {30ms, 40ms, 100ms});
  std::this_thread::sleep_for(600ms);
  run.type("q\n");
  ASSERT_TRUE(run.ends_within(1000ms));
  EXPECT_EQ(run.finish(), 0) << run.text;
  const auto elapsed = Clock::now() - t0;
  motors.stop();
  const auto by = stops_by_motor(motors.received(), {1, 2, 3});
  ASSERT_EQ(by.size(), 3u);
  for (const auto& [id, times] : by) {
    EXPECT_LE(static_cast<long>(times.size()), elapsed / 40ms + 2) << int{id};
    EXPECT_GE(times.size(), 10u) << int{id};
    for (size_t i = 1; i < times.size(); ++i) EXPECT_GE(times[i] - times[i - 1], 20ms) << int{id} << " " << i;
  }
  std::filesystem::remove(path);
}

// 7. 출력 파일이 있으면 덮어쓰지 않고, 아무것도 보내지 않는다
TEST_F(CanToolsVcan, JointRecordKeepsExistingFile) {
  const std::string path = temp_path("exists");
  { std::ofstream(path) << "keep\n"; }
  FakeMotors motors({{1, Motor{}}});
  ASSERT_TRUE(motors.ok());
  RecordRun run({path, "vcan1:1"});
  ASSERT_TRUE(run.ends_within(1000ms));
  EXPECT_EQ(run.finish(), 2) << run.text;
  motors.stop();
  EXPECT_NE(run.text.find("만들기 실패(덮어쓰지 않는다)"), std::string::npos) << run.text;
  EXPECT_EQ(lines_of(path), std::vector<std::string>{"keep"});
  EXPECT_TRUE(motors.received().empty());
  std::filesystem::remove(path);
}

// 8. 고장 비트와 Reset이 아닌 모드가 눈에 띄게 나온다
TEST_F(CanToolsVcan, JointRecordShowsModeAndFault) {
  const std::string path = temp_path("fault");
  FakeMotors motors({{1, {.position = 0.0, .mode = 2, .fault = 0x05}}, {2, {}}});
  ASSERT_TRUE(motors.ok());
  RecordRun run({path, "vcan1:1,2"});
  std::this_thread::sleep_for(250ms);
  run.type("q\n");
  ASSERT_TRUE(run.ends_within(1000ms));
  EXPECT_EQ(run.finish(), 0) << run.text;
  motors.stop();
  const double z = decoded(0.0);
  EXPECT_NE(run.text.find(start_line(1, z, "모드 Motor 고장 0x05") + "  !!\n" + start_line(2, z, "모드 Reset 고장 0x00") +
                          "\n"),
            std::string::npos) << run.text;
  // 정상이 아닌 모터만 줄 끝에 붙는다
  EXPECT_NE(run.text.find("\nvcan1  " + cell(1, z, z, z) + "  " + cell(2, z, z, z) + "  !! 1: 모드 Motor 고장 0x05\n"),
            std::string::npos) << run.text;
  EXPECT_EQ(run.text.find("!! 2:"), std::string::npos) << run.text;
  stops_by_motor(motors.received(), {1, 2});
  std::filesystem::remove(path);
}
