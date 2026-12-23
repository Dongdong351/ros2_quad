#include <gtest/gtest.h>

#include <linux/can.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <csignal>
#include <cstring>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "fake_motors.hpp"
#include "quad_hardware/can_watchdog.hpp"
#include "quad_hardware/robstride.hpp"

using namespace quad_hardware;
using namespace std::chrono_literals;

namespace {
using Clock = tools::CanWatchdog::Clock;
using Frames = std::vector<can_frame>;

const std::vector<std::string> kBuses = {fake::only_vcan("vcan0"), fake::only_vcan("vcan1")};

// 유형 1. 값은 원시 16비트다(속도·토크는 0x8000이 0). 위치는 kp 0이면 쓰이지 않는다.
can_frame op(uint8_t motor, uint16_t kd, uint16_t kp = 0, uint16_t velocity = 0x8000, uint16_t torque = 0x8000,
             uint16_t position = 0x1234) {
  return fake::ext((1u << 24) | (uint32_t(torque) << 8) | motor,
                   {uint8_t(position >> 8), uint8_t(position), uint8_t(velocity >> 8), uint8_t(velocity),
                    uint8_t(kp >> 8), uint8_t(kp), uint8_t(kd >> 8), uint8_t(kd)});
}
can_frame to_can(const robstride::Frame& f) {
  can_frame cf = fake::ext(f.id);
  std::memcpy(cf.data, f.data.data(), 8);
  return cf;
}
bool same(const can_frame& a, const can_frame& b) {
  return a.can_id == b.can_id && a.len == b.len && std::memcmp(a.data, b.data, 8) == 0;
}

// 버스마다 모터 3개의 댐핑(quad_core Passive·Error의 명령 모양).
const Frames kDamp0 = {op(1, 0x1000), op(2, 0x2000), op(3, 0x2000)};
const Frames kDamp1 = {op(4, 0x1000), op(5, 0x2000), op(6, 0x2000)};

// 제어 프로세스 쪽 소켓. 비차단. 자기가 보낸 것은 돌아오지 않고 모터 쪽 소켓이 없으므로, 이 소켓에 오는 프레임은
// 감시 프로그램이 보낸 것뿐이다. 그래서 이 소켓이 감시 프로그램의 송신 기록도 맡는다.
class Host {
 public:
  explicit Host(const std::string& name) {
    fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = static_cast<int>(if_nametoindex(fake::only_vcan(name).c_str()));
    if (fd_ < 0 || addr.can_ifindex <= 0 || ::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
      if (fd_ >= 0) ::close(fd_);
      fd_ = -1;
    }
  }
  ~Host() { if (fd_ >= 0) ::close(fd_); }
  Host(const Host&) = delete;
  Host& operator=(const Host&) = delete;

  bool ok() const { return fd_ >= 0; }
  void send(const can_frame& cf) const { ASSERT_EQ(::write(fd_, &cf, sizeof(cf)), static_cast<ssize_t>(sizeof(cf))); }
  // 지난 호출 뒤 감시 프로그램이 보낸 프레임. 불변식(유형 1, kp 0)을 여기서 모든 프레임에 확인한다.
  Frames taken() const {
    Frames out;
    for (can_frame cf{}; fd_ >= 0 && ::read(fd_, &cf, sizeof(cf)) == static_cast<ssize_t>(sizeof(cf));) {
      EXPECT_EQ((cf.can_id & CAN_EFF_MASK) >> 24, 1u) << "유형 1이 아닌 프레임을 보냈다";
      EXPECT_EQ(cf.data[4] | cf.data[5], 0) << "kp가 0이 아닌 프레임을 보냈다";
      out.push_back(cf);
    }
    return out;
  }

 private:
  int fd_{-1};
};

}  // namespace

// ---- 인자 해석 (vcan 없이 돈다) ----

TEST(CanWatchdogArgs, UsageErrors) {
  std::sig_atomic_t stop = 1;
  std::string text;
  const auto run = [&](const std::vector<std::string>& args) {
    for (const auto& a : args) if (!a.empty() && a[0] != '-') fake::only_vcan(a);
    std::ostringstream out;
    const int code = tools::can_watchdog(args, out, stop);
    text = out.str();
    return code;
  };
  EXPECT_EQ(run({}), 2);
  EXPECT_NE(text.find("사용법: can_watchdog"), std::string::npos) << text;
  EXPECT_EQ(run({"--help"}), 2);  // 옵션은 없다
  EXPECT_NE(text.find("인자 오류: --help"), std::string::npos) << text;
  EXPECT_EQ(run({"vcan0", "vcan0"}), 2);  // 같은 버스 두 번이면 자기 프레임을 호스트 명령으로 본다
  EXPECT_NE(text.find("인자 오류: vcan0"), std::string::npos) << text;
  EXPECT_EQ(run({"vcan_absent"}), 2);
  EXPECT_NE(text.find("vcan_absent 열기 실패: "), std::string::npos) << text;
  EXPECT_NE(text.find("errno "), std::string::npos) << text;
}

// ---- vcan 위의 시험. 시각은 가짜로 10 ms씩 옮긴다 ----

class WatchdogVcan : public ::testing::Test {
 protected:
  void SetUp() override {
    for (const auto& bus : kBuses)
      if (if_nametoindex(bus.c_str()) == 0)
        GTEST_SKIP() << bus << " 없음. sudo modprobe vcan && sudo ip link add " << bus << " type vcan && sudo ip link set "
                     << bus << " up";
    ASSERT_TRUE(host[0].ok() && host[1].ok());
    ASSERT_TRUE(watchdog.open(kBuses)) << log.str();
  }
  void TearDown() override {  // 남은 프레임도 불변식을 확인한다
    host[0].taken();
    host[1].taken();
  }

  static void deliver() { std::this_thread::sleep_for(2ms); }  // vcan 전달 시간
  // 버스마다 frames를 보내고, 시각을 dt 옮겨 step한다.
  void tick(const std::array<Frames, 2>& frames = {}, std::chrono::milliseconds dt = 10ms) {
    for (int b = 0; b < 2; ++b)
      for (const auto& cf : frames[b]) host[b].send(cf);
    deliver();
    now += dt;
    watchdog.step(now);
  }
  // duration 동안 10 ms마다 frames를 보낸다.
  void run(const std::array<Frames, 2>& frames, std::chrono::milliseconds duration) {
    for (auto t = 0ms; t < duration; t += 10ms) tick(frames);
  }
  Frames taken(int b) {
    deliver();
    return host[b].taken();
  }
  bool logged(const std::string& s) const { return log.str().find(s) != std::string::npos; }

  std::ostringstream log;
  tools::CanWatchdog watchdog{log};
  Clock::time_point now{};
  Host host[2]{Host(kBuses[0]), Host(kBuses[1])};
};

TEST_F(WatchdogVcan, ExitsOnSignalWithoutSending) {
  std::sig_atomic_t stop = 1;
  std::ostringstream out;
  EXPECT_EQ(tools::can_watchdog(kBuses, out, stop), 0) << out.str();
  EXPECT_NE(out.str().find("아무것도 보내지 않는다"), std::string::npos) << out.str();
  EXPECT_TRUE(taken(0).empty());
  EXPECT_TRUE(taken(1).empty());
}

// 시작·활성화의 짧은 묶음은 무장하지 않는다. 그 뒤 오래 조용해도 아무것도 보내지 않는다.
TEST_F(WatchdogVcan, ShortBurstsNeverArm) {
  run({kDamp0, kDamp1}, 400ms);  // arm_time(500 ms)보다 짧다
  for (int i = 0; i < 100; ++i) tick();
  for (int burst = 0; burst < 10; ++burst) {  // 묶음 20 ms, 쉼 120 ms(on_activate의 모양)
    tick({kDamp0, kDamp1});
    tick({kDamp0, kDamp1});
    for (int i = 0; i < 12; ++i) tick();
  }
  for (int i = 0; i < 100; ++i) tick();
  EXPECT_TRUE(taken(0).empty());
  EXPECT_TRUE(taken(1).empty());
  EXPECT_FALSE(logged("무장")) << log.str();
}

// 무장한 버스가 100 ms까지 조용하면 아무것도 없다. 넘으면 그 버스에만 템플릿을 바이트 그대로 step마다 보낸다.
TEST_F(WatchdogVcan, TakesOverOnlySilentBusAfterSilence) {
  run({kDamp0, kDamp1}, 600ms);
  EXPECT_TRUE(logged("[vcan0] 무장: 제어 프로세스가 모터를 돌리고 있다. 댐핑 템플릿이 있는 모터: 1 2 3\n")) << log.str();
  EXPECT_TRUE(logged("[vcan1] 무장: 제어 프로세스가 모터를 돌리고 있다. 댐핑 템플릿이 있는 모터: 4 5 6\n")) << log.str();

  for (int i = 0; i < 10; ++i) tick({Frames{}, kDamp1});  // vcan0은 100 ms 조용, vcan1은 계속 보낸다
  EXPECT_TRUE(taken(0).empty());
  for (int step = 0; step < 5; ++step) {
    tick({Frames{}, kDamp1});
    const Frames sent = taken(0);
    ASSERT_EQ(sent.size(), 3u) << "step " << step;
    for (std::size_t k = 0; k < 3; ++k) EXPECT_TRUE(same(sent[k], kDamp0[k])) << "step " << step << " 모터 " << k + 1;
  }
  EXPECT_TRUE(taken(1).empty());
  EXPECT_TRUE(logged("[vcan0] 대신 보내기 시작: 제어 프로세스가 110 ms 조용하다. 댐핑 모터 3개\n")) << log.str();
  EXPECT_FALSE(logged("[vcan1] 대신")) << log.str();
}

// 규칙 1: 감시 프로그램이 오래 못 돌아도, 그동안 쌓인 호스트 프레임을 먼저 읽으므로 조용하다고 보지 않는다.
TEST_F(WatchdogVcan, QueuedFramesCountAsAlive) {
  run({kDamp0, kDamp1}, 600ms);
  tick({kDamp0, kDamp1}, 300ms);
  EXPECT_TRUE(taken(0).empty());
  EXPECT_TRUE(taken(1).empty());
  EXPECT_FALSE(logged("대신 보내기 시작")) << log.str();
}

// 규칙 3: kp, 속도, 토크가 0이 아니거나 kd가 0인 프레임은 템플릿이 아니다. 새 템플릿이 옛것을 바꾼다.
// 템플릿이 없는 모터에는 아무것도 보내지 않는다. 실제 인코더로 만든 댐핑(두 모델)은 템플릿이다.
TEST_F(WatchdogVcan, TemplateRules) {
  robstride::Frame rs03, rs04;
  ASSERT_EQ(robstride::encode_operation(robstride::Model::RS03, 6, {0.7, 0, 0, 0, 25}, rs03), robstride::EncodeStatus::Ok);
  ASSERT_EQ(robstride::encode_operation(robstride::Model::RS04, 7, {-1.2, 0, 0, 0, 50}, rs04), robstride::EncodeStatus::Ok);
  const can_frame first1 = op(1, 0x1000, 0, 0x8000, 0x8000, 0x1111);
  const can_frame old5 = op(5, 0x1000, 0, 0x8000, 0x8000, 0x2222);
  const can_frame new5 = op(5, 0x3000, 0, 0x8000, 0x8000, 0x3333);
  // 모터 1: kp 있음(서기 명령), 2: 속도 0 아님, 3: 토크 0 아님, 4: kd 0
  const Frames never = {op(1, 0x1000, 1), op(2, 0x1000, 0, 0x8001), op(3, 0x1000, 0, 0x8000, 0x7FFF), op(4, 0)};
  Frames early = never, late = never;
  for (const can_frame& cf : {first1, old5, to_can(rs03), to_can(rs04)}) early.push_back(cf);
  for (const can_frame& cf : {new5, to_can(rs03), to_can(rs04)}) late.push_back(cf);
  run({early, Frames{}}, 300ms);
  run({late, Frames{}}, 300ms);  // 모터 1은 kp 있는 명령뿐, 모터 5는 새 댐핑
  EXPECT_TRUE(logged("[vcan0] 무장: 제어 프로세스가 모터를 돌리고 있다. 댐핑 템플릿이 있는 모터: 1 5 6 7\n")) << log.str();

  for (int i = 0; i < 11; ++i) tick();
  const Frames sent = taken(0);
  ASSERT_EQ(sent.size(), 4u);
  EXPECT_TRUE(same(sent[0], first1));
  EXPECT_TRUE(same(sent[1], new5));
  EXPECT_TRUE(same(sent[2], to_can(rs03)));
  EXPECT_TRUE(same(sent[3], to_can(rs04)));
  EXPECT_TRUE(taken(1).empty());
}

// 대신 보내는 중에 호스트 명령(무엇이든)이 보이면 그 step부터 멈춘다. 무장은 남아, 다시 조용하면 다시 보낸다.
TEST_F(WatchdogVcan, HostReturnStopsTakeOver) {
  run({kDamp0, kDamp1}, 600ms);
  for (int i = 0; i < 11; ++i) tick();
  EXPECT_EQ(taken(0).size(), 3u);
  EXPECT_EQ(taken(1).size(), 3u);

  tick({Frames{to_can(robstride::encode_read_can_timeout(1))}, Frames{}});  // 유형 17도 호스트 명령이다
  EXPECT_TRUE(taken(0).empty());
  EXPECT_EQ(taken(1).size(), 3u);
  EXPECT_TRUE(logged("[vcan0] 대신 보내기 멈춤: 제어 프로세스의 명령이 다시 보인다\n")) << log.str();

  for (int i = 0; i < 10; ++i) tick();
  EXPECT_TRUE(taken(0).empty());
  EXPECT_EQ(taken(1).size(), 30u);
  tick();
  const Frames again = taken(0);
  ASSERT_EQ(again.size(), 3u);
  for (std::size_t k = 0; k < 3; ++k) EXPECT_TRUE(same(again[k], kDamp0[k]));
  EXPECT_FALSE(logged("무장 해제")) << log.str();
}

// 정지(유형 4)는 무장을 푼다. 그 뒤 조용해도 보내지 않는다. 짧은 이어짐으로는 다시 무장하지 않고, 새로 오래
// 이어지면 다시 무장한다. 대신 보내는 중의 정지는 그 step부터 멈추고 무장도 푼다.
TEST_F(WatchdogVcan, StopDisarms) {
  run({kDamp0, Frames{}}, 600ms);
  tick({Frames{to_can(robstride::encode_stop(1))}, Frames{}});
  EXPECT_TRUE(logged("[vcan0] 무장 해제: 제어 프로세스가 정지(유형 4)를 보냈다\n")) << log.str();
  for (int i = 0; i < 200; ++i) tick();
  EXPECT_TRUE(taken(0).empty());

  run({kDamp0, Frames{}}, 400ms);
  for (int i = 0; i < 20; ++i) tick();
  EXPECT_TRUE(taken(0).empty());

  run({kDamp0, Frames{}}, 600ms);
  for (int i = 0; i < 11; ++i) tick();
  EXPECT_EQ(taken(0).size(), 3u);

  tick({Frames{to_can(robstride::encode_stop(2))}, Frames{}});
  for (int i = 0; i < 50; ++i) tick();
  EXPECT_TRUE(taken(0).empty());
  EXPECT_TRUE(logged("[vcan0] 무장 해제: 제어 프로세스가 정지(유형 4)를 보냈다. 대신 보내기를 멈춘다\n")) << log.str();
  EXPECT_TRUE(taken(1).empty());
}
