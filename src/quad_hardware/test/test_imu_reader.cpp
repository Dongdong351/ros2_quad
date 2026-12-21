#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <functional>
#include <mutex>
#include <numbers>
#include <thread>
#include <utility>
#include <vector>

#include "fake_imu.hpp"
#include "quad_hardware/imu_reader.hpp"

using namespace std::chrono_literals;
using quad_hardware::ImuReader;
using Clock = ImuReader::Clock;
namespace fs = std::filesystem;

namespace {

constexpr double kG = 9.80665;

bool wait_until(const std::function<bool()>& done, std::chrono::milliseconds limit = 2000ms) {
  const auto deadline = Clock::now() + limit;
  while (!done()) {
    if (Clock::now() > deadline) return false;
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

std::size_t count_entries(const char* dir) {
  return static_cast<std::size_t>(std::distance(fs::directory_iterator(dir), fs::directory_iterator()));
}

class ImuReaderTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(imu.ok()); }
  // 안전 고정(IMU-03): 수신기가 보낸 바이트는 접속 명령 묶음뿐이다.
  void TearDown() override {
    reader.stop();
    EXPECT_TRUE(fake::only_connect_commands(imu.received())) << imu.received();
  }

  void connect() {
    reader.start(imu.path());
    ASSERT_TRUE(wait_until([&] { return reader.stats().connected.load(); }));
  }
  // 수신 시각을 돌려준다
  Clock::time_point wait_sample(uint64_t device_time_ms) {
    quad_hardware::iahrs::Sample s;
    Clock::time_point t{};
    EXPECT_TRUE(wait_until([&] { return reader.latest(s, t) && s.device_time_ms == device_time_ms; }))
        << device_time_ms;
    return t;
  }
  std::vector<std::pair<bool, std::string>> logs() {
    std::lock_guard lock(log_mutex);
    return log;
  }

  fake::FakeImu imu;
  std::mutex log_mutex;
  std::vector<std::pair<bool, std::string>> log;
  ImuReader reader{[this](bool ok, const std::string& text) {
    std::lock_guard lock(log_mutex);
    log.emplace_back(ok, text);
  }};
};

// 1. 접속하면 접속 명령만 정확히 한 번. 921600 8-N-1, 흐름 제어 없음, raw를 요청했다
TEST_F(ImuReaderTest, ConnectSendsOnlyRuntimeCommands) {
  connect();
  EXPECT_EQ(imu.received(), fake::connect_bytes());
  EXPECT_EQ(reader.stats().connects, 1u);
  // 안전 고정 검사 자체를 확인한다
  EXPECT_TRUE(fake::only_connect_commands("sd=0\no=1\n" + fake::connect_bytes()));
  EXPECT_FALSE(fake::only_connect_commands(fake::connect_bytes() + "fw\n"));
  EXPECT_FALSE(fake::only_connect_commands("o=1\n"));
  EXPECT_FALSE(fake::only_connect_commands("sd=0"));
  termios t{};
  ASSERT_EQ(::tcgetattr(imu.slave(), &t), 0);  // pty는 속도를 적용하지 않고 기록만 한다
  EXPECT_EQ(::cfgetospeed(&t), B921600);
  EXPECT_EQ(::cfgetispeed(&t), B921600);
  EXPECT_EQ(t.c_cflag & CSIZE, static_cast<tcflag_t>(CS8));
  EXPECT_EQ(t.c_cflag & (PARENB | CSTOPB | CRTSCTS), 0u);
  EXPECT_EQ(t.c_iflag & (IXON | IXOFF | ICRNL), 0u);
  EXPECT_EQ(t.c_lflag & (ICANON | ECHO), 0u);
}

// 2. 최신 표본과 작은 나이. 새 레코드가 오면 바뀐다
TEST_F(ImuReaderTest, LatestSampleAndAge) {
  connect();
  quad_hardware::iahrs::Sample s;
  Clock::time_point t;
  EXPECT_FALSE(reader.latest(s, t));  // 표본 전
  ASSERT_TRUE(imu.send(fake::imu_record(1000)));
  t = wait_sample(1000);
  ASSERT_TRUE(reader.latest(s, t));
  EXPECT_LT(Clock::now() - t, 100ms);
  EXPECT_EQ(s.orientation_xyzw, (std::array<double, 4>{0.1, 0.2, 0.3, 0.5}));
  EXPECT_DOUBLE_EQ(s.angular_velocity[0], std::numbers::pi);
  EXPECT_DOUBLE_EQ(s.angular_velocity[2], -std::numbers::pi / 2);
  EXPECT_DOUBLE_EQ(s.linear_acceleration[0], kG);
  EXPECT_DOUBLE_EQ(s.linear_acceleration[2], kG);

  ASSERT_TRUE(imu.send(fake::imu_record(1004, "0.9,0,0,0.1")));
  const auto t2 = wait_sample(1004);
  ASSERT_TRUE(reader.latest(s, t));
  EXPECT_GT(t2, Clock::time_point{});
  EXPECT_EQ(s.orientation_xyzw, (std::array<double, 4>{0, 0, 0.1, 0.9}));
  EXPECT_EQ(reader.stats().received, 2u);
  EXPECT_EQ(reader.stats().malformed, 0u);
  EXPECT_EQ(reader.stats().missing, 0u);
}

// 3. 나뉘어 온 레코드는 잇고, 잘린 레코드와 깨진 레코드는 버리고 센다
TEST_F(ImuReaderTest, BrokenRecordsAreCountedAndSkipped) {
  connect();
  const std::string r = fake::imu_record(8);
  ASSERT_TRUE(imu.send(r.substr(0, 20)));
  std::this_thread::sleep_for(20ms);
  ASSERT_TRUE(imu.send(r.substr(20)));
  wait_sample(8);
  ASSERT_TRUE(imu.send(fake::imu_record(12).substr(0, 30) + "\r\n" + "garbage\r\n" + "1,2,nan\r\n"));
  ASSERT_TRUE(wait_until([&] { return reader.stats().malformed == 3; }));
  ASSERT_TRUE(imu.send(fake::imu_record(16)));
  wait_sample(16);
  EXPECT_EQ(reader.stats().received, 2u);
  EXPECT_EQ(reader.stats().malformed, 3u);
  EXPECT_EQ(reader.stats().missing, 1u);  // 12가 빠졌다
}

// 4. 데이터가 멈추면 마지막 값을 지키고 나이만 커진다. 1초 동안 없으면 끊고 다시 접속해 명령을 다시 보낸다.
// 실패 로그는 한 번, 다시 붙어도 표본이 오기 전에는 수신 로그가 없다(IMU-06).
TEST_F(ImuReaderTest, SilenceAgesThenReconnects) {
  connect();
  ASSERT_TRUE(imu.send(fake::imu_record(40)));
  const auto t0 = wait_sample(40);
  quad_hardware::iahrs::Sample s;
  Clock::time_point t;
  std::this_thread::sleep_for(300ms);
  ASSERT_TRUE(reader.latest(s, t));
  EXPECT_EQ(t, t0);
  EXPECT_GE(Clock::now() - t, 300ms);
  EXPECT_TRUE(reader.stats().connected);

  ASSERT_TRUE(wait_until([&] { return !reader.stats().connected; }, 1500ms));
  ASSERT_TRUE(wait_until([&] { return reader.stats().connects == 2 && reader.stats().connected; }, 1500ms));
  EXPECT_EQ(imu.received(), fake::connect_bytes() + fake::connect_bytes());
  ASSERT_TRUE(reader.latest(s, t));  // 끊긴 뒤에도 마지막 값
  EXPECT_EQ(s.device_time_ms, 40u);
  EXPECT_EQ(t, t0);
  const auto l = logs();
  ASSERT_EQ(l.size(), 2u);
  EXPECT_TRUE(l[0].first);
  EXPECT_FALSE(l[1].first);
  EXPECT_NE(l[1].second.find("1초 동안 유효한 레코드가 없다"), std::string::npos) << l[1].second;
}

// 5·6. 없는 경로 → 생김 → 사라짐 → 다시 생김. 프로세스는 죽지 않고, 실패가 이어지는 동안 로그는 한 번,
// 다시 붙을 때마다 접속 명령을 다시 보낸다. 링크는 임시 디렉터리에 두고 가리키는 곳은 pty만 허용한다.
TEST_F(ImuReaderTest, ReconnectsWhenDeviceComesBack) {
  char dir_template[] = "/tmp/quad_imu_test_XXXXXX";
  ASSERT_NE(::mkdtemp(dir_template), nullptr);
  const fs::path dir = dir_template;
  const fs::path link = dir / "iahrs";
  const auto point_to = [&](const fake::FakeImu& target) { fs::create_symlink(fake::only_pts(target.path()), link); };

  reader.start(link.string());
  ASSERT_TRUE(wait_until([&] { return reader.stats().connect_failures >= 2; }, 2500ms));  // 즉시, 1초 뒤
  ASSERT_EQ(logs().size(), 1u);
  EXPECT_FALSE(logs()[0].first);
  EXPECT_NE(logs()[0].second.find("열 수 없다"), std::string::npos) << logs()[0].second;

  {
    fake::FakeImu a;
    ASSERT_TRUE(a.ok());
    point_to(a);
    ASSERT_TRUE(wait_until([&] { return reader.stats().connected.load(); }));
    ASSERT_TRUE(a.send(fake::imu_record(100)));
    wait_sample(100);
    EXPECT_EQ(a.received(), fake::connect_bytes());
    // 링크를 먼저 지운다. pty 번호는 다른 프로그램의 터미널에 다시 쓰일 수 있다.
    fs::remove(link);
    a.close();
    EXPECT_EQ(a.received(), fake::connect_bytes());
  }
  ASSERT_TRUE(wait_until([&] { return !reader.stats().connected; }));
  const uint64_t failures = reader.stats().connect_failures;
  ASSERT_TRUE(wait_until([&] { return reader.stats().connect_failures >= failures + 1; }, 2500ms));
  auto l = logs();
  ASSERT_EQ(l.size(), 3u);  // 실패, 수신, 끊김. 그 뒤의 열기 실패는 알리지 않는다
  EXPECT_TRUE(l[1].first);
  EXPECT_FALSE(l[2].first);
  EXPECT_NE(l[2].second.find("장치가 끊겼다"), std::string::npos) << l[2].second;

  fake::FakeImu b;
  ASSERT_TRUE(b.ok());
  point_to(b);
  ASSERT_TRUE(wait_until([&] { return reader.stats().connected.load(); }));
  ASSERT_TRUE(b.send(fake::imu_record(200)));
  wait_sample(200);
  EXPECT_EQ(b.received(), fake::connect_bytes());
  EXPECT_EQ(reader.stats().connects, 2u);
  l = logs();
  ASSERT_EQ(l.size(), 4u);
  EXPECT_TRUE(l[3].first);

  reader.stop();
  EXPECT_FALSE(reader.stats().connected);
  fs::remove_all(dir);
}

// 장치가 스스로 내는 레코드(시각 뒤). test_iahrs.cpp의 예와 같은 값
const std::string kDeviceTail = ",25.5,0,0.5,1,180,0,-90,0.1,0.2,0.3,0.5,0.1,0.2,0.3,4,5,6";

// 실기체: sd=0x1AF 뒤 약 2초 지나야 출력이 시작된다. 접속 한 번으로 받아야 한다. 일찍 다시 접속하면
// sd=0이 장치의 시작을 매번 되돌려 영영 받지 못한다(2026-12-21 실기체, 59초 동안 27번 접속, 표본 0).
TEST_F(ImuReaderTest, WaitsForSlowStartWithOneConnect) {
  imu.run_device(2000ms, kDeviceTail);
  reader.start(imu.path());
  quad_hardware::iahrs::Sample s;
  Clock::time_point t;
  ASSERT_TRUE(wait_until([&] { return reader.latest(s, t); }, 4000ms));
  EXPECT_EQ(s.orientation_xyzw, (std::array<double, 4>{0.1, 0.2, 0.3, 0.5}));
  EXPECT_EQ(reader.stats().connects, 1u);
  EXPECT_EQ(reader.stats().connect_failures, 0u);
  EXPECT_EQ(imu.received(), fake::connect_bytes());
  const auto l = logs();
  ASSERT_EQ(l.size(), 1u);
  EXPECT_TRUE(l[0].first);
  EXPECT_NE(l[0].second.find("수신 시작(접속 뒤 2."), std::string::npos) << l[0].second;  // 실제 지연을 잰다
}

// 출력이 한도 안에 시작되지 않으면 실패 로그 한 번 뒤 다시 접속한다. 장치가 늦지 않게 되면 받는다.
TEST_F(ImuReaderTest, NoStartWithinLimitLogsOnceAndReconnects) {
  std::mutex m;
  std::vector<std::pair<bool, std::string>> l;
  ImuReader r([&](bool ok, const std::string& text) {
    std::lock_guard lock(m);
    l.emplace_back(ok, text);
  }, {.first_record = 300ms, .silence = 1000ms, .retry = 100ms});
  imu.run_device(600ms, kDeviceTail);
  r.start(imu.path());
  ASSERT_TRUE(wait_until([&] { return r.stats().connects >= 3; }, 3000ms));
  EXPECT_EQ(r.stats().received, 0u);
  {
    std::lock_guard lock(m);
    ASSERT_EQ(l.size(), 1u);
    EXPECT_FALSE(l[0].first);
    EXPECT_NE(l[0].second.find("접속 뒤 0.3초 동안 레코드가 없다. 0.1초마다 다시 연결한다"), std::string::npos)
        << l[0].second;
  }
  imu.set_device(100ms, kDeviceTail);
  quad_hardware::iahrs::Sample s;
  Clock::time_point t;
  ASSERT_TRUE(wait_until([&] { return r.latest(s, t); }, 2000ms));
  r.stop();
  std::lock_guard lock(m);
  ASSERT_EQ(l.size(), 2u);
  EXPECT_TRUE(l[1].first);
}

// 7. 멈춤은 어느 단계에서든 곧 끝난다. 시작·멈춤을 되풀이해도 스레드와 파일 기술자가 남지 않는다
TEST_F(ImuReaderTest, StopIsPromptAndLeavesNothing) {
  const auto timed_stop = [&] {
    const auto t0 = Clock::now();
    reader.stop();
    return Clock::now() - t0;
  };
  reader.start("/tmp/quad_imu_test_none/iahrs");  // 재접속 대기 중
  ASSERT_TRUE(wait_until([&] { return reader.stats().connect_failures >= 1; }));
  EXPECT_LT(timed_stop(), 100ms);
  reader.start(imu.path());  // 접속 명령 사이
  std::this_thread::sleep_for(5ms);
  EXPECT_LT(timed_stop(), 100ms);
  connect();  // 읽는 중
  EXPECT_LT(timed_stop(), 100ms);

  const std::size_t fds = count_entries("/proc/self/fd"), threads = count_entries("/proc/self/task");
  for (int i = 0; i < 12; ++i) {
    reader.start(imu.path());
    if (i % 4 == 0) {
      ASSERT_TRUE(wait_until([&] { return reader.stats().connected.load(); }));
    }
    reader.start(imu.path());  // 멈추지 않고 다시 시작해도 하나뿐이다
    std::this_thread::sleep_for(std::chrono::milliseconds(i * 5));
    reader.stop();
  }
  EXPECT_EQ(count_entries("/proc/self/fd"), fds);
  EXPECT_EQ(count_entries("/proc/self/task"), threads);
}

// 8. latest()는 기다리지 않는다. 수신 스레드가 쉬지 않고 쓰는 동안에도 호출이 짧고, 표본이 찢어지지 않는다.
// 시간으로는 try_lock과 짧은 lock을 가르지 못한다(임계 구역이 수 µs). 기다리지 않음은 코드가 보장한다.
TEST_F(ImuReaderTest, LatestDoesNotBlockOrTear) {
  connect();
  std::atomic<bool> done{false};
  std::thread writer([&] {
    for (int t = 0; !done; t += 4) {
      imu.send(fake::imu_record(t % 100000));  // 버퍼가 차면 그냥 버린다
      std::this_thread::sleep_for(50us);
    }
  });
  std::vector<double> us;
  quad_hardware::iahrs::Sample s;
  Clock::time_point t;
  std::size_t got = 0, torn = 0;
  const auto end = Clock::now() + 300ms;
  while (Clock::now() < end) {
    const auto t0 = Clock::now();
    const bool ok = reader.latest(s, t);
    us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - t0).count());
    if (ok) {
      ++got;
      torn += s.linear_acceleration[0] != static_cast<double>(s.device_time_ms) / 1000.0 * kG;
    }
  }
  done = true;
  writer.join();
  std::sort(us.begin(), us.end());
  const double p999 = us[us.size() * 999 / 1000];
  std::printf("[latest] 호출 %zu, 성공 %zu, 받은 표본 %lu, 99.9%% %.2f us, 최대 %.1f us\n", us.size(), got,
              static_cast<unsigned long>(reader.stats().received.load()), p999, us.back());
  EXPECT_GT(reader.stats().received, 100u);
  EXPECT_GT(got, us.size() / 2);
  EXPECT_EQ(torn, 0u);
  EXPECT_LT(p999, 50.0);
}

}  // namespace
