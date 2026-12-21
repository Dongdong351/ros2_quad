#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <numbers>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "fake_imu.hpp"
#include "quad_hardware/imu_monitor.hpp"

using namespace std::chrono_literals;
namespace tools = quad_hardware::tools;
using Clock = std::chrono::steady_clock;

namespace {

constexpr tools::ImuMonitorTiming kFast{100ms, 100ms};
constexpr const char* kNoDevice = "/tmp/quad_imu_monitor_none/iahrs";  // 없는 경로
constexpr double kPi = std::numbers::pi;

// 장치 레코드에서 시각을 뺀 나머지. 사원수 칸은 장치 순서(w x y z)로 적는다. 가속도 g, 각속도 deg/s.
std::string tail(std::array<double, 3> accel_g, std::array<double, 3> gyro_dps, std::array<double, 4> quat_fields) {
  char b[256];
  std::snprintf(b, sizeof(b), ",25.0,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,0,0,0,%.6f,%.6f,%.6f,%.6f,0,0,0", accel_g[0],
                accel_g[1], accel_g[2], gyro_dps[0], gyro_dps[1], gyro_dps[2], quat_fields[0], quat_fields[1],
                quat_fields[2], quat_fields[3]);
  return b;
}
// 실제 장치가 수평에서 낸 레코드(comm_test_20261111/logs/imu_capture.txt 첫 줄)의 시각 뒤
const std::string kRealLevel =
    ",31.0,-0.005,0.011,0.999,-0.019,0.047,0.069,0.073,-0.064,-0.007,0.999832,0.008547,0.006236,-0.014988,-0.000,0.000,"
    "0.000";

// 한 축으로 30도 기울인 자세. 가속도는 사원수와 따로, 회전 행렬로 직접 만든다(정지: 위쪽으로 +1 g).
// 코 내림 = +y 축으로 +30도: 가속도 (−sin, 0, cos), 사원수 (cos15°, 0, sin15°, 0)
// 오른쪽 내림 = +x 축으로 +30도: 가속도 (0, sin, cos), 사원수 (cos15°, sin15°, 0, 0)
const double kS = std::sin(kPi / 6), kC = std::cos(kPi / 6), kHc = std::cos(kPi / 12), kHs = std::sin(kPi / 12);
const std::string kNoseDown = tail({-kS, 0, kC}, {10, -20, 30}, {kHc, 0, kHs, 0});
const std::string kRightDown = tail({0, kS, kC}, {0, 0, 0}, {kHc, kHs, 0, 0});
// 장치가 사원수를 x y z w 순서로 낸다고 잘못 가정한 경우: 같은 자세를 성분만 뒤섞어 싣는다.
const std::string kLevelWrongOrder = tail({0, 0, 1}, {0, 0, 0}, {0, 0, 0, 1});
const std::string kNoseDownWrongOrder = tail({-kS, 0, kC}, {0, 0, 0}, {0, kHs, 0, kHc});

std::string temp_path(const std::string& name) {
  const auto p = std::filesystem::temp_directory_path() /
                 ("quad_imu_monitor_" + std::to_string(::getpid()) + "_" + name + ".txt");
  std::filesystem::remove(p);
  return p.string();
}
std::vector<std::string> lines_of(const std::string& s) {
  std::vector<std::string> v;
  std::istringstream in(s);
  for (std::string l; std::getline(in, l);) v.push_back(l);
  return v;
}
std::vector<std::string> file_lines(const std::string& path) {
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  return lines_of(ss.str());
}
std::vector<double> numbers_after_label(const std::string& line) {
  std::vector<std::string> cells;
  std::istringstream in(line);
  for (std::string c; std::getline(in, c, '\t');) cells.push_back(c);
  std::vector<double> v;
  for (size_t i = 3; i < cells.size(); ++i) v.push_back(cells[i] == "-" ? std::nan("") : std::stod(cells[i]));
  return v;
}
bool has_line(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// 도구를 스레드에서 돌리고, 표준 입력 대신 파이프로 줄을 넣는다(test_can_tools의 RecordRun과 같은 방식).
class MonitorRun {
 public:
  explicit MonitorRun(const std::vector<std::string>& args) {
    if (args.size() == 2 && args[1] != kNoDevice) fake::only_pts(args[1]);
    EXPECT_EQ(::pipe(fds_), 0);
    thread_ = std::thread([this, args] {
      code_ = tools::imu_monitor(args, out_, fds_[0], kFast);
      ended_ = true;
    });
  }
  ~MonitorRun() { finish(); }
  void type(const std::string& s) { EXPECT_EQ(::write(fds_[1], s.data(), s.size()), static_cast<ssize_t>(s.size())); }
  bool ends_within(std::chrono::milliseconds t) {
    for (const auto until = Clock::now() + t; !ended_ && Clock::now() < until;) std::this_thread::sleep_for(5ms);
    return ended_;
  }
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

// 가짜 IMU가 4 ms마다(250 Hz) 지금 자세의 레코드를 보낸다.
class ImuMonitorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(imu.ok());
    path = temp_path(::testing::UnitTest::GetInstance()->current_test_info()->name());
  }
  // 안전 고정(IMU-03): 가짜 IMU에 온 바이트는 접속 명령뿐이다.
  void TearDown() override {
    stop_sending();
    EXPECT_TRUE(fake::only_connect_commands(imu.received())) << imu.received();
    std::filesystem::remove(path);
  }
  void send(const std::string& record_tail) {
    {
      std::lock_guard lock(mutex);
      current = record_tail;
    }
    if (!sender.joinable())
      sender = std::thread([this] {
        for (int t = 1000; !stop; t += 4) {
          std::string r;
          {
            std::lock_guard lock(mutex);
            r = std::to_string(t) + current + "\r\n";
          }
          imu.send(r);  // 수신기가 아직 열지 않아 버퍼가 차면 버린다
          std::this_thread::sleep_for(4ms);
        }
      });
  }
  void stop_sending() {
    stop = true;
    if (sender.joinable()) sender.join();
  }
  // 수신기가 접속 명령을 다 보내고 받기 시작할 때까지
  void wait_connected() {
    for (const auto until = Clock::now() + 2s; imu.received() != fake::connect_bytes() && Clock::now() < until;)
      std::this_thread::sleep_for(5ms);
    ASSERT_EQ(imu.received(), fake::connect_bytes());
    std::this_thread::sleep_for(250ms);  // 접속 뒤 100 ms 버림 + 화면 한 줄 이상
  }
  // 자세를 바꾸고 화면이 두 줄 이상 지난 뒤 기록한다
  void hold_and_record(MonitorRun& run, const std::string& record_tail, const std::string& label) {
    send(record_tail);
    std::this_thread::sleep_for(250ms);
    run.type(label + "\n");
    std::this_thread::sleep_for(20ms);
  }

  fake::FakeImu imu;
  std::string path;
  std::mutex mutex;
  std::string current;
  std::atomic<bool> stop{false};
  std::thread sender;
};

// 1·2·4·5. 수평(실제 장치 레코드), 코 내림, 오른쪽 내림. 중력 방향의 부호, 두 방향의 일치, 각속도 부호,
// 기록 파일, q로 끝, 끝의 요약.
TEST_F(ImuMonitorTest, PosesRecordsAndSummary) {
  send(kRealLevel);
  MonitorRun run({path, imu.path()});
  wait_connected();
  hold_and_record(run, kRealLevel, "수평");
  hold_and_record(run, kNoseDown, "코 내림");
  hold_and_record(run, kRightDown, "오른쪽 내림");
  run.type("\n");  // 이름표 없는 기록
  std::this_thread::sleep_for(20ms);
  run.type("q\n");
  ASSERT_TRUE(run.ends_within(1s));
  EXPECT_EQ(run.finish(), 0) << run.text;
  EXPECT_EQ(imu.received(), fake::connect_bytes());

  // 화면: 안내, 0.1초마다 한 줄, 기록 알림, 요약
  const std::string& t = run.text;
  EXPECT_TRUE(has_line(t, "수평 [0, 0, -1], 코를 내리면 x +, 오른쪽을 내리면 y -")) << t;
  EXPECT_TRUE(has_line(t, "IMU " + imu.path() + " 수신 시작")) << t;  // 수신기 로그를 그대로 낸다
  EXPECT_TRUE(has_line(t, "중력(사원수) +0.01 -0.02 -1.00  중력(가속도) +0.01 -0.01 -1.00  차이   0.6도")) << t;
  EXPECT_TRUE(has_line(t, "중력(사원수) +0.50 -0.00 -0.87  중력(가속도) +0.50 -0.00 -0.87  차이   0.0도"
                          "  각속도 +0.17 -0.35 +0.52")) << t;
  EXPECT_TRUE(has_line(t, "중력(사원수) -0.00 -0.50 -0.87  중력(가속도) -0.00 -0.50 -0.87  차이   0.0도")) << t;
  for (const auto& l : lines_of(t)) EXPECT_FALSE(has_line(l, "도  각속도") && has_line(l, "!!")) << l;  // 안내문에는 있다
  EXPECT_TRUE(has_line(t, "기록 2: 코 내림")) << t;
  EXPECT_TRUE(has_line(t, "기록 4: (이름표 없음)")) << t;
  EXPECT_TRUE(has_line(t, "요약: 받은 표본 ")) << t;
  EXPECT_TRUE(has_line(t, "잘못된 레코드 0, 누락 0, 접속 1, 접속 실패 0, 기록 4개, 끝날 때 IMU 있음")) << t;

  // 파일: 머리 4줄, 기록 4줄, 요약 1줄
  const auto f = file_lines(path);
  ASSERT_EQ(f.size(), 9u) << run.text;
  EXPECT_EQ(f[0].rfind("# imu_monitor 시작 ", 0), 0u);
  EXPECT_EQ(f[1], "# 장치: " + imu.path());
  EXPECT_EQ(f[3].rfind("번호\t경과초\t이름표\tqx\tqy\tqz\tqw\t중력q_x", 0), 0u);
  EXPECT_EQ(f[4].rfind("1\t", 0), 0u);
  EXPECT_NE(f[4].find("\t수평\t"), std::string::npos);
  EXPECT_NE(f[7].find("\t\t"), std::string::npos);  // 빈 이름표
  EXPECT_EQ(f[8].rfind("요약: ", 0), 0u);

  // 칸: qx qy qz qw, 중력 xyz(사원수), 가속도 xyz, 각속도 xyz, 차이
  const auto level = numbers_after_label(f[4]), nose = numbers_after_label(f[5]), right = numbers_after_label(f[6]);
  ASSERT_EQ(level.size(), 14u);
  EXPECT_NEAR(level[4], 0.0127, 1e-3);   // 사람이 손으로 확인한 값: 수평에서 [0.012, −0.017, −1.000]
  EXPECT_NEAR(level[5], -0.0169, 1e-3);
  EXPECT_NEAR(level[6], -1.0, 1e-3);
  EXPECT_LT(level[13], 2.0);
  EXPECT_NEAR(nose[4], 0.5, 1e-3);       // 코를 내리면 x +
  EXPECT_NEAR(nose[5], 0.0, 1e-3);
  EXPECT_LT(nose[13], 0.1);
  EXPECT_NEAR(nose[10], 10 * kPi / 180, 1e-3);  // 각속도 부호 그대로
  EXPECT_NEAR(nose[11], -20 * kPi / 180, 1e-3);
  EXPECT_NEAR(nose[12], 30 * kPi / 180, 1e-3);
  EXPECT_NEAR(right[4], 0.0, 1e-3);
  EXPECT_NEAR(right[5], -0.5, 1e-3);     // 오른쪽을 내리면 y −
  EXPECT_LT(right[13], 0.1);
}

// 3. 사원수 성분 순서가 틀리면 수평에서는 드러나지 않고, 기울이면 차이가 커져 !!가 붙는다.
TEST_F(ImuMonitorTest, WrongQuaternionOrderIsCaughtWhenTilted) {
  send(kLevelWrongOrder);
  MonitorRun run({path, imu.path()});
  wait_connected();
  hold_and_record(run, kLevelWrongOrder, "수평 틀린 순서");
  hold_and_record(run, kNoseDownWrongOrder, "코 내림 틀린 순서");
  run.type("q\n");
  ASSERT_TRUE(run.ends_within(1s));
  EXPECT_EQ(run.finish(), 0);
  const auto f = file_lines(path);
  ASSERT_EQ(f.size(), 7u) << run.text;
  EXPECT_LT(numbers_after_label(f[4])[13], 0.1);   // 수평: 못 잡는다
  EXPECT_NEAR(numbers_after_label(f[5])[13], 60.0, 0.5);  // 30도 기울임이 60도 차이로
  EXPECT_TRUE(has_line(run.text, "중력(사원수) -0.50 -0.00 -0.87  중력(가속도) +0.50 -0.00 -0.87  차이  60.0도")) << run.text;
  bool flagged = false;
  for (const auto& l : lines_of(run.text))
    if (has_line(l, "차이  60.0도")) flagged = l.size() >= 4 && l.substr(l.size() - 4) == "  !!";
  EXPECT_TRUE(flagged) << run.text;
}

// 6. 데이터가 멈추면 IMU 없음(나이), 끝날 때 IMU가 없으면 종료 코드 1. 입력 끝(EOF)으로도 끝난다.
TEST_F(ImuMonitorTest, StaleImuAndEof) {
  send(kRightDown);
  MonitorRun run({path, imu.path()});
  wait_connected();
  stop_sending();
  std::this_thread::sleep_for(300ms);
  run.type("멈춘 뒤\n");
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(run.finish(), 1);  // EOF
  EXPECT_TRUE(has_line(run.text, "IMU 없음(나이 ")) << run.text;
  EXPECT_TRUE(has_line(run.text, "기록 1: 멈춘 뒤 (IMU 없음, 값은 '-')")) << run.text;
  EXPECT_TRUE(has_line(run.text, "끝날 때 IMU 없음")) << run.text;
  const auto f = file_lines(path);
  ASSERT_EQ(f.size(), 6u);
  EXPECT_TRUE(std::isnan(numbers_after_label(f[4])[0]));
}

// 6. 장치가 없다(없는 경로): 죽지 않고 IMU 없음, 열기 실패 로그 한 번, 종료 코드 1.
// 6. 장치가 출력을 시작하기 전(실기체 약 2초)에는 고장이 아니라 기다리는 중이라고 낸다. 접속은 한 번이다.
TEST_F(ImuMonitorTest, ShowsWaitingUntilDeviceStarts) {
  imu.run_device(400ms, kRightDown);
  MonitorRun run({path, imu.path()});
  std::this_thread::sleep_for(1000ms);
  run.type("q\n");
  ASSERT_TRUE(run.ends_within(1s));
  EXPECT_EQ(run.finish(), 0) << run.text;
  EXPECT_TRUE(has_line(run.text, "IMU 기다리는 중(접속 뒤 0.")) << run.text;
  EXPECT_TRUE(has_line(run.text, ", 보통 2초쯤 걸린다)")) << run.text;
  EXPECT_TRUE(has_line(run.text, "수신 시작(접속 뒤 0.4초)")) << run.text;
  EXPECT_TRUE(has_line(run.text, "중력(사원수) -0.00 -0.50 -0.87")) << run.text;
  // 끊김으로 보지 않는다. 접속 명령을 보내는 0.2초 동안의 첫 줄만 "IMU 없음(표본 없음)"일 수 있다(실행 파일은 첫 줄이 0.5초)
  EXPECT_FALSE(has_line(run.text, "IMU 없음(나이")) << run.text;
  EXPECT_TRUE(has_line(run.text, "접속 1, 접속 실패 0")) << run.text;
}

TEST_F(ImuMonitorTest, NoDevice) {
  MonitorRun run({path, kNoDevice});
  std::this_thread::sleep_for(350ms);
  run.type("q\n");
  ASSERT_TRUE(run.ends_within(1s));
  EXPECT_EQ(run.finish(), 1);
  EXPECT_TRUE(has_line(run.text, "IMU 없음(표본 없음)")) << run.text;
  EXPECT_TRUE(has_line(run.text, "열 수 없다")) << run.text;
  EXPECT_TRUE(has_line(run.text, "받은 표본 0, ")) << run.text;
  EXPECT_TRUE(has_line(run.text, "접속 0, 접속 실패 1")) << run.text;
}

// 5. 출력 파일이 이미 있으면 덮어쓰지 않고, IMU도 열지 않는다.
TEST_F(ImuMonitorTest, KeepsExistingFile) {
  std::ofstream(path) << "이전 기록\n";
  MonitorRun run({path, imu.path()});
  EXPECT_EQ(run.finish(), 2);
  EXPECT_TRUE(has_line(run.text, "덮어쓰지 않는다")) << run.text;
  EXPECT_EQ(file_lines(path), std::vector<std::string>{"이전 기록"});
  std::this_thread::sleep_for(50ms);
  EXPECT_TRUE(imu.received().empty());
}

// 8. 인자 오류는 종료 코드 2, 도움말은 0
TEST(ImuMonitorArgs, UsageErrors) {
  const auto run = [](std::vector<std::string> args) {
    std::ostringstream out;
    return tools::imu_monitor(args, out, -1, kFast);
  };
  EXPECT_EQ(run({}), 2);
  EXPECT_EQ(run({"/tmp/x.txt"}), 2);
  EXPECT_EQ(run({"/tmp/x.txt", ""}), 2);
  EXPECT_EQ(run({"/tmp/x.txt", kNoDevice, "extra"}), 2);
  EXPECT_EQ(run({"--help"}), 0);
}

}  // namespace
