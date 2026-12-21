#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <mutex>
#include <numbers>

#include "quad_hardware/imu_monitor.hpp"
#include "quad_hardware/imu_reader.hpp"

namespace quad_hardware::tools {
namespace {
using Clock = ImuReader::Clock;
using Vec3 = std::array<double, 3>;

constexpr const char* kUsage =
    "사용법: imu_monitor <출력 파일> <장치>\n"
    "  예: imu_monitor ~/imu_check.txt /dev/iahrs\n"
    "  몸체를 기울이며 IMU의 축과 사원수 성분 순서를 확인한다(IMU-05). 0.5초마다 한 줄.\n"
    "  IMU에는 접속 명령(sd=0 o=1 so=1 sp=4 sd=0x1AF)만 보낸다. 모터와 CAN은 건드리지 않는다.\n"
    "  Enter: 기록, 이름표 + Enter: 이름표를 붙여 기록, q + Enter 또는 입력 끝: 끝(요약을 낸다).\n"
    "  출력 파일이 이미 있으면 덮어쓰지 않는다.\n"
    "  종료 코드: 0 정상, 1 표본을 못 받았거나 끝날 때 IMU 없음, 2 사용법·파일 있음\n";
constexpr double kWarnDegrees = 10.0;

// 몸체 축의 중력 방향 = 정규화한 사원수의 켤레로 (0, 0, −1)을 돌린 것.
// quad_core/src/kinematics.cpp:56 projected_gravity와 같은 식을 성분으로 풀었다(의존을 걸지 않으려고).
Vec3 gravity_from_quaternion(const std::array<double, 4>& xyzw) {
  const double n = std::sqrt(xyzw[0] * xyzw[0] + xyzw[1] * xyzw[1] + xyzw[2] * xyzw[2] + xyzw[3] * xyzw[3]);
  const double x = xyzw[0] / n, y = xyzw[1] / n, z = xyzw[2] / n, w = xyzw[3] / n;
  return {-2 * (x * z - w * y), -2 * (y * z + w * x), -(1 - 2 * (x * x + y * y))};
}

// 정지 상태의 가속도계는 위쪽으로 +g를 잰다. 그 반대가 중력 방향이다. 사원수와 독립된 값이다.
Vec3 gravity_from_accel(const Vec3& a) {
  const double n = std::hypot(a[0], a[1], a[2]);
  return {-a[0] / n, -a[1] / n, -a[2] / n};
}

// 두 단위벡터 사이 각도(도). 어느 쪽이든 유한하지 않으면 NaN.
double angle_deg(const Vec3& a, const Vec3& b) {
  const double c = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  return std::isfinite(c) ? std::acos(std::clamp(c, -1.0, 1.0)) * 180.0 / std::numbers::pi : std::nan("");
}

std::string fmt(const char* format, auto... v) {
  char b[512];  // 한글 한 글자는 3바이트다
  std::snprintf(b, sizeof(b), format, v...);
  return b;
}

// 비상정지가 컴퓨터 전원까지 끊는다. 한 번 쓸 때마다 fsync한다(can_tools.cpp의 joint_record와 같은 방식).
void write_synced(int fd, const std::string& s, std::ostream& out) {
  for (size_t done = 0; done < s.size();) {
    const ssize_t n = ::write(fd, s.data() + done, s.size() - done);
    if (n < 0 && errno == EINTR) continue;
    if (n < 0) { out << "파일 쓰기 실패: " << std::strerror(errno) << "\n"; return; }
    done += static_cast<size_t>(n);
  }
  if (::fsync(fd) != 0) out << "파일 fsync 실패: " << std::strerror(errno) << "\n";
}

}  // namespace

int imu_monitor(const std::vector<std::string>& args, std::ostream& out, int input_fd,
                const ImuMonitorTiming& timing) {
  for (const auto& a : args)
    if (a == "--help" || a == "-h") { out << kUsage; return 0; }
  if (args.size() != 2 || args[1].empty()) { out << kUsage; return 2; }
  const std::string& device = args[1];

  // 기록을 덮어쓰지 않는다(O_EXCL).
  const int file = ::open(args[0].c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
  if (file < 0) {
    out << args[0] << " 만들기 실패(덮어쓰지 않는다): " << std::strerror(errno) << ", errno " << errno << "\n";
    return 2;
  }
  struct Closer { int fd; ~Closer() { ::close(fd); } } closer{file};
  {
    char when[32];
    const std::time_t t = std::time(nullptr);
    std::tm local{};
    std::strftime(when, sizeof(when), "%Y-%m-%d %H:%M:%S", localtime_r(&t, &local));
    write_synced(file,
                 std::string("# imu_monitor 시작 ") + when + "\n# 장치: " + device +
                     "\n# 사원수 xyzw(world ← IMU), 중력 방향은 IMU 축 단위벡터, 가속도 m/s², 각속도 rad/s, 차이는 도."
                     " '-'는 IMU 없음\n번호\t경과초\t이름표\tqx\tqy\tqz\tqw\t중력q_x\t중력q_y\t중력q_z\t"
                     "ax\tay\taz\twx\twy\twz\t차이\n",
                 out);
  }

  out << "IMU 실시간 확인. 장치 " << device << ". IMU에는 접속 명령만 보낸다. 모터와 CAN은 건드리지 않는다.\n"
      << "규약(몸체 축의 중력 방향): 수평 [0, 0, -1], 코를 내리면 x +, 오른쪽을 내리면 y -.\n"
      << "열: 경과초 | 중력(사원수) x y z | 중력(가속도) x y z | 차이 = 두 방향 사이 각도 | 각속도 x y z rad/s |"
         " 나이 | 최근 수신율 | 누적 잘못된 레코드·누락\n"
      << "가만히 둔 채 차이가 " << kWarnDegrees << "도를 넘으면 줄 끝에 !!: 사원수 성분 순서나 축이 틀렸다."
         " 수평에서는 틀려도 드러나지 않으니 기울여 본다.\n"
      << "Enter: 기록 / 이름표 + Enter: 이름표를 붙여 기록 / q + Enter: 끝\n";

  // 수신기의 로그는 수신 스레드에서 온다. 화면은 이 스레드만 쓴다.
  std::mutex log_mutex;
  std::vector<std::string> logs;
  ImuReader reader([&](bool, const std::string& text) {
    std::lock_guard lock(log_mutex);
    logs.push_back(text);
  });
  const auto print_logs = [&] {
    std::lock_guard lock(log_mutex);
    for (const auto& l : logs) out << l << "\n";
    logs.clear();
  };

  iahrs::Sample s;
  Clock::time_point received{};
  bool has_sample = false;
  const auto start = Clock::now();
  const auto age = [&](Clock::time_point now) { return std::chrono::duration<double>(now - received).count(); };
  const auto fresh = [&](Clock::time_point now) { return has_sample && now - received <= timing.stale; };
  const auto seconds = [&](Clock::time_point now) { return std::chrono::duration<double>(now - start).count(); };

  int records = 0;
  const auto record = [&](std::string label) {
    if (!label.empty() && label.back() == '\r') label.pop_back();
    std::replace(label.begin(), label.end(), '\t', ' ');  // 파일은 탭 구분이다
    const auto now = Clock::now();
    std::string line = std::to_string(++records) + "\t" + fmt("%.3f", seconds(now)) + "\t" + label;
    if (fresh(now)) {
      const Vec3 gq = gravity_from_quaternion(s.orientation_xyzw);
      for (const double v : s.orientation_xyzw) line += fmt("\t%.5f", v);
      for (const double v : gq) line += fmt("\t%.4f", v);
      for (const double v : s.linear_acceleration) line += fmt("\t%.4f", v);
      for (const double v : s.angular_velocity) line += fmt("\t%.4f", v);
      line += fmt("\t%.2f", angle_deg(gq, gravity_from_accel(s.linear_acceleration)));
    } else {
      for (int k = 0; k < 14; ++k) line += "\t-";
    }
    write_synced(file, line + "\n", out);
    out << "기록 " << records << ": " << (label.empty() ? "(이름표 없음)" : label)
        << (fresh(now) ? "" : " (IMU 없음, 값은 '-')") << "\n";
  };

  uint64_t shown_received = 0;
  auto shown_at = start;
  const auto display = [&](Clock::time_point now) {
    const ImuReader::Stats& st = reader.stats();
    const uint64_t got = st.received;
    const double hz = static_cast<double>(got - shown_received) / std::chrono::duration<double>(now - shown_at).count();
    shown_received = got;
    shown_at = now;
    const std::string tail =
        fmt("  잘못 %llu 누락 %llu", static_cast<unsigned long long>(st.malformed.load()),
            static_cast<unsigned long long>(st.missing.load()));
    if (!fresh(now)) {
      // 장치는 접속 명령 뒤 출력을 시작하기까지 약 2초 걸린다. 그동안을 고장으로 오해하지 않게 따로 낸다.
      const Clock::time_point sent{Clock::duration(st.commands_sent.load())};
      const std::string what =
          has_sample      ? fmt("IMU 없음(나이 %.0f ms)", age(now) * 1000)
          : st.connected  ? fmt("IMU 기다리는 중(접속 뒤 %.1f초, 보통 2초쯤 걸린다)",
                                std::chrono::duration<double>(now - sent).count())
                          : std::string("IMU 없음(표본 없음)");
      out << fmt("%7.1fs  ", seconds(now)) << what << tail << "\n";
      return;
    }
    const Vec3 gq = gravity_from_quaternion(s.orientation_xyzw), ga = gravity_from_accel(s.linear_acceleration);
    const Vec3& w = s.angular_velocity;
    const double diff = angle_deg(gq, ga);
    out << fmt("%7.1fs  중력(사원수) %+5.2f %+5.2f %+5.2f  중력(가속도) %+5.2f %+5.2f %+5.2f  차이 %5.1f도"
               "  각속도 %+5.2f %+5.2f %+5.2f  나이 %3.0fms %4.0fHz",
               seconds(now), gq[0], gq[1], gq[2], ga[0], ga[1], ga[2], diff, w[0], w[1], w[2], age(now) * 1000, hz)
        << tail << (diff <= kWarnDegrees ? "" : "  !!") << "\n";
  };

  reader.start(device);
  auto next_display = start + timing.display_period;
  std::string pending;
  for (bool done = false; !done;) {
    // 기다리지 않는 가져오기. 못 가져오면 직전 표본을 쓴다.
    if (reader.latest(s, received)) has_sample = true;
    print_logs();
    const auto now = Clock::now();
    if (now >= next_display) {
      display(now);
      next_display = now + timing.display_period;
    }
    // 입력을 기다리는 1 ms가 루프의 쉼이다.
    pollfd p{input_fd, POLLIN, 0};
    if (::poll(&p, 1, 1) <= 0) continue;
    char buf[256];
    const ssize_t n = ::read(input_fd, buf, sizeof(buf));
    if (n <= 0) break;  // 입력 끝. Enter 없이 남은 글자는 기록하지 않는다
    pending.append(buf, static_cast<size_t>(n));
    for (size_t nl; !done && (nl = pending.find('\n')) != std::string::npos;) {
      std::string line = pending.substr(0, nl);
      pending.erase(0, nl + 1);
      if (line == "q" || line == "q\r") done = true;
      else record(std::move(line));
    }
  }

  const auto end = Clock::now();
  const bool ok_at_end = fresh(end);
  reader.stop();  // 끝낼 때 IMU에 아무것도 보내지 않는다
  print_logs();
  const ImuReader::Stats& st = reader.stats();
  const double elapsed = seconds(end);
  const std::string summary =
      fmt("요약: 받은 표본 %llu, 평균 수신율 %.1f Hz(%.1f초), 잘못된 레코드 %llu, 누락 %llu, 접속 %llu, 접속 실패 %llu,"
          " 기록 %d개, 끝날 때 IMU %s\n",
          static_cast<unsigned long long>(st.received.load()), elapsed > 0 ? st.received / elapsed : 0.0, elapsed,
          static_cast<unsigned long long>(st.malformed.load()), static_cast<unsigned long long>(st.missing.load()),
          static_cast<unsigned long long>(st.connects.load()),
          static_cast<unsigned long long>(st.connect_failures.load()), records, ok_at_end ? "있음" : "없음");
  out << summary;
  write_synced(file, summary, out);
  return has_sample && ok_at_end ? 0 : 1;
}

}  // namespace quad_hardware::tools
