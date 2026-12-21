#pragma once

#include <chrono>
#include <ostream>
#include <string>
#include <vector>

// IMU 확인 도구. ROS에 의존하지 않는다. args는 프로그램 이름을 뺀 인자다. 돌려주는 값은 종료 코드다.
namespace quad_hardware::tools {

// 시험에서만 줄인다. 실행 파일은 기본값을 쓴다.
struct ImuMonitorTiming {
  std::chrono::milliseconds display_period{500};  // 화면 주기
  std::chrono::milliseconds stale{100};           // 이보다 오래된 표본은 없음으로 본다(quad_core imu_stale_s와 같다)
};

// imu_monitor <출력 파일> <장치>  IMU 축과 사원수 순서를 사람이 기울여 확인한다(IMU-05).
// ImuReader를 쓰므로 IMU에 나가는 바이트는 접속 명령뿐이다. CAN은 건드리지 않는다.
// input_fd에서 한 줄씩 읽는다: 줄 = 기록(글자는 이름표), q 또는 입력 끝 = 끝.
// 0 = 정상, 1 = 표본을 한 번도 못 받았거나 끝날 때 IMU 없음, 2 = 사용법·파일 있음.
int imu_monitor(const std::vector<std::string>& args, std::ostream& out, int input_fd,
                const ImuMonitorTiming& timing = {});

}  // namespace quad_hardware::tools
