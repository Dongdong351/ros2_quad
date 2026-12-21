#pragma once

#include <chrono>
#include <ostream>
#include <string>
#include <vector>

// 실기체 진단 도구(절차서 b-jetson-procedure 2, 3, 4단계). ROS에 의존하지 않는다.
// args는 프로그램 이름을 뺀 인자다. 돌려주는 값은 종료 코드다.
namespace quad_hardware::tools {

// can_listen <초> <인터페이스>...  아무것도 보내지 않는다.
// 0 = 호스트 명령 없음, 1 = 감지, 2 = 사용법·열기 실패.
int can_listen(const std::vector<std::string>& args, std::ostream& out);

// 시험에서만 줄인다. 실행 파일은 기본값을 쓴다.
struct TimeoutReadTiming {
  std::chrono::milliseconds pre_listen{300};  // 보내기 전에 듣는 시간
  std::chrono::milliseconds reply_wait{100};  // 요청 하나의 응답 대기
  std::chrono::milliseconds gap{10};          // 요청 사이 최소 간격
};

// can_timeout_read <인터페이스>:<모터id>,... ...  canTimeout(0x7028) 읽기 요청(유형 17)만 보낸다.
// 0 = 전부 응답, 1 = 읽기 실패·무응답·송신 실패 있음, 2 = 사용법·열기 실패, 3 = 다른 프로세스 감지로 거부.
int can_timeout_read(const std::vector<std::string>& args, std::ostream& out, const TimeoutReadTiming& timing = {});

// 시험에서만 줄인다. 실행 파일은 기본값을 쓴다.
struct JointRecordTiming {
  std::chrono::milliseconds pre_listen{300};      // 보내기 전에 듣는 시간
  std::chrono::milliseconds poll_period{50};      // 모터마다 정지 프레임 주기
  std::chrono::milliseconds display_period{500};  // 화면 주기. 이보다 오래 피드백이 없으면 무응답
  std::chrono::milliseconds checkpoint_period{5000};  // 최소·최대가 바뀌었으면 이 주기로 파일에 중간 저장
};

// joint_record <출력 파일> <인터페이스>:<모터id>,... ...  관절 각도 기록(CAL-01). 정지(유형 4)만 보낸다.
// input_fd에서 한 줄씩 읽는다: 빈 줄·q·입력 끝 = 끝(한계 표 저장), 글자 줄 = 그 순간 각도를 이름표와 기록.
// 0 = 정상, 1 = 무응답·송신 실패 있음, 2 = 사용법·열기 실패·파일 있음, 3 = 다른 프로세스 감지.
int joint_record(const std::vector<std::string>& args, std::ostream& out, int input_fd,
                 const JointRecordTiming& timing = {});

}  // namespace quad_hardware::tools
