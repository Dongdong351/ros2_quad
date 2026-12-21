#pragma once

#include <chrono>
#include <ostream>
#include <string>
#include <vector>

// 실기체 진단 도구(절차서 b-jetson-procedure 2, 3단계). ROS에 의존하지 않는다.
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

}  // namespace quad_hardware::tools
