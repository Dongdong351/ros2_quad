# 4족 로봇 Control layer 1차 목표 요구사항

| 항목 | 내용 |
|---|---|
| 상태 | 승인 (2026-12-17, 동완) |
| 작성일 | 2026-12-17 |
| 기준 | 이 문서가 `REQUIREMENTS.md`(120개)를 대체하는 1차 목표 기준이다. 사용자 결정은 `MERGE.md` 6~6.6절과 `2단계_방침점검.md` 5절·6절을 따른다. 다른 문서와 다르면 이 문서가 이긴다 |
| 함께 보는 문서 | `docs/DESIGN.md`(설계), `docs/ACCEPTANCE.md`(전이 조건, 합격 기준, 구현 보고). 출처에 나오는 `MERGE.md`, `motion.md`·`policy_imu.md`·`can_power.md`·`net_dash.md`, `2단계_방침점검.md`는 조사 문서이고 이 저장소에 없다. 동완이 보관한다 |

Control layer를 ROS 2 Jazzy와 ros2_control로 새로 만든다. 이 문서는 "무엇을 만족해야 하는가"만 적는다. 방법은 DESIGN.md에, 하드웨어 수치는 아래 "보정값" 절에 둔다.

## 쓰는 방법

구현자(AI 코딩 에이전트)는 아래 규칙을 따른다.

1. 작업을 시작하기 전에 그 작업에 걸린 요구사항을 읽는다.
2. 상태 칸의 값은 다섯 개다.
   - `-`: 미착수.
   - `구현`: 코드는 있다. 검증 전이다.
   - `검증`: 검증 칸의 방법대로 확인했다.
   - `확인 대기`: 사람의 답을 기다린다. 무엇을 기다리는지는 "확인 대기 목록"에 있다.
   - `삭제`: 없어진 요구사항이다.
3. `검증`으로 바꿀 때는 증거 칸을 채운다. 시험이면 시험 이름, 시뮬이면 스크립트와 결과 기록 파일, 측정이면 수치가 적힌 기록 파일, 검사면 확인한 파일과 줄이다. 증거 없이 `검증`으로 바꾸지 않는다.
4. 요구사항과 다르게 해야 하면 멈추고 동완에게 묻는다. 요구사항 문장을 스스로 고치지 않는다.
5. `확인 대기` 항목은 확인 대기 목록의 임시값으로 구현해도 된다. 상태는 답이 올 때까지 `확인 대기`로 둔다. 임시값으로 구현했다면 증거 칸에 "임시값 구현"과 그 값을 적는다.
6. 여기에 없는 요구사항을 발견하면 맨 아래 "추가 후보"에 적고 동완에게 알린다.
7. ID는 다시 쓰지 않는다. 없어진 요구사항은 지우지 않고 상태를 `삭제`로 바꾼다.
8. 요구사항 문장에 없는 수치는 보정값 표나 설정 파일에서 읽는다. 코드에 박지 않는다.
9. 출처에 나오는 Rust 코드는 읽기만 한다. 복사하지 않는다(DEV-09).
10. 작업 묶음을 끝낼 때 걸린 항목이 모두 `검증`인지 확인하고, 아닌 것을 보고한다.

표의 칸.

| 칸 | 뜻 |
|---|---|
| 출처 | `R:SAF-02`는 기존 요구서 `REQUIREMENTS.md`의 ID다. 접두어가 없는 ID(`MOT-12`, `CAN-16`, `POL-14` 등)는 추출본의 ID다. 이 문서의 ID는 출처 칸에 나오지 않는다. `결정 6`·`결정 6.1`은 MERGE.md의 절, `방침점검 5`는 `2단계_방침점검.md`의 절, `방침`은 `ros2활용방침.md`, `DESIGN n`은 DESIGN.md의 절, `C-nn`·`D-nn`·`P2-nn`은 MERGE.md의 충돌·결함 번호다 |
| 검증 | `시험`은 단위 시험, `시뮬`은 MuJoCo나 가짜 하드웨어 실행 확인, `실기`는 실기체 확인, `측정`은 수치 기록, `검사`는 코드·설정 검토 |
| 구분 | `WSL`은 WSL에서 검증이 끝난다. `WSL+실기`는 WSL에서 일부를 보고 실기체에서 마저 본다. `실기`는 실기체나 대상 제어보드가 있어야 한다. `검사`는 제약이라 검토로만 확인한다 |

대상 제어보드는 CM5 또는 Intel + 확장 보드 + RT Linux이고, 약 4달 뒤에 확정된다. 그때까지는 지금 로봇의 Jetson에서 돌린다. Jetson 전용 패키지는 쓰지 않는다(DEV-08). "대상 제어보드"에서 재라는 항목은 먼저 Jetson에서 재고, 보드가 확정되면 다시 잰다. 인식·내비게이션·VLN은 GPU AI PC가 맡고 유선 이더넷으로 붙는다.

## 요약

요구사항은 모두 164개다. 이 중 15개가 `확인 대기`다.

| 묶음 | 내용 | 개수 | WSL | WSL+실기 | 실기 | 검사 | 확인 대기 |
|---|---|---|---|---|---|---|---|
| ARCH | 구조와 실행 | 12 | 8 | 2 | 1 | 1 | 0 |
| CMD | 명령 입력 | 11 | 11 | 0 | 0 | 0 | 1 |
| FSM | 상태 머신 | 26 | 26 | 0 | 0 | 0 | 4 |
| SAF | 안전 | 28 | 13 | 10 | 4 | 1 | 7 |
| POL | RL 정책 | 16 | 14 | 1 | 1 | 0 | 0 |
| PUB | 상태 발행 | 11 | 6 | 3 | 0 | 2 | 0 |
| HW | 하드웨어 플러그인 (실기체, CAN 모터) | 20 | 0 | 5 | 15 | 0 | 1 |
| IMU | 하드웨어 플러그인 (실기체, IMU) | 7 | 0 | 2 | 5 | 0 | 0 |
| SIM | 하드웨어 플러그인 (MuJoCo) | 6 | 6 | 0 | 0 | 0 | 0 |
| PWR | Power bridge | 8 | 0 | 2 | 6 | 0 | 2 |
| RT | 실시간 성능 | 8 | 0 | 2 | 5 | 1 | 0 |
| DEV | 개발 방침과 이식성 | 10 | 1 | 0 | 0 | 9 | 0 |
| CAL | 보정 도구 | 1 | 0 | 0 | 1 | 0 | 0 |
| 합계 | | 164 | 85 | 27 | 38 | 14 | 15 |

그 밖의 절: 보정값, 추후 이식(충민과 상의) 16건, 범위 밖 27건, 확인 대기 목록 16건(해결 1건 포함), 기존 요구서에서 바뀐 것.

## 범위

| 포함 | 뺀 것 (자세히는 "범위 밖" 절) |
|---|---|
| ros2_control 구조, `quad_core`(9상태 상태 머신, 안전 감시, IK·궤적), 정책(s92d, ONNX Runtime), 실기체 하드웨어 플러그인(RobStride CAN 모터 12개, iAHRS IMU), MuJoCo 하드웨어 플러그인, Power bridge(전원보드만), `/diagnostics`, 실시간 성능, 개발 방침·이식성 | TP 앱, 대시보드, 카메라, TCP 30001–30004·HTTP 30003, BMS, 진단의 기록·표시 기능, AI layer(SLAM, Nav2, VLN 등), `twist_mux`, rosbridge, `/odom` |
| 현장 고장에서 나온 제어기 안전 동작 두 가지: 고장 남은 모터로 기동하지 않고 알림, CAN 송수신 오류에서 정지 | 충민이 Jetson에서 작업 중인 지지 휴식·go2 연속 기립·착석 경로("추후 이식" 절) |

고장 대응은 전부 Safe damping이다(결정 6.1).

## ARCH · 구조와 실행

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| ARCH-01 | Control layer는 제어보드에서 `ros2_control_node` 프로세스 하나로 실행된다. | R:ARCH-01, 방침점검 5 | 검사 | WSL | 검증 | 검사: `sim.launch.py` 64행, 제어 프로세스는 `mujoco_ros2_control`의 `ros2_control_node` 하나이고 `quad_controller`와 정책 스레드가 그 안에서 돈다. 시뮬: `acceptance.py` V-16이 그 프로세스의 RSS를 잰다(`docs/notes/a-sim-results.md`) |
| ARCH-02 | controller manager가 `read()` → `update()` → `write()`를 이 순서로 500 Hz(2 ms)마다 호출한다. | R:ARCH-02, MOT-01, CAN-18 | 검사, 측정 | WSL+실기 | - | |
| ARCH-03 | `QuadrupedController`는 ros2_control 컨트롤러 플러그인이다. | R:ARCH-03 | 검사 | WSL | 검증 | 검사: `quad_controller.cpp` 447행 `PLUGINLIB_EXPORT_CLASS`, `quad_controller_plugins.xml`(클래스 이름은 `QuadController`). 시뮬: spawner가 적재·활성화(`acceptance.py` V-10) |
| ARCH-04 | 보행 로직은 C++ 라이브러리 `quad_core`에 있다. ROS 노드·로봇·시뮬레이터 없이 단위 시험이 돈다. | R:ARCH-04, 방침점검 6 | 시험 | WSL | - | |
| ARCH-05 | `quad_core`의 진입점은 `tick(상태, 명령, dt) → 관절 명령` 하나다. | R:ARCH-05 | 검사 | WSL | - | |
| ARCH-06 | `quad_core`는 한 틱을 ① Safety monitor ② State machine ③ IK·trajectory ④ Output blending 순서로 처리한다. | R:ARCH-06 | 시험 | WSL | - | |
| ARCH-07 | 같은 입력열을 넣으면 `quad_core`의 출력열이 비트 단위로 같다. | R:ARCH-07 | 시험 | WSL | - | |
| ARCH-08 | `tick()`과 `update()` 안에서 메모리 할당, 잠금 대기, 파일·네트워크 입출력, 예외 전파가 없다. | R:ARCH-08 | 시험, 검사 | WSL | - | |
| ARCH-09 | 실기체와 MuJoCo에서 같은 컨트롤러와 설정이 돈다. 실행 인자 하나로 하드웨어 플러그인을 고른다. | R:ARCH-09 | 시뮬, 실기 | WSL+실기 | - | |
| ARCH-10 | RL 정책은 제어보드의 같은 프로세스 안에서, 500 Hz 루프와 다른 스레드에서 돈다. | R:ARCH-10, 방침점검 5, POL-19 | 시험, 검사 | WSL | 검증 | `PolicyRunner.ThreadedAnswersWithinFiftyMs`, `PolicyRunner.ThreadDoesNotInheritSchedulingOrAffinity`, `PolicyModel.InferenceOnAnotherThreadUsesOneThread`. 검사: `policy_runner.cpp` 31행(제어기 안의 `std::thread`), `policy.mode` 기본값 `threaded` |
| ARCH-11 | Power bridge는 Control 프로세스와 분리된 독립 ROS 2 노드다. 500 Hz 루프와 무관하다. | R:ARCH-11, PWR-01, PWR-07 | 검사 | 실기 | - | |
| ARCH-12 | Control layer는 AI PC와 ROS 2 토픽·서비스로만 주고받는다. 기립·보행·안전 정지에 필요한 계산은 AI PC에 기대지 않는다. | 방침점검 3·5, D-02 | 검사 | 검사 | - | |

## CMD · 명령 입력

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| CMD-01 | `/cmd_vel`을 구독해 `linear.x`, `linear.y`, `angular.z`를 속도 명령으로 쓴다. 메시지 타입은 확인 대기 W-6을 기다린다. | R:CMD-01, NET-01, POL-08 | 시뮬 | WSL | 확인 대기 | |
| CMD-02 | `/cmd_vel`이 500 ms 동안 오지 않으면 속도 명령을 0으로 본다. | R:CMD-02, POL-08, NET-04 | 시험, 시뮬 | WSL | 검증 | `QuadControllerTest.CommandAgeUsesSteadyClock`, `CommandFilter.TimeoutDeceleratesTwiceAsFast`, `CorePolicy.StaleVelocityCommandBecomesZero`. 시뮬: `acceptance.py` V-13(발행을 멈추고 2초 뒤 `velocity_command` 0, 3/3) |
| CMD-03 | `/cmd_vel`이 끊긴 것은 고장이 아니다. Error로 가지 않는다. | R:CMD-03 | 시험 | WSL | 검증 | `QuadControllerTest.CommandAgeUsesSteadyClock`(끊긴 뒤에도 WALK). 시뮬: `acceptance.py` V-13(멈춘 뒤 3.5초 동안 WALK, 고장 0) |
| CMD-04 | 속도 명령은 Walk 상태에서만 정책에 반영된다. | R:CMD-04, MOT-04, POL-08 | 시험 | WSL | - | |
| CMD-05 | 속도 명령을 축별 한계로 자르고 변화율을 제한한다. 감속은 가속보다 빠르게 허용한다. | R:CMD-05, POL-08, POL-09 | 시험 | WSL | - | |
| CMD-06 | 변화율 제한은 `control_toolbox::RateLimiter`로 한다. 명령 시간 초과, 비활성, 비유한값 처리는 `quad_core`에 둔다. | 방침점검 5·6, D-03, C-17 | 시험, 검사 | WSL | - | |
| CMD-07 | 속도 명령에 비유한값이 있으면 0으로 본다. RateLimiter에 넣기 전에 막는다. | R:CMD-06, P2-12 | 시험 | WSL | - | |
| CMD-08 | `/set_locomotion_mode` 서비스로 목표 상태(Passive, Stand, Walk)를 요청받는다. | R:CMD-07, NET-05 | 시뮬 | WSL | - | |
| CMD-09 | 같은 서비스로 소프트 정지(댐핑)를 요청받으면 즉시 Safe damping으로 간다. | R:CMD-08 | 시험, 시뮬 | WSL | - | |
| CMD-10 | 같은 서비스로 Error 해제를 요청받는다. | R:CMD-09 | 시험, 시뮬 | WSL | - | |
| CMD-11 | 서비스 응답은 수락 여부를 돌려준다. 수락할 수 없는 요청(정책 없이 Walk, 알 수 없는 값, Init 중의 소프트 정지 외 요청)은 거절한다. | R:CMD-10, P2-30 | 시뮬 | WSL | - | |

## FSM · 상태 머신

상태 이름과 흐름은 DESIGN 11.5와 같다. Init은 2026-12-17에 더했고 PPT에는 아직 없다. 충민의 운동 경로는 여기에 넣지 않는다("추후 이식" 절).

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| FSM-01 | 상태는 Init, Passive, Stand-up, Stand, Align·Join, Walk, Return, Sit-down, Error 아홉 개다. | R:FSM-01, 결정 6, 결정 6.5 | 시험 | WSL | - | |
| FSM-02 | 활성화 직후 상태는 Init이다. Init을 통과하면 Passive다. Passive에서 요청이 올 때까지 움직이지 않는다. | R:FSM-02, MOT-33, 결정 6.5 | 시험, 시뮬 | WSL | - | |
| FSM-03 | 올라가는 전이는 Passive → Stand-up → Stand → Align·Join → Walk 순서다. | R:FSM-03 | 시험 | WSL | - | |
| FSM-04 | 내려오는 전이는 Walk → Return → Stand → Sit-down → Passive 순서다. | R:FSM-04, MOT-36 | 시험 | WSL | - | |
| FSM-05 | Align·Join은 정책 기준 자세로 이동한 뒤 1초 동안 목표각과 게인을 정책 쪽으로 옮긴다. | R:FSM-05, MOT-08, MOT-09 | 시험 | WSL | 검증 | `CorePolicy.JoinBlendsTargetsAndGains` |
| FSM-06 | Return은 2초 동안 목표각과 게인을 기립 쪽으로 옮긴다. | R:FSM-06, MOT-11 | 시험 | WSL | 검증 | `CorePolicy.WalkToStandViaReturn` |
| FSM-07 | Stand-up과 Sit-down의 단계 구성은 충민의 기립 시퀀스 재정비(MIG-01)를 이식해 정한다. 임시 기준: 게인 올리기, 준비 자세 이동, 기립 순서이고 Sit-down은 그 반대다. | R:FSM-07, MOT-34, MOT-35, 결정 6.3 | 시험 | WSL | 확인 대기 | 임시값 구현(게인 올리기 0.5초 → 준비 자세 이동 → 기립 3.0초, 착석은 그 반대): `CoreStand.GainRampLengthsAreExact`, `CoreStand.FeetFollowTheRisePath`, `CoreStand.StandToPassiveViaSitDown`, `CoreStand.ToReadyRespectsReadyMaxVelocity`. 2026-12-22: Rust go2 기립 이식(준비 자세 = 접힌 휴식 자세, 기립·착석 9.0초, 합류 2.5초). 같은 날 실기체에서 속도 조정: 기립 3.2초, 착석 3.5초, 합류 1.5초, 복귀 1.5초, 정렬 가속도 한계 2.0 rad/s² (실측 STAND_UP 4.04초, SIT_DOWN 4.00초) |
| FSM-08 | 기립과 착석 동안 발은 준비 자세에서 기립 자세까지 몸체 좌표의 직선 위를 움직인다. 2026-12-22 변경(W-12, Rust go2 기립): 수평 위치 고정 → 뒤로 `stand_shift_x`, 안쪽으로 `stand_shift_y` 이동 | R:FSM-08 | 시험 | WSL | 검증 | `CoreStand.FeetFollowTheRisePath`, `CoreStand.StandToPassiveViaSitDown`, `CoreStand.RisePathOfDefaultConfigStaysInsideMachineLimits` |
| FSM-09 | 요청은 도달하려는 상태다. 중간 전이는 상태 머신이 거친다. | R:FSM-09, MOT-05 | 시험 | WSL | - | |
| FSM-10 | 전이 상태는 고장과 소프트 정지 외에는 중간에 끊기지 않는다. 끝난 뒤 그때의 목표를 따른다. | R:FSM-10 | 시험 | WSL | - | |
| FSM-11 | Passive와 Error를 떠날 때 첫 목표각은 그 순간의 실제 관절각이다. | R:FSM-11, MOT-02, CAN-13 | 시험 | WSL | - | |
| FSM-12 | 모든 전이 구간에서 목표각과 게인이 틱 사이에 연속이다. | R:FSM-12 | 시험 | WSL | 검증 | `CoreStand.TargetsAndGainsAreContinuous`, `CorePolicy.TargetsContinuousAcrossJoinAndReturn` |
| FSM-13 | Walk에서 정책 목표각은 다음 적용 틱까지 그대로 유지된다(500 Hz 보간 없음). | R:FSM-13, MOT-07 | 시험 | WSL | 검증 | `CorePolicy.WalkHoldsTargetBetweenUpdates` |
| FSM-14 | IK는 닫힌 식 해다. FK는 URDF와 일치한다. | R:FSM-14 | 시험 | WSL | 검증 | `Kinematics.FootPositionMatchesUrdf`, `Kinematics.IkRoundTripsInsideLimits`, `Kinematics.IkSolvesStandTarget`. 검사: `kinematics.cpp` 32~49행(atan2·acos 닫힌 식, 반복 없음) |
| FSM-15 | 게인을 섞을 때 kp는 유연도(1/kp) 기준으로, kd는 선형으로 옮긴다. | R:FSM-15, MOT-09 | 시험 | WSL | 검증 | `Trajectory.BlendKpIsLinearInCompliance`, `CorePolicy.JoinBlendsTargetsAndGains`, `CorePolicy.WalkToStandViaReturn` |
| FSM-16 | Passive와 Sit-down 끝의 kp는 0이다. 접은 자세를 위치 게인으로 유지하지 않는다. 엎드린 상태에서는 모든 관절의 토크가 0이다. | MOT-39, MOT-37, 결정 6.2(충민이 Rust에 구현) | 시험 | WSL | 검증 | `CoreStand.StandToPassiveViaSitDown`, `CoreStand.T03_PassiveRequestInPassiveChangesNothing`, `CoreInit.OutputIsDampingOnly`(kp 0, 목표 속도 0, 앞먹임 토크 0), `MitTorque.PureDamping`(그때 토크는 −kd·dq, 정지하면 0) |
| FSM-17 | 전이 상태는 끝없이 기다리지 않는다. 기다리는 입력이 오지 않으면 고장으로 Error에 간다. | P2-5 | 시험 | WSL | - | |
| FSM-18 | 기립은 무토크 상태의 실측각에서 시작한다. 이 실측각은 운용 한계 밖일 수 있다. 첫 목표는 실측각이다. 실측각이 운용 한계 밖이라는 이유만으로 고장으로 보지 않는다(고장 판정은 기계 한계, SAF-05). 운용 한계 안으로 들어가는 방법(중간 정렬 자세를 거칠지)은 W-12를 기다린다. | 결정 6.2, 결정 6.3, P1-3 | 시험, 시뮬 | WSL | 확인 대기 | |
| FSM-19 | 실제 제어 전에 준비 → 안전검사 → Passive 순서를 거친다. 준비(이전 실행의 정리와 재할당, 정책 적재, 통신 연결, 기동 검사)는 500 Hz 루프 밖에서 하고, 실패하면 활성화하지 않는다. 안전검사는 Init 상태에서 한다. | 결정 6.5 | 시험, 시뮬 | WSL | - | |
| FSM-20 | Init은 관절 12개와 IMU의 새 값이 모두 들어왔고 정상이며, 모든 모터가 구동 모드이고, 고장이 없고, 정책이 준비됐을 때만 Passive로 간다. 정책을 쓰지 않는 설정이면 정책 조건은 뺀다. | 결정 6.5 | 시험, 시뮬 | WSL | - | |
| FSM-21 | Init의 출력은 댐핑(kp 0, kd > 0, 목표 속도 0)이다. | 결정 6.5 | 시험 | WSL | - | |
| FSM-22 | Init 동안 관절 피드백이나 IMU 값이 아직 없는 것, 모터가 아직 구동 모드가 아닌 것은 고장이 아니다. 나머지 고장과 소프트 정지는 Init에서도 Error로 간다. | 결정 6.5 | 시험 | WSL | - | |
| FSM-23 | Init에서는 소프트 정지 외의 모드 요청을 거절한다. | 결정 6.5 | 시험, 시뮬 | WSL | - | |
| FSM-24 | Init이 제한 시간 안에 끝나지 않으면 Error로 가고, 정지 사유로 Init 시간 초과를 남긴다. 제한 시간은 확인 대기 W-14를 기다린다. | 결정 6.5 | 시험 | WSL | 확인 대기 | |
| FSM-25 | 전이 조건이 맞지 않는 목표 요청은 기다리지 않고 취소한다. 목표를 지금 머무는 상태로 되돌리고 `/quad_state`와 로그로 알린다. | 결정 6.6 | 시험, 시뮬 | WSL | - | |
| FSM-26 | Stand-up이 끝날 때 12관절의 목표각과 실측각의 차이가 기준을 넘으면 고장이다. 기준값은 확인 대기 W-16을 기다린다. | 결정 6.6 | 시험, 시뮬 | WSL | 확인 대기 | 임시값 구현 `stand_error_max` 0.198(s92d 시뮬레이션 처짐 0.0976 + 0.1, `docs/notes/a-sim-results.md`): `CoreStand.T04_BlockedLegIsStandUpFailed`, `CoreStand.T04_DroopWithinLimitReachesStand` |

## SAF · 안전

고장 대응은 하나다. 어느 고장이든 Error(Safe damping)로 간다(결정 6.1). 짧은 관절 피드백 끊김은 고장으로 보지 않는다(SAF-09, 2026-12-29).

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| SAF-01 | 안전 감시는 모든 상태에서 매 틱, 상태 머신보다 먼저 돈다. | R:SAF-01, MOT-21, P2-6 | 시험 | WSL | - | |
| SAF-02 | Init을 포함한 모든 상태에서 고장이 감지되면 그 틱에 Error(Safe damping)로 간다. 고장 종류에 따라 대응을 나누지 않는다. 예외는 하나다. 관절 피드백 끊김은 고장이 되기 전에 속도 명령을 0으로 잡는 단계가 있다(SAF-09). | R:SAF-02, 결정 6.1, 결정 6.5, C-08, 2026-12-29 동완 결정 | 시험 | WSL | - | |
| SAF-03 | Safe damping의 출력은 kp 0, kd > 0, 목표 속도 0이다. | R:SAF-03, POL-13 | 시험 | WSL | 검증 | `CoreFaults.EveryStateTimesEveryFault`(상태 9개, kp 0·kd > 0·목표 속도 0), `CoreStand.FaultInAnyStateGoesToErrorNextTick`, `CoreInit.T12_RealFaultsStillGoToError` |
| SAF-04 | Error에서 살아 있는 버스의 모터는 켜 둔 채 댐핑 명령을 받는다. 상태 머신의 Error가 모터를 끄지 않는다. | 결정 6.1, 결정 6.3, C-08, CAN-20 | 시험, 실기 | WSL+실기 | - | |
| SAF-05 | 관절각이 **기계 한계**(보정값, 실측)를 벗어나면 고장이다. 한계값은 확인 대기 W-1(실측)을 기다린다. | R:SAF-04, C-06, 결정 6.2 | 시험 | WSL | 확인 대기 | |
| SAF-06 | 완전히 엎드린 자세(보정값의 실측 휴식 자세)는 기계 한계 안에 든다. 엎드린 채 기동해도 Passive에서 고장이 나지 않는다. | 결정 6.1, C-06 | 시험, 실기 | WSL+실기 | 확인 대기 | |
| SAF-07 | 관절 속도가 한계를 기준 틱 수(10틱) 연속으로 넘으면 고장이다. 정책이 다리를 움직이는 Align·Join 합류 중과 Walk에서는 보지 않고 연속 횟수도 세지 않는다. 이 범위는 MuJoCo 측정으로 정했으므로 실기체에서 다시 확인한다(실기체의 RS04 속도 피드백은 ±15 rad/s에서 잘린다). | R:SAF-05, 결정 6.5, 2026-12-18 동완 결정(ACCEPTANCE 5절 6번) | 시험 | WSL | 검증 | `SafetyMonitor.DetectsJointVelocity`, `SafetyMonitor.JointVelocityNeedsConsecutiveTicks`, `SafetyMonitor.JointVelocityCountsPerJoint`, `SafetyMonitor.JointVelocityNotJudgedWhilePolicyDrives`, `SafetyMonitor.JointVelocityCountStartsAgainAfterPolicy`, `CorePolicy.JointVelocityNotJudgedWhilePolicyDrives`, `CoreFaults.EveryStateTimesEveryFault` |
| SAF-08 | 몸체 기울기가 기준을 넘으면 고장이다. | R:SAF-06 | 시험 | WSL | 검증 | `SafetyMonitor.DetectsTilt`, `SafetyMonitor.TiltBeyondSixtyDegrees`, `SafetyMonitor.TiltUsesNormalizedQuaternion` |
| SAF-09 | Init이 아닌 상태에서 관절 피드백 끊김은 두 단계로 본다(Init은 FSM-22). (1) 한 관절이라도 피드백 나이가 10틱(20 ms)을 넘으면 고장이 아니다. 상태는 그대로 두고 속도 명령을 감속 한계 안에서 0으로 내린다. 마지막 정지 사유에 `JOINT_FEEDBACK_LOST`와 관절을 남긴다. 모든 관절의 나이가 1.0초 동안 10틱 이하이면 속도 명령을 다시 받는다. (2) 150틱(0.3초)을 넘으면 고장이다. Init 통과와 Error 해제에는 10틱 기준을 쓴다. Passive에서 온 기립 요청은 끊긴 동안과 1.0초가 지나기 전에는 취소한다(FSM-25). | R:SAF-07, CAN-21, MOT-21, C-07, 2026-12-29 동완 결정 | 시험, 실기 | WSL+실기 | 구현 | 실기 확인 전. 단위 시험은 2026-12-29 Jetson에서 통과(quad_core 171개, quad_controller 48개): `CorePolicy.FeedbackLossHoldsTheCommandThenFaults`, `CorePolicy.FeedbackHoldFromBeforeWalkKeepsTheCommandAtZero`, `CoreStand.T03_StandRequestDuringFeedbackHoldIsCancelled`, `CoreFaults.EveryStateTimesEveryFault`, `QuadControllerTest.ShortFeedbackLossIsReportedWithoutError` |
| SAF-10 | Walk와 Align·Join에서 IMU 값이 기준 시간보다 오래되면 고장이다. | R:SAF-08, POL-14 | 시험, 실기 | WSL+실기 | - | |
| SAF-11 | 모터가 고장 표시를 보내면 고장이다. | R:SAF-09, CAN-20 | 시험, 실기 | WSL+실기 | - | |
| SAF-12 | Init이 아닌 상태에서 모터 모드가 구동 모드에서 벗어나면 고장이다(Init은 FSM-22). | R:SAF-10, CAN-20 | 시험, 실기 | WSL+실기 | - | |
| SAF-13 | 한 버스라도 bus-off나 소켓 읽기 오류가 나면 고장이다. 그 틱에 반영한다. 복구되는 오류 프레임(CRC 등, CAN이 스스로 재전송한다)과 송신 실패는 세기만 하고 고장으로 보지 않는다. 모터를 정말 잃으면 SAF-09(피드백 끊김)가 잡는다(2026-12-23 변경. 전에는 송수신 오류 하나로 고장이었다). 로봇 전체가 Error로 간다. 살아 있는 버스에는 댐핑 명령을 계속 보낸다. 끊긴 버스에도 끄기 명령을 보내지 않고 제어기 명령을 계속 보낸다. 로봇이 Error이므로 그 명령은 댐핑(kp 0, 관절별 damping_kd)이다. 그 버스의 모터가 다시 응답하면 버스 고장을 푼다(2026-12-23 변경. 전에는 살아난 버스의 모터에 끄기 명령을 보냈다). 버스가 모터의 canTimeout(1초)보다 오래 끊기면 모터가 스스로 꺼진다(SAF-26). 이 처리 방식은 Jetson 실측 뒤 확정한다(W-13). | 결정 6.1, 결정 6.3, CAN-22, CAN-24, C-09 | 시험, 실기 | WSL+실기 | 확인 대기 | |
| SAF-14 | 정책 출력에 비유한값이 있으면 고장이다. | R:SAF-11, POL-14 | 시험 | WSL | 검증 | `CorePolicy.NanResultIsPolicyInvalid`, `Policy.NanActionIsInvalidAndStateUnchanged` |
| SAF-15 | 정책 결과가 기한을 연속으로 넘기면 고장이다. | R:SAF-12, MOT-10, POL-17 | 시험 | WSL | 검증 | `CorePolicy.ThreeConsecutiveMissesIsPolicyLate`, `CorePolicy.MissCountIsCumulativeAndConsecutiveResetsOnJoin` |
| SAF-16 | 루프 초과가 기준 횟수만큼 연속되면 고장이다. | R:SAF-13, CAN-23 | 시험, 측정 | WSL+실기 | - | |
| SAF-17 | 입력(관절 값, IMU 사원수)에 비유한값이나 잘못된 값이 있으면 고장이다. 정규화할 수 없는 사원수도 잘못된 값이다. | R:SAF-14, P2-10 | 시험 | WSL | - | |
| SAF-18 | 다리 계산(IK)이 실패하면 고장이다. | MOT-41 | 시험 | WSL | - | |
| SAF-19 | Error는 해제 요청, 고장 해소(관절 피드백 나이는 10틱 이하, SAF-09), 관절 정지가 모두 충족될 때만 Init으로 간다. Init의 안전검사를 다시 통과해야 Passive가 된다. | R:SAF-15, MOT-28, C-10, 결정 6.5 | 시험 | WSL | - | |
| SAF-20 | 관절 정지 판정 기준은 0.1 rad/s다. 한 틱 값이 아니라 짧은 시간의 관절별 평균 속도로 판정한다. 속도 신호의 잡음(보정값)만으로 판정이 막히지 않는다. | MOT-15, MOT-26, P2-4, 결정 6.5 | 시험, 측정 | WSL+실기 | - | |
| SAF-21 | 마지막 정지 사유는 Error를 벗어난 뒤에도 남고 `/quad_state`로 나간다. | R:SAF-16 | 시험, 시뮬 | WSL | 검증 | `CoreStand.ClearGoesToInitAndKeepsLastStop`. 시뮬: `check_stand.py` 5단계(해제 뒤 PASSIVE의 `/quad_state.last_stop_code` 12) |
| SAF-22 | 컨트롤러가 내는 관절 명령에 비유한값이 없다. 목표각은 관절 한계 안이다. 한계값은 확인 대기 W-1을 기다린다. | R:SAF-17 | 시험 | WSL | 확인 대기 | |
| SAF-23 | 하드웨어 플러그인은 보내기 전에 명령을 다시 검증한다. 잘못된 명령은 댐핑으로 바꾼다. | R:SAF-18, CAN-19 | 시험, 실기 | 실기 | - | |
| SAF-24 | 모터 과열 경고는 고장이 아니다. `/diagnostics`의 경고로 나간다. | R:SAF-19, 결정 6, 방침점검 2 | 시험, 실기 | 실기 | - | |
| SAF-25 | 전원·배터리 값은 모터 제어와 안전 정지에 연결하지 않는다. | R:SAF-20, PWR-01 | 검사 | 실기 | - | |
| SAF-26 | 모터의 통신 두절 보호(`canTimeout`)는 반드시 켜져 있어야 한다. 끊긴 버스의 모터를 멈추는 유일한 수단이기 때문이다(SAF-13). 기동할 때 모든 모터의 설정값을 읽어 확인하고, 꺼져 있거나 기준과 다르면 활성화하지 않고 어느 모터인지 알린다. 기준값은 확인 대기 W-3을 기다린다. | R:SAF-21, P2-15, P2-16, C-15, 결정 6.3 | 실기 | 실기 | 확인 대기 | |
| SAF-27 | 물리 E-stop은 전체 전원을 차단한다. 소프트웨어가 관여하지 않는다. | R:SAF-22 | 검사 | 검사 | - | |
| SAF-28 | 관절별 rms 토크가 정격 토크(보정값)를 넘으면 `/diagnostics` 경고를 낸다. 고장이 아니다. 순간 토크를 정격으로 자르지 않는다. 계산 구간은 확인 대기 W-15를 기다린다. | 결정 6.5, MOT-40 | 시험, 실기 | WSL+실기 | 확인 대기 | |
| SAF-29 | 제어 프로세스가 모터를 돌리던 중 100 ms 동안 명령을 내지 않으면, 별도 프로세스(`can_watchdog`)가 모터를 댐핑으로 둔다. 그 프로세스는 제어 프로세스가 앞서 보낸 kp 0 명령만 다시 보낸다. 제어 프로세스가 정지(유형 4)를 보냈으면 하지 않는다(2026-12-23 추가, 임원 피드백). | DESIGN 14.8, 결정 6.1 | 시험, 실기 | WSL+실기 | 확인 대기 | |

## POL · RL 정책

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| POL-01 | 정책 모델은 MoE-CTS s92d(model_65206)다. | 결정 6, C-14, POL-01 | 검사 | WSL | - | |
| POL-02 | 추론 엔진은 ONNX Runtime이다. 엔진은 교체할 수 있는 인터페이스 뒤에 둔다. LibTorch에 의존하지 않는다. | R:POL-14, 방침점검 5, 결정 6, D-01 | 검사 | WSL | - | |
| POL-03 | 정책은 50 Hz(제어 10틱)로 실행된다. 제어 주파수는 정책 주파수의 정수배다. | R:POL-01, POL-05, RT-09 | 시험 | WSL | 검증 | `CorePolicy.RequestsEveryTenTicksOnlyWhenNeeded`, `Spec.LoadsS92dAndMatchesFixtureContract`(`policy_period_ticks` 10, 정수) |
| POL-04 | 정책 요청은 제어 틱에 묶여 나가고, 결과는 정해진 틱 수 뒤에 적용된다. | R:POL-02, P2-2 | 시험 | WSL | 검증 | `CorePolicy.RequestCarriesThisTickObservation`, `CorePolicy.ResultAppliedExactlyAtDelayTick` |
| POL-05 | 적용 틱까지 결과가 없으면 직전 목표를 유지하고 기한 초과로 센다. 늦게 온 결과는 쓰지 않는다. | R:POL-03, POL-17, POL-20 | 시험 | WSL | 검증 | `CorePolicy.LateResultIsDiscardedAndCounted`, `CorePolicy.StaleResultsAreNeverApplied` |
| POL-06 | moe 계열 정책만 지원한다. | R:POL-04 | 검사 | WSL | 검증 | 검사: 정책 규격은 `config/policy/moe_s92d_65206.yaml` 하나. `PolicyModel.WrongInputDimensionFailsToLoad`(다른 입력 차원의 모델은 적재 거부) |
| POL-07 | 관측은 45개 × 10스텝 = 450개다. 항목이 바깥이고 스텝이 안쪽인 배치다. | R:POL-05, POL-06, POL-07 | 시험 | WSL | 검증 | `Observation.LayoutIsTermMajor`, `Observation.OldestStepComesFirst`, `Spec.LoadsS92dAndMatchesFixtureContract` |
| POL-08 | 관측 전처리(자르기 → 배율, 속도 명령 불감대)가 모델 규격과 같다. | R:POL-06, POL-06, POL-10 | 시험 | WSL | 검증 | `Observation.ClipsBeforeScaling`, `Observation.DeadzoneZeroesXyButKeepsYaw`, `Observation.MatchesFixtureTrace`, `PolicyModel.FullPathMatchesFixtureTrace` |
| POL-09 | 출력 변환은 `기준각 + 배율 × 액션`이고 정책용 관절 한계로 자른다. 게인은 모델의 고정값이다. 목표 속도는 0이다. | R:POL-07, POL-12, POL-13 | 시험 | WSL | - | |
| POL-10 | 모델별 수치는 모델 규격 파일에서 읽는다. 모델을 바꿀 때 코드를 고치지 않는다. | R:POL-08, P3-6 | 시험, 검사 | WSL | - | |
| POL-11 | 신경망 출력과 전체 경로(관측 → 목표각)가 모델 패키지의 정답 자료와 일치한다. | R:POL-09, POL-04 | 시험 | WSL | - | |
| POL-12 | 합류를 시작할 때 정책의 이력을 현재 관측으로 다시 채우고 직전 액션을 0으로 둔다. 0으로 채우지 않는다. | R:POL-10, POL-11, POL-18, P2-8 | 시험 | WSL | 검증 | `CorePolicy.FirstJoinRequestHasResetFlag`, `PolicyRunner.ResetFlagResetsPolicy`, `Policy.ResetClearsHistoryAndLastAction`, `Observation.FirstPushFillsWholeHistory` |
| POL-13 | 모델 파일의 해시나 차원이 규격과 다르면 기동이 실패한다. 프로세스는 죽지 않고 오류를 보고한다. | R:POL-11, POL-01, POL-02, P2-9 | 시험 | WSL | - | |
| POL-14 | 적재한 모델의 경로와 해시를 로그와 `/diagnostics`에 낸다. | POL-03, DIAG-09 | 시뮬 | WSL | - | |
| POL-15 | 정책 스레드가 늦어도 500 Hz 루프가 막히지 않는다. | R:POL-12, RT-01 | 시험, 측정 | WSL+실기 | - | |
| POL-16 | 대상 제어보드에서 추론 시간의 분포를 재서 적용 지연 틱 수를 정한다. 개발 PC와 Jetson 값은 근거로 쓰지 않는다. | R:POL-13, POL-19, P2-26 | 측정 | 실기 | - | |

## PUB · 상태 발행

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| PUB-01 | `joint_state_broadcaster`가 `/joint_states`를 발행한다. | R:PUB-01, NET-07 | 시뮬 | WSL | 검증 | 시뮬: `check_stand.py` 3단계(STAND 5초에 `/joint_states` 2,500건 남짓, 기준 100건 이상). spawner `joint_state_broadcaster`(`sim.launch.py`) |
| PUB-02 | `imu_sensor_broadcaster`가 `/imu/data`를 발행한다. | R:PUB-02, IMU-09 | 시뮬 | WSL | 검증 | 시뮬: `check_stand.py` 3단계(`/imu/data` 100건 이상, 중력 z < −0.97). spawner `imu_sensor_broadcaster`를 `/imu/data`로 이름 바꿈(`sim.launch.py`) |
| PUB-03 | `/diagnostics`를 발행한다: 루프 주기·실행 시간, 하드웨어 통신 통계, 고장 코드, 모터 과열 경고, rms 토크 경고, IMU 수신 통계, 전원보드 상태. | R:PUB-03, 방침점검 2, 결정 6, DIAG-10 | 시뮬, 실기 | WSL+실기 | - | |
| PUB-04 | `/quad_state`를 발행한다: 현재 상태, 고장 코드, 마지막 정지 사유. 과열 경고는 넣지 않는다. | R:PUB-04, 결정 6, MOT-13 | 시뮬 | WSL | - | |
| PUB-05 | `/quad_state`에 정책이 실제로 본 속도 명령(불감대 적용 뒤)과 정책 기한 초과 횟수가 들어 있다. | R:PUB-05, POL-16, P2-11 | 시뮬 | WSL | - | |
| PUB-06 | 관절별 온도·고장·모드·피드백 나이가 `/dynamic_joint_states`로 나간다. | R:PUB-06, CAN-27 | 시뮬, 실기 | WSL+실기 | - | |
| PUB-07 | 개발용으로 관절별 목표각, kp, kd, 정책 원시 액션을 발행한다(`/quad_debug`). | R:PUB-07, POL-16 | 시뮬 | WSL | 검증 | 시뮬: `check_stand.py` 3단계(`/quad_debug`의 목표각 = 기립 자세, kp로 처짐 확인, kd > 0). `QuadControllerTest.ImuReachesThePolicyInPlace`(`action_raw`를 정책 출력과 대조) |
| PUB-08 | `/robot_description`과 관절의 `/tf`를 발행한다. | R:PUB-09 | 시뮬 | WSL | 검증 | 시뮬: `check_stand.py` 3단계(`/tf`에 관절 12개의 프레임, `/robot_description` 수신) |
| PUB-09 | 관절 이름은 URDF와 같고 순서는 [FL, FR, RL, RR] × [hip_roll, hip_pitch, knee_pitch]다. | R:PUB-10, POL-06 | 시험, 검사 | WSL+실기 | - | |
| PUB-10 | 토픽·서비스 이름은 `/cmd_vel`, `/set_locomotion_mode`, `/joint_states`, `/imu/data`, `/quad_state`, `/diagnostics`, `/battery_state`, `/power_status`다. | R:PUB-11 | 검사 | 검사 | - | |
| PUB-11 | 제어기는 `/odom`을 내지 않는다. | R:PUB-12 | 검사 | 검사 | - | |

## HW · 하드웨어 플러그인 (실기체, CAN 모터)

버스 배치, 모터 ID, 통신 범위 같은 값은 "보정값" 절에 있다.

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| HW-01 | 하드웨어 플러그인 하나가 관절 12개와 IMU를 맡는다. | R:HW-01 | 검사 | 실기 | - | |
| HW-02 | 모터는 다리별 CAN 버스 4개에 3개씩 연결된다. 버스 이름과 모터 ID는 URDF의 ros2_control 파라미터 한 곳에서 읽는다. | R:HW-02, CAN-01, CAN-02, P2-21 | 실기 | 실기 | - | |
| HW-03 | 관절마다 상태 7개(position, velocity, effort, temperature, fault, mode, age)와 명령 5개(position, velocity, effort, kp, kd)를 내보낸다. | R:HW-03, CAN-27 | 시뮬, 실기 | WSL+실기 | - | |
| HW-04 | `read()`는 도착해 있는 프레임만 가져오고 기다리지 않는다. | R:HW-04, CAN-18 | 시험, 실기 | 실기 | - | |
| HW-05 | 이번 틱에 피드백이 없던 관절은 `age`가 1 늘고, 피드백이 오면 0이 된다. | R:HW-05, CAN-21 | 시험 | WSL+실기 | - | |
| HW-06 | `write()`는 운전 제어 프레임을 보내고 응답을 기다리지 않는다. | R:HW-06, CAN-18 | 실기 | 실기 | - | |
| HW-07 | RobStride 사설 프로토콜의 확장 ID 구성, 운전 제어 명령 부호화, 피드백 해석이 매뉴얼과 같다. | R:HW-07, CAN-05, CAN-06, CAN-07 | 시험 | WSL+실기 | - | |
| HW-08 | 고장 보고(유형 21)를 해석해 고장 비트와 경고 비트를 나눈다. 고장 비트는 고장으로, 경고 비트는 `/diagnostics` 경고로 낸다. | CAN-08, CAN-31, P2-14 | 시험, 실기 | WSL+실기 | - | |
| HW-09 | 모터에 보내는 통신 유형은 운전 제어, enable, disable(고장 해제 없음), `run_mode` 쓰기, `canTimeout` 읽기(유형 17, SAF-26 확인용)뿐이다. 영점 설정, 파라미터 저장, ID·비트레이트 변경, 고장 해제는 보내지 않는다. | CAN-09 | 검사, 실기 | 실기 | - | |
| HW-10 | 설정 단계에서 버스 4개를 열고 모터 12개의 응답과 모드를 확인한다. 일부만 준비되면 활성화하지 않는다. 다음 시도로 일부 enable 상태를 넘기지 않는다. | R:HW-08, CAN-04, CAN-15 | 실기 | 실기 | - | |
| HW-11 | 모터마다 disable → `run_mode` 운전 제어 → 피드백의 고장 비트 확인 순서로 초기화한다. | CAN-11 | 실기 | 실기 | - | |
| HW-12 | 고장 상태로 남은 모터가 있으면 활성화하지 않는다. 어느 모터인지(모터 ID, 다리, 관절)와 고장 값·이름을 로그와 `/diagnostics`로 알린다. 고장을 자동으로 해제하지 않는다. | 결정 6.1, CAN-16, P2-20 | 시험, 실기 | WSL+실기 | - | |
| HW-13 | 활성화 전에 12개 관절각이 기계 한계 안인지 확인한다. 밖이면 활성화하지 않고 어느 관절인지 알린다. 기계 한계는 CAL-01 도구로 잰 값이고, 확인 대기 W-1을 기다린다. | can_power 확인 15, P1-3, 결정 6.2 | 실기 | 실기 | 확인 대기 | |
| HW-14 | enable 직전에 목표각을 실측 관절각으로 덮어쓴다. 활성화할 때 첫 명령은 kp 0(댐핑)이다. | R:HW-09, CAN-13, CAN-14, C-12 | 시험, 실기 | 실기 | - | |
| HW-15 | enable 뒤 모터 모드가 Motor이고 고장이 0인지 확인한다. 아니면 활성화가 실패한다. | CAN-14 | 실기 | 실기 | - | |
| HW-16 | 하드웨어 수명주기의 비활성화와 오류 전이에서 모터를 끈다(disable). 끄기 직전 프레임은 댐핑 명령이다. 이것은 `quad_core`의 Error 상태와 다르다. | R:HW-10, CAN-25, P2-16, P2-17 | 실기 | 실기 | - | |
| HW-17 | 계속할 수 없는 오류만 `read()`·`write()`의 오류로 돌려준다. 나머지는 상태 인터페이스로 올린다. | R:HW-13 | 시험, 실기 | 실기 | - | |
| HW-18 | 버스별 송신 실패, 수신 프레임, 잘못된 프레임 수와 마지막 OS 오류를 `/diagnostics`로 낸다. | R:HW-14, CAN-22, CAN-29 | 실기 | 실기 | - | |
| HW-19 | 무릎 모터가 늘 보내는 알려진 경고(보정값)는 고장으로 보지 않는다. 같은 보고가 반복되면 묶어서 낸다. | CAN-08, P2-14, DIAG-08 | 시험, 실기 | 실기 | - | |
| HW-20 | 다른 프로세스가 모터 CAN 버스를 쓰고 있으면 기동을 거부하고 그 프로세스의 이름을 알린다. 그 프로세스를 끄지 않는다. 이름을 찾지 못해도 기동은 거부한다. 허용된 다른 송신자는 `can_watchdog`(SAF-29) 하나다. 제어 프로세스가 조용할 때만 보낸다. | 결정 6.5 | 시험, 실기 | 실기 | - | |

## IMU · 하드웨어 플러그인 (실기체, IMU)

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| IMU-01 | iAHRS IMU를 보정값의 직렬 포트 설정으로 받는다. 수신은 500 Hz 루프 밖 스레드에서 한다. | R:HW-11, IMU-01, IMU-03 | 실기 | 실기 | - | |
| IMU-02 | `read()`는 최신 IMU 표본만 가져오고 기다리지 않는다. | R:HW-04, RT-08, P2-13 | 시험, 실기 | WSL+실기 | - | |
| IMU-03 | 연결할 때 실행 중 설정 명령만 보낸다. 센서의 영구 설정(플래시 저장, 보레이트, 필터, 보정)을 바꾸지 않는다. | IMU-02 | 검사, 실기 | 실기 | - | |
| IMU-04 | 레코드를 해석해 가속도는 m/s², 각속도는 rad/s, 사원수는 wxyz(world ← IMU)로 낸다. 형식이 틀린 레코드는 버리고 센다. | IMU-04 | 시험 | WSL+실기 | - | |
| IMU-05 | IMU의 축 정렬과 사원수 순서를 실기체를 기울여 확인한다. 투영 중력의 부호가 보정값의 규약과 같다. | R:HW-12, IMU-06, IMU-07, IMU-12 | 실기 | 실기 | - | |
| IMU-06 | IMU가 끊기면 다시 연결을 시도한다. 프로세스는 죽지 않는다. 같은 실패 로그를 반복해 남기지 않는다. | IMU-10 | 실기 | 실기 | - | |
| IMU-07 | 받은 표본 수, 누락 표본 수, 잘못된 레코드 수를 `/diagnostics`로 낸다. | IMU-05, IMU-09, P2-10 | 실기 | 실기 | - | |

## SIM · 하드웨어 플러그인 (MuJoCo)

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| SIM-01 | MuJoCo 하드웨어 플러그인은 `mujoco_ros2_control`을 쓴다. | R:SIM-01 | 시뮬 | WSL | 검증 | 검사: `quad.ros2_control.xacro` 46행 `mujoco_ros2_control/MujocoSystemInterface`, `sim.launch.py`. 시뮬: `check_stand.py`, `check_walk.py`, `acceptance.py` |
| SIM-02 | MuJoCo 모델의 관절 이름, 토크 범위가 URDF·모터 사양과 같다. | R:SIM-02 | 시험 | WSL | 검증 | `src/quad_description/test/check_mjcf.py`(관절 12개 이름, 토크 범위 60/120/120 N·m, URDF와 몸체·축·질량 대조; 2026-12-18 OK) |
| SIM-03 | 모터 안의 PD(kp·kd 명령)가 시뮬레이션에서도 같은 식으로 반영된다. | R:SIM-03 | 시험, 시뮬 | WSL | 검증 | `MitTorque.MatchesMotorFormula`, `MitTorque.AddsFeedForward`, `MitTorque.ClampsToLimit`, `MitTorque.PureDamping`. 시뮬: `check_stand.py` 3단계(STAND에서 \|q − (q_stand − τ/kp)\| 0.003 rad, 기준 0.05) |
| SIM-04 | MuJoCo에서 Passive ↔ Stand가 서비스 호출로 수행된다. | R:SIM-04 | 시뮬 | WSL | 검증 | 시뮬: `check_stand.py`(2단계 PASSIVE → STAND, 6b단계 STAND → PASSIVE), `acceptance.py` V-10 10/10(`docs/notes/a-sim-results.md`) |
| SIM-05 | MuJoCo에서 s92d 정책으로 기립 → 보행 → 복귀 → 착석이 수행된다. | R:SIM-05, 결정 6 | 시뮬 | WSL | 검증 | 시뮬: `acceptance.py` V-10 10/10(Init → Passive → Stand → Walk → Stand → Passive), `check_walk.py`(`docs/notes/a-sim-results.md`). 첫 전체 실행에서는 걷는 중 무릎 속도 고장이 났고(V-13 1회, V-16), SAF-07의 범위를 바꾼 뒤 두 번째 전체 실행은 V-10~V-17 8/8 합격(V-16 30분 고장 0) |
| SIM-06 | 시뮬레이션에 없는 상태 값(온도, 고장, 모드, 나이)은 정상값으로 채운다. | R:SIM-06 | 시뮬 | WSL | - | |

## PWR · Power bridge

전원보드(`can6`)만 다룬다. BMS는 범위 밖이다.

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| PWR-01 | 전원보드에서 배터리 전압, 모터 전압, 온도, 분기 전류, 출력 상태, 오류 비트를 읽는다. | R:PWR-01, PWR-03 | 실기 | 실기 | - | |
| PWR-02 | `/battery_state`(`sensor_msgs/BatteryState`)로 낸다. 잔량(%)은 전원보드 전압의 평균과 환산표로 구한다. 환산표는 확인 대기 W-10을 기다린다. | R:PWR-02, 결정 6, 방침점검 2 | 시험, 실기 | WSL+실기 | 확인 대기 | |
| PWR-03 | `BatteryState`로 표현할 수 없는 값(분기 전류, 출력 상태)은 `/power_status`로 낸다. | R:PWR-01, 방침점검 2 | 실기 | 실기 | - | |
| PWR-04 | 조회 주기는 1~10 Hz다. 요청 사이 최소 간격(보정값)을 지킨다. | R:PWR-03, PWR-04 | 실기 | 실기 | - | |
| PWR-05 | 읽기만 한다. 전원 출력을 바꾸는 명령이나 설정 쓰기를 보내지 않는다. | R:PWR-04, PWR-01 | 검사, 실기 | 실기 | - | |
| PWR-06 | 전원보드 통신이 실패해도 모터 제어에 영향이 없다. 값이 낡았거나 받은 적이 없으면 무효로 표시한다. | PWR-01, PWR-05, PWR-06 | 시험, 실기 | WSL+실기 | - | |
| PWR-07 | 오류 비트는 정의된 비트와 미정의 비트를 나눠 `/diagnostics`로 낸다. | P2-22, PWR-03 | 실기 | 실기 | - | |
| PWR-08 | `can6`의 비트레이트가 요구 값(보정값)이 아니면 조회하지 않고 오류를 알린다. 인터페이스 설정은 바꾸지 않는다. 설정 주체는 확인 대기 W-4를 기다린다. | PWR-02, P1-9 | 실기 | 실기 | 확인 대기 | |

## RT · 실시간 성능

합격 기준 수치는 아직 없다(확인 대기 목록 W-7).

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| RT-01 | 실시간 루프 스레드의 우선순위, 코어, 메모리 잠금을 설정 파일로 정한다. 값은 대상 제어보드 기준이다. | R:RT-01, RT-01, RT-03, D-02 | 검사 | 실기 | - | |
| RT-02 | 실시간 설정(우선순위, 메모리 잠금)이 실패하면 제어를 활성화하지 않고 오류를 알린다. | RT-04, CAN-17, P2-7 | 시험, 실기 | WSL+실기 | - | |
| RT-03 | 실시간 권한은 sudo 없이 사용자 한도(rtprio, memlock)로 얻는다. | RT-05, DESIGN 8 | 검사 | 검사 | - | |
| RT-04 | 대상 제어보드에서, 그 보드에서 함께 도는 프로세스를 켠 상태로 `read`+`write`와 전체 루프 시간의 중앙값·99백분위·최대값을 잰다. | R:RT-02, D-02, P2-19 | 측정 | 실기 | - | |
| RT-05 | 측정 결과로 직렬 구조를 유지할지 정하고 결정을 기록한다. | R:RT-03, CAN-17 | 측정 | 실기 | - | |
| RT-06 | 관절 피드백은 직전 틱 명령의 응답이고 지연이 한 틱으로 일정하다. | R:RT-04, CAN-18 | 측정 | 실기 | - | |
| RT-07 | 나이 판정(관절 피드백, IMU, `/cmd_vel`, 정책)은 단조 시계나 틱 수로 한다. 벽시계를 쓰지 않는다. | RT-07, P2-1 | 시험, 검사 | WSL+실기 | - | |
| RT-08 | 제어 주기를 놓쳐도 놓친 주기를 몰아서 따라잡지 않는다. | P2-2, RT-02 | 측정, 검사 | 실기 | - | |

## DEV · 개발 방침과 이식성

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| DEV-01 | 기존 ROS 2 패키지로 되는 것은 그것을 쓴다(controller manager, broadcaster, `robot_state_publisher`, `control_toolbox` 등). | R:DEV-01, 방침 | 검사 | 검사 | - | |
| DEV-02 | 외부 패키지의 원본 소스를 수정하지 않는다. | R:DEV-02, 방침 | 검사 | 검사 | - | |
| DEV-03 | 자체 메시지·서비스는 표준 메시지로 안 되는 것에만 두고 이유를 적는다. | R:DEV-03, 방침점검 2 | 검사 | 검사 | 검증 | 검사: `docs/DESIGN.md` 132행(자체 메시지마다 표준 메시지로 안 되는 이유), `src/quad_msgs/`(`QuadState`, `QuadDebug`, `PowerStatus`, `SetLocomotionMode` 네 개뿐) |
| DEV-04 | 자체 개발 항목(IK·FK, 궤적, 상태 머신, 안전 감시, `MitToEffortController`, 정책 실행기·관측 조립, `quad_hardware`)마다 기존 패키지 검토 근거를 문서로 남긴다. RobStride용 기존 ros2_control 드라이버 검토도 포함한다. | R:DEV-04, 방침점검 2, 방침 3 | 검사 | 검사 | 구현 | 일부만 됐다. 검사: `docs/DESIGN.md` 4.5절 표(121-129행)에 자체 개발 항목마다 검토 기록이 있다. 두 칸이 **확인 필요**로 남았다: `MitToEffortController` 대신 `ros2_controllers`의 PID 계열을 쓸 수 있는지, RobStride용 기존 ros2_control 드라이버 검토(M4 전) |
| DEV-05 | 모든 패키지의 `package.xml`에 버전, 라이선스, 의존성을 적는다. 외부 라이브러리 목록과 라이선스를 문서로 둔다. | R:DEV-05, 방침점검 2 | 검사 | 검사 | 검증 | 검사: `src/*/package.xml` 9개(모두 버전 0.1.0, 라이선스 `Proprietary`, 의존성), `docs/DEPENDENCIES.md`(외부 패키지·라이브러리·모델의 버전과 라이선스) |
| DEV-06 | 회귀 시험 전체를 명령 하나로 돌릴 수 있다. | R:DEV-06, 방침 | 시험 | WSL | 검증 | 시험: `colcon test` 한 번(`README.md` 4절). 2026-12-18 `colcon test-result --all`: `246 tests, 0 errors, 0 failures, 0 skipped` |
| DEV-07 | 외부 패키지와 라이브러리의 버전을 고정하고 기록한다. 검증 없이 갱신하지 않는다. | 방침점검 2, 방침 | 검사 | 검사 | 구현 | 일부만 됐다. 기록: `docs/DEPENDENCIES.md`(2026-12-18의 apt·pip 버전, 올리기 전 절차). 고정은 하지 않았다: apt는 `apt upgrade`가 그대로 올린다. `apt-mark hold`나 ROS 스냅샷 저장소를 쓸지는 정하지 않았다 |
| DEV-08 | Jetson·JetPack 전용 기능에 의존하지 않는다. 대상 제어보드(CM5 또는 Intel + 확장 보드 + RT Linux, Ubuntu 24.04 + Jazzy)로 옮길 수 있다. 코어 번호, 장치 이름 같은 보드별 값은 설정으로 둔다. | R:DEV-07, 방침점검 3·5, 결정 6, D-02 | 검사 | 검사 | - | |
| DEV-09 | Rust 코드를 복사하거나 Rust와의 호환 계층을 두지 않는다. 읽기만 한다. | 방침점검 4·5 | 검사 | 검사 | - | |
| DEV-10 | 하드웨어 변경과 다른 로봇으로의 재사용을 고려해, 로봇별 값(관절 수·이름, 버스, 모터 종류, 한계)을 코드가 아닌 설명 파일과 설정에 둔다. | 방침 1.5 | 검사 | 검사 | - | |

## CAL · 보정 도구

요구사항이 확정된 뒤에 구현한다.

| ID | 요구사항 | 출처 | 검증 | 구분 | 상태 | 증거 |
|---|---|---|---|---|---|---|
| CAL-01 | 모터 토크를 끈 상태에서 사람이 관절을 손으로 움직이고 Enter를 누르면 그때의 12개 관절각을 기록하는 도구를 둔다. 이 도구로 관절마다 기계 한계(양 끝)를 잰다. 모터에 토크 명령을 보내지 않는다. | 결정 6.2 | 실기 | 실기 | - (요구사항 확정 뒤 구현) | |

## 보정값

요구사항 문장에 넣지 않은 하드웨어 값이다. 상태는 `확정` 또는 `확인 대기`다. `확인 대기`는 확인 대기 목록의 번호를 적는다.

### 모터와 CAN

| 항목 | 값 | 출처 | 상태 | 걸린 요구사항 |
|---|---|---|---|---|
| 버스·모터 배치 | FL `can2` ID 1/2/3, FR `can3` 4/5/6, RL `can4` 7/8/9, RR `can5` 10/11/12 (순서: hip_roll / hip_pitch / knee_pitch) | can_power 3.1, motion 보정값(로그 12-17 probe) | 확정. 코드·udev·현장 기록이 일치한다. `CAN_STATE_MACHINE.md`만 다르다(P3-11) | HW-02 |
| 모터 모델 | hip_roll RS03 (ID 1, 4, 7, 10), hip_pitch·knee_pitch RS04 (나머지) | can_power 3.1 | 확정 | HW-07, SIM-02 |
| 모터 버스 링크 | Classic CAN 1 Mbit/s, 29비트 확장 ID, DLC 8 | CAN-01 (매뉴얼) | 확정 | HW-02, HW-07 |
| USB-CAN 어댑터 | VID 1d50 / PID 606f (gs_usb). serial → 이름: `004F003C…` can2, `0050003A…` can3, `004F0025…` can4, `00500030…` can5, `00500031…` can6 (전체 값은 can_power 3.1) | CAN-02, can_power 3.1 | 확정 (2026-09-10 확인). 대상 보드에서 udev 규칙을 새로 둔다 | HW-02, DEV-08 |
| 호스트 ID | 0xFD | CAN-05 | 확정 (사용 중인 값. 근거 문서 없음) | HW-07 |
| 통신 범위 | 위치 ±4π rad. 속도 RS03 ±20, RS04 ±15 rad/s. 토크 RS03 ±60, RS04 ±120 N·m. Kp 0~5000, Kd 0~100 | CAN-06, can_power 3.2 (매뉴얼) | 확정 | HW-07, SAF-23 |
| 피드백(유형 2) 필드 | 모드 bit23-22: 0 Reset, 1 Cali, 2 Motor. 고장 6비트: 0x01 저전압, 0x02 과전류, 0x04 과열, 0x08 엔코더, 0x10 정지 과부하, 0x20 미보정. 온도 0.1 °C | CAN-07 (매뉴얼) | 확정 | HW-07, SAF-11, SAF-12 |
| 고장 보고(유형 21) 비트 | 고장 Byte0-3, 경고 Byte4-7 (LE). 비트 의미는 CAN-08 | CAN-08 (매뉴얼) | 확정 | HW-08 |
| 무릎 상시 경고 | RS04 무릎 4개가 경고 `0x20000000`을 계속 보낸다. 뜻은 매뉴얼에 없다 | CAN-08, DIAG-08 [측정] | 확인 대기 W-9 (뜻) | HW-19 |
| `run_mode` | 0(운전 제어). 기동 때마다 쓰고 저장하지 않는다 | can_power 3.3 | 확정 | HW-09, HW-11 |
| 관절 영점 | 제어기에 영점 보정이 없다. 모터의 기계 영점을 그대로 관절각으로 쓴다. 2026-12-21에 읽은 접힌 자세(FL [0.075, −1.176, 1.970], FR [−0.062, 1.174, −1.948], RL [0.082, −1.126, 1.941], RR [−0.115, 1.176, −1.941])가 실측 휴식 자세와 맞는다. 모터 `zero_sta` 설정은 읽지 않았다 | `docs/notes/b-hardware-map.md` 7절 [측정], can_power 3.3 | 확정 (2026-12-21, 동완. W-8 해결) | HW-13 |
| 방향 부호 (모터 보고값) | hip_roll 바깥: FL −, FR +, RL +, RR −. 대퇴 뒤로: FL −, FR +, RL −, RR +. 무릎 접기: FL +, FR −, RL +, RR −. URDF의 관절 축과 같다. 근거: Rust 제어기가 같은 URDF로, 부호·영점 변환 없이 모터 각을 그대로 써서 s92d로 실기체를 걸렸다 | can_power 3.3, motion 보정값, `docs/notes/b-hardware-map.md` 7절 | 확정 (2026-12-21, 동완. W-8 해결. 관절을 하나씩 움직여 본 확인은 하지 않았다) | HW-13, SIM-02 |
| 기립 게인 kp/kd | hip_roll 150/12, hip_pitch 200/20, knee_pitch 200/20 | motion 보정값, P3-1 | 확정 (로그 12-17에서 사용 확인. 근거 문서는 없다) | FSM-07 |
| 모터 통신 두절 보호 `canTimeout` | 20000(1 s). 2026-12-21에 12개 모터에서 읽은 값이다. 기동 기준값으로 쓴다. 모터에 저장된 값이다(전원을 켠 뒤 아무도 쓰지 않은 상태에서 읽었다). 매뉴얼의 기본값은 0(꺼짐)이다 | `docs/notes/b-hardware-map.md` 5절 [측정], can_power 3.3 | 확정 (2026-12-21, 동완) | SAF-26 |
| 과열 경고 기준 | DESIGN 11.4는 135 °C. 근거 미확인 | DESIGN 11.4 | 확인 대기 W-9 | SAF-24 |
| 정격(계속) 토크 | 회전 중 RS03 20, RS04 40 N·m(345×345 mm 방열판. 220×200 mm면 35). 정지 상태 RS03 13, RS04 28.5 N·m | 저장소 `rust/docs/MOTOR_SPEC_RS03_RS04.md` (매뉴얼) | 확정 (값). 정지 정격을 따로 쓸지는 확인 대기 W-15 | SAF-28 |

### 관절 한계와 자세

| 항목 | 값 [rad] | 출처 | 상태 | 걸린 요구사항 |
|---|---|---|---|---|
| 운용 관절 한계 (URDF) | hip_roll FL·RR [−0.4363, 0.5236], FR·RL [−0.5236, 0.4363]. hip_pitch FL·RL [−2.0944, 1.3963], FR·RR [−1.3963, 2.0944]. knee FL·RL [0, 1.7453], FR·RR [−1.7453, 0]. 기계 한계보다 좁게 둔 안전 설계로 보인다. 이 좁은 한계를 계속 유지할지는 미확정 | `src/quad_description/urdf/quad_body.urdf`, 결정 6.2 | 확정 (값), 유지 여부 미확정 | FSM-14, FSM-18, SIM-02, 명령·궤적 한계 |
| 기계 관절 한계 | hip_roll FL·RR [−0.53, 0.62], FR·RL [−0.62, 0.53]. hip_pitch FL·RL [−2.19, 1.49], FR·RR [−1.49, 2.19]. knee FL·RL [0.00, 2.00], FR·RR [−2.00, 0.00]. 힙은 기구가 막지 않으므로(손으로 ±66~82°, 힙 피치는 180° 가까이 돈다) Rust가 실기체에서 쓴 값(URDF 한계 ± 0.1)을 그대로 쓴다. 무릎은 기구적 멈춤을 쟀다: 펴는 쪽 0.075~0.087, 접는 쪽 1.944~1.982. 접는 쪽은 그 바로 바깥 2.00이다. 펴는 쪽은 운용 한계(0)보다 좁힐 수 없어 0.00이다 | `docs/notes/b-hardware-map.md` 7절 [측정], 결정 6.2 | 확정 (2026-12-21, 동완. W-1 해결). 코드(`quad_core`의 기본값과 `quad_core.yaml`)에는 아직 반영하지 않았다 | SAF-05, SAF-06, SAF-22, HW-13 |
| 실측 휴식(완전 엎드림) 자세, 2026-12-16 설정 | FL [−0.197, −1.145, 1.966], FR [0.192, 1.151, −1.949], RL [0.169, −1.094, 1.943], RR [−0.189, 1.144, −1.941] | motion 보정값 [측정] | 확정 | SAF-06 |
| 부팅 실측 자세, 로그 12-17 | FL [−0.209, −1.212, 1.980], FR [0.203, 1.193, −1.956], RL [0.159, −1.135, 1.938], RR [−0.183, 1.146, −1.929] | motion 보정값 [측정] | 확정 | SAF-06 |
| Rust 기본 휴식 자세(`BELLY_POSE`) | FL [−0.209, −1.097, 1.924], FR [0.209, 1.095, −1.907], RL [0.132, −1.118, 1.951], RR [−0.140, 1.135, −1.929] | motion 보정값 | 확정 | SAF-06 |
| 정지 측정 잡음 (관절 속도) | 로그 12-17 정지 구간(50 Hz 표본): 표준편차 hip_roll 0.06~0.08, hip_pitch·knee_pitch 0.03~0.05 rad/s. 최대 0.264 rad/s는 RR hip_roll의 한 표본이다. 기립 전 13.6 s 동안 관절 위치는 최대 0.0012 rad만 변했으므로 움직임이 아니라 신호 잡음이다. 12관절이 동시에 0.1 이하인 표본은 47%, 0.1 s 평균이면 99%, 0.2 s 평균이면 100% | `20261217-go2-rise.zip`을 다시 계산, MOT-15 [측정] | 확정. 500 Hz에서는 5단계에 다시 확인 | SAF-20 |
| 피드백 끊김 기준 | 10틱(20 ms) 초과: 속도 명령 0. 150틱(0.3초) 초과: 고장. 명령을 다시 받기까지 1.0초. 전의 후보는 ROS 2 10틱(20 ms), Rust motion 50 ms, Rust CAN 300 ms였다. 현장에서 완전 끊김 전에 4~70 ms 짧은 끊김이 있었다. 2026-12-29에는 뒤 오른쪽 버스가 약 17~20 ms 멈췄다가 스스로 돌아왔는데 보행이 끝났다. 정상 보행 기록의 나이는 99.998%가 0틱, 최대 1틱이다. 모터 8→9 배선은 고쳤다 | CAN-21, C-07, 결정 6.1, 2026-12-29 실기 기록 | 확정 (2026-12-29, 동완. W-2 해결) | SAF-09 |

### IMU

| 항목 | 값 | 출처 | 상태 | 걸린 요구사항 |
|---|---|---|---|---|
| 장치 | INTH iAHRSv1, H/W 1.01, S/W 1.21, CP2102 USB-UART | policy_imu 보정값 [측정] | 확정 | IMU-01 |
| 직렬 포트 | `/dev/iahrs`(udev 링크. 규칙은 저장소에 없다), 921600 baud, 8-N-1, 흐름 제어 없음 | IMU-01 [측정] | 확정. 대상 보드에서 udev 규칙을 새로 둔다 | IMU-01 |
| 출력 주기와 마스크 | `sp=4`(250 Hz), `sd=0x1AF` | IMU-02, IMU-03 [측정] | 확정 | IMU-01, IMU-03 |
| 사원수와 중력 규약 | 사원수 wxyz, world ← IMU. 투영 중력은 수평에서 [0, 0, −1], 코를 내리면 x 양수, 오른쪽을 내리면 y 음수 | IMU-06 | 확정 | IMU-04, IMU-05 |
| 장착 | base_link와 축 정렬(x 전방, y 좌측, z 위), 위치 base_link 기준 [0, 0, −0.055] m | IMU-07, policy_imu 보정값 (명시적 가정) | 확인 대기 W-11 | IMU-05 |

### 전원보드

| 항목 | 값 | 출처 | 상태 | 걸린 요구사항 |
|---|---|---|---|---|
| 인터페이스와 비트레이트 | `can6`, 941176 bit/s (1 Mbit/s에서는 정상 프레임 0) | PWR-02 [측정] | 값은 확정. 누가 설정하는지는 확인 대기 W-4 | PWR-08 |
| 보드 주소와 프로토콜 | 주소 0xAA. 조회 ID = (종류 << 24) 또는 0xAA. 상태 응답: 배터리 V·모터 V(BE, /100), 온도 °C, flags(오류 bit0-14, 미정의 bit15-19, 출력 bit20-23). 분기 전류 AL/AR/LL/LR(BE, /100 A) | PWR-03 | 확정 (기록 응답으로 확인) | PWR-01, PWR-07 |
| 요청 최소 간격 | 50 ms | PWR-04 [측정] | 확정 | PWR-04 |
| 전압 → 잔량 환산표 | 없음 | — | 확인 대기 W-10 | PWR-02 |

### 정책 모델 규격 (s92d)

이 값은 모델 규격 파일에 둔다(POL-10). ROS 2의 지금 설정 `moe_c14_20968.yaml`은 c14 값이라 바꿔야 한다.

| 항목 | 값 | 출처 | 상태 | 걸린 요구사항 |
|---|---|---|---|---|
| 모델 | MoE-CTS s92d model_65206. 입력 450, 출력 12 | policy_imu 1절 | 확정 | POL-01 |
| ONNX 파일 | `models/s92d_65206/policy.onnx`, sha256 `5848251e4ead47ab145cea29ef0352aafd0475a7c69efea68c5e2576644d259e`. s92d 패키지 `s92d_model_65206_20261207.zip`(개발 PC의 카카오톡 받은 파일 폴더) 안의 `policy.onnx`와 해시가 같다 | 2026-12-17 대조 | 확정 | POL-01, POL-11, POL-13, SIM-05 |
| 참고: Rust용 파일 | `policy_moe_s92d_65206.bin`(QMOE v1, 6,360,956 B), sha256 `e894692456fa564f88baa119e543da8aa502083797c25e5fe40a7efb5f659709`. ONNX가 아니다 | POL-02, POL-03 | 확정 | — |
| 정답 자료 | 같은 패키지의 `inference_reference.json`: 관측 8개와 기대 액션. 이 ONNX의 해시가 적혀 있다. 기준각, 정책 한계, 관측 배율·순서, 불감대, 게인도 패키지의 설정과 아래 값이 같다 | 2026-12-17 대조 | 확정 | POL-11 |
| 기준각 `Q_DEFAULT` = 정렬 자세 | FL·RL [0, −0.6, 0.3], FR·RR [0, 0.6, −0.3] | policy_imu 보정값 | 확정 | POL-09, FSM-05 |
| 정책 게인 kp/kd | hip_roll 60/3.5, hip_pitch 85/3.0, knee_pitch 70/3.0 (고정) | policy_imu 보정값 | 확정 | POL-09 |
| 정책 목표각 한계 | FL [−0.38, 0.46] [−1.80, 1.20] [0.05, 1.57] / FR [−0.46, 0.38] [−1.20, 1.80] [−1.57, −0.05] / RL [−0.46, 0.38] [−1.80, 1.20] [0.05, 1.57] / RR [−0.38, 0.46] [−1.20, 1.80] [−1.57, −0.05] | policy_imu 보정값 | 확정 | POL-09 |
| 액션 | 배율 0.25 rad, clip ±100 | POL-12 | 확정 | POL-09 |
| 관측 | clip ±100 뒤 배율. ang_vel 0.25, joint_vel 0.05, 나머지 1 | POL-06 | 확정 | POL-08 |
| 속도 명령 불감대 | hypot(vx, vy) ≤ 0.15 m/s면 vx, vy = 0, wz 유지 | POL-10 | 확정 | POL-08 |
| 속도 명령 범위와 변화율 | vx ±0.6 m/s, vy ±0.4 m/s, wz ±40°/s (0.6981 rad/s). S119d 학습 범위는 1.0, 0.5, 1.0. 가속 0.66 m/s², 0.33 m/s², 1.5 rad/s². 감속은 2배 | POL-08, POL-09 (ROS 2 설정과 같다) | 확정 | CMD-05 |
| IMU 나이 한계 | 100 ms | POL-14 (ROS 2 설정과 같다) | 확정 | SAF-10 |

## 추후 이식 (충민과 상의)

충민이 Jetson에서 작업 중인 경로다. 지금은 요구사항으로 옮기지 않는다. 새 상태 머신에 맞게 나중에 충민과 상의해 옮긴다(결정 6). `상의` 표시는 디버깅용인지 필수인지 애매해서 여기에 둔 것이다.

| ID | 내용 | 추출본·MERGE | 새 설계에서 닿는 곳 | 상의할 것 |
|---|---|---|---|---|
| MIG-01 | 기립 시퀀스 재정비 (충민이 지금 작업·시험 중): 완전 무토크의 정렬되지 않은 자세 → 기립 전 정렬(부하 토크 0) → 기립 → Stand. 예전 Preflight 같은 중간 자세 없이 무토크에서 한 번에 일어나게 설계 중이다. 동작 데이터: `20261217-go2-rise.zip`(분석은 별도 세션) | 결정 6, 결정 6.3 | FSM-07, FSM-08, FSM-18 | 단계와 시간, 정렬 방법, 발 수평 위치 유지(FSM-08)와 맞는지 |
| MIG-02 | 지지 휴식 설정 파일(휴식 자세, 관절 한계)과 기동 때 검증 | MOT-14 | 보정값, SAF-06 | 휴식 자세·한계를 설정 파일로 둘지 |
| MIG-03 | 부팅 자세 확인(토크 켜기 전 휴식 자세 근처, 정지) | MOT-15, P1-1 | HW-13 | 관절 한계 확인 외에 자세 허용 오차를 둘지 |
| MIG-04 | 휴식 상태 kp 0, kd 1 (ROS 2 Passive는 kd 5) | MOT-16, MOT-19, C-12 | FSM Passive, SAF-03 | 댐핑 kd 값 |
| MIG-05 | 휴식 판정·안착 확인(피드백 신선, 형상, 토크, 속도), Stand-up 허용 조건 | MOT-17, MOT-18, MOT-19, C-05 | FSM Passive → Stand-up 조건 | 판정을 넣을지, 기준값 |
| MIG-06 | 기상: 실측 자세 유지 목표로 1 s 게인 올림 | MOT-20 | FSM-07 | 게인 올림 시간 |
| MIG-07 | go2 연속 기립 9 s, 하중 처짐 보정 궤적 | MOT-22, MOT-24, C-01, C-04 | FSM-07, FSM-08 | 발 수평 고정(FSM-08)과 처짐 보정의 충돌 |
| MIG-08 | 연속 하강, 게인 배율 0.08, 안착 | MOT-23, MOT-27, C-02 | FSM Sit-down, FSM-16 | 내려앉는 충격, 안착 판정 |
| MIG-09 | 합류 2.5 s, 정렬 이동 없음 | MOT-08, MOT-09, C-03 | FSM-05 | 합류 시간 1 s와 2.5 s 중 무엇 |
| MIG-10 | 정지 대기와 몸 정지 판정 | MOT-25, MOT-26, P2-4 | FSM Walk → Return, SAF-20 | 판정 기준이 측정 잡음과 같은 문제 |
| MIG-11 | Stance 게인 1 s 복귀 | MOT-12 | FSM Return | 별도 단계가 필요한지 |
| MIG-12 | Shutdown: 착석 → 구동 해제 → 전원 차단 허가 | MOT-06, MOT-29, MOT-30, MOT-31, MOT-32, C-11 | CMD-08 모드 집합, HW-16 | 새 모드를 둘지 |
| MIG-13 | 상태별 궤적 속도·가속도 한계(ruckig 계열) | MOT-07 | FSM 궤적(DESIGN 11.6 최소 저크) | 시간 기준 궤적으로 충분한지 |
| MIG-14 | 지지 휴식용 CAN 변경(기동 hold 게인 (0, 1), 끌 때 disable 응답 모드 확인) | can_power 5절, CAN-11, CAN-14 | HW-14, HW-16 | 필요한 것만 옮김 |
| MIG-15 | RestFault(빠져나갈 수 없음)를 Error + 해제로 바꾼 것의 확인 | MOT-28, C-10 | SAF-19 | 해제를 허용해도 되는지 |
| MIG-16 | 모터를 켜기 전 1 s 왕복 연결 시험(모터 꺼진 채 500 Hz) `상의` | CAN-12 | HW-10 | 필수 보호인지 디버깅용인지 |

## 범위 밖

본문에 넣지 않은 것이다. 한 줄에 하나, 이유를 함께 적는다.

| 번호 | 항목 | 추출본·기존 요구서 | 이유 |
|---|---|---|---|
| X-01 | TP 앱 연동, TP "기립" 버튼 의미 | NET-13, R:CMD-07의 TP 문구, 기존 미정 5 | 결정 6: TP 앱은 뺀다 |
| X-02 | TCP 30001 관절 상태 송출 | NET-06, NET-07 | TP 창구다. `/joint_states`(PUB-01)로 대체한다 |
| X-03 | TCP 30002 move 수신, 해석 실패 처리, 수신 간격 경고 | NET-01, NET-02, NET-03 | TP 창구다. `/cmd_vel`(CMD-01)로 대체한다 |
| X-04 | HTTP 30003 (`/pose`, `/health`, `/imu`, `/physical_ai`) | NET-08, NET-09, NET-10, NET-11, NET-12 | TP 창구다. 서비스와 표준 토픽(CMD-08, PUB)으로 대체한다 |
| X-05 | TCP 30004 진단 스트림 형식 | DIAG-01~06, DIAG-09·10의 형식 | 대시보드 창구다. 필요한 내용은 `/diagnostics`(PUB-03)와 POL-14로 낸다 |
| X-06 | 대시보드 화면, 토크 모니터링, 30004 녹화 | DASH-01~05, DIAG-13, R:PUB-08 | 결정 6: 대시보드는 뺀다 |
| X-07 | 카메라 | CAM-01~03, P3-13 | 결정 6: 카메라는 뺀다 |
| X-08 | BMS(`can1`) | BMS-01~07, R:PWR-05, C-13, D-04 | 결정 6: BMS는 펌웨어 설정 문제로 고장. 잔량은 전원보드 전압으로 낸다. `can1`은 Jetson 내장 장치다 |
| X-09 | 고장 직전 1 s CSV 기록 | CAN-26, DIAG-12 | 결정 6: 기록·표시는 나중에 대시보드 기능 |
| X-10 | 버스 고장 때 인터페이스 통계 보존 | CAN-32, P2-24 | 결정 6: 기록 기능 |
| X-11 | 명령·상태 이벤트, 사건 스트림, 명령 이력 기록 | MOT-05·MOT-13의 사건, DIAG-07, DIAG-08, P2-27, P2-28 | 결정 6: 기록·표시 기능 |
| X-12 | 과부하 누적 추정, 선 자세 무릎 토크 한계 (rms 토크 경고는 SAF-28로 넣었다) | CAN-30, MOT-40, P2-25 | 결정 6: 현장 요구의 기록·표시는 대시보드 기능. 토크·온도 값 자체는 PUB-01·PUB-06으로 나간다 |
| X-13 | `.yrlog` 텍스트 로그 | DIAG-11 | ROS 2 로깅 기본값을 쓴다 |
| X-14 | IMU 속도 추정기, 장치 시각 dt | IMU-08, P3-9 | 디버깅용. 결과를 쓰는 곳이 없다 |
| X-15 | IMU 부팅 유예 5 s | POL-15 | Init이 IMU 값을 기다리므로(FSM-20) 따로 두지 않는다. 5 s는 Init 제한 시간(W-14)의 후보다 |
| X-16 | QMOE v1 `.bin` 파일 형식 | POL-02 | ONNX Runtime(POL-02)으로 대체한다 |
| X-17 | Rust 스레드 배치·우선순위 표, `sudo -E` | RT-01·MOT-01·IMU-11·PWR-07·BMS-07의 코어 번호, RT-05 | Jetson 코어 기준이다. RT-01·RT-03에서 대상 보드 기준으로 새로 정한다 |
| X-18 | 버스별 RT 스레드 | CAN-17 | 직렬 구조로 시작하고 측정 뒤 재검토한다(RT-05) |
| X-19 | 5 s 창 주기 건전성 | CAN-23 | 연속 루프 초과(SAF-16)로 대체한다 |
| X-20 | CAN 오류 때 모터 끄고 exit(1), 복구 없음 | CAN-24 | 결정 6.1: 고장 대응은 댐핑(SAF-04, SAF-13). 해제는 SAF-19 |
| X-21 | Ctrl+C 처리 | CAN-25 | 수명주기 비활성화(HW-16)로 대체한다 |
| X-22 | Rust 기본 경로 상태(Preflight 자동 이동, Proning 위치 유지, 기본 경로 수치) | MOT-33, MOT-34, MOT-35, MOT-36, MOT-37, MOT-38 | ROS 2 9상태(FSM)로 대체한다. Proning 위치 유지는 FSM-16과 충돌한다 |
| X-23 | 정책 게시 형식과 소비자의 60 ms 판정 | MOT-10, POL-16, POL-17 | 틱 묶음 구조(POL-04, POL-05)로 대체한다 |
| X-24 | IMU가 정책보다 먼저 게시되는 코어 배치 | RT-08 | 정책 관측을 틱 입력으로 만들어 해당 없음 |
| X-25 | 전원보드 사전 확인의 Jetson 전용 부분(USB serial 확인, root로 `can6` 내리기) | PWR-02, PWR-05 | Jetson 도구(`jetson.rs`) 전제다. 비트레이트 확인(PWR-08)과 실패 격리(PWR-06)만 남긴다 |
| X-26 | Rust 개발 도구(`socketcan_bench`, `powerboard_test`, `--powerboard-readonly`, `--check-supported-rest`, `mujoco` 빌드, `pyo` 모델) | can_power 5절, policy_imu 5절, motion 실행 경로 밖 | 디버깅·개발 도구다. 지지 휴식 검증은 MIG-02로 간다 |
| X-27 | 제어보드와 AI PC 사이의 ROS 2 통신 설정(DDS 도메인, 발견 방식, 유선 이더넷) | 방침점검 D4 | 결정 6.4: AI PC 도입은 몇 달 뒤라 1차 목표에서 뺀다. 지금의 `fastdds_wsl.xml`은 WSL 전용이다 |

## 확인 대기 목록

| 번호 | 항목 | 지금 아는 것 | 걸린 요구사항 | 누구에게 | 임시로 쓸 값 |
|---|---|---|---|---|---|
| W-1 | (해결, 2026-12-21) 기계 관절 한계 | CAL-01 도구(`joint_record`)로 쟀다. 값은 "보정값" 표에 적었다. 무릎만 바뀐다(접는 쪽 2.10 → 2.00, 펴는 쪽 −0.10 → 0.00). 코드 반영과 시뮬레이션 재확인이 남았다 | SAF-05, SAF-06, SAF-22, HW-13 | — | — |
| W-2 | (해결, 2026-12-29) 피드백 끊김 기준값 | 10틱(20 ms) 초과면 속도 명령 0, 150틱(0.3초) 초과면 고장으로 정했다(동완). "보정값" 표에 적었다. 실기 확인이 남았다 | SAF-09 | — | — |
| W-3 | (해결, 2026-12-21) 모터 `canTimeout` 현재 값 | 12개 모두 20000(1 s). 기준값을 20000으로 정했다(동완). "보정값" 표에 적었다 | SAF-26 | — | — |
| W-4 | `can6` 비트레이트(941176 bit/s) 설정 주체 | Rust의 udev 서비스는 `can6`도 1 Mbit/s로 올린다 | PWR-08 | 동완(카탈로그), 충민 | 941176 |
| W-5 | (해결, 2026-12-17) s92d ONNX 파일의 위치, 해시, 정답 자료 | "정책 모델 규격" 표에 적었다 | POL-01, POL-11, POL-13, SIM-05 | — | — |
| W-6 | `/cmd_vel` 메시지 타입 (`Twist` 또는 `TwistStamped`) | 기존 요구서 미정 4 | CMD-01 | 동완 | `Twist` |
| W-7 | 기준 수치: 기울기 한계, 루프 초과 횟수, 정책 기한 초과 횟수, 500 Hz 합격 기준 | 기존 요구서 미정 7·8. 측정 뒤 정한다 | SAF-08, SAF-15, SAF-16, RT-04 | 동완 | `quad_core.yaml`: 기울기 중력 z −0.5, 정책 기한 3회, 루프 초과 5틱. 합격 기준은 없음 |
| W-8 | (해결, 2026-12-21) 관절 영점(`zero_sta`)과 방향 부호 | 문서값으로 확정했다(동완). 근거는 Rust 실기체 보행, URDF 동일, 오늘 읽은 자세다. "보정값" 표에 적었다 | HW-13 | — | — |
| W-9 | 과열 경고 기준, 무릎 상시 경고 `0x20000000`의 뜻 | DESIGN 135 °C는 근거 미확인. 경고 뜻은 매뉴얼에 없다 | SAF-24, HW-19 | 동완(RobStride 카탈로그) | 135 °C, 상시 경고는 무시 |
| W-10 | 배터리 전압 → 잔량 환산표 | 출처 없음 | PWR-02 | 동완 | 없음 |
| W-11 | IMU 장착 정렬과 위치 | 명시적 가정이다 | IMU-05 | 실기 확인 | base_link와 축 정렬, [0, 0, −0.055] m |
| W-12 | 기립 시퀀스 (무토크 → 기립 전 정렬 → 기립 → Stand) | 충민이 재정비 중이다. 중간 정렬 자세 없이 한 번에 일어나는 설계라 FSM-07·FSM-18의 임시 기준과 어긋날 수 있다. 동작 데이터는 `20261217-go2-rise.zip`이고 별도 세션에서 분석한다 | FSM-07, FSM-18 (FSM-08도 영향 가능) | 충민, 동완(데이터 분석 세션) | FSM-07의 임시 기준 |
| W-13 | CAN 버스 끊김 처리 확정 | 제안 채택: 전체 Error, 살아 있는 버스는 댐핑, 끊긴 버스도 같은 댐핑 명령(1초 넘게 끊기면 `canTimeout`으로 정지), 살아나면 버스 고장을 푼다(2026-12-23 변경. 전에는 살아나면 끄기 명령). 실제 끊김 거동은 Jetson에서 잰 뒤 확정한다 | SAF-13, SAF-26 | 동완(Jetson 실측) | SAF-13의 문장 |
| W-14 | Init 제한 시간 | 정해진 값이 없다. Rust의 IMU 부팅 유예가 5 s였다 | FSM-24 | 동완 | 5 s(후보) |
| W-15 | rms 토크 경고의 계산 구간, 정지 정격을 따로 쓸지 | s92d 실기 로그 12-17: 정책 동작 10.5 s의 rms는 hip_roll 7.7, hip_pitch 14.6, knee 17.7 N·m. 기립 9 s의 무릎은 31.0 N·m로 정지 정격(28.5)을 넘는다 | SAF-28 | 동완 | 기준 20/40/40 N·m. 구간은 없음. SAF-28은 최소 목표 뒤의 마지막 작업으로 미룬다 |
| W-16 | 기립 확인의 각도 차이 기준 | c14 시뮬레이션에서 Stand의 처짐은 최대 0.12 rad였다 | FSM-26 | 동완 | s92d 시뮬레이션에서 잰 처짐의 최댓값 + 0.1 rad |

## 기존 요구서에서 바뀐 것

| 기존 | 바뀐 것 | 새 ID | 근거 |
|---|---|---|---|
| R:POL-14, 기존 미정 1: 추론 엔진 LibTorch(또는 QMOE) | ONNX Runtime. LibTorch 의존 없음 | POL-02 | 방침점검 5, 결정 6, D-01 |
| 기존 미정 2: 모델 c14(또는 s74), `moe_c14_20968.yaml` | s92d(model_65206). 모델 규격 값을 s92d로 바꾼다 | POL-01, 보정값 | 결정 6, C-14 |
| R:DEV-07: "JetPack 전용 기능에 의존하지 않는다" | 보드 비의존. 대상 제어보드는 CM5 또는 Intel + 확장 보드 + RT Linux. 보드별 값은 설정으로 | DEV-08 | 방침점검 3·5, 결정 6, D-02 |
| R:SAF-19, R:PUB-04, 기존 미정 9: 과열 경고를 `/quad_state`에 | `/diagnostics` 경고로 낸다. `/quad_state`에서 뺀다 | SAF-24, PUB-03, PUB-04 | 결정 6, 방침점검 2 |
| R:CMD-05와 `quad_core/command_filter` 자체 구현 | `control_toolbox::RateLimiter`. 부호가 바뀔 때 거동이 달라진다 | CMD-06 | 방침점검 5·6, D-03 |
| 기존 미정 3: 고장 대응 등급 | 전부 Safe damping. 모터는 켠 채 둔다. 2026-12-29 예외 하나: 짧은 관절 피드백 끊김은 속도 명령만 0으로 한다 | SAF-02, SAF-04, SAF-09 | 결정 6.1, 2026-12-29 동완 결정 |
| DESIGN 14.3, R:HW-13: CAN 송신 실패는 세고 넘어간다 | CAN 송수신 오류는 그 틱에 고장(Error). 2026-12-23 다시 바꿈: bus-off와 소켓 읽기 오류만 고장, 복구되는 오류 프레임과 송신 실패는 세기만 한다(CRC 오류 하나로 다리가 꺼져 넘어짐) | SAF-13 | 결정 6.1, 2026-12-23 |
| R:HW-08: 모터 응답·모드만 확인 | 고장 남은 모터는 활성화하지 않고 어느 모터인지 알린다 | HW-12 | 결정 6.1 |
| R:SAF-04, `quad_core.yaml`: 한계 = URDF + 0.1 | 한계값은 확인 대기. 완전 엎드림 자세가 한계 안에 들어야 한다 | SAF-05, SAF-06 | 결정 6.1, C-06 |
| R:SAF-07, DESIGN 11.4: 피드백 10틱(20 ms) 넘으면 고장 | 10틱을 넘으면 속도 명령 0, 150틱(0.3초)을 넘으면 고장 | SAF-09 | 결정 6.1, C-07, 2026-12-29 동완 결정 |
| R:PWR-05: BMS가 고쳐지면 잔량 출처를 바꿀 수 있게 | BMS는 범위 밖 | X-08 | 결정 6 |
| R:CMD-07: "TP 앱의 기립·엎드리기가 이 서비스를 쓴다" | TP 문구를 뺐다 | CMD-08 | 결정 6 |
| R:PUB-08: 대시보드 토크 모니터링 값 | 범위 밖 | X-06 | 결정 6 |
| R:RT-02: "LiDAR·카메라 드라이버를 켠 상태로" | 대상 제어보드에서 그 보드에서 함께 도는 프로세스를 켠 상태로. 인식은 AI PC가 맡는다 | RT-04 | 방침점검 5, D-02 |
| R:ARCH-01: "온보드 컴퓨터" | "제어보드" | ARCH-01 | 방침점검 5 |
| 구분 정의: "실기는 실기체나 Jetson이 필요함" | 실기체나 대상 제어보드가 필요함 | 표의 칸 | D-02 |
| R:POL-04: "VR1은 지원하지 않는다" | 문장에서 뺐다. moe 계열만 지원하는 것은 같다 | POL-06 | 범위 정리 |
| 표의 "단계·작업" 칸 (M0~M8, 작업 번호) | 뺐다. 구현 계획이 새로 나오면 거기서 연결한다 | — | 이 문서 형식 |
| R:FSM-01, R:FSM-02: 상태 여덟 개, 활성화 직후 Passive | Init을 더해 아홉 개. 활성화 직후 Init이고 안전검사를 통과해야 Passive다 | FSM-01, FSM-02, FSM-19~24 | 결정 6.5 |
| R:SAF-15: Error 해제 → Passive | Error 해제 → Init → Passive | SAF-19 | 결정 6.5 |
| R:SAF-05: 관절 속도가 한계를 넘으면 고장 | 연속 10틱 넘을 때 고장. Align·Join 합류 중과 Walk에서는 보지 않는다 | SAF-07 | 결정 6.5, 2026-12-18 동완 결정 |
| 새로 더한 것 (기존 요구서에 없음) | ARCH-12, CMD-06, FSM-16, FSM-17, FSM-19~26, SAF-04, SAF-06, SAF-13, SAF-18, SAF-20, SAF-28, POL-14, HW-08, HW-09, HW-11, HW-12, HW-13, HW-15, HW-19, HW-20, IMU-02~07, PWR-03, PWR-06, PWR-07, PWR-08, RT-02, RT-03, RT-07, RT-08, DEV-07, DEV-09, DEV-10 | — | 추출본·결정·방침점검 |

## 추가 후보

구현 중 발견한 요구사항 후보를 여기에 적는다. 동완이 확인하면 해당 묶음으로 옮기고 ID를 붙인다.

| 날짜 | 내용 | 발견한 곳 | 처리 |
|---|---|---|---|
| | | | |
