# A 단계 보고서: 시뮬레이션에서 `/cmd_vel`대로 걷기

| 항목 | 내용 |
|---|---|
| 날짜 | 2026-12-18 |
| 브랜치 | `feat/cmd-vel-walk` (시작 `722ada5`) |
| 그림의 기준 코드 | 커밋 `f57b5d2`(이 보고서를 처음 넣은 커밋). 이 보고서를 고친 다음 커밋에서 그림과 줄 번호를 코드와 다시 대조했다. 그 커밋에서 바뀐 `src/`는 주석, launch 파일의 설명 글, 시험, `quad_bringup/package.xml`의 의존성 한 줄뿐이라 제품 로직이 같고, 그림이 가리키는 줄도 옮겨지지 않았다. 합격 실행(`7de1df3`) 뒤에 바뀐 코드 전체는 5절 끝 |
| 기준 문서 | `docs/ACCEPTANCE.md`(합격 기준), `docs/REQUIREMENTS.md`, `docs/DESIGN.md` |
| 원자료 | `docs/notes/a-sim-results.md`, `docs/notes/a-sim-results.json`(합격한 두 번째 실행), `docs/notes/a-sim-results-run1.json`(실패한 첫 실행) |

## 1. 요약

1. **된 것.** MuJoCo에서 s92d 정책이 `/cmd_vel`대로 걷는다. 시뮬레이션 합격 시험 V-10~V-17이 8개 모두 통과했고(두 번째 전체 실행, 약 55분), 단위 시험은 246개 중 실패 0, 건너뜀 0이다(V-01~V-08 통과).
2. **안 된 것.** V-18(팀원이 README만 보고 실행)은 아직 아무도 하지 않았다. 실기체(B 단계)는 시작하지 않았다. 첫 전체 실행은 무릎 속도 고장으로 실패했고, 그 뒤 "정책이 다리를 움직이는 동안에는 관절 속도 고장을 보지 않는다"로 정해서(2026-12-18 동완) 두 번째 실행이 통과했다.
3. **정할 것.** 아래 1.1의 표. 가장 급한 것은 2번(RS04 속도 피드백 ±15 rad/s와 s92d의 무릎 18.3 rad/s)이고 충민의 확인이 필요하다. 실기체 단계에서 할 것은 1.2, 합격 실행 뒤라 고치지 않고 미룬 것은 1.3에 있다.

### 1.1 정할 것과 알아 둘 것

| 번호 | 내용 | 왜 중요한가 | 할 일 |
|---|---|---|---|
| 1 | **관절 속도 고장은 Align·Join 합류 중과 Walk에서 보지 않는다**(2026-12-18 결정). 다른 상태에서는 그대로 본다 | 걷는 중에 한 관절이 폭주해도 이 고장으로는 잡히지 않는다. 관절 한계, 기울기, 모터 고장 같은 다른 고장에만 기댄다. 이 범위는 MuJoCo 측정으로만 정했다 | 알아 둘 것. 실기체 M6·M7에서 다시 본다 |
| 2 | **RS04(무릎) 속도 피드백은 ±15 rad/s에서 잘린다.** 시뮬레이션의 s92d 보행은 무릎을 15.9~18.3 rad/s까지 쓴다(두 실행의 최댓값, `a-sim-results.md`) | 실기체에서는 (a) 정책이 받는 관절 속도 관측이 15에서 잘려 학습 때와 달라질 수 있고, (b) 관절 속도 고장(한계 14.5)은 15까지밖에 못 본다 | **충민 확인 필요**: 실제 무릎이 15 rad/s를 넘는지, 넘으면 피드백이 어떻게 나오는지. 그 답으로 정책 관측과 고장 기준을 정한다 |
| 3 | **`quad_hardware`는 `bus_FL`, `bus_FR`, `bus_RL`, `bus_RR`의 `fault` 상태 인터페이스를 내야 한다**(0 정상) | 없으면 제어기가 인터페이스를 잡지 못해 활성화되지 않는다(`quad_controller.cpp:97-98`, `196-202`). 시뮬레이션은 버스가 없어서 이 검사를 건너뛴다 | B 단계 `quad_hardware` 작업에 넣는다 |
| 4 | **기계 한계(관절 고장 판정의 끝값)는 시뮬레이션 값이다**(W-1) | 실기체 값이 없다. 틀리면 정상 동작이 `JOINT_LIMIT` 고장이 되거나, 진짜 한계 밖을 못 잡는다 | CAL-01 도구로 실측 |
| 5 | **기립 확인 기준 `stand_error_max` 0.198 rad는 시뮬레이션에서 정했다**(W-16. 처짐 0.0976 + 여유 0.1) | 실기체의 처짐은 다를 수 있다 | 실기체 첫 기립에서 다시 잰다 |
| 6 | **모터 과열 경고 135 °C는 임시값이다**(W-9) | 근거를 확인하지 못했다. 경고일 뿐 고장은 아니다 | 근거 확인 |
| 7 | **루프 초과가 두 번째 실행에서 10번 나왔다**(첫 실행은 1번). 원인은 모른다. 그 시간에 이 PC에서 다른 프로그램(다른 작업 세션)이 돌고 있었다 | 시뮬레이션에서는 루프 초과를 세기만 하고 고장으로 보지 않는다(`quad_controller.cpp:309-313`). 그래서 "5틱 연속이면 고장"은 시뮬레이션으로 시험되지 않았다 | 실기체 V-21(Jetson, 10분)에서 잰다 |
| 8 | **ARCH-03은 클래스 이름을 `QuadrupedController`로 적었는데 코드는 `QuadController`다** | 이름만 다르고 동작은 같다. 클래스를 바꾸면 `controllers.yaml`의 플러그인 이름도 바뀐다 | 요구사항 글을 `QuadController`로 고칠지, 클래스를 바꿀지 정한다 |
| 9 | **V-18이 남았다** | A 완료 조건이다 | 팀원 한 명이 `README.md`만 보고 실행한다 |
| 10 | 정책 스레드의 우선순위는 지금 일반(`SCHED_OTHER`)이고, 활성화할 때 실시간 설정을 확인하지 않는다(RT-02) | 설계는 `SCHED_FIFO` 70, 다른 코어다. 시뮬레이션에서는 정책 기한 초과 0이었다 | B 단계(대상 보드)에서 정한다 |
| 11 | apt 패키지의 버전을 기록만 하고 잠그지는 않았다(DEV-07) | `apt upgrade`가 ROS 패키지를 그대로 올린다 | `apt-mark hold`나 ROS 스냅샷 저장소를 쓸지 정한다(`docs/DEPENDENCIES.md`) |
| 12 | **첫 전체 실행 밖에서 V-13도 같은 고장(`JOINT_VELOCITY RL_knee_pitch`)으로 한 번 실패했다**(1번 결정 전, Ctrl+C 확인용 실행) | 무릎이 한계 위로 10틱 연속인 일이 전체 실행 밖에서도 났다. 결정 뒤 V-13은 두 번 통과했다(두 번째 전체 실행, 5절 끝의 `--only V-13`) | 알아 둘 것. `a-sim-results.md` "실패하거나 다시 한 실행"의 3번 |
| 13 | **DEV-04(자체 개발마다 기존 패키지 검토)는 일부만 됐다** | DESIGN 4.5 표의 두 칸이 **확인 필요**로 남았다: `MitToEffortController` 대신 `ros2_controllers`의 PID 계열을 쓸 수 있는지, RobStride용 기존 ros2_control 드라이버 | 드라이버 검토는 M4(`quad_hardware`) 전에. `REQUIREMENTS.md`의 DEV-04는 `구현`(검증 전)으로 적었다 |
| 14 | **시뮬레이션의 모터는 토크를 60/120/120 N·m(롤/힙 피치/무릎)에서 평평하게 자른다**(`controllers.yaml:29`, `mit_torque.hpp:19`). 정책은 속도에 따라 토크가 줄어드는 모터 곡선으로 학습했다(DESIGN 11.4) | 빨리 돌 때 시뮬레이션의 모터가 학습 때보다 센 토크를 낼 수 있다. 둘을 비교한 것은 한 번뿐이다: 결정 전 `check_walk.py` 보행 57초 기록에서 무릎 토크가 학습 때의 범위 밖으로 나간 적이 없었다(가장 작은 여유 5.8 N·m). 이 비교의 기록 파일은 저장소에 없다 | 알아 둘 것. 실기체에서는 모터가 실제 곡선을 따른다 |
| 15 | **mock 하드웨어용 `bus_*` gpio(초기값 0)는 계획서의 파일 목록 밖에서 더했다**(커밋 `91fbd3d`, `quad_description/urdf/quad.ros2_control.xacro:93-106`) | 계획(`docs/plans/2026-12-17-a-sim-cmd-vel.md`)에 없던 파일이다. mock에서 3번의 인터페이스를 내기 위한 것이고 MuJoCo에는 영향이 없다 | 알아 둘 것 |
| 16 | **DESIGN 11.4의 RS04 수치(무부하 20.9 rad/s, 16.8 rad/s에서 약 60 N·m)와 속도 피드백 ±15 rad/s는 저장소에 없는 문서에서 왔다** | 출처 `docs/notes/MOTOR_SPEC_RS03_RS04.md`는 작업 폴더에만 있고 커밋되지 않았다. 다른 사람은 이 수치를 확인할 수 없다 | 그 문서를 저장소에 넣을지 정한다 |

### 1.2 B 단계(실기체)에서 할 것

1. **`quad_hardware`는 활성화 전에 모든 버스·고장 상태 값에 0을 써 두어야 한다.** 제어기는 상태 인터페이스 값을 읽지 못하거나 NaN이면 255로 바꾼다(`quad_controller.cpp:40`, `305`). 버스 값 255는 `CAN_BUS_ERROR`, 관절 고장 값 255는 `MOTOR_FAULT`다(`safety_monitor.cpp:47-52`). 버스 오류는 Init을 포함한 모든 상태에서 보고, 관절 고장은 Init에서만 그 관절이 도착한 뒤(위치·속도가 유한하고 피드백 나이가 한계 안)부터 본다(`safety_monitor.cpp:29`). 초기값을 주지 않은 인터페이스는 NaN으로 시작한다(mock 하드웨어에서 확인한 것이 `quad.ros2_control.xacro:72`의 주석에 있다).
2. **걷는 중 관절 한계 안에서 한 관절이 폭주하면 막는 것이 적다.** 1.1의 1번 결정으로 Walk에서는 관절 속도를 보지 않는다. 남은 것은 기울기(60°), 기계 한계, 정책 이상·지연, 운용자의 정지다. 실기체에서 속도 한계로 이것을 고칠 수는 없다: RS04의 속도 피드백이 15 rad/s에서 잘려서 정상 보행(시뮬레이션 15.9~18.3 rad/s)과 폭주를 속도로 구별할 수 없다. 추종 오차나 토크를 보는 검사가 후보다.
3. **관절 속도 검사는 Align·Join이 첫 정책 결과를 기다리며 자세를 잡고 있는 동안에도 꺼진다.** 판정을 끄는 조건 `joining()`은 ② 단계가 시작되면 참이 되는데(`core.hpp:45`, `safety_monitor.cpp:31`), 그 단계는 첫 결과가 적용될 때까지 기준 자세를 붙잡고 있다(`core.cpp:326-331`). 결과가 두 번 늦으면(세 번째는 `POLICY_LATE`) 이 시간이 길어야 약 66 ms다.

### 1.3 뒤로 미룬 것 (하지 않음)

합격 실행 뒤에 제품 코드를 바꾸게 되므로 하지 않았다. 고치면 합격 시험을 다시 돌려야 한다.

| 무엇 | 지금 | 위치 |
|---|---|---|
| `INIT_TIMEOUT`으로 멈춘 이유가 Error에서 보이게 | Init이 기다리던 것(`waiting_for`)은 Init 동안에만 나오고, Error에서는 `INIT_TIMEOUT`만 남는다. 기다리던 비트를 그대로 두거나 `last_stop_detail`에 넣는 것이 후보 | `core.cpp:113` |
| 정책 워밍업 두 번 | 모델을 열 때 엔진이 한 번, `load_policy`가 0 입력으로 한 번 더 돌린다 | `onnx_engine.cpp:81`, `policy.cpp:108-111` |
| `validate()`가 `init_hold_s < init_timeout_s`를 요구하지 않음 | 둘 다 양수인지만 본다. 거꾸로 두면 Init은 늘 시간 초과다 | `config.cpp:65-71` |
| 비활성화 뒤의 `/diagnostics` | 마지막 요약을 한 번 더 내고 멈춘다. "inactive" 상태를 따로 내지 않는다 | `quad_controller.cpp:389-391` |
| `CAN_BUS_ERROR`에 다리 이름 없음 | 어느 버스인지 `last_stop_detail`에 나오지 않는다 | `safety_monitor.cpp:47-48` |
| 시험에서만 쓰는 함수 | `SafetyMonitor::reset()`, `CommandFilter::reset()`은 제품 코드가 부르지 않는다 | `safety_monitor.cpp:87-90`, `command_filter.cpp:33` |
| 시험 도우미 중복 | `reach_passive`가 시험 파일 세 곳에 따로 있다 | `quad_core/test/test_core_{init,policy,stand}.cpp` |
| Error 해제의 정지 판정 | 0.2초(100틱) 평균 속도로 보므로, 막 움직이기 시작한 관절은 속도 v rad/s일 때 약 10/v틱 동안 정지로 보인다 | `safety_monitor.cpp:77-85` |

## 2. 그림

모두 커밋 `f57b5d2`의 코드를 보고 그렸고(처음 그린 `ca34100`과 그림이 가리키는 줄이 같다), 이 보고서를 고치며 코드와 다시 대조했다. 줄 번호는 `src/` 아래 경로다. 설계와 코드가 다른 곳은 코드를 따랐고, 차이는 4절에 적었다.

### G1 구조: 프로세스, 스레드, 패키지, 토픽

```mermaid
flowchart LR
  subgraph AI["팀원 노드 (예: Nav2, 조그)"]
    U["/cmd_vel 발행<br/>/set_locomotion_mode 호출"]
  end
  subgraph RSP["robot_state_publisher 프로세스"]
    R["URDF → /tf, /robot_description"]
  end
  subgraph CM["ros2_control_node 프로세스 (mujoco_ros2_control)"]
    direction TB
    subgraph RT["제어 루프 스레드 500 Hz (controller_manager)"]
      HW["MujocoSystemInterface<br/>(MuJoCo 물리, 외부 패키지)"]
      JSB["joint_state_broadcaster"]
      IMB["imu_sensor_broadcaster"]
      QC["quad_controller<br/>(quad_controller 패키지)"]
      CORE["quad_core::Core.tick()<br/>(quad_core 패키지)"]
      MIT["mit_sim = MitToEffortController<br/>(quad_sim 패키지)"]
      QC --> CORE
      QC -->|"목표각, kp, kd"| MIT
      MIT -->|"토크"| HW
      HW -->|"관절, IMU"| QC
    end
    subgraph PT["정책 스레드 (일반 우선순위)"]
      POL["PolicyRunner → quad_policy::Policy<br/>ONNX Runtime, s92d"]
    end
    subgraph EX["ROS 실행기 스레드"]
      SUB["/cmd_vel 구독, 모드 서비스,<br/>/diagnostics 1 Hz 타이머"]
    end
    subgraph PUBT["발행 스레드 2개 (realtime_tools RealtimePublisher)"]
      RTP["/quad_state 발행기, /quad_debug 발행기<br/>발행기마다 자기 스레드에서 보낸다"]
    end
    QC <-->|"요청·결과 최신값 칸"| POL
    SUB -->|"실시간 버퍼, 원자 변수"| QC
    QC -->|"50 Hz마다 메시지 칸에 씀 (trylock)"| RTP
  end
  SP["spawner 프로세스<br/>(컨트롤러 적재·활성화 뒤 끝남)"] -.-> CM
  R -->|"/robot_description"| CM
  U -->|"/cmd_vel, /set_locomotion_mode"| SUB
  RTP -->|"/quad_state, /quad_debug 50 Hz"| AI
  SUB -->|"/diagnostics 1 Hz"| AI
  JSB -->|"/joint_states"| AI
  IMB -->|"/imu/data"| AI
  HW -->|"/sim/odom (시뮬레이션 전용)"| AI
  R -->|"/tf"| AI
```

| 그림의 칸 | 코드 |
|---|---|
| 세 프로세스와 spawner | `quad_bringup/launch/sim.launch.py:13-34`(spawner, 순서와 파라미터), `54-59`(robot_state_publisher), `62-67`(ros2_control_node) |
| 500 Hz와 컨트롤러 목록 | `quad_bringup/config/controllers.yaml:1-11` |
| MuJoCo 하드웨어, `/sim/odom` | `quad_description/urdf/quad.ros2_control.xacro:45-52` |
| quad_controller → mit_sim (`mit_sim/` 접두어) | `sim.launch.py:22`, `quad_controller/src/quad_controller.cpp:83-88` |
| mit_sim의 토크 계산 | `quad_sim/src/mit_to_effort_controller.cpp:130-144`, `quad_sim/include/quad_sim/mit_torque.hpp:10-20` |
| quad_controller → Core | `quad_controller.cpp:354` |
| 정책 스레드, 우선순위 | `quad_controller/src/policy_runner.cpp:61-83`(`66-69`: 일반 우선순위, 모든 CPU) |
| 요청·결과 최신값 칸 | `policy_runner.cpp:41-57` |
| `/cmd_vel` 구독, 서비스, 발행기, 1 Hz 타이머 | `quad_controller.cpp:162-179` |
| `/quad_state`, `/quad_debug` 50 Hz | `quad_controller.cpp:152`, `369`, `406-443`. 주기는 `state_publish_rate` 기본 50(`63`) |
| 발행 스레드 2개 | 발행기 만들기 `quad_controller.cpp:171-174`, 메시지 칸에 쓰기 `409-424`, `426-441`(`trylock`, `unlockAndPublish`). 발행기마다 스레드를 하나 띄워 거기서 보낸다는 것은 설치된 `realtime_tools/realtime_publisher.hpp`(Jazzy, 3.14.1)의 코드와 설명으로 확인 |
| `/robot_description` → ros2_control_node | 내는 쪽 `sim.launch.py:54-59`(robot_state_publisher), 받는 쪽은 `60-61`의 주석. 구독은 controller_manager 안(`controller_manager.hpp`의 `robot_description_subscription_`)이라 외부 코드이고, 소스를 따라가 보지는 않았다 |

실행기 스레드가 몇 개인지와 MuJoCo가 물리를 어느 스레드에서 돌리는지는 외부 패키지(`mujoco_ros2_control`, `controller_manager`)의 일이라 확인하지 않았다.

### G2 한 틱: `/cmd_vel`이 다리로 가는 길

```mermaid
sequenceDiagram
  participant U as 팀원 노드
  participant E as 실행기 스레드
  participant M as MuJoCo
  participant C as quad_controller.update()
  participant K as Core.tick()
  participant P as 정책 스레드
  participant S as mit_sim
  U->>E: /cmd_vel (실시간 버퍼에 쓰고 단조 시계로 수신 시각 기록)
  loop 2 ms마다 (500 Hz)
    M->>C: read: 관절 각도·속도, IMU
    C->>C: TickInput 만들기 (관절, IMU, 요청, /cmd_vel과 나이, 도착한 정책 결과)
    C->>K: tick(input)
    K->>K: 안전 감시 → 고장이면 Error
    K->>K: 상태 전이 → 속도 명령 제한기
    K->>K: 3틱 전 요청의 정책 결과 적용 → 동작 → 기계 한계로 자름
    K-->>C: 목표각, kp, kd, 상태, 정책 요청(있으면)
    opt Walk 또는 합류 중이고 틱 번호가 10의 배수 (50 Hz)
      C-)P: 관측 재료 (각속도, 중력 방향, 명령, 관절)
      P-)C: 목표각 12개와 게인 (다음 틱부터 가져가고, 요청 3틱 뒤에 적용)
    end
    C->>S: 명령 인터페이스 5개 mit_sim/관절/position, velocity, effort, kp, kd
    S->>M: write: 토크 = kp(목표각−각도) + kd(목표속도−속도) + 전향값
  end
  Note over U,C: /cmd_vel이 실제 시간 500 ms 동안 없으면 목표 속도가 0이 되고 제한기가 명령을 줄여 0으로 만든다
```

| 그림의 칸 | 코드 |
|---|---|
| `/cmd_vel` 수신과 시각 | `quad_controller.cpp:162-165`, `47-51` |
| TickInput 만들기 | `quad_controller.cpp:305-352` (`/cmd_vel` 나이 `344-350`) |
| tick 호출, 정책 요청 넘기기, 명령 쓰기 | `quad_controller.cpp:354`, `355`, `359-366` |
| 안전 감시 → Error | `quad_core/src/core.cpp:53`, `58-61`; `quad_core/src/safety_monitor.cpp:24-75` |
| 상태 전이 | `core.cpp:62-72`, `123-187` |
| 속도 명령 제한기 (Walk이고 목표가 Walk일 때만 통과) | `core.cpp:75-79`, `quad_core/src/command_filter.cpp` |
| 정책 결과 적용, 동작, 자르기 | `core.cpp:84-94`, `262-286`, `306-339` |
| 10틱마다 요청 | `core.cpp:116-119`, `288-304`; 주기 `quad_bringup/config/policy/moe_s92d_65206.yaml:7` |
| 적용 지연 3틱 | `quad_controller.cpp:69`, `136`; `core.cpp:266` |
| 정책 스레드의 추론 | `policy_runner.cpp:71-82`, `86-103`; `quad_policy/src/policy.cpp:50-79`; `quad_policy/src/onnx_engine.cpp:51` |
| 데드존 (0.15 m/s) | `quad_policy/src/observation.cpp:12-15`, `23` |
| 토크 계산 | `mit_to_effort_controller.cpp:130-144`, `mit_torque.hpp:15-19` |
| 명령 인터페이스 5개 | `quad_controller.cpp:30`(이름과 순서), `83-88`, `359-366`; `mit_to_effort_controller.cpp:19` |
| 500 ms 뒤 목표 0, 제한기로 줄임 | `command_filter.cpp:21-31`; 한계 `quad_bringup/config/quad_core.yaml:40-44`(줄일 때는 늘릴 때의 2배 빠르기) |

시간: 한 틱 2 ms(`controllers.yaml:3`). 정책 추론은 이 보고서를 쓰며 돌린 V-13에서 1331번, 최대 1.249 ms였다(launch 로그의 `policy steps 1331, last 0.323 ms, max 1.249 ms`, `quad_controller.cpp:250`이 비활성화 때 쓰는 줄). 그 launch 로그는 임시 폴더에 있었고 저장소에 남기지 않았다. 한 번의 실행에서 본 값이다. 적용까지의 여유는 3틱 = 6 ms다. 두 번의 전체 실행에서 정책 기한 초과는 0번이었다. 컨트롤러의 실행 순서(quad_controller가 mit_sim보다 먼저)는 controller_manager가 연결(chain)에 따라 정하는 것으로, 외부 코드라 확인하지 않았다.

### G3 상태 머신

```mermaid
stateDiagram-v2
  state "Init (안전검사, kp 0)" as Init
  state "Passive (힘 빼기, kp 0)" as Passive
  state "Stand-up (9.9초)" as StandUp
  state "Stand" as Stand
  state "Align·Join (자세 이동 + 1초 합류)" as Align
  state "Walk (/cmd_vel 반영)" as Walk
  state "Return (2초)" as Return
  state "Sit-down (3.5초)" as SitDown
  state "Error (댐핑, kp 0)" as Error
  [*] --> Init : 활성화
  Init --> Passive : T-01 검사 0.2초 연속 통과
  Passive --> StandUp : T-03 목표 Stand/Walk, IMU 정상
  StandUp --> Stand : T-04 궤적 끝, 처짐 0.198 rad 이하
  Stand --> Align : T-05 목표 Walk, 정책 준비, IMU 정상
  Stand --> SitDown : T-06 목표 Passive
  Align --> Stand : T-07 자세 이동 중 목표 변경, 되돌아간 뒤
  Align --> Walk : T-08 합류 끝
  Walk --> Return : T-09 목표 변경, 명령 0이 0.5초
  Return --> Stand : T-10 궤적 끝
  SitDown --> Passive : T-11 궤적 끝
  Init --> Error : T-02 5초 초과
  Error --> Init : T-14 해제, 고장 없음, 정지
  note right of Error
    T-12 고장, T-13 소프트 정지:
    Init을 포함한 모든 상태에서 온다
  end note
```

| 화살표 | 코드 |
|---|---|
| 활성화 → Init | `quad_controller.cpp:217`(새 Core), `quad_core/include/quad_core/core.hpp:55`(시작 상태 Init) |
| T-01, T-02 | `core.cpp:126-132` (기다리는 조건 `404-415`) |
| T-03 (안 맞으면 취소) | `core.cpp:135-139` |
| T-04 (처짐 초과면 `STAND_UP_FAILED`) | `core.cpp:140-155` |
| T-05 (안 맞으면 취소), T-06 | `core.cpp:156-162` |
| T-07 (되돌아가는 동안도 상태는 Align·Join), T-08 | `core.cpp:163-172`, `244-253` |
| T-09, T-10, T-11 | `core.cpp:173-183` |
| T-12, T-13 (그 틱에 Error, 첫 고장을 남김) | `core.cpp:58-61`, `91-94`, `225-237` |
| T-14 | `core.cpp:62-68`, 정지 판정 `safety_monitor.cpp:77-85` |
| 요청 중 Init에서 온 것은 버림 | `core.cpp:70`, 서비스 쪽 거절 `quad_controller.cpp:268-271` |

**시험으로 확인(ACCEPTANCE 4절).** `CoreRandom.EveryTransitionIsVisited`가 무작위 100만 틱에서 실제로 지나간 전이를 `build/quad_core/transitions.txt`에 쓴다. 이 보고서를 쓰며 돌린 전체 시험 뒤의 파일은 19줄이다. Error가 아닌 곳으로 가는 11줄은 그림의 화살표 11개(T-01, T-03~T-11, T-14)와 하나씩 같다. Error로 가는 8줄(Init, Passive, StandUp, Stand, AlignJoin, Walk, Return, SitDown → Error)은 노트 "Init을 포함한 모든 상태에서 온다"(T-12, T-13)와 같고, 그중 Init → Error는 T-02 화살표이기도 하다. Error 자신을 뺀 상태 8개가 모두 있다. 그림에 있고 파일에 없는 화살표, 파일에 있고 그림에 없는 전이는 없다.

`build/`는 git에 들어가지 않으므로 파일 내용을 그대로 옮겨 둔다(이 보고서를 고치며 전체 시험을 다시 돌린 뒤의 파일, 앞의 19줄과 같다). 한 줄이 "전 상태 → 다음 상태"다.

```text
AlignJoin Error
AlignJoin Stand
AlignJoin Walk
Error Init
Init Error
Init Passive
Passive Error
Passive StandUp
Return Error
Return Stand
SitDown Error
SitDown Passive
Stand AlignJoin
Stand Error
Stand SitDown
StandUp Error
StandUp Stand
Walk Error
Walk Return
```

### G4 기동: 준비 → 모터 켜기 → Init → Passive

```mermaid
flowchart TD
  L["ros2 launch quad_bringup sim.launch.py"] --> CMN["ros2_control_node: URDF 읽기,<br/>MuJoCo 하드웨어 적재"]
  CMN --> SPN["spawner: 컨트롤러 4개를 차례로 적재·설정·활성화<br/>joint_state_broadcaster, imu_sensor_broadcaster, mit_sim, quad_controller"]
  SPN --> CFG["quad_controller 설정(on_configure)<br/>파라미터, quad_core 설정 검사,<br/>모델 규격 읽기, sha256·차원 확인, 워밍업"]
  CFG -->|"하나라도 실패"| R1(["거부 1: 설정 실패.<br/>로그에 이유, 제어기 없음, mit_sim의 kp·kd 0이라 토크 0"])
  CFG --> CLM["controller_manager가 인터페이스를 잡는다<br/>(on_activate 전, 외부 코드)"]
  CLM -->|"요청한 인터페이스가 하드웨어에 없음<br/>(실기체에서 bus_*/fault 없음 포함)"| R2(["거부 2: 활성화 실패"])
  CLM --> ACT["활성화(on_activate)<br/>인터페이스 수와 타입을 한 번 더 확인,<br/>새 Core(Init), 정책 스레드 시작"]
  ACT -->|"수나 타입이 다름(예비 검사)<br/>또는 정책 스레드를 못 띄움"| R2
  ACT --> MOT["모터 켜기<br/>시뮬레이션에는 없다: 모드는 늘 2(Motor)로 본다.<br/>실기체 quad_hardware는 아직 없다"]
  MOT --> INIT["Init: 매 틱 안전검사<br/>관절 12개 도착, 모터 모드, IMU, 정책 준비"]
  INIT -->|"고장(버스, 관절 한계, 모터 고장 등)"| ERR(["Error"])
  INIT -->|"5초 안에 통과 못 함"| R3(["거부 3: INIT_TIMEOUT으로 Error.<br/>이유(waiting_for)는 Init 5초 동안만 /diagnostics에 1 Hz로 나오고,<br/>Error에서는 fault INIT_TIMEOUT만 남는다"])
  INIT -->|"모든 조건이 0.2초 연속"| PAS(["Passive: 요청을 받는다"])
  R3 -.->|"원인을 고치고 MODE_CLEAR(4).<br/>정지 판정 전에 온 것은 버려지니 다시 보낸다"| INIT
```

| 그림의 칸 | 코드 |
|---|---|
| launch, spawner 순서 | `sim.launch.py:13-34`, `62-67` |
| on_configure | `quad_controller.cpp:102-185` (모델 `127-132`, 실패 `148-151`) |
| 모델 sha256, 차원, 워밍업 | `quad_policy/src/policy.cpp:85-118` |
| mit_sim의 시작값 0 | `mit_to_effort_controller.cpp:95-115` |
| controller_manager의 인터페이스 확인 | 외부 코드. 설치된 `libcontroller_manager.so`에 있는 메시지 `Unable to activate controller '{}' since the state interface '{}' is not available.`(명령 인터페이스도 같은 꼴)로 확인했고, 소스를 따라가 보지는 않았다. 그래서 `on_activate`의 수 검사는 예비다 |
| on_activate | `quad_controller.cpp:194-234` (수·타입 검사 `198-213`, Core와 정책 스레드 `216-222`: 스레드를 못 만들면 `policy_runner.cpp:31`이 예외를 내고 `219-221`이 거부) |
| 시뮬레이션의 모터 모드·나이 기본값 | `quad_controller.cpp:322-327`, `333` |
| Init의 기다림과 시간 초과 | `core.cpp:126-132`, `404-415`; 고장 판정 `safety_monitor.cpp:24-75`(Init 예외 `28-29`, `53-56`) |
| `waiting_for` | Init에서만 값이 있다 `core.cpp:113`; `quad_controller/src/diagnostics.cpp:17`, `24-25`, `49`; 1 Hz 타이머 `quad_controller.cpp:178` |
| 해제 → Init → Passive | `core.cpp:62-68`, `126-130`. 시험 `QuadControllerTest.InitTimeoutClearsThroughInitToPassive`(이 보고서를 고치며 더함: 시간 초과, 원인 제거, 첫 해제는 버려짐, 다시 해제, Init, Passive) |

**다시 활성화할 때.** 비활성화했다가 다시 활성화하면, Error였어도 T-14(해제 요청과 정지 판정) 없이 새 Core가 Init에서 시작하고 마지막 정지 사유(`last_stop`)도 지워진다(`quad_controller.cpp:217`, `225`). 활성화마다 Init 검사를 다시 하라는 FSM-19의 설계대로다. 이 길에서 kp는 내내 0이다: Error의 댐핑, 비활성화 때 쓰는 댐핑(`quad_controller.cpp:238-246`), Init의 댐핑(`core.cpp:307-309`). Error에서 다시 활성화하는 경우만 따로 보는 시험은 없다.

### G5 고장: 감지부터 모터가 멈출 때까지

```mermaid
flowchart TD
  subgraph D["감지 (모두 Core.tick() 안, 같은 틱)"]
    SM["SafetyMonitor.check: 버스, 비유한값, 모터 고장, 모드, 피드백 끊김,<br/>관절 한계, 관절 속도, IMU 끊김, 사원수, 기울기, 루프 초과<br/>상태마다 보는 고장이 다르다: 아래 표의 '상태마다 보는 고장'"]
    OP["소프트 정지 요청 (DAMPING)"]
    PO["정책 결과: 3번 연속 안 옴(POLICY_LATE), 값 이상(POLICY_INVALID)"]
    ST["Stand-up 끝 처짐 초과, IK 실패, Init 5초 초과,<br/>출력 목표·게인의 비유한값"]
  end
  OV["quad_controller: 루프 주기 초과 판정<br/>(시뮬레이션에서는 세기만 함)"] --> SM
  SM --> EE
  OP --> EE
  PO --> EE
  ST --> EE
  EE["enter_error: 상태 Error, 목표 Passive,<br/>첫 고장만 사유로 남김, 정지 판정 창 새로 시작"]
  EE --> DMP["그 틱의 출력 = 댐핑<br/>kp 0, kd 댐핑값, 목표 속도 0"]
  DMP --> WR["quad_controller가 명령 인터페이스에 씀"]
  WR --> MT["mit_sim: 토크 = kd × (0 − 관절 속도)"]
  MT --> STOP(["MuJoCo의 관절이 감속해 멈춤"])
  EE --> PUB["/quad_state: state 7, fault_code, last_stop_detail<br/>/diagnostics: ERROR"]
  STOP --> CLR{"해제 요청(CLEAR)과 고장 없음과<br/>Error에 들어온 뒤 0.2초 평균 속도 ≤ 0.1 rad/s"}
  CLR -->|"예"| INI(["Init → 검사 통과 → Passive"])
  CLR -->|"아니오: 요청을 버림"| STOP
```

| 그림의 칸 | 코드 |
|---|---|
| SafetyMonitor 순서와 조건 | `safety_monitor.cpp:24-75` (관절 속도 제외 범위 `31`, `36-41`) |
| 상태마다 보는 고장 (ACCEPTANCE 2.4 표와 같다) | 모터 고장·버스·관절 한계·루프 초과는 모든 상태. 관절 속도는 Align·Join 합류 중과 Walk를 뺀 모든 상태(`safety_monitor.cpp:31`, `39`). 피드백 끊김·모드·관절 비유한값은 Init을 뺀 모든 상태, Init에서는 아직 안 온 관절로 보고 그 관절은 판정하지 않음(`27-29`, `50`, `53-56`). 기울기·잘못된 사원수는 Init, Passive, Error를 뺀 모든 상태(`67-71`). IMU 끊김은 Align·Join, Walk(`65`). 정책 이상·지연은 합류 중과 Walk: 정책을 요청한 뒤에만 보므로(`core.cpp:117`, `263`). IK 실패는 Stand-up, Sit-down(`core.cpp:362`). 기립 실패는 Stand-up의 마지막 틱(`core.cpp:141-152`). Init 시간 초과는 Init(`core.cpp:131`). 표의 칸마다 `CoreFaults.EveryStateTimesEveryFault`가 확인한다 |
| 소프트 정지 | `core.cpp:60-61`; 서비스 `quad_controller.cpp:290-292` |
| 정책 결과의 고장 | `core.cpp:262-286`, `84`, `91-94` |
| 처짐, IK, Init 시간 초과, 비유한 출력 | `core.cpp:152`, `362`, `131`, `86-90` |
| 루프 초과 (시뮬레이션은 고장 아님) | `quad_controller.cpp:311-313`, `quad_controller/include/quad_controller/quad_controller.hpp:28` |
| enter_error | `core.cpp:225-237` |
| 댐핑 출력 | `core.cpp:306-310`, `394-402` |
| 명령 쓰기 → 토크 | `quad_controller.cpp:359-366`; `mit_to_effort_controller.cpp:130-144`; `mit_torque.hpp:15` |
| `/quad_state`, `/diagnostics` | `quad_controller.cpp:406-425`, `diagnostics.cpp:33-37` |
| 해제 | `core.cpp:62-68`, `safety_monitor.cpp:77-85`; 서비스 `quad_controller.cpp:293-295` |

실기체에서는 mit_sim 대신 모터가 같은 식을 돈다. 통신이 끊긴 다리는 모터의 `canTimeout`이 멈추게 하도록 설계했지만(DESIGN 14.5), `quad_hardware`가 없어서 이 경로는 아직 코드가 없다.

## 3. 합격표

### 3.1 단위 시험 (V-01~V-08)

이 보고서를 고치며(5절 끝의 수정 커밋) 다시 돌렸다: `colcon build`, `colcon test --parallel-workers 1` 뒤 `colcon test-result --all`, 메모리 상한 6 GB 안. 고치기 전(`f57b5d2`)에는 245개였고, 이 수정에서 시험 하나(`QuadControllerTest.InitTimeoutClearsThroughInitToPassive`)를 더했다.

| V | 기준 | 실측 | 판정 | 기록 |
|---|---|---|---|---|
| V-01 | 실패 0, 건너뜀 0, 명령 하나 | `Summary: 246 tests, 0 errors, 0 failures, 0 skipped` | 통과 | `colcon test-result --all`의 출력(기록 파일 없음. 같은 명령으로 다시 볼 수 있다). 명령은 `README.md` 4절 |
| V-02 | T-01~T-14마다 "간다"와 "조건 하나 빠지면 안 간다" | 모두 있음 | 통과 | `src/quad_core/test/test_core_{init,stand,policy}.cpp`. 이름이 `T01_`~`T14_`로 시작하는 시험과 같은 파일의 전이 시험(예: T-07은 `AlignPoseAbortReturnsToStand`, `JoinPhaseRunsToTheEnd`). T-nn마다 시험을 짝지은 표는 작업 6 기록에 있고 저장소에는 없다 |
| V-03 | 2.5절 50칸 | 50칸 모두 표와 같음 | 통과 | `QuadControllerTest.RequestTableMatchesAcceptance` (`src/quad_controller/test/test_quad_controller.cpp`) |
| V-04 | 9상태 × 검사하는 고장 전부 + 소프트 정지 | 조건 17가지(고장을 일으키는 조건 16가지와 소프트 정지) × 11행(9상태, Stand-up은 마지막 틱을, Align·Join은 합류 중을 따로) = 187번 재생. 그중 136번은 그 틱에 Error(Error 행은 해제가 거절됨), 51번은 상태가 그대로. 따로 INIT_TIMEOUT 1번, IK_FAILED 2번(Stand-up, Sit-down) | 통과 | `CoreFaults.EveryStateTimesEveryFault` (`test_core_faults.cpp`) |
| V-05 | 무작위 100만 틱, 비유한 출력 0, 기계 한계 안, 표에 없는 전이 0 | 100만 틱(시드 1~10), 위반 0. 전이 목록은 2절 G3 | 통과 | `CoreRandom.*` (`test_core_random.cpp`). `build/quad_core/transitions.txt`는 git에 들어가지 않아 19줄을 G3 아래에 옮겨 적었다 |
| V-06 | 전이 중 목표각·게인의 틱 사이 변화 ≤ 설정 한계 | 위반 0 | 통과 | `CoreStand.TargetsAndGainsAreContinuous`, `CorePolicy.TargetsContinuousAcrossJoinAndReturn`, `CorePolicy.AlignPoseAbortReturnsToStand` |
| V-07 | `tick()` 할당 0, 예외 0, 같은 입력이면 비트까지 같은 출력 | 할당 0, 예외 0, 비트 일치 | 통과 | `CoreRt.*` (`test_core_rt.cpp`) |
| V-08 | 정답 8개와 액션 차이 ≤ 1e-5 | 최대 6.85e-07 (전체 경로: 원시 액션 4.97e-09, 목표각 4.95e-10) | 통과 | `PolicyModel.NetworkMatchesPackageInference`, `FullPathMatchesFixtureTrace` (`src/quad_policy/test/test_policy.cpp`). 값은 `build/quad_policy/test_policy`를 직접 돌려 출력한 것이고 기록 파일은 없다. 이 보고서를 고치며 다시 돌려 같은 값을 봤다 |

### 3.2 시뮬레이션 (V-10~V-18)

두 번째 전체 실행(2026-12-18 10:03~, 커밋 `7de1df3`, `acceptance.py`). 각 번호마다 headless launch를 새로 띄웠다. 기록은 `docs/notes/a-sim-results.json`과 `a-sim-results.md`.

| V | 기준 | 실측(가장 나쁜 값) | 판정 | 기록 |
|---|---|---|---|---|
| V-10 | Init → Passive → Stand → Walk → Stand → Passive, 10회 중 10회, 고장 0 | 10/10, 고장 0. 기립 9.90 s, 합류 1.92 s, 복귀 2.00 s, 착석 3.50 s | 통과 | `a-sim-results.json`의 `V-10`, `a-sim-results.md` |
| V-11 | 8개 명령 × 3회, 뒤 6초 평균 오차 ≤ 0.10 m/s·rad/s | 0.0727 (명령 (−0.3, 0, 0)) | 통과 | `a-sim-results.json`의 `V-11`, `a-sim-results.md` |
| V-12 | V-10~16 내내 중력 z < −0.9 | −0.9883 (V-15, 소프트 정지로 주저앉을 때) | 통과 | `a-sim-results.json`의 `V-12`(각 번호의 중력 z 최댓값), `a-sim-results.md` |
| V-13 | 발행 중단 2초 뒤 명령 0, 몸체 ≤ 0.05 m/s, Walk 유지 | 명령 0 (3/3), 0.0069 m/s | 통과 | `a-sim-results.json`의 `V-13`, `a-sim-results.md` |
| V-14 | 걷다가 Stand, 위상을 바꿔 20/20, 4.0초 안 | 20/20, 가장 긴 것 2.757 s, 위상 0.006~0.958 | 통과 | `a-sim-results.json`의 `V-14`, `a-sim-results.md` |
| V-15 | 소프트 정지 0.1초 안 Error, 해제 → Init → Passive → 보행, 5/5 | 5/5, 가장 긴 것 0.028 s | 통과 | `a-sim-results.json`의 `V-15`, `a-sim-results.md` |
| V-16 | 30분 무작위 명령, 넘어짐 0, 고장 0, 기한 초과 0, 메모리 증가 ≤ 10 MB | 1803.9 s, 명령 511개, 넘어짐 0, 고장 0, 기한 초과 0, RSS +0.02 MiB | 통과 | `a-sim-results.json`의 `V-16`, `a-sim-results.md` |
| V-17 | V-11 3회 사이 차이 ≤ 0.03 m/s | 0.0060 m/s | 통과 | `a-sim-results.json`의 `V-17`(V-11의 3회에서 계산), `a-sim-results.md` |
| V-18 | 팀원 한 명이 README만 보고 실행 | **하지 않음.** 작성자가 새 clone에서 README만 따라 걸리게 해 본 것은 V-18이 아니다(2026-12-18, 아래 5절) | **미완** | 없음 |

첫 전체 실행(커밋 `95d33ca`)은 6/8로 실패했다. V-16이 1128.8 s에 `JOINT_VELOCITY RL_knee_pitch`로 끝났고, 그래서 V-12도 끝까지 보지 못했다. 전체 실행 밖에서는 V-13도 같은 고장으로 한 번 실패했다(1.1의 12번). 그 뒤 결정과 두 번째 실행의 경과는 `a-sim-results.md` "경과"에 있다. 기준은 바꾸지 않았다.

참고 수치(합격 기준은 아님, 두 번째 실행): 무릎 최대 속도 15.91~18.29 rad/s, 한계 14.5 초과 최장 연속 7~11 표본(상태를 가리지 않고 센 값), 루프 초과 합 10번(V-10 1, V-11 1, V-16 8).

## 4. 설계와 다르게 만든 것

DESIGN의 해당 자리에도 "(A 단계 구현, 2026-12-18)"으로 적었다.

| 무엇 | 설계 | 코드 | 이유 | 위치 |
|---|---|---|---|---|
| 관절 속도 고장의 범위 | 모든 상태 | Align·Join 합류 중과 Walk에서는 보지 않고 연속 횟수도 세지 않는다 | 동완 결정(2026-12-18, ACCEPTANCE 5절 6번). s92d의 정상 보행이 무릎을 7~11틱 연속 한계 위로 올린다 | `safety_monitor.cpp:31`, `36-41`; `core.hpp:45` |
| Error 해제의 정지 판정 | 최근 0.2초 평균 속도 | 0.2초를 Error에 들어온 뒤부터 센다. 그래서 Error 직후 0.2초 동안 해제는 버려진다 | 들어오기 전 표본이 섞이면 이제 막 움직이기 시작한 로봇도 정지로 보인다. 기준보다 엄격한 쪽 | `core.cpp:230-231`, `safety_monitor.cpp:77-85` |
| `/diagnostics` 내는 곳 | `update()`가 실시간 발행기로 | `update()`는 최신값 칸에 요약만 쓰고, 1 Hz 벽시계 타이머가 실행기 스레드에서 낸다 | 문자열 만들기와 로그를 실시간 루프 밖으로 빼려고 | `quad_controller.cpp:176-179`, `371-404` |
| `/diagnostics` 내용 | 고장 코드, 과열 경고, rms 토크 경고, 모델 경로·해시 | 상태, 고장, 마지막 정지 사유, `waiting_for`, 취소한 요청 수, 루프 초과·기한 초과 수, 최고 온도와 과열 경고 | rms 토크 경고(SAF-28)와 모델 경로·해시(POL-14)는 ACCEPTANCE 1절에서 뒤로 미뤘다 | `diagnostics.cpp:21-55` |
| 과열 경고 온도의 자리 | 설정 파라미터 | `controllers.yaml`의 `motor_warning_temperature`(135.0) | `quad_core.yaml`은 `default_config()`와 같아야 하는데 이 값은 `quad_core`가 쓰지 않는다 | `controllers.yaml:14-17`, `quad_controller.cpp:64` |
| 시뮬레이션의 루프 초과 | 연속 5틱이면 고장 | 시뮬레이션(`use_sim_time`)에서는 세기만 하고 고장이 아니다 | A 단계 전부터 있던 코드(2026-12-16). 시뮬레이션 시각의 주기로는 실제 지연을 알 수 없다 | `quad_controller.cpp:309-313` |
| 정책 스레드 우선순위 | `SCHED_FIFO` 70, 다른 코어 | `SCHED_OTHER`, 모든 CPU | 권한 없이 돌리려고. 대상 보드에서 정한다(코드의 shortcut 주석) | `policy_runner.cpp:65-69` |
| 활성화 때 실시간 설정 확인(RT-02) | 실패하면 활성화 안 함 | 확인하지 않는다 | 실기체 단계의 일 | `quad_controller.cpp:194-234` |
| `last_stop_detail` 글 | 예: "IMU 시간 초과" | 고장 이름과 관절 이름. 예: "MOTOR_FAULT FL_knee_pitch" | 실시간 루프에서 할당 없이 고르도록 미리 만든 문자열 | `quad_controller.cpp:154-160`, `418` |
| 정책 API | `load(spec)`, `reset(sample)` | `load_policy(spec, package_dir, &error)`, `reset()` 뒤 첫 `step()`의 표본으로 이력을 채움 | 모델 경로를 실행 때 받고, 실패 이유를 문자열로 돌려주려고 | `policy.cpp:45-48`, `85-118` |
| `stand_error_max`, Init 제한 시간 | "시뮬레이션에서 정함", "후보 5초" | 0.198 rad, 5.0 s | 처짐 실측 0.0976 + 0.1. 5초는 W-14 후보 그대로 | `quad_bringup/config/quad_core.yaml:23`, `35` |
| ARCH-03 클래스 이름 | `QuadrupedController` | `QuadController` | 1.1의 8번 | `quad_controller.cpp:447` |

## 5. 직접 확인할 것

`README.md`를 위에서부터 따라 한다. 아래는 그 요약이다. 터미널마다 `cd ~/ros2_quad`, `source wsl_env.sh`, `source install/setup.bash`를 먼저 한다.

1. 시험: `colcon test-result --verbose`의 마지막 줄이 `Summary: 246 tests, 0 errors, 0 failures, 0 skipped`.
2. 띄우기: `ros2 launch quad_bringup sim.launch.py` (README는 메모리 상한을 붙인 `headless:=true` 명령. 뷰어를 보려면 `headless:=true`를 뺀다).
3. 다른 터미널: `ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 2}"`. 약 12초 뒤 `/quad_state`의 `state`가 4(WALK).
4. `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"`. 뷰어에서는 앞으로 걷는다. `/sim/odom`의 `twist.twist.linear.x`가 0.3 근처.
5. `{mode: 3}`으로 소프트 정지하면 그 자리에서 주저앉고 `state` 7. `{mode: 4}`를 (1초쯤 뒤 다시) 보내면 8(INIT)을 거쳐 0(PASSIVE).

**작성자의 README 확인(V-18 아님).** 2026-12-18, 이 보고서를 처음 넣은 커밋을 새 폴더에 clone해서 README만 따라 했다. 빌드 1분 30초(경고 0), 시험 `245 tests, 0 errors, 0 failures, 0 skipped`, headless launch, `state` 0 확인, WALK 요청 뒤 `state` 4, `/cmd_vel` x 0.3에서 `/sim/odom`의 x 0.302~0.312 m/s, `/cmd_vel`을 끊자 명령 0으로 WALK 유지, STAND(2), PASSIVE(0), 서 있다가 소프트 정지와 해제 뒤 PASSIVE, `/diagnostics`의 `waiting_for`까지 됐다. README에 없어서 고친 것은 launch 때 나오는 실시간 권한 경고(`Could not enable FIFO RT scheduling policy`)의 설명 하나다. 명령이 빠진 곳은 없었다.

**합격 실행 뒤에 바뀐 코드.** 두 번째 전체 실행(커밋 `7de1df3`의 코드) 뒤에 바뀐 것은 아래 두 묶음뿐이다. 먼저 커밋 `f57b5d2`(이 보고서를 처음 넣은 커밋)에서 바뀐 것이다. 전체 실행(약 55분)은 다시 돌리지 않았고, `f57b5d2`의 코드로 `acceptance.py --only V-13`을 한 번 돌려 통과했다(45.6 s, 몸체 속도 최대 0.012 m/s). 이 실행의 JSON과 launch 로그는 작업 세션의 임시 폴더에만 있었고 저장소에는 기록이 없다.

- `src/quad_core/src/safety_monitor.cpp:30`: 주석 한 줄(측정 범위 "7~11틱"). 동작은 같다.
- `src/quad_core/test/test_core_policy.cpp`: 새 시험 `CorePolicy.JointVelocityJudgedOnTheWayBackFromAnAbortedAlign`(자세 이동 중에 취소된 Align·Join이 Stand로 되돌아가는 동안에는 관절 속도를 본다). 판정 범위를 Align·Join 전체로 넓히면 이 시험이 실패하는 것을 확인했다.
- `src/quad_bringup/scripts/acceptance.py`: V-16 메모리 기준을 MiB로 바꿔 비교한다(10 MB = 9.54 MiB). 전에는 MiB 값을 10과 비교해 기준보다 약 5 % 느슨했다. 두 번째 실행의 증가 0.02 MiB는 어느 쪽으로도 통과다.
- `src/quad_policy/package.xml`: 설명 글만.

이 보고서를 고친 커밋(`f57b5d2` 다음 커밋)에서 바뀐 `src/`는 아래뿐이고, 제품 로직은 바뀌지 않았다. 시뮬레이션은 다시 돌리지 않았다.

- `src/quad_core/src/safety_monitor.cpp:19`: 주석 한 줄. "Core가 설정을 나중에 검사한다"는 틀린 설명을 "Core는 이것을 만들기 전에 검사하고, 여기서 자르는 것은 시험처럼 직접 만들 때를 위한 것"으로 고쳤다. 자르는 코드는 그대로다.
- `src/quad_bringup/launch/sim.launch.py:1`, `mock.launch.py:1`: 설명 글의 `ros2/wsl_env.sh`를 저장소 맨 위의 `wsl_env.sh`로.
- `src/quad_bringup/package.xml`: `<exec_depend>ros2launch</exec_depend>`(`acceptance.py`가 `ros2 launch`를 띄운다).
- `src/quad_core/test/support.hpp`: 시험용 정책 설정 `policy_config()`의 기준 자세와 게인을 옛 c14 값에서 배포 모델 s92d의 값(`moe_s92d_65206.yaml`)으로. 그래서 `src/quad_core/test/test_core_policy.cpp`의 `CorePolicy.RequestsEveryTenTicksOnlyWhenNeeded`가 기대하는 Align·Join 자세 이동 길이를 771틱에서 455틱으로 다시 계산했다(가장 먼 관절이 힙 피치 0.2056 rad에서 무릎 0.0716 rad로 바뀜, 가속도 한계 0.5 rad/s²에서 0.9091 s). 같은 파일의 주석 두 곳("자세 이동의 한가운데")도 고쳤다. 다른 시험은 바꾸지 않고 통과했다.
- `src/quad_controller/test/test_quad_controller.cpp`: 새 시험 `QuadControllerTest.InitTimeoutClearsThroughInitToPassive`(G4의 해제 길).
