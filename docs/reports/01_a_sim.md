# A 단계 보고서: 시뮬레이션에서 `/cmd_vel`대로 걷기

| 항목 | 내용 |
|---|---|
| 날짜 | 2026-12-18 |
| 브랜치 | `feat/cmd-vel-walk` (시작 `722ada5`) |
| 그림의 기준 코드 | 커밋 `ca34100`. 이 보고서 커밋에서 바뀐 제품 코드는 `safety_monitor.cpp:30`의 주석 한 줄뿐이라 줄 번호가 같다 |
| 기준 문서 | `docs/ACCEPTANCE.md`(합격 기준), `docs/REQUIREMENTS.md`, `docs/DESIGN.md` |
| 원자료 | `docs/notes/a-sim-results.md`, `docs/notes/a-sim-results.json`(합격한 두 번째 실행), `docs/notes/a-sim-results-run1.json`(실패한 첫 실행) |

## 1. 요약

1. **된 것.** MuJoCo에서 s92d 정책이 `/cmd_vel`대로 걷는다. 시뮬레이션 합격 시험 V-10~V-17이 8개 모두 통과했고(두 번째 전체 실행, 약 55분), 단위 시험은 245개 중 실패 0, 건너뜀 0이다(V-01~V-08 통과).
2. **안 된 것.** V-18(팀원이 README만 보고 실행)은 아직 아무도 하지 않았다. 실기체(B 단계)는 시작하지 않았다. 첫 전체 실행은 무릎 속도 고장으로 실패했고, 그 뒤 "정책이 다리를 움직이는 동안에는 관절 속도 고장을 보지 않는다"로 정해서(2026-12-18 동완) 두 번째 실행이 통과했다.
3. **정할 것.** 아래 1.1의 표. 가장 급한 것은 2번(RS04 속도 피드백 ±15 rad/s와 s92d의 무릎 18.3 rad/s)이고 충민의 확인이 필요하다.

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

## 2. 그림

모두 커밋 `ca34100`의 코드를 보고 그렸다. 줄 번호는 `src/` 아래 경로다. 설계와 코드가 다른 곳은 코드를 따랐고, 차이는 4절에 적었다.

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
    QC <-->|"요청·결과 최신값 칸"| POL
    SUB -->|"실시간 버퍼, 원자 변수"| QC
  end
  SP["spawner 프로세스<br/>(컨트롤러 적재·활성화 뒤 끝남)"] -.-> CM
  U -->|"/cmd_vel, /set_locomotion_mode"| SUB
  QC -->|"/quad_state, /quad_debug 50 Hz"| AI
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
    C->>S: 명령 인터페이스 mit_sim/관절/position, kp, kd
    S->>M: write: 토크 = kp(목표각−각도) + kd(목표속도−속도) + 전향값
  end
  Note over U,C: /cmd_vel이 실제 시간 500 ms 동안 없으면 명령 0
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

시간: 한 틱 2 ms(`controllers.yaml:3`). 정책 추론은 이 보고서를 쓰며 돌린 V-13에서 1331번, 최대 1.249 ms였다(launch 로그의 `policy steps 1331, last 0.323 ms, max 1.249 ms`). 적용까지의 여유는 3틱 = 6 ms다. 두 번의 전체 실행에서 정책 기한 초과는 0번이었다. 컨트롤러의 실행 순서(quad_controller가 mit_sim보다 먼저)는 controller_manager가 연결(chain)에 따라 정하는 것으로, 외부 코드라 확인하지 않았다.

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

### G4 기동: 준비 → 모터 켜기 → Init → Passive

```mermaid
flowchart TD
  L["ros2 launch quad_bringup sim.launch.py"] --> CMN["ros2_control_node: URDF 읽기,<br/>MuJoCo 하드웨어 적재"]
  CMN --> SPN["spawner: 컨트롤러 4개를 차례로 적재·설정·활성화<br/>joint_state_broadcaster, imu_sensor_broadcaster, mit_sim, quad_controller"]
  SPN --> CFG["quad_controller 설정(on_configure)<br/>파라미터, quad_core 설정 검사,<br/>모델 규격 읽기, sha256·차원 확인, 워밍업"]
  CFG -->|"하나라도 실패"| R1(["거부 1: 설정 실패.<br/>로그에 이유, 제어기 없음, mit_sim의 kp·kd 0이라 토크 0"])
  CFG --> ACT["활성화(on_activate)<br/>인터페이스 수와 타입 확인,<br/>새 Core(Init), 정책 스레드 시작"]
  ACT -->|"인터페이스가 없거나 수가 다름<br/>(실기체에서 bus_*/fault 없음 포함)"| R2(["거부 2: 활성화 실패"])
  ACT --> MOT["모터 켜기<br/>시뮬레이션에는 없다: 모드는 늘 2(Motor)로 본다.<br/>실기체 quad_hardware는 아직 없다"]
  MOT --> INIT["Init: 매 틱 안전검사<br/>관절 12개 도착, 모터 모드, IMU, 정책 준비"]
  INIT -->|"고장(버스, 관절 한계, 모터 고장 등)"| ERR(["Error"])
  INIT -->|"5초 안에 통과 못 함"| R3(["거부 3: INIT_TIMEOUT으로 Error.<br/>/diagnostics의 waiting_for에 이유"])
  INIT -->|"모든 조건이 0.2초 연속"| PAS(["Passive: 요청을 받는다"])
```

| 그림의 칸 | 코드 |
|---|---|
| launch, spawner 순서 | `sim.launch.py:13-34`, `62-67` |
| on_configure | `quad_controller.cpp:102-185` (모델 `127-132`, 실패 `148-151`) |
| 모델 sha256, 차원, 워밍업 | `quad_policy/src/policy.cpp:85-118` |
| mit_sim의 시작값 0 | `mit_to_effort_controller.cpp:95-115` |
| on_activate | `quad_controller.cpp:194-234` (인터페이스 검사 `198-213`, Core와 정책 `216-222`) |
| 시뮬레이션의 모터 모드·나이 기본값 | `quad_controller.cpp:322-327`, `333` |
| Init의 기다림과 시간 초과 | `core.cpp:126-132`, `404-415`; 고장 판정 `safety_monitor.cpp:24-75`(Init 예외 `28-29`, `53-56`) |
| `waiting_for` | `quad_controller/src/diagnostics.cpp:17`, `24-25`, `49` |

### G5 고장: 감지부터 모터가 멈출 때까지

```mermaid
flowchart TD
  subgraph D["감지 (모두 Core.tick() 안, 같은 틱)"]
    SM["SafetyMonitor.check: 버스, 비유한값, 모터 고장, 모드, 피드백 끊김,<br/>관절 한계, 관절 속도(합류 중·Walk 제외), IMU 끊김, 사원수, 기울기, 루프 초과"]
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

이 보고서를 쓰며 한 번 더 돌렸다: `colcon test --parallel-workers 1` 뒤 `colcon test-result --all`, 메모리 상한 6 GB 안.

| V | 기준 | 실측 | 판정 | 기록 |
|---|---|---|---|---|
| V-01 | 실패 0, 건너뜀 0, 명령 하나 | `Summary: 245 tests, 0 errors, 0 failures, 0 skipped` | 통과 | `colcon test-result --all`의 출력. 명령은 `README.md` 4절 |
| V-02 | T-01~T-14마다 "간다"와 "조건 하나 빠지면 안 간다" | 모두 있음 | 통과 | `src/quad_core/test/test_core_{init,stand,policy}.cpp`. 이름이 `T01_`~`T14_`로 시작하는 시험과 같은 파일의 전이 시험(예: T-07은 `AlignPoseAbortReturnsToStand`, `JoinPhaseRunsToTheEnd`). T-nn마다 시험을 짝지은 표는 작업 6 기록에 있고 저장소에는 없다 |
| V-03 | 2.5절 50칸 | 50칸 모두 표와 같음 | 통과 | `QuadControllerTest.RequestTableMatchesAcceptance` (`src/quad_controller/test/test_quad_controller.cpp`) |
| V-04 | 9상태 × 검사하는 고장 전부 + 소프트 정지 | 165경우 + INIT_TIMEOUT + IK_FAILED(Stand-up, Sit-down) | 통과 | `CoreFaults.EveryStateTimesEveryFault` (`test_core_faults.cpp`) |
| V-05 | 무작위 100만 틱, 비유한 출력 0, 기계 한계 안, 표에 없는 전이 0 | 100만 틱(시드 1~10), 위반 0. 전이 목록은 2절 G3 | 통과 | `CoreRandom.*` (`test_core_random.cpp`), `build/quad_core/transitions.txt` |
| V-06 | 전이 중 목표각·게인의 틱 사이 변화 ≤ 설정 한계 | 위반 0 | 통과 | `CoreStand.TargetsAndGainsAreContinuous`, `CorePolicy.TargetsContinuousAcrossJoinAndReturn`, `CorePolicy.AlignPoseAbortReturnsToStand` |
| V-07 | `tick()` 할당 0, 예외 0, 같은 입력이면 비트까지 같은 출력 | 할당 0, 예외 0, 비트 일치 | 통과 | `CoreRt.*` (`test_core_rt.cpp`) |
| V-08 | 정답 8개와 액션 차이 ≤ 1e-5 | 최대 6.85e-07 (전체 경로: 원시 액션 4.97e-09, 목표각 4.95e-10) | 통과 | `PolicyModel.NetworkMatchesPackageInference`, `FullPathMatchesFixtureTrace` (`src/quad_policy/test/test_policy.cpp`). 값은 이 보고서를 쓰며 `build/quad_policy/test_policy`를 직접 돌려 출력한 것 |

### 3.2 시뮬레이션 (V-10~V-18)

두 번째 전체 실행(2026-12-18 10:03~, 커밋 `7de1df3`, `acceptance.py`). 각 번호마다 headless launch를 새로 띄웠다. 기록은 `docs/notes/a-sim-results.json`과 `a-sim-results.md`.

| V | 기준 | 실측(가장 나쁜 값) | 판정 |
|---|---|---|---|
| V-10 | Init → Passive → Stand → Walk → Stand → Passive, 10회 중 10회, 고장 0 | 10/10, 고장 0. 기립 9.90 s, 합류 1.92 s, 복귀 2.00 s, 착석 3.50 s | 통과 |
| V-11 | 8개 명령 × 3회, 뒤 6초 평균 오차 ≤ 0.10 m/s·rad/s | 0.0727 (명령 (−0.3, 0, 0)) | 통과 |
| V-12 | V-10~16 내내 중력 z < −0.9 | −0.9883 (V-15, 소프트 정지로 주저앉을 때) | 통과 |
| V-13 | 발행 중단 2초 뒤 명령 0, 몸체 ≤ 0.05 m/s, Walk 유지 | 명령 0 (3/3), 0.0069 m/s | 통과 |
| V-14 | 걷다가 Stand, 위상을 바꿔 20/20, 4.0초 안 | 20/20, 가장 긴 것 2.757 s, 위상 0.006~0.958 | 통과 |
| V-15 | 소프트 정지 0.1초 안 Error, 해제 → Init → Passive → 보행, 5/5 | 5/5, 가장 긴 것 0.028 s | 통과 |
| V-16 | 30분 무작위 명령, 넘어짐 0, 고장 0, 기한 초과 0, 메모리 증가 ≤ 10 MB | 1803.9 s, 명령 511개, 넘어짐 0, 고장 0, 기한 초과 0, RSS +0.02 MiB | 통과 |
| V-17 | V-11 3회 사이 차이 ≤ 0.03 m/s | 0.0060 m/s | 통과 |
| V-18 | 팀원 한 명이 README만 보고 실행 | **하지 않음.** 작성자가 새 clone에서 README만 따라 걸리게 해 본 것은 V-18이 아니다(2026-12-18, 아래 5절) | **미완** |

첫 전체 실행(커밋 `95d33ca`)은 6/8로 실패했다. V-16이 1128.8 s에 `JOINT_VELOCITY RL_knee_pitch`로 끝났고, 그래서 V-12도 끝까지 보지 못했다. 그 뒤 결정과 두 번째 실행의 경과는 `a-sim-results.md` "경과"에 있다. 기준은 바꾸지 않았다.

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
| 버스 인터페이스 | 버스마다 `fault` | 같다. 시뮬레이션은 버스 없음(정상으로 봄), mock은 xacro가 초기값 0으로 냄 | SIM-06 | `quad_controller.cpp:97-98`, `334-335`; `quad.ros2_control.xacro` |
| `stand_error_max`, Init 제한 시간 | "시뮬레이션에서 정함", "후보 5초" | 0.198 rad, 5.0 s | 처짐 실측 0.0976 + 0.1. 5초는 W-14 후보 그대로 | `quad_bringup/config/quad_core.yaml:23`, `35` |
| ARCH-03 클래스 이름 | `QuadrupedController` | `QuadController` | 1.1의 8번 | `quad_controller.cpp:447` |

## 5. 직접 확인할 것

`README.md`를 위에서부터 따라 한다. 아래는 그 요약이다. 터미널마다 `cd ~/ros2_quad`, `source wsl_env.sh`, `source install/setup.bash`를 먼저 한다.

1. 시험: `colcon test-result --verbose`의 마지막 줄이 `Summary: 245 tests, 0 errors, 0 failures, 0 skipped`.
2. 띄우기: `ros2 launch quad_bringup sim.launch.py` (README는 메모리 상한을 붙인 `headless:=true` 명령. 뷰어를 보려면 `headless:=true`를 뺀다).
3. 다른 터미널: `ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 2}"`. 약 12초 뒤 `/quad_state`의 `state`가 4(WALK).
4. `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"`. 뷰어에서는 앞으로 걷는다. `/sim/odom`의 `twist.twist.linear.x`가 0.3 근처.
5. `{mode: 3}`으로 소프트 정지하면 그 자리에서 주저앉고 `state` 7. `{mode: 4}`를 (1초쯤 뒤 다시) 보내면 8(INIT)을 거쳐 0(PASSIVE).

**작성자의 README 확인(V-18 아님).** 2026-12-18, 이 보고서 커밋을 새 폴더에 clone해서 README만 따라 했다. 빌드 1분 30초(경고 0), 시험 `245 tests, 0 errors, 0 failures, 0 skipped`, headless launch, `state` 0 확인, WALK 요청 뒤 `state` 4, `/cmd_vel` x 0.3에서 `/sim/odom`의 x 0.302~0.312 m/s, `/cmd_vel`을 끊자 명령 0으로 WALK 유지, STAND(2), PASSIVE(0), 서 있다가 소프트 정지와 해제 뒤 PASSIVE, `/diagnostics`의 `waiting_for`까지 됐다. README에 없어서 고친 것은 launch 때 나오는 실시간 권한 경고(`Could not enable FIFO RT scheduling policy`)의 설명 하나다. 명령이 빠진 곳은 없었다.

**합격 실행 뒤에 바뀐 코드.** 두 번째 전체 실행(커밋 `7de1df3`의 코드) 뒤에 바뀐 것은 아래뿐이다. 전체 실행(약 55분)은 다시 돌리지 않았고, `acceptance.py --only V-13`을 한 번 돌려 통과했다(45.6 s, 몸체 속도 최대 0.012 m/s).

- `src/quad_core/src/safety_monitor.cpp:30`: 주석 한 줄(측정 범위 "7~11틱"). 동작은 같다.
- `src/quad_core/test/test_core_policy.cpp`: 새 시험 `CorePolicy.JointVelocityJudgedOnTheWayBackFromAnAbortedAlign`(자세 이동 중에 취소된 Align·Join이 Stand로 되돌아가는 동안에는 관절 속도를 본다). 판정 범위를 Align·Join 전체로 넓히면 이 시험이 실패하는 것을 확인했다.
- `src/quad_bringup/scripts/acceptance.py`: V-16 메모리 기준을 MiB로 바꿔 비교한다(10 MB = 9.54 MiB). 전에는 MiB 값을 10과 비교해 기준보다 약 5 % 느슨했다. 두 번째 실행의 증가 0.02 MiB는 어느 쪽으로도 통과다.
- `src/quad_policy/package.xml`: 설명 글만.
