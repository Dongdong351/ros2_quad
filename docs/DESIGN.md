# 4족 로봇 제어기 설계 (ROS 2 · ros2_control)

| 항목 | 내용 |
|---|---|
| 상태 | 확정(1차 목표 기준). 고치려면 동완에게 확인한다 |
| 작성일 | 2026-12-16 (2026-12-17 1차 목표 요구사항 기준으로 갱신) |
| 읽는 사람 | 이 문서로 구현 계획을 세우고 코드를 작성할 구현자(Claude Code) |
| 요구사항 | `docs/REQUIREMENTS.md`. **이 문서와 다르면 요구사항 문서가 이긴다.** 전이 조건과 합격 기준은 `docs/ACCEPTANCE.md`에 있다. 괄호 안의 `SAF-13` 같은 ID는 그 문서의 것이다 |
| 기준 자료 | `4족_로봇_SW_아키텍처.pptx` 최종본(2026-12-16), 저장소 `quadruped-robot`의 `dev`·`feat/policy-module` 브랜치, `2단계_방침점검.md`, `ros2활용방침.md` |
| 저장소 | `Yuil-Robotics/ros2_quad`. `2단계_방침점검.md` 같은 조사 문서와 `rust/` 경로는 이 저장소에 없다(`rust/`는 `quadruped-robot` 저장소) |

이 문서는 4족 로봇(Quadruped Robot, 약칭 quad)의 Control layer를 ROS 2 Jazzy와 ros2_control 위에 새로 만드는 설계다. AI layer(SLAM, Nav2, 사람 추종, 제스처, VLN)는 다른 팀원이 만들고, 이 문서에는 그쪽과 주고받는 인터페이스만 적는다.

문서 안의 표기는 다음과 같다.

- **확정**: 동완이 결정했거나 최종 PPT에 있는 내용이다. 바꾸려면 동완에게 묻는다.
- **제안**: 이 문서를 쓰면서 채운 내용이다. 구현 중 더 나은 방법이 있으면 바꾸고 이 문서를 고친다.
- **확인 필요**: 사실 여부를 아직 확인하지 못했다. 18절의 해당 마일스톤에서 확인한다.
- **임시(W-n)**: 사람의 답이나 실측을 기다린다. 적힌 값으로 구현해도 되지만 확정이 아니다. 번호는 요구사항 문서의 확인 대기 목록과 같고, 20절에 모아 두었다.

---

## 1. 배경

- 로봇은 Unitree Go2와 비슷한 구성의 자체 제작 4족 로봇이다. 관절 12개(RobStride RS03/RS04), 3D LiDAR, 깊이 카메라, IMU를 쓴다.
- 컴퓨터는 둘로 나눈다. **제어보드**는 Control layer를 돌리고, **AI PC**(GPU)는 인식, 내비게이션, VLN을 맡아 유선 이더넷으로 붙는다. 지금 로봇에 달린 컴퓨터는 Jetson Orin 한 대지만 새 제어기는 Jetson에 의존하지 않는다(DEV-08). AI PC 도입은 몇 달 뒤다. **확정**
- 지금은 Rust로 만든 제어기(`rust/`)가 실기체에서 돌고 있다. 팀원들은 1월 말 시연까지 이 Rust 제어기 위에서 작업한다.
- 새 제어기는 Rust 제어기를 옮긴 것이 아니다. 구조와 제어·안전 로직을 새로 설계한다. Rust 코드는 참고 자료로만 쓴다(19절).
- 회사 요구사항은 사무실 층 자율주행, 사람 추종, 제스처 명령, VLN이다. 이 기능들이 ROS 2 표준 패키지를 쓸 수 있도록 Control layer가 ROS 2 인터페이스를 제공해야 한다.

## 2. 목표, 비목표, 피해야 할 것

### 목표

1. ros2_control 구조에서 500 Hz로 도는 보행 제어기를 만든다. 실기체와 MuJoCo에서 같은 컨트롤러가 돈다.
2. 제어·안전 로직(`quad_core`)을 ROS와 무관한 C++ 라이브러리로 만든다. 로봇과 시뮬레이터 없이 단위 테스트로 검증한다.
3. 상태 머신으로 엎드림, 기립, 정책 보행, 복귀, 착석, 고장 대응을 다룬다.
4. 강화학습 보행 정책(moe 계열)을 50 Hz로 실행한다.
5. AI layer가 쓸 ROS 2 토픽·서비스를 제공한다(9절).

### 비목표

- SLAM, Nav2, 사람 추종, 제스처, VLN, `twist_mux`, rosbridge 설정. 인터페이스만 맞춘다.
- TP 앱, 대시보드, 카메라. 기존 TCP 30001~30004와 HTTP 30003 창구도 만들지 않는다. **확정**
- BMS(`can1`). 펌웨어 설정 문제로 값이 나오지 않는다. 잔량은 전원보드 전압으로 구한다(16절). **확정**
- 고장의 기록·표시(정지 직전 기록, 고장 이력). 나중에 대시보드 기능으로 만든다. **확정**
- 제어보드와 AI PC 사이의 DDS 설정. AI PC를 들일 때 정한다. **확정**
- 충민이 Jetson에서 작업 중인 운동 경로(지지 휴식, go2 연속 기립·하강). 나중에 충민과 상의해 새 상태 머신에 맞게 옮긴다(MIG-01~16). **확정**
- 강화학습 학습, 모델 변환 도구.
- Rust 제어기의 수정이나 제거.
- VR1(게인을 정책이 정하는 모델) 지원. moe 계열만 지원한다. **확정**
- 접지 추정, 상태 추정기(자체 오도메트리). 오도메트리는 AI layer의 LiDAR 관성 오도메트리가 낸다.

### 피해야 할 것

- **고장이 났는데 멈출 경로가 없는 구조.** Rust 제어기의 미해결 항목(`rust/docs/MOTION_KNOWN_ISSUES.md`)은 모두 여기에 해당한다. Error 상태에 도달하는 코드가 없고, 제어 쪽이 CAN 상태와 IMU 끊김을 모른다.
- **실시간 루프 안에서 기다리는 코드.** 응답 대기, 잠금 대기, 메모리 할당, 파일·네트워크 입출력.
- **모델을 바꿀 때마다 코드를 고쳐야 하는 구조.** 모델별 수치는 설정 파일에 둔다.
- **시뮬레이션과 실기체에서 다른 제어 코드가 도는 구조.**

## 3. 제약

| 항목 | 내용 |
|---|---|
| 제어보드 | 예정은 CM5 또는 Intel + 확장 보드이고, 약 4달 뒤(2027년 4월쯤)에 확정된다. **그때까지는 지금 로봇의 Jetson(Ubuntu 24.04, Jazzy)에서만 돌린다.** 단, Jetson·JetPack 전용 패키지는 쓰지 않는다. 코어 번호와 장치 이름 같은 보드별 값은 설정에 둔다 **확정** |
| ROS | ROS 2 Jazzy |
| 모터 | RobStride RS03(힙 롤) ×4, RS04(힙 피치·무릎) ×8. 사설 프로토콜, CAN 2.0 확장 프레임, 1 Mbit/s |
| CAN | USB-CAN(candleLight, `gs_usb`) 4개. `can2`=FL, `can3`=FR, `can4`=RL, `can5`=RR. 다리마다 모터 3개 |
| 전원 | `can6` 전원보드(941 176 bit/s). 누가 이 비트레이트로 설정하는지는 **임시(W-4)** |
| IMU | iAHRS, USB-UART 921 600 baud, 250 Hz |
| 비상정지 | 전체 전원 차단 스위치. 소프트웨어가 관여하지 않는다 |
| AI PC에서 도는 것 | LiDAR 오도메트리, Nav2, 카메라 인식, VLN. 제어보드와는 ROS 2 토픽·서비스로만 주고받는다. 기립, 보행, 안전 정지에 필요한 계산은 AI PC에 기대지 않는다(ARCH-12) |
| 일정 | 2027년 1월 말 시연. 새 제어기가 그때까지 안 되면 Rust 제어기로 시연한다 |
| USB 구성 | 지금 로봇은 USB-CAN 5개가 USB 2.0 허브 하나에 연결돼 있다. 대상 제어보드의 구성은 M4에서 확인한다 |

## 4. 접근 방식

### 4.1 제어 틀: ros2_control **확정**

세 가지를 비교했다.

| 안 | 내용 | 결과 |
|---|---|---|
| A. ros2_control | 하드웨어 플러그인 + 컨트롤러 플러그인. controller manager가 `read()` → `update()` → `write()`를 500 Hz로 호출 | **채택** |
| B. 자체 러너 | 직접 만든 실시간 루프와 HAL, ROS 2는 토픽 경계에만 사용 | 기각 |
| C. B + ros2_control 어댑터 | 자체 러너와 ros2_control 양쪽에서 실행 | 기각. 실행 경로가 둘이라 일정에 부담 |

A를 고른 이유는 이렇다.

- 직접 만들어도 루프는 읽기 → 계산 → 쓰기 모양이 된다. 같은 것을 다시 만드는 시간을 제어 로직 설계에 쓴다.
- 실기체와 MuJoCo의 교체, 스레드 우선순위와 코어 고정, 주기·실행 시간 진단, `/joint_states` 발행을 틀이 제공한다.
- 직접 설계하려는 부분(안전, 상태 머신, 궤적, 정책 연결)은 `quad_core`에 그대로 남는다. `quad_core`가 ROS에 의존하지 않으므로 B에서 얻으려던 것(시뮬레이터 없는 시험, 같은 입력에 같은 출력)도 유지된다.

500 Hz가 지켜지는지는 ros2_control이 보장하지 않는다. RT 커널, 스레드 설정, 루프 안의 코드가 정한다. 이 점은 B도 같다.

### 4.2 루프 구조: 직렬, 측정 후 재검토 **확정**

- 한 스레드에서 `read()` → `update()` → `write()`를 순서대로 실행한다.
- Rust 제어기는 CAN 스레드와 제어 스레드가 따로 돌고 공유 상태로 값을 주고받았다. 이 구조에서는 제어 스레드가 읽은 값이 어느 주기의 것인지 정해지지 않고, 같은 구조체를 두 스레드가 고쳐 써서 수정이 덮일 수 있었다. 직렬 구조에서는 이 문제가 없다.
- 대가는 CAN 송수신과 제어 계산이 2 ms 예산을 나눠 쓴다는 점이다. 참고로 Jetson의 Rust 제어기에서 CAN 스레드(버스 4개 합)가 쓴 시간은 평균 약 1.04 ms였다(제어기만 실행, 코어 1 고정). 최악값은 모르고, 대상 제어보드의 근거로 쓰지 않는다.
- 그래서 구현 초기에 실측한다(18절 M4). 예산을 넘으면 아래 순서로 물러난다.
  1. 프레임마다 시스템 호출을 하지 않고 묶어서 보내고 받는다(`sendmmsg`, `recvmmsg`).
  2. 하드웨어 플러그인 안에 버스별 작업 스레드를 둔다. 작업 스레드는 자기 시계로 돌지 않고 제어 틱의 신호로 깨어난다.
  3. ros2_control의 비동기 하드웨어 설정을 쓴다. 박자가 둘이 되므로 마지막 수단이다.

### 4.3 MuJoCo 연결: `mujoco_ros2_control` **확정**

- ros-controls 조직이 관리하는 패키지이고 Jazzy용 apt 패키지가 있다.
- 기각한 안: 기존 `sim2sim-mujoco`(Windows 프로그램, 자체 바이너리 프로토콜)에 붙는 플러그인, MuJoCo를 내장한 자체 플러그인.
- 이 패키지는 관절별 kp·kd 명령을 받지 않는다(0.1.4에서 확인). 그래서 변환 컨트롤러를 둔다(15절).

### 4.4 정책 추론: C++로 새로 작성, moe 계열만, ONNX Runtime **확정**

- Rust의 `policy_runtime`, `physical_ai`는 읽기만 한다.
- 추론 엔진은 ONNX Runtime이고 LibTorch에 의존하지 않는다(POL-02). 비교와 이유는 12.5절에 있다.

### 4.5 자체 개발 검토 기록

`ros2활용방침.md` 3절의 검토 기록이다(DEV-04).

| 자체 개발 | ① 검토한 후보 | ② 후보로 안 되는 이유 | ③ 자체 개발이 나은 점 |
|---|---|---|---|
| 다리 IK·FK | KDL, Pinocchio | 범용 라이브러리라 3자유도 다리 하나에 의존이 크다 | 닫힌 식이 짧다. 결과가 결정적이고 계산량이 일정하다 |
| 궤적(최소 저크) | Ruckig | 속도·가속도 한계를 실시간으로 다시 계획하는 기능이 필요 없다 | 1차원 다항식이라 짧다. 의존이 없다 |
| 상태 머신 | YASMIN, SMACC2, BehaviorTree.CPP | 실시간 루프 안에서 메모리를 할당하지 않는다는 조건을 맞추기 어렵다 | 상태 9개와 전이표만 있으면 된다. `tick()`을 그대로 재생할 수 있다 |
| 안전 감시 | 없음 | 고장 조건이 이 로봇 고유의 것이다 | `quad_core` 안에서 상태 머신보다 먼저 돌 수 있다 |
| 정책 실행기, 관측 조립 | 없음 | 관측 배치가 모델 고유의 규격이다 | 제어 틱에 묶을 수 있다. 추론 자체는 ONNX Runtime이 한다 |
| `MitToEffortController` | `ros2_controllers`의 PID 계열. 매 틱 게인을 명령으로 받을 수 있는지 **확인 필요** | `mujoco_ros2_control`은 `position`, `velocity`, `effort` 명령만 받는다 | 플러그인 원본을 고치지 않고 컨트롤러 플러그인으로 해결한다 |
| `quad_hardware` | RobStride용 기존 ros2_control 드라이버. 아직 찾아보지 않았다. **확인 필요**(M4 전) | 검토 뒤 적는다 | 검토 뒤 적는다 |

- 속도 명령의 변화율 제한은 자체 구현 대신 `control_toolbox::RateLimiter`를 쓴다(12.3절). **확정**
- 자체 메시지는 표준 메시지가 없는 것에만 둔다(DEV-03). `QuadState`(상태 머신의 상태와 정지 사유), `SetLocomotionMode`(목표 상태 요청), `QuadDebug`(관절별 게인과 원시 액션), `PowerStatus`(분기 전류와 출력 상태. 나머지는 `BatteryState`로 낸다).

## 5. 설계 원칙

구현 중 판단이 필요하면 이 원칙으로 돌아온다.

1. **`quad_core`는 순수하다.** 스레드, 시계, 파일, ROS 노드, 전역 상태가 없다. 진입점은 `tick()` 하나이고, 같은 입력열에 같은 출력열을 낸다.
2. **루프 안에서는 기다리지 않는다.** `read()`는 도착해 있는 것만 가져오고, `write()`는 보내고 바로 돌아온다.
3. **모든 입력에는 나이가 있다.** 관절 피드백, IMU, 속도 명령, 정책 출력마다 얼마나 오래된 값인지 함께 넘긴다. 안전 감시가 나이를 본다. 나이는 단조 시계나 틱 수로 재고 벽시계를 쓰지 않는다(RT-07).
4. **지연은 일정하게 만든다.** 관절 피드백은 항상 한 틱 전 명령의 응답이다. 정책은 제어 틱에 묶어 정해진 틱에 적용한다.
5. **쓰는 쪽은 하나다.** 스레드 사이에 오가는 값은 쓰는 스레드가 하나인 최신값 버퍼에 둔다. 읽고 고쳐서 다시 쓰는 공유 구조체를 만들지 않는다.
6. **안전 감시가 가장 먼저 돈다.** 상태별 제어 코드에 버그가 있어도 고장 조건은 그 코드를 거치지 않고 검사된다.
7. **제어를 넘겨받을 때는 목표를 실제값에서 시작한다.** 토크를 켤 때, Passive에서 벗어날 때, 고장에서 복귀할 때 모두 해당한다.
8. **안전망은 여러 겹이다.** `quad_core`의 안전 감시, 하드웨어 플러그인의 명령 검증, 모터의 통신 두절 보호, 물리 비상정지 순이다.

## 6. 전체 구조

```
        AI PC : AI layer (다른 팀원, 비실시간 ROS 2 노드)
     Nav2 · 사람 추종 · VLN ──▶ twist_mux ──▶ /cmd_vel, /set_locomotion_mode
          ▲ /joint_states /imu/data /quad_state /diagnostics /battery_state
══════════╪═══════════════ 유선 이더넷 (ROS 2) ══════════════════════════
          │            제어보드 : Control layer (이 문서)
┌─────────┴───────────────────────────────────────────────────────────┐
│ ros2_control_node (프로세스 하나)                                     │
│                                                                     │
│  실시간 스레드 500 Hz (controller manager)                            │
│   ① read()    quad_hardware : CAN 수신분 비우기, IMU 최신값           │
│   ② update()  joint_state_broadcaster, imu_sensor_broadcaster        │
│               quad_controller → quad_core.tick()                     │
│   ③ write()   quad_hardware : CAN 명령 송신                          │
│                                                                     │
│  정책 스레드 (실시간 우선순위는 루프보다 낮음)  quad_policy            │
│  IMU 수신 스레드 (비실시간)                                           │
│  ROS 실행기 스레드 (비실시간)  구독, 서비스, 발행                      │
└─────────────────────────────────────────────────────────────────────┘
┌──────────────────────────┐
│ quad_power_bridge (별도 노드, 비실시간) can6 전원보드 → /battery_state │
└──────────────────────────┘
```

### 스레드

| 스레드 | 주기 | 우선순위(제안) | 하는 일 | 루프와 주고받는 방식 |
|---|---|---|---|---|
| 실시간 루프 | 500 Hz | `SCHED_FIFO` 90, 코어 1개 전용 | `read` → `update` → `write` | — |
| 정책 | 틱 신호로 깨어남(50 Hz) | `SCHED_FIFO` 70, 다른 코어. 지금 코드는 `SCHED_OTHER`, 코어 제한 없음(`policy_runner.cpp:65-69`, 대상 보드에서 정한다) | 관측 조립, 추론, 출력 변환 | 요청·결과 각각 최신값 버퍼 |
| IMU 수신 | 250 Hz(장치 주기) | 일반 | 시리얼 수신, 파싱 | 최신값 버퍼 |
| ROS 실행기 | 이벤트 | 일반 | `/cmd_vel` 구독, 모드 서비스, 발행 | 실시간 버퍼, 실시간 발행기 |

우선순위와 코어는 설정 파일로 정한다(RT-01). 값은 대상 제어보드에서 M4 때 측정하며 정하고, Jetson에서 쓰던 Rust 제어기의 코어 배치는 따르지 않는다.

## 7. 저장소와 패키지

### 위치 **확정**

저장소는 `Yuil-Robotics/ros2_quad`다. `quadruped-robot`의 `feat/ros2-control` 브랜치 `ros2/`를 커밋 이력째 옮겨 왔다(2026-12-17). 예전 저장소의 `ros2/`는 더 고치지 않는다. git 규칙은 1차 작업이 끝난 뒤에 정한다.

```
ros2_quad/
├─ docs/                    DESIGN, REQUIREMENTS, ACCEPTANCE, plans/, reports/, notes/
├─ models/s92d_65206/       정책 모델(ONNX), 계약, 정답 자료, 라이선스
└─ src/
   ├─ quad_msgs/            메시지, 서비스
   ├─ quad_description/     URDF(xacro), ros2_control 태그, MJCF
   ├─ quad_core/            제어·안전 로직. ROS 노드 없음
   ├─ quad_policy/          관측 조립, 추론 엔진, 출력 변환. ROS 노드 없음
   ├─ quad_controller/      ros2_control 컨트롤러 플러그인
   ├─ quad_hardware/        ros2_control 하드웨어 플러그인 (RobStride CAN, iAHRS)
   ├─ quad_sim/             MuJoCo용 설정과 시뮬레이션 전용 컨트롤러
   ├─ quad_power_bridge/    전원 노드
   └─ quad_bringup/         launch, 설정 YAML
```

### 의존 방향

```
quad_bringup ─▶ quad_controller ─▶ quad_core
            │                  └─▶ quad_policy
            ├─▶ quad_hardware
            ├─▶ quad_sim
            ├─▶ quad_description
            └─▶ quad_msgs ◀── quad_controller, quad_power_bridge
```

- `quad_core`와 `quad_policy`는 ROS 노드 없이 단위 시험이 돈다. ament 패키지 형태이고, 의존은 Eigen에 더해 `quad_core`는 `control_toolbox`(`RateLimiter` 헤더), `quad_policy`는 ONNX Runtime이다. `control_toolbox` 때문에 `quad_core`를 빌드하려면 ROS 환경이 필요하다.
- `quad_core`는 `quad_policy`를 모른다. 정책의 요청과 결과는 `tick()`의 입출력으로 오간다(11.2절).

### 이름 규칙

- 패키지·토픽 접두어는 `quad`. 문서에서 로봇은 "4족 로봇"으로 쓴다.
- 관절 이름은 URDF와 같다: `{FL,FR,RL,RR}_{hip_roll,hip_pitch,knee_pitch}`.
- 관절 순서는 어디서나 `[FL, FR, RL, RR] × [hip_roll, hip_pitch, knee_pitch]`이고, 모터 id 1~12와 같은 순서다.
- 좌표계는 REP-103을 따른다. `base_link`는 x 앞, y 왼쪽, z 위.

## 8. 개발 환경

### 공통

| 항목 | 값 |
|---|---|
| OS | Ubuntu 24.04 |
| ROS | ROS 2 Jazzy |
| 빌드 | colcon, C++20, `-Wall -Wextra -Wpedantic` |
| 시험 | GoogleTest(`ament_cmake_gtest`), launch 시험 |

필요한 apt 패키지(제안. 설치된 버전의 실제 이름은 M0에서 확인한다).

```
ros-jazzy-ros2-control  ros-jazzy-ros2-controllers  ros-jazzy-xacro
ros-jazzy-robot-state-publisher  ros-jazzy-mujoco-ros2-control
ros-jazzy-realtime-tools  ros-jazzy-control-toolbox  ros-jazzy-onnxruntime-vendor
libeigen3-dev  can-utils
```

- ONNX Runtime은 apt 패키지 `ros-jazzy-onnxruntime-vendor`(0.1.1, ONNX Runtime 1.24.3)를 쓴다. x86_64와 ARM64가 모두 있다.
- 외부 패키지와 라이브러리의 버전을 고정하고 기록한다. 검증 없이 올리지 않는다(DEV-07). 라이브러리 목록과 라이선스를 문서로 두고, 모든 `package.xml`에 버전·라이선스·의존성을 적는다(DEV-05).

### 개발 PC **제안**

- 회사 PC는 Windows이고 WSL에 Ubuntu-24.04가 있다. 팀원 4명이 같은 환경을 쓰도록 `ros2/docker/Dockerfile`을 둔다.
- 컨테이너는 Jazzy 기본 이미지에 위 패키지를 더한 것이다. MuJoCo 뷰어는 WSLg로 띄운다.
- 소스는 호스트에 두고 컨테이너에 마운트한다. 빌드 산출물(`build/`, `install/`, `log/`)은 git에서 제외한다.

### 제어보드

- Ubuntu 24.04와 Jazzy를 직접 설치한다. 컨테이너를 쓰지 않는다.
- Jetson·JetPack 전용 기능을 쓰지 않는다(DEV-08).
- 실시간 스레드를 쓰려면 실행 계정에 실시간 우선순위와 메모리 잠금 권한이 필요하다(`/etc/security/limits.conf`의 `rtprio`, `memlock`). `sudo` 없이 실행한다(RT-03).
- CAN 인터페이스를 올리는 systemd 서비스와, USB-CAN·IMU의 이름을 정하는 udev 규칙은 대상 보드에 새로 둔다. 기존 서비스(`config/systemd/robstride-can@.service`)는 `can6`도 1 Mbit/s로 올리므로 그대로 쓰면 전원보드와 통신하지 못한다. **임시(W-4)**

### 명령

```bash
colcon build --symlink-install
colcon test && colcon test-result --verbose
ros2 launch quad_bringup sim.launch.py        # MuJoCo
ros2 launch quad_bringup robot.launch.py      # 실기체
```

## 9. 외부 계약 (ROS 2 인터페이스)

AI layer가 의존하는 부분이다. 이름은 최종 PPT와 같다. 여기 있는 것을 바꾸면 팀원에게 알린다.

### 구독하는 것

| 이름 | 타입 | 보내는 쪽 | 처리 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `twist_mux` | `linear.x`, `linear.y`, `angular.z`만 쓴다. 500 ms 동안 오지 않으면 0으로 본다. Walk 상태에서만 반영한다 |

- 타입 `Twist`는 **임시(W-6)**다. Jazzy의 Nav2와 `twist_mux` 기본값에 맞췄다. `TwistStamped`로 바꾸려면 Nav2와 `twist_mux` 설정을 함께 바꿔야 한다.
- 여러 명령의 우선순위를 정하는 일(`twist_mux`)은 AI layer의 몫이다. 제어기는 `/cmd_vel` 하나만 받는다.

### 서비스

| 이름 | 타입 | 내용 |
|---|---|---|
| `/set_locomotion_mode` | `quad_msgs/srv/SetLocomotionMode` | 목표 상태를 요청한다 |

```
# quad_msgs/srv/SetLocomotionMode.srv   (제안)
uint8 MODE_PASSIVE = 0      # 앉아서 힘 빼기
uint8 MODE_STAND   = 1      # 서 있기
uint8 MODE_WALK    = 2      # 정책 보행 (조그·자율주행 가능 상태)
uint8 MODE_DAMPING = 3      # 소프트 정지. 즉시 댐핑
uint8 MODE_CLEAR   = 4      # Error 해제 요청
uint8 mode
---
bool accepted
string message
```

- 요청은 "도달하고 싶은 상태"다. 중간 전이는 상태 머신이 알아서 거친다. 예를 들어 Passive에서 `MODE_WALK`를 요청하면 Stand-up → Stand → Align·Join → Walk 순으로 간다.
- `accepted`는 요청이 받아들여졌다는 뜻이고 도달했다는 뜻이 아니다. 도달 여부는 `/quad_state`로 본다.
- 수락할 수 없는 요청(정책 없이 Walk, 알 수 없는 값, Init 중의 소프트 정지 외 요청)은 거절한다(CMD-11, FSM-23).

### 발행하는 것

| 이름 | 타입 | 주기(제안) | 내는 쪽 |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 500 Hz 또는 낮춤 | `joint_state_broadcaster` |
| `/dynamic_joint_states` | `control_msgs/msg/DynamicJointState` | 위와 같음 | `joint_state_broadcaster`. 온도·고장·나이가 여기에 실린다 |
| `/imu/data` | `sensor_msgs/msg/Imu` | 250 Hz | `imu_sensor_broadcaster`(토픽 이름은 remap) |
| `/quad_state` | `quad_msgs/msg/QuadState` | 50 Hz | `quad_controller` |
| `/quad_debug` | `quad_msgs/msg/QuadDebug` | 50 Hz | `quad_controller`. 개발용 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz | controller manager(주기·실행 시간), `quad_controller`(상태, 고장 코드, 마지막 정지 사유, Init에서 기다리는 조건 `waiting_for`, 취소한 요청 수, 루프 초과·정책 기한 초과 수, 최고 모터 온도와 과열 경고. rms 토크 경고와 모델 경로·해시는 아직 없다 (A 단계 구현, 2026-12-18)), `quad_hardware`(CAN·IMU 통신 통계, 모터 고장과 경고), `quad_power_bridge`(전원보드 상태) |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | 1 Hz | `quad_power_bridge` |
| `/power_status` | `quad_msgs/msg/PowerStatus` | 1 Hz | `quad_power_bridge`. `BatteryState`로 표현할 수 없는 값 |
| `/robot_description`, `/tf` | — | — | `robot_state_publisher` |

`/odom`과 `odom → base_link` 변환은 AI layer의 LiDAR 관성 오도메트리가 낸다. 제어기는 내지 않는다.

QoS는 기본값(신뢰성 보장, 깊이 10 안팎)으로 시작한다. Nav2가 기본값을 기대하기 때문이다. **제안**

`/quad_state`의 고장 코드는 11.4절의 코드에 `OPERATOR_STOP`(소프트 정지)을 더한 것이다.

```
# quad_msgs/msg/QuadState.msg   (제안. 필드는 M1에서 확정)
std_msgs/Header header
uint8 STATE_PASSIVE=0
uint8 STATE_STAND_UP=1
uint8 STATE_STAND=2
uint8 STATE_ALIGN_JOIN=3
uint8 STATE_WALK=4
uint8 STATE_RETURN=5
uint8 STATE_SIT_DOWN=6
uint8 STATE_ERROR=7
uint8 STATE_INIT=8              # 기존 번호를 바꾸지 않으려고 뒤에 둔다
uint8 state
uint8 goal_mode                 # 마지막으로 받아들인 요청
uint16 fault_code               # 현재 고장. 0이면 없음 (11.4절의 코드)
uint16 last_stop_code           # 마지막 정지 사유. Error를 벗어나도 남는다
string last_stop_detail         # 고장 이름, 한 관절의 고장이면 관절 이름도. 예: "MOTOR_FAULT FL_knee_pitch", "TILT" (A 단계 구현, 2026-12-18)
float32[3] velocity_command     # 정책이 실제로 본 명령 [vx, vy, wz]. 불감대를 적용한 뒤의 값
uint32 loop_overrun_count
uint32 policy_deadline_miss_count
```

모터 과열 경고는 `/quad_state`에 넣지 않고 `/diagnostics`의 경고로 낸다(SAF-24, PUB-04). **확정**

`QuadDebug`에는 관절별 목표각, 목표 속도, kp, kd, 정책의 원시 액션, 피드백 나이를 싣는다.

## 10. ros2_control 인터페이스

URDF의 `<ros2_control>` 태그에 선언한다. 실기체와 MuJoCo는 `<hardware>`의 플러그인만 다르다.

### 관절 (12개 각각)

| 종류 | 이름 | 단위 | 비고 |
|---|---|---|---|
| 상태 | `position` | rad | 모터 피드백 |
| 상태 | `velocity` | rad/s | 모터 피드백. 제어기에서 미분하지 않는다 |
| 상태 | `effort` | N·m | 모터 피드백 |
| 상태 | `temperature` | °C | 권선 온도 |
| 상태 | `fault` | — | 피드백의 고장 표시 6비트(0x3F)를 숫자로. 실기체는 유형 21 고장 보고를 받으면 0x40을 더해 래치한다. 0이 아니면 고장이다 |
| 상태 | `mode` | — | 0 Reset, 1 Cali, 2 Motor |
| 상태 | `age` | 틱 | 마지막 피드백 이후 지난 틱 수 |
| 명령 | `position` | rad | 목표각 |
| 명령 | `velocity` | rad/s | 목표 속도 |
| 명령 | `effort` | N·m | 토크 전향값 |
| 명령 | `kp` | N·m/rad | |
| 명령 | `kd` | N·m·s/rad | |

모터 안에서 도는 제어식은 다음과 같다(RobStride 운전 제어 모드).

```
토크 = kp · (목표각 − 실제각) + kd · (목표속도 − 실제속도) + 전향값
```

안정성을 맡는 것은 이 모터 내부 루프다. 제어보드의 500 Hz 루프는 목표와 게인을 정하고 안전을 감시한다.

### CAN 버스 (4개 각각) **제안**

`<gpio>` 태그로 버스마다 상태 하나를 선언한다. 이름은 `bus_{FL,FR,RL,RR}`이다.

| 종류 | 이름 | 비고 |
|---|---|---|
| 상태 | `fault` | 0 정상, 1 송신 또는 수신 오류(버스 끊김 포함) |

버스 오류를 `read()`·`write()`의 반환값으로 알리면 controller manager가 하드웨어 전체를 비활성화해서, 살아 있는 버스의 댐핑까지 끊긴다. 그래서 상태로 올리고 `quad_core`가 판단한다(14.7절).

시뮬레이션에는 버스가 없다. `has_motor_status`가 false이면 제어기는 버스 인터페이스를 잡지 않고 버스를 정상으로 본다(SIM-06). mock은 xacro에서 `bus_*/fault`를 초기값 0으로 낸다. 실기체의 `quad_hardware`는 이 네 인터페이스를 내야 한다. 없으면 제어기가 인터페이스를 잡지 못해 활성화되지 않는다(`quad_controller.cpp:97-98`, `196-202`) (A 단계 구현, 2026-12-18).

### IMU 센서 (이름 `imu`)

`imu_sensor_broadcaster`가 요구하는 표준 상태 인터페이스(자세 사원수 4, 각속도 3, 선가속도 3)와 `age`(초)를 내보낸다.

## 11. `quad_core`

### 11.1 역할

로봇 상태와 사용자 명령을 받아 관절 명령 12개를 계산한다. PPT의 네 단계가 이 안에 있다: ① Safety monitor ② State machine ③ IK · trajectory ④ Output blending.

### 11.2 인터페이스 **제안**

아래는 형태를 보이는 예시다. 이름과 필드는 구현하면서 다듬는다.

```cpp
namespace quad_core {

inline constexpr int kNumJoints = 12;
inline constexpr int kNumBuses = 4;

struct JointFeedback {
  double q, dq, tau;          // rad, rad/s, N·m
  double temperature;         // °C
  uint8_t fault;              // 모터 피드백의 고장 표시
  uint8_t mode;               // 2 = Motor
  uint32_t age_ticks;         // 마지막 피드백 이후 틱 수
};

struct ImuSample {
  Eigen::Quaterniond orientation;      // world ← base
  Eigen::Vector3d angular_velocity;    // base 좌표, rad/s
  Eigen::Vector3d linear_acceleration;
  double age_s;
};

struct UserCommand {
  Mode goal;                  // PASSIVE, STAND, WALK
  bool damping_request;       // 소프트 정지
  bool clear_request;         // Error 해제
  double vx, vy, wz;          // m/s, m/s, rad/s
  double velocity_age_s;      // 마지막 /cmd_vel 이후 시간
};

struct PolicyOutput {         // quad_policy가 만든 결과
  uint64_t request_tick;      // 어느 요청의 답인지
  std::array<double, kNumJoints> q_target, kp, kd, action_raw;
  bool valid;                 // 유한값 검사 통과 여부
};

struct PolicyRequest {        // 정책에게 추론을 부탁하는 관측
  uint64_t tick;
  bool reset;                 // 이력을 현재 표본으로 다시 채우라는 표시
  /* 각속도, 중력 방향, 속도 명령, 관절각, 관절속도 */
};

struct JointCommand { double q, dq, tau_ff, kp, kd; };

struct TickInput {
  uint64_t tick;
  double dt;                                  // 직전 틱 이후 실제 경과 시간
  std::array<JointFeedback, kNumJoints> joints;
  std::array<bool, kNumBuses> bus_fault;      // 다리별 CAN 버스의 송수신 오류
  ImuSample imu;
  UserCommand command;
  std::optional<PolicyOutput> policy;         // 지난 틱 이후 도착한 결과
  bool loop_overrun;                          // 직전 틱이 주기를 넘겼는지
  bool policy_ready;                          // 정책 적재와 워밍업이 끝났는지. 정책을 쓰지 않는 설정이면 true
};

struct TickOutput {
  std::array<JointCommand, kNumJoints> joints;
  std::optional<PolicyRequest> policy_request;
  Status status;                              // 상태, 고장 코드, 진행도 등
};

class Core {
 public:
  explicit Core(const Config& config);
  TickOutput tick(const TickInput& input);
};

}  // namespace quad_core
```

규칙.

- `tick()` 안에서 메모리를 할당하지 않고, 예외를 밖으로 던지지 않고, 시계를 읽지 않는다. 시간은 `dt`와 각 입력의 나이로만 안다.
- 정책 스레드를 `quad_core`가 알지 못한다. 요청은 출력으로 나가고 결과는 다음 틱들의 입력으로 들어온다. 그래서 정책 결과까지 기록해 두면 `tick()`을 그대로 재생할 수 있다.
- `Config`는 평범한 구조체다. YAML을 읽어 채우는 일은 `quad_controller`가 한다.

### 11.3 한 틱의 처리 순서

1. **안전 감시.** 입력을 검사해 고장 집합을 만든다.
2. **상태 머신.** 고장이 있으면 Error로 간다. 없으면 목표 상태 쪽으로 전이 조건을 본다.
3. **동작 생성.** 현재 상태의 생성기가 원하는 관절 명령을 낸다.
4. **출력 합성.** 전이 구간의 섞기, 관절 한계와 게인 범위 자르기, 비유한값 차단을 한다. 목표각은 **기계 한계**로 자른다. 운용 한계로 자르면 엎드린 자세에서 첫 목표가 실측각에서 튄다(11.6절).
5. **정책 요청.** 정책이 필요한 상태이고 요청할 틱이면 관측을 만들어 내보낸다.

### 11.4 안전 감시

아홉 상태 모두에서 매 틱 검사한다. 하나라도 걸리면 고장 종류와 상관없이 Error(Safe damping)로 간다(SAF-02). Init의 예외 둘은 표 아래에 있다. **확정** 기준값은 설정 파라미터다.

| 코드 | 조건 | 기준 | 근거 |
|---|---|---|---|
| `JOINT_FEEDBACK_LOST` | 관절 피드백 나이가 기준 초과 | 10틱(20 ms) **임시(W-2)** | SAF-09. 현장에서 4~70 ms의 짧은 끊김이 있었다 |
| `CAN_BUS_ERROR` | 한 버스라도 송신·수신 오류 | 한 번 **임시(W-13)** | SAF-13, 14.7절 |
| `MOTOR_FAULT` | 모터 고장 표시가 0이 아님 | — | 프로토콜 |
| `MOTOR_NOT_RUNNING` | 모터 모드가 Motor(2)가 아님 | — | 모터가 재시작됐다는 뜻 |
| `JOINT_LIMIT` | 관절각이 **기계 한계** 밖 | 시뮬레이션은 2026-12-16 설정값, 실기체는 값 없음 **임시(W-1)** | SAF-05. CAL-01 도구로 잰다 |
| `JOINT_VELOCITY` | 한 관절의 속도가 한계를 연속으로 초과. Align·Join 합류 중과 Walk에서는 보지 않는다 | 롤 19, 힙 피치·무릎 14.5 rad/s를 10틱(20 ms) 연속 | 아래 설명 |
| `IMU_STALE` | Walk, Align·Join에서 IMU 나이 초과 | 100 ms | Rust `IMU_STALE_TIMEOUT_MS` |
| `TILT` | 몸체 기울기 과다(중력 방향의 z 성분) | z > −0.5 **임시(W-7)** | SAF-08 |
| `POLICY_INVALID` | 정책 출력에 비유한값 | — | SAF-14 |
| `POLICY_LATE` | 정책 기한 초과가 연속 | 3회 **임시(W-7)** | SAF-15 |
| `LOOP_OVERRUN` | 루프 초과가 연속. 시뮬레이션(`use_sim_time`)에서는 세기만 하고 고장으로 보지 않는다(`quad_controller.cpp:309-313`) (A 단계 구현, 2026-12-18) | 5틱 **임시(W-7)** | SAF-16 |
| `INPUT_INVALID` | 입력에 비유한값, 또는 정규화할 수 없는 사원수 | — | SAF-17 |
| `IK_FAILED` | 다리 IK가 해를 내지 못함 | — | SAF-18 |
| `INIT_TIMEOUT` | Init이 제한 시간 안에 끝나지 않음 | 5초 **임시(W-14)** | FSM-24 |
| `STAND_UP_FAILED` | Stand-up의 마지막 틱에 목표각과 실측각의 차이가 기준 초과 | 0.198 rad(시뮬레이션 처짐 0.0976 + 0.1, `docs/notes/a-sim-results.md`) **임시(W-16)** | FSM-26 |

- **관절 한계는 둘이다.** 기계 한계는 실제로 움직일 수 있는 끝이고, 고장 판정과 기동 검사에 쓴다. 운용 한계는 URDF의 값이고, 궤적의 도착점에 쓴다. 완전히 엎드리면 무릎이 1.91~1.98 rad로 운용 한계(1.7453)를 넘지만 기계 한계 안이다. 그래서 엎드린 채 기동해도 고장이 아니다(SAF-06). 운용 한계를 지금처럼 좁게 둘지는 아직 정하지 않았다.
- **Init의 예외.** 관절 피드백이 아직 오지 않은 것(`JOINT_FEEDBACK_LOST`)과 모터가 아직 구동 모드가 아닌 것(`MOTOR_NOT_RUNNING`)은 Init에서 고장이 아니라 기다리는 조건이다(FSM-22). 피드백이 오지 않은 관절은 값도 판정하지 않는다. 기다림은 `INIT_TIMEOUT`이 끝낸다. 나머지 고장은 Init에서도 그대로 Error다.
- **관절 속도는 연속 틱으로 본다.** MuJoCo의 정상 보행에서도 무릎이 14.5~15.3 rad/s에 최대 4틱 닿아서, 한 틱 기준으로는 고장과 구별할 수 없었다(s92d로 바꾸기 전의 옛 측정값이다. s92d는 7~11틱이다. 아래 항목). 한계를 모터 피드백 범위(RS03 ±20, RS04 ±15)보다 낮게 둔 것은 범위에서 잘린 값도 초과로 세기 위해서다. 약 25 Hz보다 빠른 떨림은 속도가 0을 지날 때마다 횟수가 지워져 잡지 못한다. 10틱은 MuJoCo에서만 정한 값이라 M6·M7에서 확인한다.
- **정책이 다리를 움직이는 동안(Align·Join 합류 중, Walk)은 관절 속도를 보지 않는다(2026-12-18 동완 결정).** s92d의 정상 보행은 MuJoCo에서 무릎을 15.9~18.3 rad/s까지, 한계 위로 7~11틱 연속 올려서(두 번의 전체 실행, `/joint_states` 표본) 첫 합격 시험의 V-16이 이 고장으로 끝났다(`docs/notes/a-sim-results.md`). 모터는 그 속도를 낸다(RS04 무부하 20.9 rad/s, 16.8 rad/s에서 약 60 N·m. 정책은 20 rad/s 모터 곡선으로 학습했다). 보지 않는 동안은 연속 횟수도 세지 않아서, 다시 보는 첫 틱(예: Return)부터 새로 10틱이 필요하다. Align·Join의 자세 이동을 포함한 나머지 상태와 한계, 10틱, 정책의 명령, 명령 한계, 게인은 그대로다. 그 대가로 Walk에서 폭주하는 관절은 이 고장으로 잡지 못하고, 관절 한계·기울기 같은 다른 고장에 기댄다. 범위는 MuJoCo 측정(Walk → Stand 20회, 관절 표본 87 543개에서 한계 초과는 Walk에만 있었다. 가장 긴 연속 9틱, 최대 17.36 rad/s. Return의 무릎 최대는 0.19 rad/s. 결정 전에 감독 세션이 한 번 돌린 측정이고, 쓴 스크립트는 저장소에 없다)으로 정했으므로 실기체에서 다시 확인한다. 실기체의 RS04 속도 피드백은 ±15 rad/s에서 잘린다.
- `/cmd_vel`이 끊긴 것은 고장이 아니다. 속도 명령을 0으로 볼 뿐이다.
- 모터 과열 경고(135 °C, `controllers.yaml`의 `motor_warning_temperature`, **임시(W-9)**)는 고장이 아니고 `/diagnostics`의 경고로만 나간다. 과열 고장은 모터가 직접 보고한다.
- Error는 모터를 끄지 않는다. 살아 있는 버스의 모터는 켠 채 댐핑 명령을 받는다(SAF-04). 모터를 끄는 것은 하드웨어 수명주기의 비활성화와 오류뿐이다(14.1절).

### 11.5 상태 머신

상태는 아홉 개다. 최종 PPT 4번 슬라이드의 여덟 개에 Init을 더했고, Error를 해제하면 Passive가 아니라 Init으로 간다(2026-12-17 결정. PPT에는 아직 없다). **확정**

```
Init ──(안전검사 통과)──▶ Passive

Passive ──▶ Stand-up ──▶ Stand ──▶ Align·Join (1 s) ──▶ Walk
   ▲                      │  ▲                           │
   └────── Sit-down ◀─────┘  └──────── Return (2 s) ◀────┘

모든 상태(Init 포함)에서 고장 또는 소프트 정지 ──▶ Error (Safe damping, kd > 0)
Error ──(해제 요청 + 조건 충족)──▶ Init
```

| 상태 | 종류 | 동작 | 게인 |
|---|---|---|---|
| Init | 전이 | 안전검사를 하며 기다린다. 목표각 없음 | kp 0, kd 댐핑값 |
| Passive | 머무는 상태 | 엎드려 힘을 뺀다. 목표각 없음. 정지해 있으면 모든 관절 토크가 0이다 | kp 0, kd 댐핑값 |
| Stand-up **임시(W-12)** | 전이 | ① 게인 올리기 ② 준비 자세로 이동 ③ 발을 내려 기립 | 기립 게인까지 올린다 |
| Stand | 머무는 상태 | 기립 자세 유지 | 기립 게인 |
| Align·Join | 전이 | ① 정책 기준 자세로 이동 ② 1초 동안 정책 출력으로 넘어감 | 기립 게인 → 정책 게인 |
| Walk | 머무는 상태 | 정책 출력을 따른다 | 정책 게인(moe는 고정) |
| Return | 전이 | 2초 동안 기립 자세와 기립 게인으로 돌아옴 | 정책 게인 → 기립 게인 |
| Sit-down **임시(W-12)** | 전이 | ① 발을 올려 엎드림 ② 게인 내리기 | 기립 게인 → kp 0 |
| Error | 머무는 상태 | 목표 속도 0으로 감쇠만 건다 | kp 0, kd 댐핑값 |

전이 조건의 정확한 뜻, 전이표(T-01~14), 고장마다 검사하는 상태, 상태와 요청의 조합은 **`docs/ACCEPTANCE.md` 2절**이 기준이다. 여기에는 되풀이하지 않는다.

규칙.

- **Init은 실제 제어 전의 관문이다**(FSM-19~24). **확정** 준비는 두 부분으로 나뉜다.
  1. **준비.** 이전 실행의 정리와 재할당, 정책 적재, CAN·IMU 연결, 기동 검사, 모터 켜기. 메모리 할당과 파일·네트워크 작업이 들어가므로 500 Hz 루프 밖, 수명주기의 설정·활성화 단계에서 한다(13절, 14.1절). 실패하면 활성화하지 않는다.
  2. **안전검사.** `quad_core`의 Init 상태가 매 틱 본다. 관절 12개와 IMU의 새 값이 모두 들어왔고 정상이며, 모든 모터가 구동 모드이고, 버스 오류와 다른 고장이 없고, 정책이 준비됐으면 Passive로 간다.
- Init에서는 소프트 정지 외의 모드 요청을 거절한다. Passive에 도달한 뒤 새 요청이 있어야 움직인다.
- Error를 해제하면 Init의 안전검사를 다시 통과해야 한다. 바로 Passive로 가면 Init에서 실패한 로봇도 해제 한 번으로 검사를 건너뛴다.
- 아홉 상태 모두 고장과 소프트 정지로 Error에 갈 수 있어야 한다. 새 상태를 더할 때도 같다.
- 전이 상태는 고장과 소프트 정지 외에는 중간에 끊지 않는다. 끝난 뒤 그때의 목표를 본다.
- 조건이 안 맞는 요청은 기다리지 않고 취소한다(FSM-25). 목표를 지금 머무는 상태로 되돌린다. **확정**
- Stand-up이 끝날 때 실제로 섰는지 확인한다(FSM-26). 12관절의 목표각과 실측각 차이가 기준을 넘으면 `STAND_UP_FAILED` 고장이다. 기준값은 **임시(W-16)**. **확정**
- 소프트 정지로 들어간 Error는 고장 코드가 `OPERATOR_STOP`이다. 나오는 조건은 다른 Error와 같다.
- Walk가 아닌 상태에서는 속도 명령을 쓰지 않는다.
- 목표가 Walk에서 벗어나면 바로 Return으로 가지 않는다. 속도 명령의 목표를 0으로 두고 정책으로 계속 걷다가, 명령이 0인 채 0.5초(`walk_settle_s`)가 지나면 간다. 바로 가면 발이 떠 있는 채 기립 자세로 섞여 MuJoCo에서 넘어졌다. 고장과 소프트 정지는 기다리지 않는다.
- 상태에 들어갈 때 궤적의 출발점은 그 순간의 목표값이다. Passive와 Error에서 나올 때는 실제 관절각이 출발점이다(원칙 7).
- Passive와 Sit-down 끝의 kp는 0이다. 접은 자세를 위치 게인으로 유지하지 않는다(FSM-16). **확정**
- 전이 상태는 끝없이 기다리지 않는다(FSM-17). Align·Join에서 정책이나 IMU가 오지 않으면 `POLICY_LATE`, `IMU_STALE`로 Error에 간다. 나머지 전이는 정해진 시간에 끝난다. 무언가를 기다리는 조건을 새로 넣으면 제한 시간과 고장 코드를 함께 둔다.
- Error를 나올 때의 정지 기준은 **0.1 rad/s**이고, 한 틱 값이 아니라 최근 0.2초의 관절별 평균 속도로 본다(SAF-20). 0.2초는 Error에 들어온 뒤부터 센다. 들어오기 전의 표본이 섞이면 이제 막 움직이기 시작한 로봇도 정지로 보이기 때문이다. 그래서 Error 직후 0.2초 동안의 해제 요청은 버려진다(`core.cpp:230-231`) (A 단계 구현, 2026-12-18). 실기 로그(12-17)에서 완전히 멈춘 관절의 속도 값이 표준편차 0.03~0.08, 최대 0.26 rad/s로 흔들려서, 한 틱만 보면 12관절이 동시에 0.1 이하인 경우가 47%뿐이었다. 0.2초 평균이면 모두 통과했다. 이 로그는 50 Hz 표본이라 500 Hz에서 평균 시간을 다시 확인한다. **확인 필요**
- 기립 단계는 충민이 재정비하고 있다(완전 무토크 → 기립 전 정렬 → 기립 → Stand). 준비 자세를 거치지 않는 방식이라 위 단계와 다를 수 있다. 정해지면 이 절과 11.6절을 고친다. **임시(W-12)**

### 11.6 궤적과 IK **제안**

상태 머신이 쓰는 자세는 넷이다. 수치는 Rust `config/robot.rs`의 값이고 출발점으로만 쓴다.

| 자세 | 정의 | Rust의 값 |
|---|---|---|
| 엎드림 | 발 중심이 몸체 원점 아래 일정 높이 | 발 높이 −0.135 m |
| 준비 **임시(W-12)** | 엎드림 높이에서 힙 롤을 바깥으로 벌림 | 벌림 0.1 rad, 이동 속도 0.1 rad/s |
| 기립 | 엎드림에서 발을 수직으로 내림 | 0.25 m 내려 발 높이 −0.385 m |
| 정책 기준 | 모델 규격의 기준각 | 모델마다 다름(12.4절) |

Passive와 Error의 댐핑 kd는 설정값이다. 출발값은 M3에서 MuJoCo로 정한다.

- **대상.** Stand-up, Sit-down, Align·Join의 자세 이동, Return.
- **방식.** 시작과 끝의 속도가 0인 점대점 이동이다. 5차 다항식(최소 저크) 시간 보간을 쓴다. 이동 시간은 관절 속도·가속도 한계에서 계산한다. Rust 제어기는 외부 라이브러리(ruckig)를 썼으나 이 용도에는 필요하지 않다.
- **기립의 출발점.** 무토크로 엎드린 실측각에서 시작한다. 이 값은 운용 한계 밖일 수 있고, 그 이유만으로 고장으로 보지 않는다(FSM-18). 첫 목표는 실측각 그대로이고, 궤적의 도착점만 운용 한계 안에 둔다. 운용 한계 안으로 들어가는 방법은 **임시(W-12)**로, 준비 자세로 가는 궤적이 맡는다.
- **기립과 착석.** 발 위치를 몸체 좌표에서 수직으로 움직이고 IK로 관절각을 구한다. 몸체가 수평을 유지하고 발이 미끄러지지 않는다.
- **IK.** 3자유도 다리의 닫힌 식 해를 쓴다. Rust 제어기는 수치 반복 해법을 썼고 수렴 실패와 결과의 비결정성이 우려됐다. 무릎 모터 고정자가 허벅지 링크에 고정된 구조라 힙 각도 보정항이 필요 없다. 해가 없으면 `IK_FAILED` 고장이다.
- **기구 치수.** `quad_core`는 URDF를 읽지 않는다. 힙 위치, 링크 길이를 `Config`로 받는다. 값이 URDF와 일치하는지는 시험에서 URDF 기반 FK와 대조한다.
- **게인 섞기.** kp는 유연도(1/kp)를 선형으로 옮기고 kd는 선형으로 옮긴다. 처짐이 토크/kp이므로, 목표각과 같은 진행도로 섞으면 평형 자세가 두 끝 사이를 고르게 옮겨 간다. Rust `leg_controller.rs`의 `blended_gains`가 이 방식이다.

### 11.7 Walk에서 정책 출력을 다루는 방식

- 정책은 50 Hz로 목표각을 낸다. 제어 루프는 새 목표가 적용되는 틱에 목표각을 바꾸고 다음 적용까지 유지한다(0차 유지). **제안**
- 500 Hz로 보간하지 않는 이유: 학습 환경에서 목표각은 정책 한 스텝 동안 그대로 유지된다. Rust 제어기에서 가속도 한계를 걸어 부드럽게 만들었을 때 MuJoCo 폐루프 보행이 무너졌다(`MOTION_KNOWN_ISSUES.md` 2번).
- 보간은 설정으로 켤 수 있게만 해 둔다. 기본은 끔이다.

## 12. 정책 (`quad_policy`)

### 12.1 역할

한 번의 호출로 관측 조립, 신경망 실행, 출력 변환을 한다. 이력과 직전 액션은 이 라이브러리가 기억한다.

```cpp
auto policy = quad_policy::load_policy(spec_yaml, package_dir, &error);   // 비실시간. 파일 읽기, 해시·차원 검증, 워밍업
policy->reset();                              // 다음 step()의 표본으로 이력을 채운다 (A 단계 구현, 2026-12-18)
auto out = policy->step(sample);              // 정책 한 스텝
```

### 12.2 제어 틱에 묶기 **제안**

Rust 제어기의 정책 스레드는 자기 시계로 50 Hz를 돌았다. 새 구조에서는 제어 루프가 박자를 준다.

- 정책이 필요한 상태에서 틱 번호가 10의 배수이면 `quad_core`가 `PolicyRequest`를 낸다.
- `quad_controller`가 요청을 정책 스레드에 넘기고 깨운다.
- 결과는 요청 틱 + D 틱에 적용한다. D는 설정값(`policy_apply_delay_ticks`)이다.
- 적용 틱까지 결과가 오지 않으면 기한 초과로 세고, 직전 목표를 유지한다. 연속되면 안전 감시가 반응한다.
- D의 값은 대상 제어보드에서 추론 시간의 분포를 재서 정한다. 개발 PC와 Jetson에서 잰 값은 근거로 쓰지 않는다(POL-16).

이렇게 하면 관측이 항상 제어 틱의 값으로 만들어지고, 관측에서 적용까지의 지연이 일정하다. 시뮬레이션과 실기체의 타이밍도 같아진다.

시험과 결정적 재현을 위해 스레드 없이 같은 틱에서 바로 실행하는 방식도 둔다.

### 12.3 moe 계열의 입출력 규격

아래는 Rust `physical_ai`에서 확인한 내용이고, 쓸 모델 s92d의 값과 같다(요구사항 문서 "정책 모델 규격"). 수치는 모델마다 다르므로 코드에 쓰지 않고 모델 규격 파일(12.4절)에서 읽는다.

**관측.** 한 스텝 45개, 이력 10스텝, 합 450개.

| 항목 | 크기 | 배율 | 비고 |
|---|---|---|---|
| 몸체 각속도 | 3 | 0.25 | 몸체 좌표 |
| 중력 방향 | 3 | 1 | 몸체 좌표로 돌린 `[0, 0, −1]` |
| 속도 명령 | 3 | 1 | vx, vy, wz |
| 관절각 | 12 | 1 | 실제각 − 기준각 |
| 관절 속도 | 12 | 0.05 | |
| 직전 액션 | 12 | 1 | |

- **배치.** 항목이 바깥, 스텝이 안쪽이다. 각속도 10스텝, 중력 10스텝, … 순서로 이어 붙인다. 스텝을 바깥에 두어도 길이는 450으로 같아서 길이 검사로는 잡히지 않는다. 단위 시험으로 고정한다.
- **전처리.** 먼저 ±100으로 자르고 배율을 곱한다. 속도 명령은 전후·좌우 성분의 크기가 0.15 m/s 이하이면 두 성분을 0으로 한다(요 명령은 유지).
- **속도 명령 준비.** 범위 제한과 변화율 제한을 거친 값을 정책에 준다. 한계는 vx ±0.6, vy ±0.4 m/s, wz ±40°/s, 가속 0.66 / 0.33 m/s², 1.5 rad/s², 감속은 2배 허용이다.
- **변화율 제한기.** `control_toolbox::RateLimiter`를 축마다 하나씩 쓴다(CMD-06). **확정** 감속 2배는 비대칭 한계로 표현한다. 시간 초과, 비활성, 비유한값 처리는 `quad_core`에 두고 제한기에 넣기 전에 목표를 0으로 만든다. RateLimiter는 비유한값을 그대로 통과시키기 때문이다.
- 부호가 바뀔 때의 거동이 예전 자체 구현과 다르다. 0을 지날 때까지는 감속 한계, 그 뒤로는 가속 한계를 쓴다. 학습 때 쓴 명령 램프와 맞는지 M5에서 확인한다. **확인 필요**

**출력.** 액션 12개.

```
목표각 = 기준각 + 0.25 × 액션      (그 뒤 정책용 관절 한계로 자른다)
게인   = 모델의 고정값
```

- 기준각이 세 곳(정렬 자세, 액션 기준, 관측 기준)에서 같아야 한다. 관측 기준이 어긋나면 정책이 바로 무너진다.
- 정책용 관절 한계는 학습 중 적용된 값이라 넓히면 안 된다.

### 12.4 모델 규격 파일 **제안**

모델 파일 옆에 YAML 하나를 둔다. 새 모델을 받으면 파일 둘만 바꾼다.

쓸 모델은 MoE-CTS **s92d**(model_65206)다(POL-01). **확정** 아래 수치와 `joint_limits`, `gains`의 값은 요구사항 문서의 "정책 모델 규격 (s92d)" 표에 있다.

```yaml
name: moe_s92d_65206
model_file: policy.onnx
sha256: "5848251e4ead47ab145cea29ef0352aafd0475a7c69efea68c5e2576644d259e"
policy_period_ticks: 10
history_length: 10
observation:
  clip: 100.0
  angular_velocity_scale: 0.25
  joint_velocity_scale: 0.05
  command_deadzone_xy: 0.15
action:
  scale: 0.25
  clip: 100.0
default_pose:   [0.0, -0.6, 0.3,  0.0, 0.6, -0.3,  0.0, -0.6, 0.3,  0.0, 0.6, -0.3]
joint_limits:   # [하한, 상한] × 12
gains:          # [kp, kd] × 12
command_limits: { vx: 0.6, vy: 0.4, wz: 0.6981 }   # S119d 기준
```

- ONNX 파일은 `models/s92d_65206/policy.onnx`다. s92d 패키지(`s92d_model_65206_20261207.zip`)의 파일과 해시가 같은 것을 확인했다(2026-12-17).
- 해시나 차원이 규격과 다르면 설정이 실패한다. 프로세스는 죽지 않고 오류를 알린다(POL-13).

### 12.5 추론 엔진

ONNX Runtime을 쓴다. **확정** 엔진은 갈아 끼울 수 있는 인터페이스 뒤에 둔다.

| 안 | 얻는 것 | 잃는 것 | 결과 |
|---|---|---|---|
| ONNX Runtime | 가볍다. CPU, GPU, ARM을 모두 지원한다 | `.pt`를 `.onnx`로 바꾸는 단계가 생긴다 | **채택** |
| LibTorch(CPU) | 받은 `.pt`를 변환 없이 읽는다 | 약 256 MB로 크고 pip 휠 경로에 묶인다 | 기각 |
| 고정 그래프 직접 구현(Rust의 QMOE 방식) | 의존이 없고 가볍다 | 모델 구조가 바뀌면 코드와 변환 도구를 고쳐야 한다 | 기각 |

### 12.6 검증

- 정답 자료(조립된 입력과 기대 출력)로 신경망 출력과 전체 경로(관측 → 목표각)를 대조한다. 정답은 s92d 패키지의 `inference_reference.json`(관측 8개와 기대 액션)이다.
- 관측 배치 순서를 못 박는 단위 시험을 둔다.

## 13. `quad_controller`

`controller_interface::ControllerInterface`를 구현하는 플러그인이다. 얇게 유지한다.

| 단계 | 하는 일 |
|---|---|
| 설정 | 파라미터에서 `quad_core::Config`를 만든다. 모델 규격을 읽고 정책을 준비한다. 적재한 모델의 경로와 해시를 로그와 `/diagnostics`에 낸다(POL-14. 아직 없다, ACCEPTANCE 1절에서 뒤로 미룸). 구독·서비스·발행기를 만든다 |
| 활성화 | 실시간 설정(우선순위, 메모리 잠금)이 실패했으면 활성화하지 않고 오류를 알린다(RT-02. 지금 코드는 이 확인을 하지 않는다 (A 단계 구현, 2026-12-18)). 상태·명령 인터페이스를 잡는다. 이전 실행의 요청, 버퍼, 정책 결과를 비운다. 정책 스레드를 시작한다. `quad_core`를 새로 만들어 Init에서 시작한다. 그래서 Error에서 비활성화했다가 다시 활성화하면 T-14의 해제 요청과 정지 판정 없이 Init으로 가고, 마지막 정지 사유(`last_stop`)도 지워진다. 활성화마다 Init 검사를 다시 하는 FSM-19의 설계대로이고, 이 길에서 kp는 내내 0이다(Error의 댐핑 → 비활성화의 댐핑 → Init의 댐핑. `quad_controller.cpp:217`, `243`) (A 단계 구현, 2026-12-18) |
| `update()` | ① 상태 인터페이스와 버퍼에서 `TickInput`을 만든다 ② `tick()` ③ 명령 인터페이스에 쓴다 ④ 정책 요청을 넘기고 깨운다(코드는 ④를 ③보다 먼저 한다: `quad_controller.cpp:355`, `359-366`) ⑤ 정해진 주기로 `/quad_state`, `/quad_debug`를 실시간 발행기로 낸다. `/diagnostics`는 `update()`가 최신값 칸에 요약을 쓰고, 1 Hz 벽시계 타이머가 실행기 스레드에서 읽어 낸다(`quad_controller.cpp:176-179`, `371-404`) (A 단계 구현, 2026-12-18) |
| 비활성화 | 정책 스레드를 멈춘다. 명령을 댐핑으로 둔다(코드는 댐핑을 먼저 쓰고 정책 스레드를 멈춘다: `quad_controller.cpp:238-248`) (A 단계 구현, 2026-12-18) |

- `update()` 안의 규칙은 `quad_core`와 같다. 할당, 잠금 대기, 로그 출력(실시간 안전하지 않은 것)을 하지 않는다.
- `/cmd_vel`과 모드 요청은 비실시간 콜백에서 실시간 버퍼에 쓴다. 단조 시계로 잰 수신 시각을 같이 넣어 나이를 계산한다.
- 명령 인터페이스 이름의 접두어를 파라미터로 받는다. 실기체에서는 하드웨어의 인터페이스를 직접 잡고, 시뮬레이션에서는 15절의 변환 컨트롤러를 거친다.
- 500 Hz 루프의 주기와 실행 시간은 controller manager가 `/diagnostics`로 낸다. 루프 초과 여부는 `update()`의 `period` 인자로 판단한다.
- 주기를 놓쳐도 놓친 만큼 몰아서 실행하지 않는다(RT-08). controller manager가 그렇게 동작하는지는 M4에서 본다. **확인 필요**
- **rms 토크 경고**(SAF-28). 관절별 측정 토크의 rms가 정격 토크(힙 롤 20, 힙 피치·무릎 40 N·m)를 넘으면 `/diagnostics` 경고를 낸다. 고장이 아니고, 순간 토크를 정격으로 자르지도 않는다. **확정** rms 계산 구간과, 멈춰 있을 때의 정격(13 / 28.5 N·m)을 따로 쓸지는 **임시(W-15)**다.

## 14. `quad_hardware` (실기체)

`hardware_interface::SystemInterface`를 구현한다. 12개 관절과 IMU를 한 플러그인이 맡는다.

### 14.1 수명주기

| 단계 | 하는 일 |
|---|---|
| 초기화 | URDF의 파라미터에서 관절별 버스 이름, 모터 id, 모터 종류를 읽는다 |
| 설정 | 이전 실행에서 남은 자기 스레드, 소켓, 버퍼를 정리하고 새로 만든다. SocketCAN 소켓 4개를 기다리지 않는 방식으로 연다. 다른 프로세스가 버스를 쓰는지 확인한다(아래 기동 검사). 모터마다 끄기(유형 4) → `run_mode`를 운전 제어로 쓰기 → 피드백의 고장 비트 확인 순서로 초기화한다. `canTimeout`을 읽어 확인한다(14.5절). IMU 시리얼을 열고 수신 스레드를 시작한다 |
| 활성화 | 아래 기동 검사를 한다. 첫 명령을 댐핑(kp 0)으로 두고 목표각을 실측 관절각으로 덮어쓴다. 모터 12개를 켠다(유형 3). 모드가 Motor이고 고장이 0인지 확인한다. 아니면 활성화가 실패한다 |
| `read()` | 14.2절 |
| `write()` | 14.3절 |
| 비활성화 | 댐핑 명령을 보낸 뒤 모터를 끈다(유형 4) |
| 오류 | 댐핑 명령과 끄기 명령을 보내고 소켓을 닫는다 |

**기동 검사.** 하나라도 걸리면 활성화하지 않고, 어느 모터인지(id, 다리, 관절)를 로그와 `/diagnostics`로 알린다.

| 검사 | 처리 |
|---|---|
| 다른 프로세스가 모터 CAN 버스를 쓰고 있는가 | 쓰고 있으면 기동을 거부하고 프로세스 이름을 알린다. **그 프로세스를 끄지 않는다**(HW-20) **확정** |
| 모터 12개가 모두 응답하는가 | 일부만 준비되면 실패. 이미 켠 모터가 있으면 끄고 끝낸다(HW-10) |
| 고장 상태로 남은 모터가 있는가 | 고장 값과 이름을 알린다. 자동으로 해제하지 않는다(HW-12) **확정** |
| 관절각이 기계 한계 안인가 | 한계값은 2026-12-21에 정했다(요구사항 문서 "보정값"의 "기계 관절 한계"). 플러그인의 이 검사는 아직 구현하지 않았다(HW-13) |
| `canTimeout`이 켜져 있고 기준과 같은가 | 14.5절 **임시(W-3)** |

- 여기까지가 Init의 준비 단계다. 활성화가 끝나면 `quad_core`의 Init 상태가 안전검사를 이어받는다(11.5절). `/quad_state`에는 그때부터 Init이 보이고, 준비 단계의 실패는 로그와 `/diagnostics`로만 나간다.
- 다른 프로세스를 찾는 방법은 **제안**이다. 모터에 무언가를 보내기 전에 버스를 잠깐 들어, 내가 보내지 않은 호스트 명령이 있는지 본다. 이름은 `/proc`에서 찾는다. 다른 계정의 프로세스 이름까지 읽을 수 있는지는 **확인 필요**다. 이름을 못 찾아도 기동은 거부한다.
- 제어기에는 영점과 방향 부호의 보정이 없다. 모터의 기계 영점을 그대로 관절각으로 쓴다. 부호는 요구사항 문서의 값이고 URDF의 관절 축과 같다. **확정**(2026-12-21, 동완. W-8 해결. 근거: Rust 제어기가 같은 URDF와 같은 방식으로 실기체를 걸렸다)
- 설정과 활성화는 실시간이 아니므로 응답을 기다려도 된다. 재시도와 제한 시간을 둔다. Rust `can/policy.rs`는 연결 재시도 3회, 모터 초기화 제한 20초를 썼다.
- 네 다리는 하나의 안전 단위다. 일부 다리만 준비된 상태로 활성화하지 않는다.
- 구현(2026-12-21, `quad_system.cpp`). 가상 CAN 시험만 통과했고 실기체에서는 확인하지 않았다.
  - 기동 검사는 설정에서 한다. 아무것도 보내기 전에 0.3초 듣는다. 그다음 모터마다 정지 → `run_mode` 쓰기 → 고장·모드 확인 → `canTimeout` 읽기 순서다. 기준이 되는 `canTimeout` 값은 URDF 파라미터 `can_timeout`이고 기본값이 없다.
  - 활성화는 정지(유형 4)를 한 번 더 보내 지금의 응답·고장·모드를 다시 확인한다. 그다음 모터마다 댐핑(kp 0) → enable → 10 ms → 댐핑 순서로 켜고, 마지막 댐핑의 응답으로 모드와 고장을 확인한다. enable 전에 댐핑을 먼저 보내는 까닭은 모터에 이전 실행의 운전 명령이 남아 있을 수 있어서다.
  - 요청 하나의 응답은 100 ms까지 기다리고 3번까지 보낸다. enable은 1번만 보낸다.
  - 설정이 실패하면 버스를 닫고 끝낸다. 활성화가 실패하면 모든 모터에 댐핑 뒤 정지를 보낸다. 다시 하려면 다시 설정해야 한다.
- 활성화 때 kp 0으로 시작하므로 토크가 켜지는 순간 관절이 튀지 않는다. 목표를 실제값에 맞추는 일은 `quad_core`가 Passive를 떠날 때도 한다.

### 14.2 `read()`

- 각 소켓에 도착해 있는 프레임을 꺼낸다. 없으면 바로 돌아온다. 한 틱에 버스당 32개까지만 꺼낸다(1 Mbit/s에서 한 틱에 버스가 나르는 프레임은 약 15개다. 프레임이 쏟아져도 틱이 길어지지 않게 한다).
- 유형 2(피드백) 프레임을 모터 id로 찾아 관절의 상태 인터페이스를 갱신하고 그 관절의 `age`를 0으로 한다.
- 이번 틱에 피드백이 없던 관절은 `age`를 1 올린다.
- 유형 21(고장 보고) 프레임은 고장 비트와 경고 비트를 나눈다. 고장 비트는 `fault` 상태로, 경고 비트는 `/diagnostics`의 경고로 낸다(HW-08).
- 수신 오류가 나면 그 버스의 `fault` 상태를 1로 한다. 같은 틱의 `update()`가 본다.
- IMU는 수신 스레드의 최신값 버퍼에서 복사하고 나이를 계산한다.
- 피드백은 명령에 대한 응답으로 온다. 그래서 `read()`가 보는 값은 직전 틱 `write()`의 응답이고, 지연은 한 틱으로 일정하다.
- 피드백에는 시각과 순번이 없다. 수신 시각은 호스트가 붙인다. 커널의 수신 시각을 쓸 수 있는지는 구현에서 판단한다.

### 14.3 `write()`

- 관절마다 명령 5개(목표각, 목표 속도, 전향값, kp, kd)를 검증한다. 비유한값이거나 통신 범위를 넘으면 그 틱의 명령을 댐핑으로 바꾸고 오류 횟수를 올린다.
- 유형 1(운전 제어) 프레임으로 만들어 보낸다. 응답을 기다리지 않는다.
- 송신이 실패하면(송신 버퍼가 찬 경우 포함) 그 버스의 `fault` 상태를 1로 하고 횟수를 센다. 나머지 버스에는 계속 보낸다(14.7절).

### 14.4 RobStride 프로토콜 요약

출처는 `rust/docs/MOTOR_SPEC_RS03_RS04.md`(제조사 매뉴얼 정리)다. 구현 때 그 문서를 직접 본다.

- CAN 2.0, 29비트 확장 프레임, 데이터 8바이트. ID의 bit 28~24가 통신 유형, bit 23~8이 데이터 영역, bit 7~0이 목적지다.
- **유형 1 명령.** ID bit 23~8에 토크 전향값, 데이터에 목표각, 목표 속도, Kp, Kd를 16비트씩 싣는다. 상위 바이트가 먼저다.
- **유형 2 피드백.** ID에 모터 id, 고장 표시 6비트, 모드 2비트. 데이터에 현재 각, 각속도, 토크, 온도(°C × 10).
- **값 변환.** 아래 범위를 0~65535에 선형으로 싣는다.

| 값 | RS03 | RS04 |
|---|---|---|
| 위치 | ±12.57 rad | 같음 |
| 속도 | ±20 rad/s | ±15 rad/s |
| 토크 | ±60 N·m | ±120 N·m |
| Kp | 0~5000 | 같음 |
| Kd | 0~100 | 같음 |

- 유형 3 구동 시작, 유형 4 정지, 유형 17 파라미터 읽기, 유형 18 파라미터 쓰기, 유형 21 고장 보고. 호스트 id는 0xFD다.
- **보내는 것을 제한한다**(HW-09). 유형 1, 유형 3, 유형 4(고장 해제 없이), 유형 18의 `run_mode`, 유형 17의 `canTimeout` 읽기만 보낸다. 영점 설정, 파라미터 저장, id·비트레이트 변경, 고장 해제(유형 4의 `Byte0 = 1`)는 보내지 않는다.
- RS04 무릎 모터 4개가 경고 `0x20000000`을 계속 보낸다. 뜻은 매뉴얼에 없다. 고장으로 보지 않고, 반복되면 묶어서 낸다(HW-19). **임시(W-9)**
- 피드백의 위치는 ±4π 안에서 돈다.

### 14.5 모터의 통신 두절 보호

- 파라미터 `canTimeout`(0x7028)이 0이 아니면 그 시간 동안 명령이 없을 때 모터가 Reset 모드로 간다. 20000이 1초다. 매뉴얼의 기본값은 0(꺼짐)이다. 2026-12-21에 실기체에서 읽은 값은 12개 모두 20000(1초)이고, 모터에 저장된 값이다.
- **반드시 켜져 있어야 한다**(SAF-26). **확정** 제어보드나 프로세스가 멈췄을 때, 그리고 버스가 끊겼을 때 그 모터를 멈추는 유일한 수단이다.
- 설정 단계에서 12개의 값을 읽는다. 꺼져 있거나 기준과 다르면 활성화하지 않고 어느 모터인지 알린다. 플러그인이 값을 쓰지는 않는다.
- 기준값은 20000(1초)이다. **확정**(2026-12-21, 동완. W-3 해결) URDF 파라미터 `can_timeout`으로 준다.
- Reset 모드에서 로봇이 어떻게 내려앉는지는 M6에서 확인한다. **확인 필요**

### 14.6 IMU

- iAHRS의 동기 ASCII 출력을 받는다. 921 600 baud, 250 Hz. 접속할 때 출력 항목과 주기를 설정하는 명령을 보낸다(`rust/src/imu/README.md`). 실행 중 설정만 바꾸고, 플래시 저장, 보레이트, 필터, 보정 같은 영구 설정은 바꾸지 않는다(IMU-03).
- 형식이 틀린 레코드는 버리고 센다. 받은 표본, 누락, 잘못된 레코드 수를 `/diagnostics`로 낸다(IMU-04, 07).
- 끊기면 수신 스레드가 다시 연결을 시도한다. 프로세스는 죽지 않고, 같은 실패 로그를 반복하지 않는다(IMU-06).
- IMU는 `base_link`와 축이 같고 [0, 0, −0.055] m에 장착됐다고 가정한다. **임시(W-11)** 이 가정과 사원수 성분 순서(wxyz)는 실기체를 기울여 봐야 확인된다. 수평에서는 순서가 틀려도 드러나지 않는다.
- 중력 방향 벡터는 `quad_core`가 자세 사원수에서 계산한다. 부호 규약: 수평에서 `[0, 0, −1]`, 코를 내리면 x 성분이 양수, 오른쪽을 내리면 y 성분이 음수.

### 14.7 고장을 알리는 방식

- `read()`와 `write()`가 오류를 반환하는 것은 플러그인 전체가 계속할 수 없는 경우뿐이다. 이때 controller manager가 하드웨어를 비활성화하고 모터가 꺼진다. 버스 하나의 오류는 여기에 들지 않는다.
- 피드백 끊김, 모터 고장, 모드 이탈, 버스 오류는 상태 인터페이스(`age`, `fault`, `mode`, 버스의 `fault`)로 올리고 `quad_core`의 안전 감시가 판단한다.
- 버스별 송신 실패 횟수, 수신 프레임 수, 잘못된 프레임 수, 마지막 OS 오류를 `/diagnostics`로 낸다.

**CAN 버스가 끊겼을 때** **임시(W-13)**. Jetson에서 실제 끊김을 잰 뒤 확정한다.

1. `quad_core`가 `CAN_BUS_ERROR`로 로봇 전체를 Error로 보낸다. 수신 오류는 같은 틱에, 송신 오류는 `update()` 뒤에 나므로 다음 틱(2 ms 뒤)에 반영된다.
2. 살아 있는 버스의 모터는 켠 채 댐핑 명령을 계속 받는다.
3. 끊긴 버스의 모터는 `canTimeout`으로 멈춘다(14.5절).
4. 끊긴 버스가 다시 살아나면 플러그인이 그 버스의 모터에 끄기 명령(유형 4)을 보낸다. 그 모터는 Motor 모드가 아니므로 `MOTOR_NOT_RUNNING`이 남고, 다시 쓰려면 하드웨어를 다시 활성화해야 한다.

## 15. MuJoCo (`quad_sim`)

- 하드웨어 플러그인은 `mujoco_ros2_control/MujocoSystemInterface`이고, `mujoco_model` 파라미터로 MJCF 장면 파일을 준다. 이 패키지가 제공하는 `ros2_control_node`를 쓰고 `use_sim_time`을 켠다.
- MJCF는 URDF에서 만든다. 패키지의 URDF → MJCF 변환기는 실험 단계라고 문서에 적혀 있다. 기존 `sim2sim-mujoco` 저장소에 이 로봇의 MJCF가 있으면 참고한다.
- 실행 인자 하나(`use_sim`)로 실기체와 MuJoCo를 고른다. 컨트롤러와 설정은 같다. **확정**(PPT)

### kp·kd 명령의 처리

실기체에서는 PD가 모터 안에서 돈다. `mujoco_ros2_control` 0.1.4는 명령으로 `position`, `velocity`, `effort`만 받고 kp·kd는 무시한다(`docs/notes/env-check.md` Q2).

- `quad_sim`에 연결형 컨트롤러 `MitToEffortController`를 둔다. 관절마다 목표각, 목표 속도, 전향값, kp, kd를 참조 인터페이스로 받고, 10절의 제어식으로 토크를 계산해 MuJoCo의 `effort` 명령에 쓴다. `quad_controller`는 접두어 파라미터만 바꿔 이 컨트롤러에 연결한다.
- PD가 물리 스텝마다 돌지 않고 500 Hz로만 돈다. MuJoCo의 기립과 보행에서는 문제가 없었다. 실기체와 거동이 크게 다르면 MuJoCo 플러그인을 바깥에서 확장하거나 자체 하드웨어 플러그인을 검토한다.

### 시뮬레이션에 없는 상태

온도, 고장, 모드, 나이, 버스 오류는 MuJoCo에 없다. `quad_controller`가 정상값(온도 0, 고장 0, 모드 2, 나이 0, 버스 오류 0)으로 채운다(SIM-06).

### 시뮬레이션의 한계

- 기존 MuJoCo 모드는 명령 하나에 한 주기만큼만 적분해서 같은 설정이면 항상 같은 결과가 나왔다. `mujoco_ros2_control`은 물리와 제어 틱이 한 스텝씩 맞물려 돌지 않는다. 그래서 실행마다 결과가 조금 다르다.
- 결정적 재현이 필요한 시험은 `quad_core` 단위 시험으로 한다. MuJoCo는 폐루프 거동을 보는 용도다.

## 16. `quad_power_bridge`

- 제어 프로세스와 분리된 일반 ROS 2 노드다. 500 Hz 루프와 무관하고 1 Hz 수준으로 돈다. **확정**(PPT)
- `can6`의 전원보드에서 배터리 전압, 모터 전압, 온도, 분기 전류, 출력 상태, 오류 비트를 읽는다. 읽기만 하고 출력 변경이나 설정 쓰기 명령은 보내지 않는다. 요청 사이는 50 ms 이상 띄운다.
- 배터리 전압과 잔량은 `/battery_state`로, 거기에 담을 수 없는 값(모터 전압, 분기 전류, 출력 상태)은 `/power_status`로 낸다. 오류 비트는 정의된 것과 미정의인 것을 나눠 `/diagnostics`로 낸다(PWR-07).
- 잔량(%)은 전원보드 전압을 몇 초 평균한 뒤 환산표로 구한다. **확정** 환산표는 아직 없다. **임시(W-10)**
- `can6`의 비트레이트가 941 176 bit/s가 아니면 조회하지 않고 오류를 알린다. 인터페이스 설정은 바꾸지 않는다(PWR-08). 누가 설정하는지는 **임시(W-4)**다.
- 통신이 실패해도 모터 제어에 영향이 없다. 값이 낡았거나 받은 적이 없으면 무효로 표시한다(PWR-06).
- 전원 값은 관측용이다. 모터 제어나 안전 정지에 연결하지 않는다.
- 프로토콜과 실패 처리는 `rust/docs/POWERBOARD.md`, `powerboard_test/`를 참고한다.
- 우선순위가 낮다. 보행이 된 뒤에 만든다.

## 17. bringup과 실시간 설정

`quad_bringup`이 launch 파일과 YAML을 가진다.

| launch | 띄우는 것 |
|---|---|
| `robot.launch.py` | `robot_state_publisher`, `ros2_control_node`(실기체 플러그인), `joint_state_broadcaster`, `imu_sensor_broadcaster`, `quad_controller`, `quad_power_bridge` |
| `sim.launch.py` | 위와 같되 MuJoCo 플러그인과 그 패키지의 `ros2_control_node`, `MitToEffortController`. `quad_power_bridge`는 띄우지 않는다 |

controller manager 설정의 출발점(**제안**. M4에서 조정). 코어 번호는 보드마다 다르므로 보드별 설정 파일에 둔다(RT-01).

```yaml
controller_manager:
  ros__parameters:
    update_rate: 500
    thread_priority: 90
    cpu_affinity: [1]      # 예시. 대상 제어보드에서 정한다
    lock_memory: true
```

- 우선순위나 메모리 잠금 설정이 실패하면 제어를 활성화하지 않고 오류를 알린다(RT-02).
- 제어보드의 다른 프로세스가 실시간 루프의 코어를 쓰지 않게 한다. 방법(커널 인자로 코어 격리, 또는 launch에서 코어 지정)은 M4에서 측정하며 정한다.
- USB-CAN 인터럽트가 처리되는 코어도 함께 본다.

## 18. 구현 순서와 완료 기준

각 마일스톤은 독립된 구현 계획 하나의 크기다. 순서대로 진행하되 M4는 M2·M3와 병행할 수 있다. M4는 설계의 가장 큰 불확실성(2 ms 예산)을 다루므로 미루지 않는다.

| 번호 | 내용 | 완료 기준 |
|---|---|---|
| M0 | 환경과 뼈대. Dockerfile, 워크스페이스, 빈 패키지 9개 | 컨테이너와 대상 제어보드에서 `colcon build`, `colcon test` 통과 |
| M1 | `quad_msgs`, `quad_description`. 메시지·서비스 정의, URDF에 `<ros2_control>` 태그 | 가짜 하드웨어(`mock_components`)로 띄웠을 때 관절 12개의 상태·명령 인터페이스가 10절과 같게 나열됨. `/joint_states`와 `/tf` 발행 |
| M2 | `quad_core`. 타입, 안전 감시, 상태 머신, 궤적, IK, 합성 | 아래 "M2 시험 목록" 전부 통과. `tick()`에서 할당이 없음을 확인 |
| M3 | MuJoCo 기립. `quad_controller`, `quad_sim` | MuJoCo에서 Init → Passive → Stand → Passive를 서비스 호출로 수행. 15절의 kp·kd 확인 항목 결론을 이 문서에 기록 |
| M4 | CAN 실측. `quad_hardware`의 `read()`·`write()` | 대상 제어보드에서, 그 보드에서 함께 도는 프로세스를 켠 상태로 10분 측정. `read`+`write` 시간과 전체 루프 시간의 중앙값, 99백분위, 최대값, 관절별 피드백 누락률 표를 이 문서에 기록. 4.2절의 대안으로 갈지 결정. 합격 기준 수치는 아직 없다 **임시(W-7)** |
| M5 | 정책. `quad_policy`(ONNX Runtime, s92d), 틱 묶기, Align·Join, Walk, Return | 정답 자료 대조 통과. MuJoCo에서 기립 → 보행 → 복귀 → 착석. 대상 제어보드에서 추론 시간 분포를 재고 D 값을 정함. |
| CAL-01 | 기계 한계 측정 도구. 모터 토크를 끈 채 사람이 관절을 움직이고 Enter를 누르면 12개 관절각을 기록한다. 토크 명령을 보내지 않는다 | 관절마다 기계 한계의 양 끝을 재서 W-1을 확정. M6보다 먼저 한다 |
| M6 | 실기체 기립. 수명주기, 기동 검사, 모터 초기화, IMU | 로봇을 매단 상태에서 Passive ↔ Stand. 다른 프로세스가 CAN을 쓸 때 기동 거부 확인. 고장 주입(CAN 케이블 분리, IMU 분리)에서 Error로 가는 것과 14.7절의 버스 끊김 처리 확인. W-1, W-3이 정해져 있어야 한다 |
| M7 | 실기체 보행 | 평지에서 `/cmd_vel`로 보행. 소프트 정지 확인 |
| M8 | 전원 브리지 | 전원보드 값이 `/battery_state`, `/power_status`, `/diagnostics`로 나감. 통신을 끊어도 제어에 영향 없음 |

### M2 시험 목록

- 전이표의 모든 행을 한 번씩 지난다.
- 11.4절의 고장을 하나씩 주입하면 어느 상태에서든 다음 틱에 Error가 된다.
- Error에서는 조건이 맞기 전에 해제 요청이 무시된다.
- Passive와 Error를 떠날 때 첫 목표각이 실제 관절각과 같다.
- 전이 구간 내내 목표각과 게인이 연속이다(틱 사이 변화가 한계 이하).
- 출력에 비유한값이 나오지 않는다. 비유한값을 내는 가짜 정책을 끼워 확인한다.
- 정책 결과가 오지 않으면 직전 목표를 유지하고, 연속되면 Error가 된다.
- `/cmd_vel` 나이가 500 ms를 넘으면 정책에 주는 속도 명령이 0이다.
- IK와 FK를 왕복하면 원래 값이 나온다. FK가 URDF 기반 계산과 일치한다.
- 같은 입력열을 두 번 넣으면 출력열이 비트 단위로 같다.
- 엎드린 실측 자세(무릎 1.91~1.98 rad)에서 Passive가 고장 없이 유지되고, 기립의 첫 목표가 실측각과 같다.
- 버스 하나의 오류를 주입하면 Error가 되고 출력은 댐핑이다.
- 한계를 넘은 관절 속도가 10틱 이어질 때만 고장이다. Align·Join 합류 중과 Walk에서는 고장이 아니고, 그 뒤 다시 보는 첫 틱부터 새로 센다.
- 걷는 중 목표가 Stand로 바뀌면 속도 명령이 0인 채 0.5초가 지난 뒤 Return으로 간다.
- 관절 속도에 실측 크기의 잡음(표준편차 0.08 rad/s)이 있어도 멈춘 로봇의 Error를 해제할 수 있다.
- 아홉 상태 각각에서 고장과 소프트 정지가 Error로 간다.
- Init은 조건이 하나라도 빠지면 Passive로 가지 않고, 제한 시간이 지나면 `INIT_TIMEOUT`으로 Error가 된다. Init 동안 출력은 댐핑이고 소프트 정지 외 요청은 거절된다.
- Error를 해제하면 Init을 거쳐 Passive로 간다. 안전검사 조건이 빠져 있으면 Passive에 닿지 않는다.

## 19. 기존 코드 참고 목록

Rust 코드는 읽기만 한다. 복사하지 않고, Rust와의 호환 계층도 두지 않는다(DEV-09). **확정** 무엇을 참고할지는 동완이 정한다. "의견"은 이 문서의 제안이고 "채택"은 동완이 채운다.

| 대상 | 위치 | 참고할 내용 | 의견 | 채택 |
|---|---|---|---|---|
| RobStride 프레임 | `rust/src/can/protocol.rs`, `docs/MOTOR_SPEC_RS03_RS04.md` | ID 구성, 값 변환, 고장 해석 | 규격은 그대로 따른다 | |
| 모터 초기화 순서 | `rust/src/can/motor_init.rs`, `docs/CAN_STATE_MACHINE.md` | 탐색, 모드 설정, 위치 읽기, 구동 시작, 확인 | 순서를 따르고 수명주기 단계에 맞춘다 | |
| 재시도·제한 시간 | `rust/src/can/policy.rs` | 연결 재시도, 초기화 제한, 주기 건전성 기준 | 출발값으로 쓴다 | |
| SocketCAN 설정 | `rust/src/can/socketcan_*.rs`, `config/` | 기다리지 않는 소켓, udev, systemd | 대상 보드에 udev 규칙과 서비스를 새로 둔다. `can6` 비트레이트에 주의 | |
| iAHRS 수신 | `rust/src/imu/` | 접속 명령, 줄 파싱, 중력 방향 계산, 부호 규약 | 규격과 부호 규약을 따른다. 속도 추정은 가져오지 않는다 | |
| 기립·착석 수치 | `rust/src/config/robot.rs` | 엎드림 발 높이 −0.135 m, 기립 거리 0.25 m, 힙 롤 벌림 0.1 rad, 속도·가속도 한계, 기립 게인 | 출발값으로 쓰고 MuJoCo에서 다시 맞춘다 | |
| 정렬·합류·복귀 | `rust/src/motion/leg_controller.rs` | 정렬 속도 0.5 rad/s, 합류 1초, 복귀 2초, 게인 섞는 식 | 시간과 섞는 식을 따른다 | |
| 관절 한계 | `rust/src/config/robot.rs` `LEG_JOINT_LIMITS` | 다리별 한계 | 운용 한계는 URDF, 기계 한계는 CAL-01 실측을 쓴다. 대조만 한다 | |
| 정책 규격 | `rust/src/physical_ai/`, `rust/src/config/physical_ai.rs`, `policy_runtime/REQUIREMENTS.md` | 관측 배치, 배율, 명령 제한, 만료 시간 | 12절에 반영했다 | |
| 정책 대조 자료 | `rust/tests/physical_ai/fixtures/moe.json` | 관측·액션·목표각의 기대값 | 형식만 참고한다. 시험에는 s92d 패키지의 자료를 쓴다 | |
| 과부하 추정 | `rust/src/can/overload.rs` | 토크 이력으로 보호 누적을 추정 | 1차 목표 범위 밖 | |
| 전원보드 | `rust/docs/POWERBOARD.md`, `powerboard_test/` | 프로토콜, 실패 처리 | 16절에서 참고 | |
| 미해결 항목 | `rust/docs/MOTION_KNOWN_ISSUES.md` | 고장 경로 부재, 시계 문제 | 같은 문제를 만들지 않는지 M2 시험으로 확인 | |
| 실기체 시험 절차 | `rust/docs/PHYSICAL_TEST_CHECKLIST.md`, `FIELD_FAULT_LOG.md` | 시험 순서, 과거 고장 기록 | M6·M7에서 참고 | |
| 하드웨어 조사 | `rust/docs/JETSON_HARDWARE.md` | 버스, 장치 이름, USB 구성 | CAN 배치만 3절에 반영했다. 컴퓨터 쪽은 Jetson 한정이다 | |

주의: `feat/policy-module` 브랜치의 제어 주기는 250 Hz이고 `dev`는 500 Hz다. 이 설계는 500 Hz다.

## 20. 열린 항목

### 확인 대기 (임시로 표시한 것)

번호와 내용은 요구사항 문서의 확인 대기 목록을 따른다. 답이 오면 해당 절의 **임시** 표시를 지우고 값을 고친다.

| 번호 | 항목 | 임시값 | 누구에게 | 이 문서의 절 |
|---|---|---|---|---|
| W-1 | 기계 관절 한계 | 시뮬레이션에서만 2026-12-16 설정값(무릎 최대 2.10 rad, 전체는 요구사항 문서의 W-1). 실측 전에는 기동 검사(HW-13)를 실기체에서 켜지 않는다 | 동완(CAL-01 실측) | 11.4, 14.1, 18 |
| W-2 | 피드백 끊김 기준 | 10틱(20 ms) | 충민 | 11.4 |
| W-3 | 모터 `canTimeout` 값 | 없음. 실기체 전에 확인 | 동완(카탈로그), 충민 | 14.1, 14.5, 18 |
| W-4 | `can6` 비트레이트 설정 주체 | 941 176 bit/s | 동완(카탈로그), 충민 | 3, 8, 16 |
| W-5 | (해결) s92d ONNX 파일, 해시, 정답 자료 | — | — | 12.4, 12.6 |
| W-6 | `/cmd_vel` 타입 | `Twist` | 동완 | 9 |
| W-7 | 기울기, 정책 기한, 루프 초과, 500 Hz 합격 기준 | z −0.5, 3회, 5틱. 합격 기준은 없음 | 동완 | 11.4, 18 |
| W-8 | 관절 영점과 방향 부호 | 요구사항 문서의 문서값 | 충민(실기) | 14.1 |
| W-9 | 과열 경고 기준, 무릎 상시 경고의 뜻 | 135 °C, 상시 경고는 무시 | 동완(카탈로그) | 11.4, 14.4 |
| W-10 | 전압 → 잔량 환산표 | 없음 | 동완 | 16 |
| W-11 | IMU 장착 정렬과 위치 | 축 정렬, [0, 0, −0.055] m | 실기 확인 | 14.6 |
| W-12 | 기립 시퀀스 | 게인 올리기 → 준비 자세 → 기립. 착석은 반대 | 충민, 동완 | 11.5, 11.6 |
| W-13 | CAN 버스 끊김 처리 | 14.7절의 순서 | 동완(Jetson 실측) | 11.4, 14.7 |
| W-14 | Init 제한 시간 | 값 미정. 후보 5초(Rust의 IMU 부팅 유예) | 동완 | 11.4 |
| W-15 | rms 토크 경고의 계산 구간, 정지 정격을 따로 쓸지 | 기준은 20 / 40 / 40 N·m. 구간은 없음. 최소 목표 뒤의 마지막 작업으로 미룬다 | 동완 | 13 |
| W-16 | 기립 확인의 각도 차이 기준 | 시뮬레이션에서 잰 처짐의 최댓값 + 0.1 rad | 동완 | 11.4, 11.5 |

### 동완이 정할 것

| 번호 | 항목 | 이 문서의 제안 |
|---|---|---|
| 2 | 운용 한계(URDF)를 지금처럼 좁게 둘지 | 유지 |
| 3 | 문서 언어 | 한국어. Tuan과 공유할 9절은 필요하면 영어로 따로 |

### 구현 전에 확인할 것

| 번호 | 항목 | 확인 시점 |
|---|---|---|
| 1 | 부하 상태에서 CAN 송수신 시간과 최악값 | M4 |
| 2 | 모터가 구동 시작 전에도 유형 1 명령에 응답하는지(M4를 토크 없이 측정할 수 있는지) | M4 |
| 3 | ONNX Runtime을 실시간 프로세스에 넣었을 때 메모리 잠금의 영향, 스레드 수 | M5 |
| 4 | `RateLimiter`의 부호 전환 거동이 학습 때의 명령 램프와 맞는지 | M5 |
| 5 | 주기를 놓쳤을 때 controller manager가 몰아서 실행하는지 | M4 |
| 6 | RobStride용 기존 ros2_control 드라이버가 있는지 | M4 전 |
| 7 | IMU 축 정렬과 사원수 순서 | M6 |
| 8 | 통신 두절 보호가 걸렸을 때 로봇의 거동 | M6 |

## 21. 구현자에게 맡기는 것

- 클래스와 파일의 세부 구성, 내부 이름.
- 궤적 시간 계산의 세부, IK의 닫힌 식 유도.
- 스레드 사이 버퍼의 구체적 구현(`realtime_tools`의 것을 쓸지 직접 둘지).
- 정책 스레드를 깨우는 방법. 실시간 루프에서 불러도 안전한 것이어야 한다.
- 파라미터 선언 방식.
- 시험의 구체적 구성.

이 문서와 다르게 구현하게 되면 해당 절을 고치고 이유를 한 줄 남긴다.

## 참고 자료

- ros2_control controller manager 문서 (Jazzy): https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html
- mujoco_ros2_control 문서 (Jazzy): https://control.ros.org/jazzy/doc/mujoco_ros2_control/doc/index.html
- mujoco_ros2_control 저장소: https://github.com/ros-controls/mujoco_ros2_control
