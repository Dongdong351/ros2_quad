# B 단계 인계: `quad_hardware`를 노트북 + Jetson에서 이어 하기

2026-12-21, 개발 PC(WSL) 세션에서 씀. 노트북 세션은 개발 PC 세션의 메모리를 못 본다. 이 문서와 아래 "읽을 문서"만 보고 이어 한다.

## 지금 상태 (2026-12-21 밤, Jetson 현장 세션이 씀. 새 세션은 여기부터 읽는다)

**목표**: 오늘 밤 안에 ROS 2 제어기로 실제 로봇을 세우고 걸린다. 동완은 12-22부터 1주 휴가다. 그 전에 "Rust 제어기 로봇"을 "ROS 2로 도는 로봇"으로 팀에 넘긴다.

**일하는 방식**(동완이 정함): 구현은 Opus 서브에이전트가 하고 주 세션은 지시·검토·빌드·시험·커밋만 한다. 로봇을 움직이는 일은 반드시 동완과 같이 한다. 비상정지는 Jetson 전원까지 끊는다. 보고할 때 요구사항 번호만 쓰지 않고 뜻을 풀어 쓴다. push는 동완이 한다. git 작성자는 이 저장소에만 `Dongdong351`로 설정했다.

| 된 것 | 근거 |
|---|---|
| `quad_hardware` 플러그인: CAN 입출력, 기동 검사, 켜기·끄기, IMU 수신 | 시험 115개 통과. 가상 CAN과 가상 터미널 |
| 도구: `can_listen`, `can_timeout_read`, `joint_record`, `imu_monitor` | 넷 다 실기체에서 돌렸다 |
| 실기체에서 읽은 것 | 모터 12개 `canTimeout` 20000(1초), 관절 한계, IMU 수신(접속 뒤 약 2~3초에 시작). `b-hardware-map.md` 6~8절 |
| 실기체 분기(`hardware:=real`)와 `robot.launch.py` | 가상 CAN에서 `ros2_control_node`로 확인: 설정, 켜기, Ctrl-C로 끄기, 기동 거부 |
| 작업 공간 전체를 Jetson에서 빌드 | 시험 354개 통과(2026-12-21). `ros-jazzy-onnxruntime-vendor`를 설치했다. `mujoco_ros2_control`은 없다(시뮬레이션은 개발 PC에서) |

| 하는 중 / 다음 | 내용 |
|---|---|
| 된 것(22:40) | `robot.launch.py`의 `controller:=true`. 가상 CAN의 가짜 모터로 Init → Passive → Stand → Walk, 소프트 정지, 오류 해제, Ctrl-C로 끄기를 확인했다. 실시간 우선순위 없이 읽기 33 µs, 쓰기 50 µs, 제어기 15 µs. 정책 추론은 기한을 9번 넘겼다(고장은 아님) |
| 된 것(22:50, 실기체) | **1단계 통과**: `ros2 launch quad_bringup robot.launch.py`를 Mac ssh 창에서 띄웠다. 기동 검사 통과(버스당 9프레임, 재시도 없음), 모터 12개 Reset·고장 0, IMU 수신, 버스 오류 0, 제어 스레드 SCHED_FIFO 90·코어 1, 메모리 잠금 1.7 GB. 로봇은 바닥에 엎드려 있다(FL [−0.210, −1.143, 1.964]) |
| 된 것(22:55, 실기체) | **2단계 통과**: 모터 켜기(댐핑만). 모터 12개 Motor 상태·고장 0·응답 빠짐 0, 버스당 초당 1510프레임(500 Hz), CAN 오류 0, 로봇 움직임 없음. 무릎 모터 4개(3·6·9·12번)는 매 주기 경고 0x20000000을 보낸다. Rust 때도 같았고 플러그인이 무시한다. **3단계 통과**: `kill -9`로 제어 프로그램을 죽이면 끄기 명령 없이 명령만 끊긴다. 약 1초 뒤 댐핑 저항이 사라졌다(동완이 손으로 확인). 모터는 꺼질 때 버스로 알리지 않는다 |
| 된 것(23:25, 실기체) | **4단계 통과: 서고 걸었다.** 매단 기립 12초, 바닥 기립 8초(기울기 1° 미만, 무릎 15~20 N·m), 전진 0.2 m/s 17초, 제자리 회전 0.3 rad/s 23초, 기립 복귀, 앉기, 소프트 정지. WALK 합계 약 7분, 고장 0. 최대 토크 엉덩이 앞뒤 38·무릎 28 N·m, 무릎 속도 11 rad/s, 온도 32 °C. 기록은 Jetson `~/quad_logs/`(rosbag 2 GB, git에 넣지 않는다) |
| 실기체에서 드러난 문제 | ① 소프트 정지(`damping_kd` 5.0)가 52 kg 몸체에는 약해 거의 낙하한다 ② 정책 기한 초과가 WALK 7분에 26번(3번 연속이면 `POLICY_LATE`). 정책 스레드가 일반 우선순위다 ③ 매단 채 PASSIVE에 두면 다리가 안쪽으로 말려 `JOINT_LIMIT` ④ WALK 중 IMU 나이가 한 번 28.6 ms까지 갔다(기준 100 ms) |
| 고치는 중 | ①②의 수정은 브랜치 `feat/policy-rt-damping`에 있다: 정책 스레드에 SCHED_FIFO 80과 코어 2, `damping_kd` 12/20/20. 빌드와 단위 시험만 했다. **실기체 확인 전이다.** 확인할 것: 걷기 2~3분에 정책 기한 초과 횟수, 서 있을 때 소프트 정지의 하강 속도 |
| 넘긴 것 | 팀 인계 문서 `docs/notes/team-handover-2026-12-21.md`, README 10절(실기체 실행) |
| 그다음(휴가 뒤) | `feat/policy-rt-damping`을 실기체에서 확인하고 합친다. `main`에 merge. 아래 "일부러 뺀 것" |

실기체에서 지킬 것: 로봇을 켜는 launch는 **Mac 터미널의 ssh 창**에서 **전경으로** 띄운다. VS Code 터미널은 실시간 우선순위 한도가 0이다(경고만 내고 돈다). 백그라운드(`&`)로 띄우면 Ctrl-C가 전달되지 않아 모터가 켜진 채 남는다. 그때는 `ros2 control set_hardware_component_state quad inactive`로 끈다.

오늘 밤 일부러 뺀 것(휴가 뒤 할 일): `/diagnostics`에 버스·관절·IMU 통계 내기, 무릎 한계([0.00, 2.00])를 `quad_core` 코드에 넣기와 시뮬레이션 재확인, 켜기 전 관절 한계 검사, 루프 시간 10분 측정, 실시간 우선순위를 못 얻으면 켜지 않게 하기, 버스 오류 프레임 가운데 어느 것을 고장으로 볼지, `quad_power_bridge`, 이 문서 3절의 체크 목록 정리.

## 0. 정한 것 (2026-12-21, 동완)

| # | 결정 |
|---|---|
| D1 | AGENTS.md를 고쳤다(main `05cf76a`): 함께 일하는 사람이 로봇 실물을 눈으로 볼 수 없는 원격 작업에서만 AI는 Jetson에서 읽기만 한다. 실물이 보이는 곳에서는 빌드·실행·실기체 명령 모두 제약이 없다(옛 72행 "AI는 실기체에 명령을 보내지 않는다"는 main `b9f33ee`에서 지웠다) |
| D2 | Jetson에서 `git pull`로 받는다(동완이 자격 증명을 준비) |
| D3 | sudo로 실시간 우선순위 한도를 한 번 넣는 데 동의했다. 아래 "실시간 권한" 참고. 넣기 전에 충민에게 알린다 |
| D4 | `quad_power_bridge`를 넣는다. 전원보드(`can6`, 941 176 bit/s) 전압을 몇 초 평균해 환산표로 배터리 %를 구해 `/battery_state`로 낸다(DESIGN 16절, PWR-01~08). `can1`은 BMS용이고 BMS가 고장이라 쓰지 않는다. 환산표(W-10)는 출처가 없어 정해야 한다. **우선순위는 실기체 보행이 된 뒤**다 |

### 실시간 권한 (D3)

- Jetson 커널은 실시간 커널이다(`6.8.12-1029-rt-tegra`, `/sys/kernel/realtime` = 1). memlock 한도는 약 1.9 GB다(`ulimit -l` = 1996556). 2026-12-23 정정: 충분하지 않았다. 제어 프로세스가 잠근 양이 1867 MB였고(실제 사용은 331 MB, 나머지는 할당기 예약 공간), 스레드가 늘자 `quad_controller` 준비가 "Resource temporarily unavailable"로 실패했다. `robot.launch.py`가 제어 프로세스에 `MALLOC_ARENA_MAX=8`을 준다. 한도 자체는 바꾸지 않았다.
- 부족한 것은 `ulimit -r`(rtprio) = 0 하나다. 이대로면 `ros2_control_node`가 제어 스레드를 SCHED_FIFO 90(DESIGN 17절 `thread_priority: 90`)으로 올리지 못하고, RT-02에 따라 제어를 활성화하지 않는다.
- 한도는 root만 고칠 수 있는 `/etc/security/limits.d/`에 있어서 **한 번만** sudo가 필요하다. 그 뒤 제어기는 sudo 없이 돈다(RT-03).
- 예: `/etc/security/limits.d/99-realtime.conf`에 `yuilsw - rtprio 95` 한 줄. 다시 로그인해야 적용된다. 다른 프로세스의 동작은 바뀌지 않는다(쓸 수 있는 한도만 늘어난다).

## 1. 지킬 것

- **실기체**: 로봇이 눈에 보이지 않는 원격 작업에서는 Jetson에서 읽기만 한다(AGENTS.md). 로봇을 움직이는 단계는 비상정지를 든 사람이 있을 때 시작한다.
- **구현 시작**: 동완이 "시작해"라고 할 때만 구현한다. 그 전에는 점검 → 보고 → 확인.
- **기존 Rust 코드**(`~/quadruped-robot-sim2real`): 읽기만 한다. 복사하거나 호환 계층을 두지 않는다(DEV-09). 숨은 버그가 옮겨 올 수 있다. 이 폴더는 정리 대상이 아니다. 건드리지 않는다.
- **Jetson 공유**: 충민이 같은 Jetson으로 실기체 시험을 한다. Rust 제어기 `quadruped-robot`(root)이 켜져 있으면 CAN 작업을 하지 않는다(`pgrep -a quadruped-robot`). 시간은 충민과 맞춘다.
- **Jetson 설정**(udev, `robstride-can@.service`, can6 drop-in, limits): 바꾸기 전에 동완에게 묻는다. 만든 사람(전 HW 담당)이 인수인계 없이 떠났다.
- **빌드 부하**: Jetson RAM 15 GiB, 카메라 노드가 함께 돈다. `colcon build --parallel-workers 2` 정도로 제한한다.
- **정책 동작 제한**: 정책이 다리를 움직이는 동안(Align·Join, Walk) 명령을 깎는 제한(속도·가속도·저크)을 넣지 않는다. 예전에 ruckig로 제한했을 때 following error가 커서 못 걸었다. 무릎 속도(시뮬레이션 18.3 rad/s, RS04 피드백은 ±15에서 잘림)와 그 안전 문제는 알고 있으나 **일부러 미룬 과제**다. 막힌 일로 다시 꺼내지 않는다.
- **git**: 브랜치 `feat/quad-hardware`. 자주 커밋·push. 커밋 메시지는 한국어 한 줄. 검토 없이 main에 merge한다(빌드가 깨지면 main에 push하지 않는다). 파일은 이름으로 add.

## 2. 지금 상태

| 위치 | 커밋 | 내용 |
|---|---|---|
| `main` | `fa04f1d` | A 단계 완료(PR #1): `quad_core`, `quad_controller`, `quad_policy`(ONNX Runtime, s92d), MuJoCo 보행. 합격 시험 V-10~V-17 통과, 단위 시험 246개. 팀 규칙(AGENTS.md 등) |
| `feat/quad-hardware` | `d02c5f0` (main 위로 rebase됨) | `quad_hardware`: RobStride 프레임 변환(`robstride.cpp`), iAHRS 레코드 해석(`iahrs.cpp`). ROS 의존 없는 정적 라이브러리, 시험 25개 통과. 문서 `b-hardware-map.md`, `b-jetson-procedure.md`(초안), 이 문서 |

아직 없는 것: ros2_control 하드웨어 플러그인 본체, CAN 소켓 입출력, IMU 수신 스레드, 실기체 launch, 시험 도구.

## 3. 할 일 (순서대로)

### 3.1 준비
- [x] D3 적용(2026-12-21): `/etc/security/limits.d/99-realtime.conf`에 `yuilsw - rtprio 95`. 새 ssh 로그인은 `ulimit -r` = 95다. 그 전에 뜬 VS Code 서버 아래의 터미널은 0으로 남는다. 서버는 `yuilsw` 계정을 함께 쓰는 사람과 공유하므로 혼자 죽이지 않는다. 재부팅하면 풀린다. 그 전에 실시간 우선순위가 필요하면 일반 ssh 터미널에서 띄운다
- [x] Jetson에 저장소 받기와 빌드(2026-12-21): `~/ros2_quad`, `feat/quad-hardware`. `colcon build --packages-up-to quad_hardware --parallel-workers 2` 34초, 시험 25개 통과. Jetson: Ubuntu 24.04, Jazzy, aarch64

### 3.2 `quad_hardware` 플러그인 (DESIGN 14절, 요구사항 HW-01~20, IMU-01~07)
- [x] `hardware_interface::SystemInterface` 플러그인. 관절 12개 상태 7개·명령 5개(HW-03) (2026-12-21 구현, `vcan` 시험 통과. 실기체 미확인)
- [x] **`bus_{FL,FR,RL,RR}/fault` 상태 인터페이스**. 없으면 `quad_controller`가 활성화되지 않는다(`quad_controller.cpp:97-98`) (2026-12-21 구현, `vcan` 시험 통과. 실기체 미확인)
- [x] SocketCAN `can2`~`can5` 비차단 입출력(HW-04, HW-06). 송신 실패는 버스 고장으로 올린다(14.3). 버스 끊김은 "응답 없음 → 송신 대기열 참(ENOBUFS)" 순서로 온다(`b-hardware-map.md` 5절 7번) (2026-12-21 구현, `vcan` 시험 통과. 실기체 미확인)
- [x] 수명주기 순서: 버스 4개 열기·12개 응답 확인(HW-10) → disable → `run_mode` → 고장 확인(HW-11, HW-12) → 기계 한계 확인(HW-13, **W-1 실측 전에는 실기에서 끈다**) → 목표각을 실측각으로, kp 0(HW-14) → enable 확인(HW-15). 끌 때 댐핑 후 disable(HW-16) (2026-12-21 구현, `vcan` 시험 통과. 실기체 미확인)
- [x] 기동 거부(V-20): 모터 무응답, 남은 고장, `canTimeout` 꺼짐(**모터 기본값이 0 = 꺼짐**, SAF-26), 다른 프로세스의 CAN 사용(HW-20) (2026-12-21 구현, `vcan` 시험 통과. 실기체 미확인)
- [ ] iAHRS: `/dev/iahrs`, 921600 bps, 루프 밖 스레드(IMU-01). 실행 중 설정 명령만(IMU-03). 사원수 wxyz(W-11 임시)
- [ ] 무릎 상시 경고 `0x20000000`은 고장 아님(HW-19). `/diagnostics`에 버스·IMU 통계(HW-18, IMU-07)
- [ ] 가상 CAN(`vcan`)으로 위 동작과 V-20 네 경우 재현(절차서 0단계)

### 3.3 도구와 launch
- [x] 수신 전용 버스 듣기 도구 `can_listen`(절차서 2단계). `vcan` 시험 통과. 실기체에서는 아직 안 돌렸다
- [x] `canTimeout`(0x7028, 유형 17) 읽기 도구 `can_timeout_read`(3단계). 20000 = 1초. `vcan` 시험 통과. 실기체에서는 아직 안 돌렸다
- [x] CAL-01: 토크 없이 손으로 움직이고 Enter로 12개 각을 기록하는 도구 `joint_record`(4단계). `vcan` 시험 통과. 실기체에서는 아직 안 돌렸다
- [ ] 실기체 launch: 처음에는 `joint_state_broadcaster`만(6단계 루프 시간 측정)
- [ ] `b-jetson-procedure.md`의 남은 `TBD` 채우기(1~4단계는 채웠다. 6단계가 남았다)

### 3.3a `quad_power_bridge` (M8, 보행이 된 뒤)
- [ ] `can6` 전원보드 조회(읽기만, 요청 사이 50 ms 이상), 전압 평균 → 환산표 → `/battery_state`. 나머지 값은 `/power_status`, 오류 비트는 `/diagnostics`
- [ ] 환산표(W-10) 정하기. 프로토콜은 `rust/docs/POWERBOARD.md`, `powerboard_test/`를 읽기만 하고 참고한다

### 3.4 동완이 하는 실기체 시험
절차서 1~7단계(토크 없음 → `canTimeout` 읽기 → CAL-01 → 기동 거부 → 루프 시간 → ★매단 상태 `canTimeout` 동작) 다음 ACCEPTANCE 3.3의 V-22~V-27.
시험으로 정할 값: W-11 IMU 축·사원수, W-16 기립 확인 기준, W-7 루프 시간 기준. W-9(과열 경고 135 °C)는 제조사 기본값임을 확인했다(요구사항 문서 반영은 동완 결정).

### 3.5 그 밖에 남은 것
- `wit_ros2_imu`(robot_ws)가 `/dev/imu_usb`를 9600 bps로 연다. 지금 그 링크가 iAHRS를 가리키므로, 누가 띄우면 IMU 입력이 깨진다. 충민에게 알린다
- 충민이 12-18에 s114d, s119d 정책으로 실기체를 돌렸다. 우리는 s92d. 바꿀지 동완에게 확인
- `MOTOR_SPEC_RS03_RS04.md`는 개발 PC에만 있다(커밋 안 됨). 노트북에서 필요하면 Jetson의 매뉴얼 PDF(`~/RS03User Manual260713.pdf`, `~/RS04User Manual260713.pdf`)를 본다
- A 단계 V-18(팀원이 README만 보고 실행), 요구사항 ARCH-03 클래스 이름(`QuadrupedController` vs 코드 `QuadController`)

## 4. 읽을 문서

| 문서 | 볼 곳 |
|---|---|
| `AGENTS.md` | 팀 규칙 |
| `docs/DESIGN.md` | 10절(인터페이스), 14절(`quad_hardware`), 17절(bringup·실시간), 18절(마일스톤) |
| `docs/REQUIREMENTS.md` | HW, IMU, RT, CAL, SAF 묶음. 확인 대기 목록(W-n) |
| `docs/ACCEPTANCE.md` | 3.3절 실기체 합격 기준(V-20~V-27) |
| `docs/notes/b-hardware-map.md` | 관절·버스·모터 표, Jetson 현황, 5절 조사 결과 |
| `docs/notes/b-jetson-procedure.md` | 실험 절차 |
