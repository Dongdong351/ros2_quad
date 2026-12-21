# B 실기체: 하드웨어 배치와 Jetson 현황

2026-12-18 10:30~11:10에 확인. 근거는 `docs/REQUIREMENTS.md` 보정값, `docs/HARDWARE.md`(chore/team-rules), Jetson을 ssh로 읽은 결과(읽기만, 실행·변경 없음).

## 1. 관절 ↔ 버스 ↔ 모터

| 관절 | 버스 | 모터 id | 모델 | 방향 부호(모터 보고값, W-8 확인 대기) |
|---|---|---|---|---|
| FL_hip_roll | can2 | 1 | RS03 | 바깥 − |
| FL_hip_pitch | can2 | 2 | RS04 | 대퇴 뒤로 − |
| FL_knee_pitch | can2 | 3 | RS04 | 접기 + |
| FR_hip_roll | can3 | 4 | RS03 | 바깥 + |
| FR_hip_pitch | can3 | 5 | RS04 | 대퇴 뒤로 + |
| FR_knee_pitch | can3 | 6 | RS04 | 접기 − |
| RL_hip_roll | can4 | 7 | RS03 | 바깥 + |
| RL_hip_pitch | can4 | 8 | RS04 | 대퇴 뒤로 − |
| RL_knee_pitch | can4 | 9 | RS04 | 접기 + |
| RR_hip_roll | can5 | 10 | RS03 | 바깥 − |
| RR_hip_pitch | can5 | 11 | RS04 | 대퇴 뒤로 + |
| RR_knee_pitch | can5 | 12 | RS04 | 접기 − |

- 버스·id·모델은 **확정**(보정값). Jetson의 udev 규칙 주석에도 "2026-09-10 읽기 전용 파라미터 조회로 FL 1..3, FR 4..6, RL 7..9, RR 10..12 확인"이 있다.
- 방향 부호와 영점은 문서값이다. 실기체 V-22에서 확인한다.
- 실기체용 설정 파일(관절 → 버스, id, 모델)은 이 표를 그대로 옮긴다.

## 2. Jetson에서 읽은 것

| 항목 | 값 | 우리에게 주는 뜻 |
|---|---|---|
| OS, ROS | Ubuntu 24.04.5, Jazzy, aarch64, RAM 15 GiB | 빌드 환경은 있다. ros2_quad는 `~/ros2_quad`에 받았다(12-21) |
| CAN 이름 | udev `99-robstride-socketcan.rules`가 gs_usb 시리얼로 `can2`~`can6`을 붙인다 | 보정값의 시리얼과 같다. 새로 만들 필요 없음 |
| CAN 기동 | `robstride-can@.service`가 1 Mbit/s로 올린다. `can6`은 drop-in `override.conf`로 941 176 bit/s, `restart-ms 0` | W-4의 "누가 설정하나"는 이 drop-in이다. 현재 비트레이트: can2~5 1 000 000, can6 941 176 |
| bus-off 복구 | `restart-ms 0` (can2 기준) | 버스가 bus-off가 되면 자동 복구되지 않는다. 우리 프로세스는 root가 아니라 직접 되살릴 수 없다. W-13 판단에 넣는다 |
| 송신 큐 | `tx_queue_len` 10 | 틱마다 버스당 3프레임이면 여유가 있지만, 응답이 막히면 금방 찬다. 송신 실패를 버스 고장으로 올리는 설계(14.3)와 맞다 |
| IMU | `/dev/iahrs` → ttyUSB 번호는 바뀐다(12-18 ttyUSB0, 12-21 ttyUSB5. 5G 모뎀이 ttyUSB0~4를 차지할 때가 있다) (`99-iahrs.rules`, CP2102 10c4:ea60 시리얼 0001). `/dev/imu_usb`도 같은 장치를 가리킨다(`imu_usb.rules`, USB 포트 경로 기준) | `/dev/iahrs`를 쓴다 |
| 옛 규칙 | `99-robstride-legs.rules`: CH340 USB-시리얼을 `robstride/can_*`로 연결 | 지금 구성(gs_usb)과 무관해 보인다. 충민에게 확인 |
| 실시간 권한 | 12-18: `yuilsw`의 `ulimit -r` = 0. 12-21: `limits.d/99-realtime.conf`에 `yuilsw - rtprio 95`를 넣었다. memlock은 1 996 560 kB 그대로 | RT-03(sudo 없이 실시간 우선순위)이 된다. 새 로그인부터 적용된다(`b-handoff.md` 3.1) |
| 코어 격리 (12-21, 현장) | 커널 인자 `isolcpus=domain,managed_irq,1-3 nohz_full=1-3 rcu_nocbs=1-3 irqaffinity=0,4-7`. 코어 8개 중 1~3이 격리돼 있다 | DESIGN 17절의 "코어 격리 방법"은 이미 되어 있다. 예시 `cpu_affinity: [1]`은 격리된 코어 안이다. 어느 코어를 쓸지는 M4 측정에서 정한다 |
| 가상 CAN (12-21, 현장) | `vcan` 모듈이 이 커널에 있다(`modinfo vcan`). 올려져 있지는 않다 | 절차서 0단계의 가상 CAN 시험을 Jetson에서도 할 수 있다. 올릴 때 sudo가 필요하다 |
| 함께 도는 것 | Rust `quadruped-robot`(root, sudo, 10:06 시작), RealSense 카메라 노드, `monitor_can6.py`·대시보드(can6) | Rust가 켜져 있으면 B6 이후는 못 한다. M4 루프 측정은 "함께 도는 프로세스를 켠 상태"가 조건이다 |
| 다른 프로세스 찾기 | root 프로세스의 이름과 명령줄은 `yuilsw`로 읽힌다(`ps`에 보임). 그 프로세스의 파일 기술자는 읽을 수 없다 | DESIGN 14.1의 "확인 필요"에 대한 답: 버스를 들어서 감지하고, 이름은 후보 목록(`quadruped-robot` 등)으로 찾는 수밖에 없다 |

## 3. 대역폭 어림

1 Mbit/s에서 29비트 확장 프레임 8바이트는 약 130비트다. 다리 하나에 틱(2 ms)마다 명령 3 + 응답 3 = 약 780비트, 버스 부하 약 39 %. 여유는 있지만 유형 21 고장 보고나 무릎 경고가 쏟아지면 줄어든다.

## 4. 직접 조사할 것

HW 담당자는 인수인계 자료 없이 Jetson에 자료를 남기고 부서를 옮겼다. 아래는 우리가 Jetson 자료와 실측으로 파악한다.

| 항목 | 방법 | 읽기만으로 되나 |
|---|---|---|
| 1. `99-robstride-legs.rules`(CH340 `robstride/can_*`)를 아직 쓰나 | `lsusb`에 1a86:7523이 있는지, `/dev/robstride/`가 있는지, 코드·스크립트에서 쓰는 곳 | 된다 |
| 2. `/dev/iahrs`와 `/dev/imu_usb` 중 기준 | 두 규칙의 기준(시리얼 vs 포트 경로)과 코드에서 쓰는 이름 | 된다 |
| 3. 모터 12개의 현재 `canTimeout`(W-3) | 로그·기록에는 없다(`quad-logs` 검색 결과 없음). 유형 17 읽기를 버스에 보내야 한다 | **안 된다.** 절차서 3단계에서 실측 |
| 4. 방향 부호와 영점(W-8) | `quad-records/*.jsonl.gz`와 로그의 엎드린 자세 관절각이 문서 부호와 맞는지 대조 | 간접 근거까지. 확정은 V-22 |
| 5. Rust 제어기를 root로 돌리는 이유 | `rust/docs/BMS.md` 15행: `can1`(BMS)을 제어기가 직접 올리므로 root 필요. `CAN_STATE_MACHINE.md`: SCHED_FIFO, mlock | 됐다. 우리는 `can1`을 쓰지 않으므로 root 이유 중 하나는 해당 없음 |
| 6. 로봇을 비울 수 있는 시간 | HW 사실이 아니라 일정. 로봇을 쓰는 충민과 맞춘다 | — |
| 7. bus-off를 겪은 적이 있나, 어떻게 되살렸나 | `rust/docs/FIELD_FAULT_LOG.md`, 로그, `comm_test_20261111/CAN1_REPAIR.md` | 된다 |
| 8. `wit_ros2_imu`(robot_ws)는 무엇인가 | `robot_ws/src`의 launch와 설정, 연결된 장치 | 된다 |
| 9. 모터 규격 원문 | Jetson `~/RS03User Manual260713.pdf`, `~/RS04User Manual260713.pdf`와 `MOTOR_SPEC_RS03_RS04.md` 대조 | 된다 |

## 5. 조사 결과 (2026-12-21, 읽기만)

4절 1, 2, 4, 7, 8, 9번. Jetson은 ssh로 읽기만 했고(로봇 제어기는 꺼져 있었다), 4번은 개발 PC의 `quad-robot-sm/20261217-go2-rise.zip`(12-17 Rust 제어기 기립·보행 기록)으로 봤다.

| 항목 | 결과 | 우리에게 주는 뜻 |
|---|---|---|
| 1. `99-robstride-legs.rules` | 쓰지 않는다. USB에 CH340(1a86:7523)이 없고 `/dev/robstride/`도 없다. Rust 코드에는 `/dev/robstride/can_*` 문자열이 남아 있지만 버스 이름표일 뿐이고, 실제로는 `socketcan_init.rs`의 `can2`~`can5`를 연다(`MOTOR_SCAN_REFERENCE.md` 32행). `rust/docs/CAN_STATE_MACHINE.md`의 버스표(FR 1~3, FL 4~6, RR 7~9, RL 10~12)는 옛 USB-시리얼 시절 문서로, 코드(`config/robot.rs`, FL 1~3, FR 4~6, RL 7~9, RR 10~12)와 다르다 | 무시한다. 1절 표는 코드와 같다 |
| 2. `/dev/iahrs`와 `/dev/imu_usb` | 둘 다 지금 같은 CP2102(iAHRS)를 가리킨다. `/dev/iahrs`는 장치 시리얼 기준이라 포트를 바꿔도 따라가고, `/dev/imu_usb`는 USB 포트 2.1 경로 기준이라 그 포트에 꽂힌 무엇이든 가리킨다. iAHRS를 쓰는 코드(Rust `imu/mod.rs`, `comm_test` 점검 스크립트)는 모두 `/dev/iahrs`, 921600 bps | `/dev/iahrs`를 쓴다(확정) |
| 8. `wit_ros2_imu` | `robot_ws/src`의 WIT IMU 드라이버(2026-08). `/dev/imu_usb`를 **9600 bps**로 연다. 자체 규칙 파일은 CH340 기준인데 그 장치는 지금 없다. 실행 중이 아니고, systemd, `yuil_slam`, `yuil_nav2`, 카메라 작업 공간 어디에서도 부르지 않는다 | 옛 IMU용으로 보인다. **주의**: 누가 이 노드를 띄우면 iAHRS 포트를 9600 bps로 다시 설정해 우리 IMU 입력이 깨진다. 충민에게 알릴 것 |
| 4. 방향 부호와 영점 | 간접 근거로는 1절 부호와 맞는다. ① Rust 제어기는 관절 부호·영점 변환 없이 모터 각을 그대로 정책 관측에 넣고(`rust/src` 검색에 부호 변환 없음), 그 상태로 s92d가 걸었다. 기본 자세 `q_default`는 ros2_quad의 `default_pose`와 같다([0, ∓0.6, ±0.3]). ② 엎드린 자세(FL −0.21, −1.21, 1.98 / FR 0.20, 1.19, −1.96 / RL 0.16, −1.14, 1.94 / RR −0.18, 1.15, −1.93)의 좌우 부호가 1절 표의 무늬와 맞고, 무릎은 문서대로 FL·RL +, FR·RR −로 접힌다. 엎드린 자세는 ros2_quad의 기계 한계 안이다(무릎 여유 약 0.12 rad). ③ 수평으로 엎드렸을 때 `projected_gravity` = [−0.005, −0.013, −1.0](몸체 축 +X 앞, +Y 왼쪽, +Z 위), 쿼터니언 순서 wxyz. Rust는 IMU 축을 몸체 축으로 그대로 쓴다(장착 회전 없음) | 정책 관측의 부호 체계는 실기체와 시뮬레이션이 같다고 봐도 된다. 앞·뒤 같은 절대 방향은 V-22에서 확정한다. `robot-rest-go2.json`의 `joint_limits_rad`는 ros2_quad의 기계 한계 임시값과 같은 수(출처가 같음)라서 W-1의 새 근거는 아니다 |
| 7. bus-off | 기록된 bus-off는 없다. 비슷한 사건은 11-16 17:01 RR 버스 전체 끊김 하나(`FIELD_FAULT_LOG.md` 3.9): 모터 10~12가 같은 주기에 응답을 멈췄고, 14 ms 뒤 송신 대기열이 차서 `ENOBUFS`(os error 105)로 제어기가 멈췄다. 전원을 껐다 켜서 되살렸고, 인터페이스 상태(bus-off 여부)는 재부팅으로 사라졌다. 원인 후보는 배선·전원·어댑터이고 가려지지 않았다. `quad-logs`의 12-17, 12-18 실행 3개에는 bus-off, `ENOBUFS`, error-passive가 없다. `CAN1_REPAIR.md`는 BMS용 `can1`(SPI) 드라이버 수리 기록이라 다리 버스와 무관하다 | 버스 끊김은 "응답 없음 → 송신 대기열 참(ENOBUFS)" 순서로 온다. 14.3의 "송신 실패 = 버스 고장" 판정이 이 경우를 잡는다. 재발하면 재부팅 전에 `ip -details -statistics link show canN`을 남긴다 |
| 9. 모터 규격 원문 | `MOTOR_SPEC_RS03_RS04.md`의 주요 값이 매뉴얼 원문과 맞다: 정격·최대 토크, 무부하 200 rpm, 토크 상수, 통신 범위(위치 ±4π, 속도 RS03 ±20 / RS04 ±15 rad/s, Kp 0~5000, Kd 0~100), 과열 고장 145 °C, `canTimeout` 파라미터 `0x7028`(uint32, 20000 = 1초, 기본 0 = 꺼짐). 원문에는 **과열 경고 기본값 135 °C**(유형 21 경고 bit0)가 있다. 무릎 상시 경고 `0x20000000`(bit29)의 뜻은 원문에도 없다 | W-9(과열 경고 135 °C)의 근거는 제조사 기본값이다. `canTimeout` 기본값이 0(꺼짐)이므로 절차서 3단계의 실측이 꼭 필요하다(SAF-26) |

## 6. 실기체에서 처음 읽은 것 (2026-12-21 20:56~20:57, 토크 없음)

동완이 현장에서 실행했다. Rust 제어기는 꺼져 있었다. 도구는 `can_listen`, `can_timeout_read`(커밋 `a8be478`의 빌드). 출력 원본은 Jetson의 `~/can_listen_1221_2056.txt`, `~/can_timeout_1221_2057.txt`.

| 항목 | 결과 | 우리에게 주는 뜻 |
|---|---|---|
| 버스 듣기 5초 (`can2`~`can5`, 아무것도 보내지 않음) | 네 버스 모두 프레임 0, 버스 오류 프레임 0, 호스트 명령 없음 | 꺼진 모터는 스스로 아무것도 보내지 않는다. 무릎 상시 경고도 꺼진 상태에서는 오지 않는다. 다른 프로세스 감지가 꺼진 버스에서 잘못 걸리지 않는다 |
| `canTimeout` 읽기 (4절 3번) | 모터 1~12 모두 20000(1.000초), 응답 상태 0x00(성공). 12개 모두 첫 요청에 답했다(버스당 송신 3프레임) | 통신 두절 보호가 켜져 있다(SAF-26). 기준값을 20000으로 정했다(W-3 해결) |
| 우리 프레임 형식 | 유형 17 요청과 응답 해석이 실제 모터와 맞았다 | `robstride.cpp`가 실제 모터와 통신한 첫 기록이다. 유형 1, 2, 3, 4, 18은 아직 실기체에서 쓰지 않았다 |
| 값이 저장된 것인가 | Jetson과 모터의 전원은 분리되어 있지 않다(동완). 오늘 16:02 부팅 때 모터 전원도 함께 들어왔고, 그 뒤 버스를 쓴 것은 Rust 제어기뿐이며 Rust 코드에는 `canTimeout`을 쓰는 곳이 없다 | 20000은 모터에 저장된 값이다. 비상정지로 전원이 끊겼다 켜져도 남는다. 플러그인은 읽기만 하면 된다(HW-09를 바꿀 필요가 없다) |

아직 보지 못한 것: Rust 제어기를 켠 상태에서의 "다른 프로세스 감지", Rust가 대기 중에도 프레임을 보내는지.
