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
| OS, ROS | Ubuntu 24.04.5, Jazzy, aarch64, RAM 15 GiB | 빌드 환경은 있다. ros2_quad는 아직 없다 |
| CAN 이름 | udev `99-robstride-socketcan.rules`가 gs_usb 시리얼로 `can2`~`can6`을 붙인다 | 보정값의 시리얼과 같다. 새로 만들 필요 없음 |
| CAN 기동 | `robstride-can@.service`가 1 Mbit/s로 올린다. `can6`은 drop-in `override.conf`로 941 176 bit/s, `restart-ms 0` | W-4의 "누가 설정하나"는 이 drop-in이다. 현재 비트레이트: can2~5 1 000 000, can6 941 176 |
| bus-off 복구 | `restart-ms 0` (can2 기준) | 버스가 bus-off가 되면 자동 복구되지 않는다. 우리 프로세스는 root가 아니라 직접 되살릴 수 없다. W-13 판단에 넣는다 |
| 송신 큐 | `tx_queue_len` 10 | 틱마다 버스당 3프레임이면 여유가 있지만, 응답이 막히면 금방 찬다. 송신 실패를 버스 고장으로 올리는 설계(14.3)와 맞다 |
| IMU | `/dev/iahrs` → ttyUSB0 (`99-iahrs.rules`, CP2102 10c4:ea60 시리얼 0001). `/dev/imu_usb`도 같은 장치를 가리킨다(`imu_usb.rules`, USB 포트 경로 기준) | `/dev/iahrs`를 쓴다 |
| 옛 규칙 | `99-robstride-legs.rules`: CH340 USB-시리얼을 `robstride/can_*`로 연결 | 지금 구성(gs_usb)과 무관해 보인다. 충민에게 확인 |
| 실시간 권한 | `yuilsw`의 `ulimit -r` = 0. `limits.conf`에 rtprio·memlock 설정 없음 | RT-03(sudo 없이 실시간 우선순위)을 지금은 못 한다. 실험 전에 `limits.d`에 한 줄이 필요하다(동완 판단) |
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
