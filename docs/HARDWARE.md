# 하드웨어 설정표

장치가 어디에 어떻게 연결되는지 적는다. 코드와 설정에 넣는 포트, 장치 이름, 속도, IP는 여기서 가져간다. 여기에 없는 값은 추측하지 말고 담당에게 묻고, 확인하면 이 표에 채운다.

- 모터, IMU, 전원보드의 자세한 보정값(게인, 관절 한계, 프로토콜)은 `docs/REQUIREMENTS.md`의 "보정값" 절이 원본이다.
- 상태 칸: `확정`은 실물로 확인했다는 뜻이다. `확인 필요`는 아직 확인하지 않았다는 뜻이다.

## 온보드 컴퓨터

| 항목 | 값 | 상태 |
|---|---|---|
| 보드 | NVIDIA Jetson Orin, 8코어, 16 GB RAM | 확인 필요: 장치 트리는 Orin Nano, 사양은 Orin NX 16 GB와 같다 |
| OS | Ubuntu 24.04, L4T R39, ROS 2 Jazzy | 확정 (2026-12-17) |
| 저장장치 | NVMe 128 GB | 확정 |
| 최종 제어보드 | 2027년 4월쯤 확정. 그때까지 Jetson 전용 기능(JetPack 전용 패키지)을 쓰지 않는다 | — |

## 장치

| 장치 | 모델 | 연결 | 장치 이름 · 주소 | 속도 · 주기 | 쓰는 쪽 | 상태 |
|---|---|---|---|---|---|---|
| 관절 모터 ×12 | RobStride RS03 (hip_roll), RS04 (hip_pitch, knee_pitch) | USB-CAN ×4 (gs_usb) | `can2` FL ID 1/2/3, `can3` FR 4/5/6, `can4` RL 7/8/9, `can5` RR 10/11/12 | CAN 1 Mbit/s | 제어 | 확정 |
| 전원보드 | — | USB-CAN (gs_usb) | `can6`, 보드 주소 0xAA | CAN 941176 bit/s (1 Mbit/s 아님) | 제어 (`quad_power_bridge`) | 확정. 누가 이 속도로 올리는지는 확인 필요 |
| 배터리 BMS | — | 온보드 CAN (SPI) | `can1` | CAN 250 kbit/s | 지금 안 씀 (BMS 버그) | 확정 |
| IMU | INTH iAHRSv1 (CP2102 USB-UART) | USB-UART | `/dev/iahrs` (udev 링크) | 921600 baud, 250 Hz | 제어 | 확정. udev 규칙은 저장소에 없다 |
| 3D LiDAR | Livox Mid-360S (IMU 내장) | 이더넷 | IP 미정 | 미정 | SLAM | 확인 필요: IP, Mid-360S의 ROS 드라이버 지원 |
| 깊이 카메라 | Intel RealSense D435if | USB 3.0 | 미정 | 미정 | 비전 | 확인 필요 |
| 마이크 · 스피커 | 미정 | 미정 (USB, 3.5 mm, 블루투스 중) | 미정 | — | VLN | 확인 필요 (`aplay -l`, `arecord -l`) |
| 비상정지 | — | 배선 (소프트웨어 없음) | — | — | — | 확인 필요: 배터리 출력에서 끊는지 전원보드에서 끊는지 |
| TP 앱 기기 | 태블릿 또는 PC (미정) | 로봇의 Wi-Fi 핫스팟, rosbridge | — | — | 운용자 | 확인 필요 |

USB-CAN 어댑터는 시리얼 번호로 `can2`~`can6` 이름을 붙인다. 시리얼 번호 목록은 `docs/REQUIREMENTS.md` 보정값에 있다. 대상 보드에서 udev 규칙과 CAN을 올리는 서비스를 새로 둔다.

## 확인할 것

- Jetson의 `~/robot_ws`에 `wit_ros2_imu` 패키지가 있다. 위 표에 없는 WIT IMU를 SLAM에서 쓰는지 충민에게 확인한다.
- Livox LiDAR의 IP와 호스트 쪽 이더넷 설정.
- RealSense의 시리얼 번호와 쓰는 해상도·주기.
