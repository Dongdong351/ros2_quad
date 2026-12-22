# 환경 분석 (Phase 0)

측정일: 2026-12-16. 이 Jetson에서 직접 확인한 값만 적었습니다. 확인하지 못한 항목은 "미확인"으로 표시합니다.

## 1. 시스템

| 항목 | 확인 값 | 확인 방법 |
|---|---|---|
| L4T | R39.2.0 (`/etc/nv_tegra_release`: R39, REVISION 2.0) | 파일 |
| Kernel | 6.8.12-1021-rt-tegra (PREEMPT_RT) | `uname -r` |
| 일반 프로세스 CPU | 0,4,5,6,7 (`nproc` = 5) | `nproc`, affinity |
| CPU 격리 | `isolated` = 1-3, `isolcpus=domain,managed_irq,1-3 nohz_full=1-3 rcu_nocbs=1-3 irqaffinity=0,4-7` | `/sys/devices/system/cpu/isolated`, `/proc/cmdline` |
| RAM | 15,598 MB, 측정 시 가용 12.6 GB | `free -m` |
| 디스크 | `/` 116 GB 중 34 GB 여유 | `df -h` |
| sudo | 비밀번호 필요 (에이전트는 시스템 패키지를 설치할 수 없음) | `sudo -n true` |
| ROS 2 | Jazzy, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` | env |
| 셸 ROS 환경 | `~/.bashrc`: `ROS_DOMAIN_ID=7`, `ROS_NAMESPACE=robot1`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, `~/robot_ws/install/local_setup.bash` 전체 source | `~/.bashrc` |

CPU/전력 모드(MAXN_SUPER), Governor, Swap 상태는 요청서의 측정값을 그대로 인용하며 이번에 다시 확인하지 않았습니다.

## 2. 기존 디렉터리와 Git 상태 (변경하지 않음)

| 경로 | 내용 | Git 상태 |
|---|---|---|
| `~/chung/jetson_slam` | Python 2D 스캔 정합 SLAM + 저장 지도 위치추정. MID-360s + D435IF. 루프 폐쇄 없음 | `0e6e628`, README·소스 수정 및 미추적 파일 다수 (`real.json`, `real.launch.py` 등) |
| `~/chung/jetson_slam.tar.gz` | 위 폴더 압축본 | - |
| `~/chung/quadruped-robot-sim2real` | `~/quadruped-robot-sim2real` 심볼릭 링크. Rust RT 제어기, Tauri, 정책 | `9be97e1`, `logs/` 미추적 |
| `~/robot_ws` | 기존 colcon WS: `livox_ros_driver2`, `wit_ros2_imu`, `yuil_nav2`, `quad_slam`(RTAB-Map 실험) | livox만 git (`4a1def9`, config·launch 로컬 수정) |
| `~/Livox-SDK2` | Livox SDK2 소스, `/usr/local/lib/liblivox_lidar_sdk_*` 설치됨 | `08f523c` |
| `~/yuil_dog_camera_ws` | RealSense + 카메라 relay (측정 시 실행 중, 도메인 7) | - |

## 3. 재사용 판단

| 대상 | 판단 | 근거 |
|---|---|---|
| Livox SDK2 | **재사용** | `/usr/local/lib`에 이미 설치됨 |
| livox_ros_driver2 | **재사용** (`~/robot_ws/install/livox_ros_driver2`를 underlay로 사용) | MID-360s·Jazzy 지원 커밋(`13eb05e`) 포함 빌드가 이미 있음. jetson_slam도 이 빌드를 사용. 다시 빌드하지 않음 |
| `~/robot_ws/src/quad_slam` | 사용 안 함 | RTAB-Map 실험 패키지. 이름이 신규 패키지와 같아 스크립트에서 `robot_ws`를 환경에서 제외하고 livox만 다시 추가 |
| wit_ros2_imu | 사용 안 함 | jetson_slam은 MID-360s 내장 IMU를 사용. 외부 IMU는 LiDAR와 시간 동기·Extrinsic 근거가 없음 |
| Gen2 URDF + visual mesh | **재사용** (복사본) | Rust 제어기가 쓰는 `rust/src/config/yuil_quadruped_robot_gen2.urdf` (`config/robot.rs`의 `URDF_PATH`) |
| jetson_slam 센서 설정 | **재사용** | `real.json`의 LiDAR 장착 TF, 근거리 필터, 토픽, frame. 상세는 `SENSOR_CONFIGURATION.md` |
| GLIM | **신규 설치 필요** | 설치되어 있지 않음. 공식 PPA에 arm64 CPU 바이너리 존재 (`DEPENDENCIES.md`) |
| ros-jazzy-gtsam 4.2 | 유지 | ros-jazzy-rtabmap이 사용. GLIM의 GTSAM 4.3과 soname 충돌 → GLIM 프로세스만 `/usr/local/lib`를 먼저 찾도록 격리 |

## 4. 실행 중인 ROS 그래프 (도메인 7)

다음 노드가 **다른 호스트**에서 도메인 7로 보입니다 (이 Jetson의 `ps`에는 없음): `robot_state_publisher`, `yuil_legacy_bridge` (`/joint_states`, `/imu/data`), `twist_mux` (`/diagnostics`), `foxglove_bridge`, `yuil_web_control`, `camera_link_bridge_tf` 등. `/tf`, `/tf_static`, `/robot_description`, `/cmd_vel*`도 이미 있습니다.

신규 SLAM이 도메인 7에 들어가면 `base_link` TF와 `/robot_description`이 두 곳에서 발행됩니다. 그래서 jetson_slam과 같은 **도메인 103**을 기본값으로 사용합니다. 외부 PC의 RViz2도 `ROS_DOMAIN_ID=103`으로 접속합니다.

> 2026-12-22 변경: ROS 2 제어기와 Nav2가 서로 보여야 해서 도메인 7로 합쳤습니다. 두 곳에서 나오던 `/robot_description`은 `quad_description` 하나로 합쳐서 없앴습니다(`docs/slam/README.md` 맨 위 표).

## 5. 기존 RT 제어기 (코드 기준)

`rust/src/config/realtime.rs`: CAN core 1/prio 99, motion core 2/99, net core 3/99, IMU core 4/85, physical_ai core 4/80. `utils/realtime.rs`: SCHED_FIFO, `sched_setaffinity`, `mlockall`. 사이클마다 `diagnostics/health.rs`의 `CycleTracker`가 start lateness, execution time과 `deadline_misses`(lateness + execution > period)를 집계하고, TCP 30004(`DIAGNOSTICS_PORT`)로 내보냅니다. Phase 6의 RT 영향 평가는 평균 CPU 사용률이 아니라 이 값으로 합니다.

## 6. 관찰된 기존 부하 (SLAM과 무관)

SLAM 벤치마크 중 이미 실행 중이던 `camera_relay_node`(약 22%)와 `realsense2_camera_node`(약 12%)는 affinity가 지정되지 않아 **CPU 4**에서 주로 실행되었습니다. CPU 4는 RT IMU와 RL 스레드가 쓰는 코어입니다. SLAM은 이 코어를 사용하지 않습니다. 다만 RL을 함께 실행할 때는 카메라 스택의 CPU 고정 여부를 검토해야 합니다. 이번 작업에서는 변경하지 않았습니다.
