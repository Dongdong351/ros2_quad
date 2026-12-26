# 아키텍처

```text
Jetson Orin NX
├── 기존 RT 제어 (변경 없음): CPU1 CAN · CPU2 motion · CPU3 net · CPU4 IMU+RL
└── ros2_quad  (ROS_DOMAIN_ID=7, taskset -c 5-7. Nav2와 지도 화면만 4-7)
    │
    ├── livox_ros_driver2 (재사용) ── /livox/lidar  PointCloud2 10 Hz, frame livox_frame,
    │                                 점마다 float64 'timestamp'(epoch ns)
    │                              └─ /livox/imu    Imu 200 Hz, frame livox_frame, 가속도 단위 g
    ├── robot_state_publisher ─────── /tf_static, /robot_description (quad.urdf.xacro)
    ├── glim_rosnode (CPU)
    │     전처리(근거리 0.3 m, 랜덤 voxel 10k점) → IMU 사전적분 + 점 단위 deskew
    │     → 키프레임 GICP 오도메트리(fixed-lag 5 s) → passthrough 서브맵
    │     → pose graph + VGICP loop closure (비동기)
    │     출력: TF map→odom→base_link, /glim_ros/odom(child livox_imu), /map_3d(transient local), /glim_ros/*
    │     종료(SIGINT) 시 maps/3d/<map>/glim_dump 저장
    └── odom_bridge ─────────────── /odom (child base_link, twist는 base_link 기준), /diagnostics 1 Hz
```

## TF 트리

```text
map ─(GLIM)─ odom ─(GLIM)─ base_link ─(URDF)─ base ─ head ─ lidar/camera ...   (본체 mesh)
                                      ├(URDF)─ imu                               (보행용 본체 IMU, GLIM 미사용)
                                      └(URDF)─ livox_frame ─(URDF)─ livox_imu    (측정 프레임)
```

- 각 TF는 발행 주체가 하나입니다. GLIM의 `imu→lidar` 발행은 끄고(`publish_imu2lidar: false`) URDF가 그 TF를 담당합니다.
- `map→odom`은 loop closure 보정만 담고 `odom→base_link`는 연속입니다 (GLIM 설계, REP-105).
- 다리 revolute joint는 `/joint_states`가 없으면 TF가 나오지 않습니다. 도메인 103에는 `/joint_states`가 없으므로 RViz에서 다리가 보이지 않는 것이 정상입니다. SLAM은 다리 TF를 사용하지 않습니다.

## 인터페이스 (향후 Nav2용)

| Topic | Type | Frame | QoS |
|---|---|---|---|
| `/odom` | nav_msgs/Odometry | `odom` → `base_link`, twist는 base_link | reliable, depth 10 |
| `/tf` | map→odom, odom→base_link | 스캔 시작 시각 stamp | - |
| `/map_3d` | PointCloud2 (전역 지도, 서브맵 갱신 시) | `map` | reliable, transient local, depth 1 |
| `/glim_ros/aligned_points_corrected` | PointCloud2 (현재 스캔) | `map` | depth 10 |
| `/diagnostics` | DiagnosticArray | `quad_slam: GLIM odometry` | - |

원점: GLIM의 `odom` 원점은 중력 정렬된 **초기 IMU(`livox_imu`) 위치**이므로, 시작 시 `odom→base_link`는 0이 아니라 약 (0.46, -0.03, -0.05) m입니다 (실기 확인).

공분산: GLIM은 오도메트리 공분산을 제공하지 않으므로 `/odom`의 공분산은 0입니다. Nav2나 robot_localization을 붙일 때 값을 정해야 합니다. 각속도는 GLIM이 내보내지 않으므로 연속 자세를 차분해 계산합니다.

## CPU 배치

GLIM, 위치 추정기, LiDAR 드라이버는 `taskset -c 5-7`로 실행합니다 (빌드, bag 기록·재생 포함). Nav2와 지도 화면은 `taskset -c 4-7`로 실행합니다 (`scripts/env.sh`의 `NAV_CPUS`). GLIM 내부 스레드 수는 `num_threads: 2`(전처리, 오도메트리, loop 검출 각각)와 `OMP_NUM_THREADS=3`(할당 CPU 수)입니다. GTSAM은 TBB 없는 빌드(`libgtsam-notbb`)라 TBB 스레드 풀이 생기지 않습니다. 벤치마크 스크립트는 CPU 0에서 실행합니다.

## 지도 저장

GLIM은 종료 시에만 지도를 저장합니다. `mapping.launch.py`를 Ctrl+C로 끄거나 `scripts/save_map.sh`(glim_rosnode에 SIGINT를 보낸 뒤 저장이 끝날 때까지 대기)를 사용합니다. 종료 신호 후 대기 시간은 120 s(`sigterm_timeout`)입니다.

```text
maps/3d/<map_name>/
├── metadata.json       생성 시각, 호스트, 설정 경로, CPU, 도메인
├── glim_config/        사용한 GLIM 설정 전체 사본 (T_lidar_imu 포함)
├── glim_dump/          GLIM 원본: graph.bin/values.bin(pose graph), 000NNN/(서브맵 점·공분산·프레임별 pose·IMU bias)
│   ├── odom_lidar.txt  스캔별 LiDAR pose, loop 보정 전 (TUM)
│   └── traj_lidar.txt  스캔별 LiDAR pose, 최적화 후 (TUM): 향후 ray casting용 센서 원점
└── map.ply             export_map.py 결과 (map frame, float xyz)
```
