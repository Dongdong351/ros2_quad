# 센서 설정 (jetson_slam 재사용 및 GLIM 변환)

## 1. 원본 위치

| 항목 | 원본 파일 | 값 |
|---|---|---|
| LiDAR 장착 TF | `~/chung/jetson_slam/real.json` → `sensors.lidar` (`real.launch.py`가 `static_transform_publisher`로 발행) | parent `base_link`, child `livox_frame`, translation `[0.499396442, 0.000100187, 0.044356196]` m, quaternion xyzw `[0.600543247, -0.005931375, 0.799557954, -0.004439160]` |
| LiDAR 근거리 필터 | `real.json` `sensors.lidar.min_range_m` | 0.30 m |
| IMU 토픽 | `real.json` `imu_topic` | `/livox/imu` (MID-360s **내장 IMU**) |
| LiDAR 토픽, frame | `real.json`, `real.launch.py` | `/livox/lidar`, `livox_frame` |
| 드라이버 파라미터 | `real.launch.py` | `xfer_format 0`, `multi_topic 0`, `data_src 0`, `publish_freq 10.0`, `output_data_type 0`, `frame_id livox_frame` |
| 네트워크 | `~/robot_ws/src/livox_ros_driver2/config/MID360s_config.json` (로컬 수정본) | LiDAR `192.168.1.142`, host `192.168.1.5` (`enP7p1s0`), 포트 56100–56501 |
| 드라이버 점 Extrinsic | 같은 파일 `extrinsic_parameter` | 모두 0 (점군은 센서 원점 좌표 그대로) |
| 본체 URDF | `quadruped-robot-sim2real/rust/src/config/yuil_quadruped_robot_gen2.urdf` | `base→head` `(0.3782, 0, 0.01785)`, `head→lidar` `(0.11446, 0, 0.028336)` rpy `(0, 1.2217, 0)`, `base→imu` `(0.01, -2.5e-5, 0.057)` |

## 2. 기존 처리 방식 분석

- **IMU 선택**: jetson_slam은 MID-360s 내장 IMU를 씁니다. `jetson_node.py:217-229`에서 `base_link ← livox_frame` TF의 회전을 그대로 IMU 회전(`base_from_imu`)으로 사용합니다. 즉 **IMU 축 = 점군 축**으로 가정합니다. Livox 매뉴얼의 "IMU 데이터는 점군 좌표와 축이 같다"는 설명과 일치합니다.
- **IMU 단위**: `gyro.py`에 "Livox driver passes native acceleration in g and gyro in rad/s"라고 적혀 있습니다. 녹화 bag에서도 |a| ≈ 1.0을 확인했습니다.
- **시간 동기**: 점 단위 `timestamp` 필드(float64, epoch ns)를 사용합니다. IMU와 LiDAR는 같은 장치 시계를 쓰므로 별도 동기 장치가 없습니다.
- **Rust 제어기 IMU**: URDF의 `imu` 링크(본체 IMU, `/imu/data`)는 보행 제어용이며 jetson_slam과 GLIM은 사용하지 않습니다.

## 3. `real.json` LiDAR 회전 분해 (검증)

`real.json` 쿼터니언 = URDF lidar 링크 장착(pitch 1.2217 rad = 70°) × 링크 기준 Z축 180° × 약 3.9° 바닥 평면 보정입니다 (jetson_slam README 설명과 일치).

| 계산 | 결과 |
|---|---|
| `base_link→livox_frame` RPY (URDF 규약, fixed-axis XYZ) | (-3.044°, -73.798°, -177.078°) = (-0.053128091, -1.288024002, -3.090596143) rad |
| 센서 +Z(MID-360 위쪽)의 base 표현 | (0.960, -0.004, 0.279) → 거의 전방, 수평에서 16° 위 |
| 센서 +X의 base 표현 | (-0.279, -0.014, 0.960) → 위쪽 |
| 센서 Z축 기울기 (base Z 기준) | 73.82° |
| Ry(70°)·Rz(180°)와의 차이 | 3.91° (대부분 링크 기준 pitch -3.82°) |
| URDF lidar 링크 → livox_frame translation | (0.0040, 0.0001, 0.0057) m |

70°는 URDF 링크 값입니다. 실제 측정 프레임은 Z축 180° 회전과 보정이 더해져 **73.8°** 기울어져 있습니다. 70°를 따로 다시 적용하지 않았습니다.

### 독립 검증 2건 (녹화 bag `jetson_slam/maps/slam_retest_20261207_160246`)

1. **정지 중력 방향**: 첫 IMU 샘플의 a = (0.949, -0.004, 0.308) g, 정규화하면 (0.951, -0.004, 0.309)입니다. `real.json` 회전으로 예측한 base +Z의 센서 표현은 (0.960, -0.015, 0.279)이고 차이는 약 1.7°입니다. 로봇이 완전히 수평이 아닐 수 있으므로 회전 방향과 크기가 맞는 것으로 판단합니다.
2. **GLIM 초기 자세 추정**: `T_world_imu` 쿼터니언 (-0.0028, -0.588, -0.005, 0.809) → Y축 약 -72°. 장착 기울기 73.8°와 일치합니다.

## 4. GLIM에 적용한 값

| 항목 | 적용 위치 | 값 | 근거 |
|---|---|---|---|
| `base_link→livox_frame` | `quad_description/urdf/quad.urdf.xacro` `livox_frame_joint` | xyz `0.499396442 0.000100187 0.044356196`, rpy `-0.053128091 -1.288024002 -3.090596143` | `real.json` 쿼터니언의 정확한 변환. 왕복 오차 1.5e-16. `tf2_echo`로 쿼터니언 (0.601, -0.006, 0.800, -0.004) 재현 확인 |
| `livox_frame→livox_imu` | 같은 파일 `livox_imu_joint` | xyz `0.011 0.02329 -0.04412`, rpy 0 | Livox Mid-360S 매뉴얼: IMU 위치 (11.0, 23.29, -44.12) mm, 축 정렬 |
| `T_lidar_imu` | `quad_slam/config/glim/config_sensors.json` | `[0.011, 0.02329, -0.04412, 0, 0, 0, 1]` | GLIM 정의 `p_lidar = T_lidar_imu · p_imu` → 평행이동 = 점군 프레임에서 본 IMU 원점. URDF `livox_imu_joint`와 같은 값이어야 함 |
| `acc_scale` | `config_ros.json` | 9.80665 | 드라이버 가속도 단위 g (자동 감지 대신 명시) |
| `imu_frame_id` / `lidar_frame_id` / `base_frame_id` | `config_ros.json` | `livox_imu` / `livox_frame` / `base_link` | 드라이버가 IMU에도 `livox_frame`을 넣으므로 그대로 두면 GLIM의 `imu→lidar` TF가 자기 자신을 가리킴 |
| `publish_imu2lidar` | `config_ros.json` | false | `livox_frame→livox_imu`는 robot_state_publisher가 발행 (중복 TF 방지) |
| `distance_near_thresh` | `config_preprocess.json` | 0.3 m | `real.json` `min_range_m` |
| 점 단위 시간 | `config_sensors.json` `autoconf_perpoint_times: true` (기본값) | - | GLIM이 float64 절대 ns를 감지해 상대 시간으로 변환 (로그 확인) |

### 변환 방향 정리

- URDF/TF `base_link→livox_frame`는 `T_base_lidar`입니다 (자식 좌표를 부모로 옮김). jetson_slam `static_transform_publisher`의 `--frame-id base_link --child-frame-id livox_frame`과 같은 방향입니다.
- GLIM은 TF에서 `T_imu_base`를 조회해 `T_odom_base = T_odom_imu · T_imu_base`로 `odom→base_link`를 발행합니다 (`glim_ros2/src/glim_ros/rviz_viewer.cpp`).
- 드라이버 `extrinsic_parameter`는 0이므로 점군에 회전이 미리 적용되지 않습니다. 장착 회전은 TF 한 곳에서만 적용됩니다.

## 5. Self-filtering 판단

MID-360 수직 FOV는 센서 XY 평면 기준 -7°~+52°이고, 센서 Z축이 전방(base 기준 73.8° 기울어짐)을 향합니다. 따라서 센서 뒤쪽 7° 너머는 보지 않습니다. 앞다리 발(LiDAR 기준 약 0.23 m 뒤, 0.45 m 아래)은 약 27° 뒤에 있고 뒷다리와 몸통은 더 뒤에 있으므로 FOV 밖입니다. 머리와 카메라 등 근접 구조는 0.3 m 근거리 필터로 제거됩니다. 따라서 이번 단계에서는 별도 self-filter 노드와 `/joint_states` 의존성을 추가하지 않았습니다. 실기 점군에서 다리 반사가 보이면 GLIM `enable_cropbox_filter`를 먼저 검토합니다. (계산 기반 판단이며 실기 점군 육안 확인은 미완료)

## 6. 원본과 신규 설정의 차이

| 항목 | jetson_slam | ros2_quad | 이유 |
|---|---|---|---|
| LiDAR 장착 TF 발행 | `static_transform_publisher` (real.json) | URDF joint (robot_state_publisher) | 본체 URDF와 TF 트리 통합. 값은 동일 |
| IMU frame | 없음 (`livox_frame` 회전만 사용, 평행이동 무시) | `livox_imu` (매뉴얼 오프셋 포함) | GLIM의 IMU 사전적분에는 lever arm이 필요 |
| 지도 frame | 2D `map` | `map → odom → base_link` (GLIM) | 3D SLAM, REP-105 |
| D435IF 깊이 | 사용 | 사용 안 함 | 이번 범위는 LiDAR-IMU SLAM |
| Livox 설정 파일 | `robot_ws` 설치본 `MID360s_config.json` | `quad_slam/config/livox/MID360s_config.json` (같은 내용의 복사본) | 다른 WS 파일 수정에 영향받지 않도록 |

## 7. 미확인 사항

- **바닥 평면 보정 3.9°**: README는 "재장착 후 다시 확인"이라고 적고 있습니다. 녹화일(2026-12-07) 이후 재장착 여부를 확인하지 못했습니다.
- **Mid-360S IMU 오프셋**: 매뉴얼 값이며 개별 장치 캘리브레이션은 하지 않았습니다. GLIM은 LiDAR-IMU lever arm 오차 수 mm에 민감하지 않습니다.
- **URDF `lidar` 링크 mesh 위치**: 시각화용 mesh는 URDF 원래 위치(70°)에 그대로 두었습니다. 측정 프레임 `livox_frame`과 약 3.9° 차이가 나는 것은 의도된 것입니다.
- ~~LiDAR 네트워크 연결~~ **확인 완료** (2026-12-16): 새 WS의 설정으로 `/livox/lidar` 9.8 Hz, `/livox/imu` 200 Hz 수신 (`BENCHMARK.md` §6).
- **실기 이동 중 지도 품질**: 녹화 bag(같은 장착 상태)으로만 확인했습니다. 실기 실시간 확인은 정지 상태에서만 했습니다.
