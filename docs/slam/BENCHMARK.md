# 벤치마크와 검증 결과

§1–§4는 **녹화 bag 재생** 결과이고, §6은 **실기 센서 실시간(정지 상태)** 결과입니다. RL 동시 실행, RT jitter, 장시간 구동, 실기 이동 Mapping은 아직 측정하지 않았습니다 (§5).

## 1. 조건

| 항목 | 값 |
|---|---|
| 입력 | `~/chung/jetson_slam/maps/slam_retest_20261207_160246` (2026-12-07, 이 로봇의 Mid-360S): `/livox/lidar` 2349개(10 Hz, 스캔당 19,968점), `/livox/imu` 46,985개(200 Hz), 235 s |
| 실행 | `scripts/replay_bag.sh <bag> 1.0`: 실시간 1.0배, `--clock`, `start_driver:=false` |
| GLIM | 1.2.2 CPU, `quad_slam/config/glim` (odometry_cpu + passthrough + pose_graph). sudo 없이 deb을 풀어 실행 (`GLIM_PREFIX`). 바이너리는 PPA 설치본과 같음 |
| CPU | 모든 SLAM 프로세스 `taskset -c 5-7`. 측정 스크립트는 CPU 0 |
| 동시 실행 | 기존 카메라 스택(`realsense2_camera_node`, `camera_relay_node`, affinity 미지정). RL 제어기는 **OFF** |
| 도메인 | 113, LOCALHOST (테스트 격리) |
| 측정 | `scripts/benchmark.sh 210` (tegrastats + psutil, 1 Hz). 원자료는 `docs/benchmarks/replay_glim_run2_*` |

## 2. 자원 사용 (Test 2 상당: RL OFF, GLIM ON, bag 입력)

| 프로세스 | CPU % (한 코어 = 100) mean / p95 / p99 / max | RSS mean / max | 스레드 | affinity |
|---|---|---|---|---|
| glim_rosnode | 48.0 / 62.6 / 72.7 / 82.5 | 221 / 309 MB | 25 | 5,6,7 |
| odom_bridge | 1.3 / 2.0 / 3.0 / 3.0 | 32.5 MB | 17 | 5,6,7 |
| robot_state_publisher | 0.1 / 1.0 / 1.0 / 1.0 | 32 MB | 14 | 5,6,7 |

첫 번째 재생(`replay_glim_only_*`)의 GLIM 결과는 48.2 / 63.5 / – / 79.5 %로 재현되었습니다. RSS는 지도가 커지면서 늘어납니다 (26 m 경로 기준 최대 309 MB). 장시간 증가율은 아직 측정하지 않았습니다.

| 시스템 | mean / p95 / max |
|---|---|
| CPU 1, 2, 3 (격리 RT 코어) | 0 / 0 / 0 % (SLAM 프로세스가 실행되지 않음) |
| CPU 4 | 25.6 / 64.8 / 81 %: **기존 카메라 스택**(측정 시 `camera_relay_node` 약 22%, `realsense2_camera_node` 약 12%가 CPU 4에서 실행). SLAM 아님 |
| CPU 5 / 6 / 7 | 33.6 / 32.7 / 32.4 % 평균 (GLIM + bag play 약 5% + 카메라 스택 일부) |
| GPU (GR3D_FREQ) | 0 / 0 / 0 % → GLIM의 GPU 사용 없음. `ldd`로 CUDA 미링크도 확인 |
| VDD_IN | 9.48 W 평균 / 10.62 W 최대. 시작 전 단일 샘플(카메라 스택 실행 중)은 8.52 W → 증가분 약 1 W (bag 재생 포함, 대략적인 값) |
| 온도 (cpu / tj) | 46.9 °C 평균 / 48.1 °C 최대 |
| RAM (시스템) | 4.61 GB 평균 / 4.69 GB 최대 |

## 3. 처리 성능

| 항목 | 결과 | 근거 |
|---|---|---|
| Odometry 출력 주기 | 9.8 Hz (입력 10 Hz) | `/diagnostics` `odom_rate_hz` (5 s 창) |
| 마지막 출력 경과 시간 | 0.10 s | `/diagnostics` `last_odom_age_s` |
| 스캔 시작 stamp → `/odom` 발행 | 0.092 s. 스캔 길이가 100 ms이므로 스캔이 끝난 직후 출력. `/clock` 40 Hz 해상도 때문에 ±25 ms | `/diagnostics` `stamp_to_publish_latency_s` |
| 처리 여유 | 235 s bag을 offline(`glim_rosbag`)으로 **44 s**에 처리 (약 5.3배 실시간, CPU 5-7, 4 GB MCAP 읽기 포함) | `ab/cfg_base` 실행 |
| Queue 적체 | 실시간 재생 중 출력이 입력을 따라감 (9.8 Hz). bag 종료 후 GLIM이 바로 idle 상태가 됨 | 위 항목 |
| 지도 저장 | 0.6 s, dump 15 MB, PLY 1.9 MB (154,760점, 서브맵 16개) | 로그 `saved`, `save_map.sh` |
| IMU 초기화 | 첫 스캔 이후 약 3 s | 로그 `initial IMU state estimation result` |

## 4. 지도·위치 품질 (ground truth 없음, 정성 평가와 일관성 평가만)

| 항목 | 결과 |
|---|---|
| 경로 | 26.0 m, 231 s, 약 5 m 구간을 두 번 왕복하고 시작점으로 복귀 |
| 끝점 - 시작점 | (-0.05, -0.08, **+0.26**) m. 수평 0.09 m |
| Loop closure | offline 디버그 로그 기준 후보 29개 평가, **25개 채택** (inlier ≥ 0.5, 0.36–1.00) |
| 최적화 보정량 | 최적화 전후 pose 차이 최대 6 mm. 이 경로에서는 오도메트리 drift가 작아 보정이 작음 |
| z +0.26 m 해석 | `odom_factor_stddev`를 1e-3에서 1e-2로 완화해도(loop 영향 10배) 끝점 z가 0.27 m로 유지됨 → loop가 이 높이 차이를 **확인**함. 지도에서 바닥은 시작 `base_link` 기준 z = -0.07 m이고 첫 서브맵은 z = 0.41 m → 엎드린 자세로 시작해 일어선 것과 일치. drift가 아니라 실제 자세 변화로 보이지만 확인하지 않음. 기본값 1e-3 유지 |
| 바닥 평면 | 기울기 **0.12°**, 평면 잔차 2.1 cm (점 9,961개). 장착 Extrinsic 회전이 틀리면 이 값이 크게 나와야 함 |
| 벽·천장 | 상면도와 측면도에서 벽이 한 겹, 천장(z ≈ 2.9 m)과 바닥이 평행 (`docs/benchmarks/replay_map_top.png`, `replay_map_side.png`) |
| 원거리 이상점 | 18,671점(12%)이 반경 15 m 또는 \|z\| 3 m 밖 (창·유리 너머 반사로 추정). PLY에 그대로 포함 |

## 5. 미측정 항목과 측정 절차

| 테스트 | 상태 | 절차 |
|---|---|---|
| 실기 센서 실시간 (Livox 드라이버 포함) | **미실행** (센서 연결 확인 불가) | `run_mapping.sh` + `benchmark.sh 300 live_glim --proc glim_rosnode livox_ros_driver2_node odom_bridge` |
| Test 1: RL ON / GLIM OFF | 미실행 (모터 구동 승인 필요) | 제어기 실행 후 `benchmark.sh 300 rl_only --proc <제어기 바이너리>`, 동시에 TCP 30004 진단 스트림의 채널별 `start_lateness`(p99/max)와 `deadline_misses` 기록 |
| Test 3: RL ON / GLIM ON (정지) | 미실행 | 위와 같음 + `run_mapping.sh`. Test 1과 `deadline_misses`, lateness p99/max를 비교. 평균 CPU 사용률로 판단하지 않음 |
| Test 4: 실제 보행 + Mapping | 미실행 (안전 구역과 승인 필요) | Test 3 + 직진, 회전, 폐루프 경로 |
| 장시간 (≥30분) RSS, 온도 | 미실행 | `benchmark.sh 1800 long_run` |
| 절대 위치 정확도 | 측정 불가 (ground truth 없음) | 줄자로 잰 기준점 왕복 또는 모션캡처 필요 |

CPU 4 주의: RL과 IMU RT 스레드가 쓰는 CPU 4에서 이미 카메라 스택이 최대 81%까지 사용 중입니다. SLAM은 CPU 4를 쓰지 않지만 Test 1/3에서 카메라 스택이 RL 지연에 주는 영향을 별도로 확인해야 합니다.

## 6. 실기 센서 실시간 (정지 상태, RL OFF)

2026-12-16 12:13. `run_mapping.sh map_name:=live_stationary_test` (드라이버 + URDF + GLIM + bridge), 센서와 로봇 정지, 도메인 113 LOCALHOST. 원자료: `docs/benchmarks/live_stationary_*`.

| 항목 | 결과 |
|---|---|
| 센서 입력 | `/livox/lidar` 9.81–9.85 Hz, `/livox/imu` 200.1 Hz (192.168.1.142, 새 WS의 `MID360s_config.json` 사용) |
| `/odom` | 9.93 Hz (58 s 동안 575개), frame `odom` → `base_link` |
| 정지 drift | 58 s 동안 최대 9.9 mm, 마지막 위치 변화 (-6.6, 1.5, 0.4) mm |
| 스캔 시작 → `/odom` 발행 (wall clock) | 0.11–0.12 s (스캔 길이 0.1 s → 스캔 종료 후 약 10–20 ms) |
| glim_rosnode | CPU 40.3 / 43.8 / 44.8 / 45.7 % (mean/p95/p99/max), RSS 178 / 182 MB, 22 스레드, affinity 5-7 |
| livox_ros_driver2_node | CPU 17.3 / 18.9 / 19.6 / 20.2 %, RSS 47 / 49 MB, 21 스레드, affinity 5-7 |
| odom_bridge / robot_state_publisher | 0.5 % / 0.03 %, 각각 약 32 MB |
| CPU 1–3 | 0 % |
| GPU | 0 % |
| VDD_IN | 9.42 W 평균 (카메라 스택 실행 중) |
| 지도 저장 | `save_map.sh`가 실행 중인 GLIM을 멈추고 dump와 PLY를 생성 (1 submap, 1,671점: 정지 상태라 키프레임이 적음) |

### 관찰된 경고

- **시작 시점의 시간 경고**: 드라이버 시작 직후 약 0.1 s 동안 GLIM이 `large time difference between points and imu`(약 -1.0 s)와 `large time gap between consecutive LiDAR frames`(0.5–1.4 s)를 648번 출력했습니다. 모두 IMU 초기화(12:13:27.225) 이전에 발생했고 이후에는 다시 나타나지 않았습니다. 드라이버가 시작할 때 몰아서 보내는 데이터 때문인 것으로 봅니다. 시작 후 약 3초 동안 센서를 움직이지 않도록 README에 적어 두었습니다.
- **드라이버 종료 시 segfault**: `livox_ros_driver2_node`가 `Livox Lidar SDK Deinit completely!`와 `lddc destory` 이후 exit -11로 종료됩니다. 데이터 처리가 모두 끝난 뒤의 종료 경로 문제이며(업스트림 드라이버) GLIM의 저장에는 영향이 없습니다.
