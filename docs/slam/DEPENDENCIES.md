# 의존성, 버전, 라이선스

## 1. 신규 설치 필요 (시스템, sudo)

`scripts/install_dependencies.sh`. 공식 koide3 PPA의 arm64 **CPU 빌드**만 설치합니다. 2026-12-16에 `apt-get -s`로 시뮬레이션한 결과입니다.

| 패키지 | 버전 | 설치 위치 | 라이선스 |
|---|---|---|---|
| ros-jazzy-glim-ros | 1.2.2-0noble (glim_ros2 태그 v1.2.2 = `fc72f46`) | /opt/ros/jazzy | MIT |
| ros-jazzy-glim | 1.2.2-0noble (glim 태그 v1.2.2 = `faa264a`) | /opt/ros/jazzy | MIT |
| libgtsam-points-dev | 1.2.2 | /usr/local | MIT |
| libgtsam-notbb-dev | 4.3.0 (soname `libgtsam.so.4`, 파일 4.3a1) | /usr/local | BSD-3-Clause (GTSAM) |
| libiridescence-dev | 1.1.3 (뷰어 라이브러리. 링크 의존성일 뿐이며 온보드 뷰어는 비활성화) | /usr/local | MIT |
| libmetis5 | 5.1.0.dfsg-7build3 (Ubuntu) | /usr/lib | Apache-2.0 |

- 제거되거나 업그레이드되는 패키지는 없습니다. 986개 파일 중 기존 파일과 겹치는 파일도 없습니다 (deb 내용과 파일시스템 대조).
- 설치하지 않는 것: `*-cuda12.6`/`*-cuda13.1` 변형, 업스트림 문서의 `libboost-all-dev libglfw3-dev libmetis-dev`(소스 빌드용), Livox SDK2·driver(기존 것 재사용).
- 필요한 디스크 용량은 약 75 MB입니다.

### GTSAM soname 충돌과 대응

`ros-jazzy-gtsam 4.2.0`(ros-jazzy-rtabmap 의존성)과 GLIM의 GTSAM 4.3이 같은 soname `libgtsam.so.4`를 씁니다. ROS를 source하면 `LD_LIBRARY_PATH`의 `/opt/ros/jazzy/lib/aarch64-linux-gnu`가 먼저 검색되어, 그대로 두면 GLIM이 4.2를 로드합니다 (ABI 불일치).
대응: `slam.launch.py`가 **glim_rosnode 프로세스에만** `LD_LIBRARY_PATH=/usr/local/lib:...`를 지정합니다 (`glim_lib_path` 인자). rtabmap과 시스템 전역 설정은 바꾸지 않습니다. `ldd`로 glim_rosnode와 모든 GLIM 모듈이 4.3을 로드하고 CUDA 라이브러리를 링크하지 않는 것을 확인했습니다.

### sudo 없이 평가하는 방법 (에이전트가 사용한 방법)

```bash
# deb을 내려받아 임의 디렉터리에 풀기 (시스템 변경 없음)
dpkg -x <각 .deb> $GLIM_PREFIX
GLIM_PREFIX=$GLIM_PREFIX ./scripts/run_mapping.sh     # 또는 replay_bag.sh
```

`scripts/env.sh`가 `GLIM_PREFIX`를 `AMENT_PREFIX_PATH`/`LD_LIBRARY_PATH`/`glim_lib_path`에 반영합니다. 운영 환경에서는 PPA 설치를 사용합니다.

## 2. 재사용 (설치·빌드하지 않음)

| 구성 | 위치 | 버전 | 라이선스 |
|---|---|---|---|
| Livox SDK2 | `/usr/local/lib/liblivox_lidar_sdk_shared.so` (`~/Livox-SDK2`) | `08f523c930b2` | MIT |
| ROS 2 Jazzy 패키지 | robot_state_publisher, xacro, tf2_ros, tf2_eigen, nav_msgs, diagnostic_msgs, rosbag2 + mcap, rviz2 | 설치되어 있음 | Apache-2.0 / BSD |
| Python | numpy, psutil (benchmark), rosbag2_py | 설치되어 있음 | BSD |

### 소스로 빌드하는 외부 패키지 (`quad.repos`)

`scripts/fetch_external.sh`가 아래 버전을 `src/external/`에 받습니다. 소스는 git에 올리지 않고 버전만 `quad.repos`에 고정합니다. 원본은 수정하지 않습니다. `scripts/build.sh`가 함께 빌드합니다 (빌드 옵션은 `colcon.meta`).

| 패키지 | 버전 | 용도 | 라이선스 |
|---|---|---|---|
| lidar_localization_ros2 | `360d792` (github.com/rsasaki0109/lidar_localization_ros2) | 저장 지도 위 위치 추정 (`scripts/run_localization.sh`) | BSD-2-Clause |
| ndt_omp_ros2 | `f8baeef` (github.com/rsasaki0109/ndt_omp_ros2) | NDT 정합. lidar_localization_ros2가 쓴다 | BSD-2-Clause |
| livox_ros_driver2 | `4a1def9` (github.com/Livox-SDK/livox_ros_driver2) | MID-360S 드라이버. Livox SDK2가 `/usr/local`에 있어야 한다. LiDAR 설정은 `quad_slam/config/livox/`의 것을 쓴다 | MIT |

2026-12-23 이전에는 `~/chung/lidarloc_ws`와 `~/robot_ws`의 빌드를 썼습니다. 같은 커밋입니다.

## 3. 신규 패키지 (이 WS)

| 패키지 | 빌드 | 내용 |
|---|---|---|
| quad_description | ament_cmake | Gen2 URDF 복사본(`quadruped-robot-sim2real@9be97e18`, collision 제거) + visual mesh 21개 + Livox frame xacro |
| quad_slam | ament_cmake (C++ `odom_bridge`) | GLIM CPU config, Livox config, sensors/slam launch |
| quad_slam | ament_cmake | `mapping.launch.py`, RViz 설정 |

만들지 않은 패키지: `yuil_mapping`(지도 저장은 GLIM 내장 dump와 `scripts/export_map.py`로 충분), `third_party/`(외부 패키지는 apt와 기존 WS에서 가져옴).
