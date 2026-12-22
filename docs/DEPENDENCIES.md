# 외부 패키지와 라이브러리 (DEV-05, DEV-07)

| 항목 | 내용 |
|---|---|
| 기준 | 2026-12-18, 개발 PC(WSL2, Ubuntu 24.04.5, x86_64)에 설치된 버전 |
| 확인 방법 | apt: `dpkg-query -W -f='${Package} ${Version}\n' <패키지>`. pip: `~/.venvs/quad_policy/bin/pip list`. 라이선스: 설치된 `/opt/ros/jazzy/share/<패키지>/package.xml`의 `<license>`, `/usr/share/doc/<패키지>/copyright`, 헤더의 저작권 문구 |
| 설치 | `README.md` 1절의 apt 명령 두 개(1.1의 `ros-jazzy-ros-base ros-dev-tools`, 1.2의 패키지 목록). 가상환경을 쓰는 도구만 9절의 `python3-venv`도 |

## 올리기 전에

버전을 올리기 전에 전체 시험을 돌리고, 모두 통과해야 올린다(DEV-07).

1. `README.md` 4절: `colcon test` 뒤 `colcon test-result --verbose`가 실패 0, 건너뜀 0.
2. `README.md` 8절: `check_stand.py`, `check_walk.py`가 `OK`.
3. 정책·시뮬레이션 쪽(`onnxruntime_vendor`, `mujoco_ros2_control`, `control_toolbox`, `ros2_control`)을 올리면 `acceptance.py` 전체(약 55분)도 돌리고 `docs/notes/a-sim-results.md`에 적는다.
4. 올린 뒤 이 표의 버전을 고친다.

apt는 버전을 잠그지 않는다. ROS 저장소에 새 버전이 나오면 `apt upgrade`가 그대로 올린다. 지금은 이 표로 기록만 한다. 실제로 잠글지(`apt-mark hold` 또는 ROS 스냅샷 저장소)는 정하지 않았다.

## ROS 2 패키지 (apt, `ros-jazzy-*`)

| 패키지 | 버전 | 라이선스 | 쓰는 곳 |
|---|---|---|---|
| `ros-base` | 0.11.0-1noble.20261105.164630 | (메타 패키지) | 전체. `rclcpp`, `rclpy`, `std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `diagnostic_msgs` 등 |
| `rclcpp` | 28.1.23-1noble.20261105.084818 | Apache-2.0 | `quad_controller`, `quad_sim` |
| `rclpy` | 7.1.13-1noble.20261105.084753 | Apache-2.0 | `quad_bringup/scripts/*.py` |
| `diagnostic_msgs` | 5.3.8-1noble.20261105.060146 | Apache-2.0 | `quad_controller`의 `/diagnostics` |
| `ros2-control` (`controller_manager`, `hardware_interface`, `controller_interface`) | 4.50.0-1noble.20261105.150451 (셋 모두 4.50.0) | Apache-2.0 | `quad_controller`, `quad_sim`, launch. mock 하드웨어(`mock_components/GenericSystem`)도 `hardware_interface`에 들어 있다 |
| `ros2-controllers` (`joint_state_broadcaster`, `imu_sensor_broadcaster`) | 4.43.1-1noble.20261105.164907 (둘 모두 4.43.1) | Apache-2.0 | `/joint_states`, `/imu/data` |
| `control-toolbox` | 4.11.1-1noble.20261105.110503 | Apache-2.0 | `quad_core`의 속도 명령 변화율 제한(`RateLimiter`) |
| `realtime-tools` | 3.14.1-1noble.20261105.103417 | BSD-3-Clause | `quad_controller`의 실시간 버퍼와 발행기 |
| `pluginlib` | 5.4.6-1noble.20261031.122708 | BSD | `quad_controller`, `quad_sim` 플러그인 |
| `xacro` | 2.1.1-1noble.20261025.230251 | BSD | `quad_description` URDF |
| `robot-state-publisher` | 3.3.4-1noble.20261105.103958 | BSD | `/tf`, `/robot_description` |
| `launch-ros` | 0.26.13-1noble.20261105.085658 | Apache-2.0 | `quad_bringup/launch` |
| `ros2launch` | 0.26.13-1noble.20261105.125738 | Apache-2.0 | `ros2 launch` 명령. `acceptance.py`가 이것으로 시뮬레이션을 띄운다. `ros-base`에 들어 있다 |
| `mujoco-ros2-control` (+ `-plugins`, `-msgs`) | 0.1.4-1noble.20261106.003212 (셋 모두 0.1.4) | Apache-2.0 | MuJoCo 시뮬레이션(`sim.launch.py`) |
| `mujoco-vendor` (MuJoCo C 라이브러리 3.12.0) | 0.1.2-1noble.20261106.001359 | Apache-2.0 | `mujoco_ros2_control`이 쓴다 |
| `onnxruntime-vendor` (ONNX Runtime 1.24.3, CPU) | 0.1.1-1noble.20261010.180341 | 패키지 Apache-2.0, ONNX Runtime MIT | `quad_policy`의 추론 엔진 |
| `ament-cmake-gtest` | 2.5.7-1noble.20261025.230436 | Apache-2.0 | 모든 C++ 단위 시험 |
| `rmw-fastrtps-cpp` / `fastrtps` | 8.4.5-1noble.20261105.065411 / 2.14.7-1noble.20260911.035053 | Apache-2.0 | ROS 통신. WSL 설정은 `fastdds_wsl.xml` |
| `rosbridge-suite` (`rosbridge_server`, `rosbridge_library`, `rosapi`) | 2.7.1-1noble.20261106.030927 (셋 모두 2.7.1). 2026-12-22 Jetson에서 읽은 값 | BSD | `quad_bringup/launch/tp_bridge.launch.py`. TP 앱 WebSocket. `rosapi`는 띄우지 않는다 |
| `twist-mux` | 4.5.0-1noble.20261106.030648. 2026-12-22 Jetson에서 읽은 값 | Apache-2.0 | `tp_bridge.launch.py`. `/cmd_vel_teleop` → `/cmd_vel` |
| `image-proc`, `depth-image-proc` | 5.0.13 (apt 후보 값, 2026-12-22. 설치 뒤 `dpkg-query`로 확인) | BSD | `quad_navigation/launch/depth_obstacles.launch.py`. 뎁스 축소와 점군. 설치: `sudo apt install ros-jazzy-image-proc ros-jazzy-depth-image-proc` |

`ros-dev-tools` 1.0.3(colcon 등)도 설치되어 있다.

## 시스템 라이브러리 (apt)

| 패키지 | 버전 | 라이선스 | 쓰는 곳 |
|---|---|---|---|
| `libeigen3-dev` | 3.4.0-4build0.1 | MPL-2.0 | `quad_core`(헤더만) |
| `libyaml-cpp-dev` | 0.8.0+dfsg-6build1 | MIT | `quad_policy`의 모델 규격 파일 읽기 |
| `libssl-dev` (OpenSSL 3) | 3.0.13-0ubuntu3.18 | Apache-2.0 | `quad_policy`의 모델 sha256 확인 |
| `nlohmann-json3-dev` | 3.11.3-1 | MIT | `quad_policy` 시험(정답 자료 읽기)만 |
| `python3-numpy` | 1:1.26.4+ds-6ubuntu1 | BSD | `rclpy` 메시지 배열(스크립트가 직접 쓰지는 않는다) |
| `python3-venv` | 3.12.3-0ubuntu2.1 | PSF-2.0 (Python 라이선스) | 아래 가상환경을 만들 때만(`README.md` 9절) |

## Python 가상환경 (`~/.venvs/quad_policy`, pip)

빌드, 시험, 보행에는 쓰지 않는다. 두 도구만 쓴다.

| 패키지 | 버전 | 라이선스 | 쓰는 곳 |
|---|---|---|---|
| `mujoco` | 4.1.0 | Apache-2.0 | `src/quad_description/test/check_mjcf.py` |
| `onnxruntime` | 1.24.3 | MIT | `src/quad_policy/test/make_reference.py`(정책 시험의 정답 자료를 다시 만들 때)만 |
| `numpy` | 2.5.5 | BSD | 위 두 도구 |

시뮬레이션이 쓰는 MuJoCo는 `mujoco-vendor`의 C 라이브러리 3.12.0이고, `check_mjcf.py`가 쓰는 Python `mujoco`는 4.1.0이다. 두 버전이 다르다. `check_mjcf.py`가 MJCF를 시뮬레이션과 다르게 읽을 수 있는지는 확인하지 않았다.

## 정책 모델

| 파일 | 라이선스 | 쓰는 곳 |
|---|---|---|
| `models/s92d_65206/policy.onnx` 외 | `models/s92d_65206/LICENSE.robotlab`(Apache-2.0), `LICENSE.rsl_rl`(BSD-3-Clause, 저작권 ETH Zurich·NVIDIA) | `quad_policy`. sha256은 `src/quad_bringup/config/policy/moe_s92d_65206.yaml`이 확인한다 |

## 알아 둘 것

- **`libonnxruntime.so`는 ROS 환경을 불러와야 찾는다.** `libquad_controller.so`는 `libonnxruntime.so.1`을 필요로 하지만 RUNPATH가 없다(`readelf -d`로 확인). `/opt/ros/jazzy/setup.bash`가 `LD_LIBRARY_PATH`에 `/opt/ros/jazzy/opt/onnxruntime_vendor/lib`를 넣어서 찾는다. ROS 환경 없이 띄우면 적재에 실패한다.
- **`control_toolbox::rate_limiter`는 `quad_core`의 링크 의존에 `rclcpp`, `tf2`, `pluginlib`을 끌어온다.** `quad_core`는 `RateLimiter` 헤더 템플릿만 쓰지만, 이 CMake 대상의 링크 목록을 그대로 물려받는다. 그래서 `quad_core`를 빌드하려면 ROS 환경이 필요하다(DESIGN 7절).
- **`mujoco_ros2_control`은 launch할 때 `Using the legacy anti-windup technique is deprecated` 경고를 낸다.** 이 패키지 안의 경고이고, 이 저장소의 설정과는 상관없다. 동작에는 영향이 없다.
- **arm64.** `control-toolbox`, `onnxruntime-vendor`, `mujoco-ros2-control`이 packages.ros.org에 arm64로도 있다는 것은 2026-12-17에 감독 세션이 확인했다. 이 문서를 쓰면서 다시 확인하지는 않았다(DEV-08).
- 이 저장소의 패키지는 모두 버전 0.1.0, 라이선스 `Proprietary`다(각 `package.xml`).
