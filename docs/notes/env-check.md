# WSL 환경 확인 결과 (작업 1)

확인일 2026-12-16. Ubuntu 24.04 `noble`, 커널 `6.18.33.2-microsoft-standard-WSL2`, ROS 2 Jazzy.
설치 버전: `ros-jazzy-mujoco-ros2-control` 0.1.4, `ros-jazzy-controller-manager` 4.50.0, MuJoCo(Python, venv) 4.1.0.
플러그인 소스는 0.1.4 태그를 읽었고, 소스의 `include/`는 설치된 `/opt/ros/jazzy/include/mujoco_ros2_control/`와 `diff -rq`로 같다.

모든 셸에서 먼저 `source ros2/wsl_env.sh`를 한다(아래 "WSL 통신 문제").

## 결론 일곱 개

| 번호 | 결론 | 근거 |
|---|---|---|
| Q1 | 예. WSLg에서 뷰어 창이 뜬다. 화면 없이: launch 인자 `headless:=true`, 하드웨어 파라미터 `<param name="headless">true</param>` | 뷰어 창은 동완이 2026-12-16 확인. headless 실행 로그 `Running in HEADLESS mode.`. 데모 URDF `test_robot.urdf`의 `<param name="headless">$(arg headless)</param>`. 소스 `mujoco_system_interface.cpp:341` |
| Q2 | `mit_to_effort` | 플러그인은 명령 인터페이스로 `position`, `velocity`, `effort`(`torque`, `force`는 같은 값)만 받는다. 다른 이름은 `Unsupported command interface '...' for joint '...'. Skipping it!` 경고 후 무시된다(`mujoco_system_interface.cpp:1696~1704`, 내보내기는 `:755~775`) |
| Q3 | 아래 "Q3 조각" | `docs/hardware_interface.rst` IMU 절, `mujoco_system_interface.cpp:592~672, 1069~1087, 2114~2165`, MuJoCo 4.1.0 실측 |
| Q4 | `/mujoco_ros2_control_node/set_pause`, `/mujoco_ros2_control_node/step_simulation`, `/mujoco_ros2_control_node/reset_world`. 규칙은 아래 "Q4 규칙" | 실행 중 `ros2 service list` 출력, 서비스 호출 실측 |
| Q5 | 있음. 하드웨어 파라미터 `odom_free_joint_name` + `odom_topic`, 타입 `nav_msgs/msg/Odometry`. 아래 "Q5 세부" | `mujoco_system_interface.cpp:421~465, 1130~1162`, `docs/hardware_interface.rst` 44~47줄 |
| Q6 | 패키지 `mujoco_ros2_control`, 실행 파일 `ros2_control_node` (`/opt/ros/jazzy/lib/mujoco_ros2_control/ros2_control_node`). `use_sim_time: True` 필요. `controller_manager` 패키지의 같은 이름 실행 파일은 쓰지 않는다 | `ros2 pkg executables mujoco_ros2_control`, 데모 실행 중 `ps` 출력, `docs/hardware_interface.rst` "a slightly modified ros2_control node is required" |
| Q7 | `controller_manager` 4.50.0(`hardware_interface`, `controller_interface`도 4.50.0). `SystemInterface`: `/opt/ros/jazzy/include/hardware_interface/hardware_interface/system_interface.hpp`, `ControllerInterface`: `/opt/ros/jazzy/include/controller_interface/controller_interface/controller_interface.hpp`, `ChainableControllerInterface`: `/opt/ros/jazzy/include/controller_interface/controller_interface/chainable_controller_interface.hpp` | `dpkg -l`, 각 `package.xml`의 `<version>`, 헤더의 `class ... :` 줄 |

### Q2 세부
- `effort` 명령은 MJCF 액추에이터가 `motor`(또는 `general`)일 때만 쓸 수 있다. `position`/`velocity` 액추에이터에 `effort`를 붙이면 오류 로그가 난다(`mujoco_system_interface.cpp:1788~1800`).
- 데모의 `list_hardware_interfaces` 결과에도 명령 인터페이스는 `joint1/position` 같은 표준 이름만 있다.
- 따라서 `kp`, `kd`, `q_des`, `dq_des`, `tau_ff`를 받아 `tau = kp(q_des - q) + kd(dq_des - dq) + tau_ff`로 바꿔 `effort`에 쓰는 체인 컨트롤러(작업 14의 `mit_to_effort`)가 필요하다.

### Q3 조각

`<ros2_control>`(xacro):

```xml
<sensor name="imu">
  <param name="mujoco_type">imu</param>
  <param name="mujoco_sensor_name">imu</param>  <!-- MJCF 센서 이름 앞부분. 없으면 sensor name을 쓴다 -->
  <state_interface name="orientation.x"/>
  <state_interface name="orientation.y"/>
  <state_interface name="orientation.z"/>
  <state_interface name="orientation.w"/>
  <state_interface name="angular_velocity.x"/>
  <state_interface name="angular_velocity.y"/>
  <state_interface name="angular_velocity.z"/>
  <state_interface name="linear_acceleration.x"/>
  <state_interface name="linear_acceleration.y"/>
  <state_interface name="linear_acceleration.z"/>
</sensor>
```

MJCF(`base_link` 몸체 안에 사이트, 사이트 축을 `base_link`와 같게 둔다):

```xml
<body name="base_link" ...>
  <site name="imu" pos="0 0 0" quat="1 0 0 0"/>
</body>
...
<sensor>
  <framequat name="imu_quat" objtype="site" objname="imu"/>
  <gyro name="imu_gyro" site="imu"/>
  <accelerometer name="imu_accel" site="imu"/>
</sensor>
```

생기는 상태 인터페이스(10개): `imu/orientation.{x,y,z,w}`, `imu/angular_velocity.{x,y,z}`, `imu/linear_acceleration.{x,y,z}`. `<state_interface>`로 적은 것만 내보낸다. `*_covariance` 이름도 받지만 노이즈가 0이면 0이다.

확인한 사실:
- 사원수 순서: MuJoCo `framequat`의 sensordata는 `(w, x, y, z)` 순서이고, 플러그인이 `[0]→orientation.w, [1]→x, [2]→y, [3]→z`로 옮긴다(`mujoco_system_interface.cpp:1072~1075`). ROS 쪽 이름은 그대로 믿으면 된다. MuJoCo 4.1.0에서 yaw 90°인 몸체의 `framequat`가 `[0.7071, 0, 0, 0.7071]`(= qpos의 w,x,y,z)로 나왔다.
- 자세 기준: `framequat`에 `reftype`이 없으면 세계 좌표계 기준 사이트 자세다.
- `gyro`: 사이트 좌표계, rad/s. yaw 90°로 돌린 몸체에 몸체 x축 회전을 주자 `gyro = [1, 0, 0]` (세계 기준으로는 `[0, 1, 0]`).
- `accelerometer`: 사이트 좌표계, 중력 반력을 포함한다. 바닥에 놓인 수평 몸체에서 `[0, 0, +9.81]`, 자유 낙하 중 `[0, 0, 0]`. 실제 IMU와 같은 부호다.
- 이름 규칙: MJCF 센서 이름은 `<mujoco_sensor_name>` + 접미사 `_quat`, `_gyro`, `_accel`. 셋 중 하나라도 없으면 `Failed to find IMU sensor` 오류를 내고 그 IMU를 건너뛴다(인터페이스가 안 생긴다).
- 주의: 접미사를 바꾸는 `orientation_mjcf_suffix`, `angular_velocity_mjcf_suffix`, `linear_acceleration_mjcf_suffix`는 소스에서 `<hardware>`의 파라미터로 읽는다(`get_hardware_info().hardware_parameters`, `:2119~2124`). 문서 예시처럼 `<sensor>` 안에 두면 무시된다. 기본 접미사를 쓰면 문제없다.
- `noise` 속성(표준편차)을 MJCF 센서에 주면 플러그인이 가우시안 노이즈를 더한다.

### Q4 규칙
- 서비스(노드 이름은 `mujoco_ros2_control_node`. 문서 예시의 `/ros2_control_node/...`는 이 설치와 다르다):
  - `/mujoco_ros2_control_node/set_pause` (`mujoco_ros2_control_msgs/srv/SetPause`, 요청 `bool paused`)
  - `/mujoco_ros2_control_node/step_simulation` (`.../StepSimulation`, 요청 `uint32 steps`). 일시정지 상태에서만 된다. 실행 중이면 즉시 `success=False, "Cannot step simulation: simulation is not paused."`. 다 끝날 때까지 블록한다.
  - `/mujoco_ros2_control_node/reset_world` (`.../ResetWorld`, 요청 `string keyframe`, `SimulationState state_overrides`). `keyframe`이 비면 시작 시 저장한 상태로 돌아간다.
  - `/mujoco_ros2_control_node/set_free_joint_state` (`.../SetFreeJointState`)
- 실측(데모, timestep 0.002): 일시정지 2초 동안 `/clock` 0건, 시각 그대로. `steps: 100` → 시각 +0.200 s. 재개 1초 뒤 +0.998 s.
- `/clock`은 물리 스텝마다 나간다(데모에서 `ros2 topic hz /clock` 약 486~497 Hz = 1/0.002 × 실시간 배율). 일시정지 중에는 시계가 멈추므로 `use_sim_time`인 컨트롤러 매니저의 갱신도 멈춘다.
- timestep과 update_rate:
  - 물리 스레드는 컨트롤러 매니저와 별개로 벽시계 × `sim_speed_factor` 속도로 MJCF `timestep`마다 한 스텝씩 진행한다. 매 스텝 전에 마지막 `write()`가 넣은 명령을 적용하고(`apply_staged_control_inputs`), 다음 `write()`까지 그 값을 유지한다.
  - 컨트롤러 매니저(`mujoco_ros2_control`의 `ros2_control_node`)는 시뮬레이션 시각으로 `1/update_rate`만큼 잔 뒤 `read → update → write`를 한다(`mujoco_ros2_control_node.cpp:155~174`). 물리와 한 스텝씩 맞물리는 방식(lockstep)은 아니다.
  - 확인은 `on_init`에서 하나뿐이다: `timestep > 1/rw_rate`이면 `MuJoCo simulator frequency ... is smaller than the controller manager's update rate` 경고만 낸다(`mujoco_system_interface.cpp:491~503`). 실패시키지는 않는다. `rw_rate`는 `<ros2_control>`에 따로 주지 않으면 컨트롤러 매니저 `update_rate`와 같다(데모 `list_hardware_components` 결과 `rw_rate=100` = `update_rate: 100`).
  - 규칙: `timestep <= 1/update_rate`이고, `1/update_rate`가 `timestep`의 정수배가 되게 한다. 500 Hz면 `timestep` 0.002 또는 0.001(기존 MJCF는 0.001 → 제어 한 틱에 물리 2스텝).
- 초기 자세 선택(우선순위 높은 순):
  1. 하드웨어 파라미터 `override_start_position_file`(비어 있지 않고 읽기에 성공한 경우). 이것이 있으면 `initial_keyframe`은 무시된다.
  2. 하드웨어 파라미터 `initial_keyframe` = MJCF `<keyframe><key name="...">`의 이름. `mj_resetDataKeyframe`으로 `qpos`(자유 관절 포함), `qvel`, `ctrl`을 모두 적용한다. 이름이 없으면 `Failed to find keyframe` → 액추에이터 등록 실패 → 하드웨어 `on_init` 실패.
  3. 둘 다 없으면 `<ros2_control>` 관절의 `<state_interface name="position"><param name="initial_value">`(없으면 0). 이때 자유 관절 위치는 MJCF의 몸체 `pos`.
  - `reset_world`를 빈 `keyframe`으로 부르면 위에서 정한 시작 상태로 돌아간다.

### Q5 세부
- 하드웨어 파라미터(`<hardware>` 안):
  - `odom_free_joint_name` (기본값 `floating_base_joint`). MJCF의 자유 관절 이름. 이 이름의 관절이 자유 관절이 아니면 `on_init` 실패. 이 이름의 관절이 없으면 아무것도 내지 않는다(데모가 그렇다).
  - `odom_topic` (기본값 `/simulator/floating_base_state`). 작업에서 쓸 값: `<param name="odom_topic">/sim/odom</param>`.
- 메시지: `nav_msgs/msg/Odometry`. `header.frame_id = "odom"`(고정), `child_frame_id` = 자유 관절이 달린 몸체 이름, `header.stamp`는 시뮬레이션 시각.
- 내보내는 시점: 하드웨어 `read()` 안에서 realtime publisher의 `try_publish`로 낸다. 즉 컨트롤러 매니저 주기마다 시도하고, 직전 발행이 아직 안 끝났으면 건너뛴다.
- 값의 좌표계(자유 관절 `qpos`/`qvel`을 그대로 넣는다):
  - `pose.position`: 세계 좌표. `pose.orientation`: 세계 기준 자세, `qpos[3..6]`의 `(w,x,y,z)`를 `orientation.w/x/y/z`에 맞게 옮긴다.
  - `twist.linear`: 세계 좌표계 속도(MuJoCo 자유 관절 규칙). `nav_msgs/Odometry` 관례(`child_frame_id` 기준)와 다르다.
  - `twist.angular`: 몸체 좌표계 각속도. MuJoCo 4.1.0 실측: yaw 90° 몸체에서 `qvel` 선속도 `(1,0,0)` → 세계 `(1,0,0)`, `qvel` 각속도 `(1,0,0)` → 세계 `(0,1,0)`.
- 데모에서는 자유 관절 이름이 `cube1_freejoint`, `cube2_freejoint`라 오도메트리 토픽은 생기지 않았다. 소스와 문서로만 확인했다.
- 다른 방법(참고): `FreeJointStatePublisherPlugin`(`mujoco_plugins` 파라미터, 토픽 `/free_joint_state_publisher/free_joint_states`, 타입 `mujoco_ros2_control_msgs/msg/FreeJointStateArray`, 기본 50 Hz, 데모에서 수신 확인), 또는 `mujoco_type`이 `pose`인 센서(`framepos`+`framequat`, 상태 인터페이스 `<이름>/position.{x,y,z}`, `<이름>/orientation.{x,y,z,w}`, 데모의 `pose` 센서와 `/pose_broadcaster/pose`).

## Torch (Step 4)
- `~/.venvs/quad_policy/bin/python`: `torch 2.12.1+cpu`, `mujoco 4.1.0`
- CMake 경로(`torch.utils.cmake_prefix_path`): `/home/dongdong/.venvs/quad_policy/lib/python3.12/site-packages/torch/share/cmake`
  - CMake에서 `-DCMAKE_PREFIX_PATH=/home/dongdong/.venvs/quad_policy/lib/python3.12/site-packages/torch/share/cmake` 또는 `Torch_DIR=<위 경로>/Torch`

## WSL 통신 문제
- 증상: 데모의 `ros2_control_node`가 `/robot_description`을 받지 못해 초기화되지 않았다. 작은 메시지는 오가는데 큰 메시지와 늦게 붙은 구독자는 받지 못했다. `ros2` CLI의 데몬 기반 명령(`ros2 topic list` 등)과 `ros2 control ...`은 응답 없이 멈췄다.
- 원인:
  - WSL이 `networkingMode=mirrored`(`C:\Users\user\.wslconfig`)이고, 이 모드에서는 127.0.0.1로 보내는 1,472바이트를 넘는 UDP 데이터그램이 사라진다(같은 기계의 다른 주소로는 60 KB도 통과). Fast DDS의 기본 UDP 전송은 이보다 큰 데이터그램을 보낸다. 또 `lo`에 `MULTICAST` 플래그가 없다.
  - CLI 멈춤: 이 모드에서 닫힌 127.0.0.1 포트로의 TCP 연결은 거절되지 않고 시간 초과까지 기다린다. `ros2` 데몬은 `127.0.0.1:11511+ROS_DOMAIN_ID`(XML-RPC)에 있어서, 데몬이 없을 때 이 연결이 바로 실패하지 않는다. 실측: 아무도 듣지 않는 `127.0.0.1`의 11511, 11558, 8080, 5000, 60000 포트 연결이 모두 3초 제한에서 `TimeoutError`(한 포트는 즉시 거절). `timeout 25 ros2 topic list`와 `timeout 25 ros2 control list_hardware_interfaces` 모두 25초에 끊겼다(rc 124).
- 해결: `ros2/wsl_env.sh`
  - `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
  - `FASTRTPS_DEFAULT_PROFILES_FILE=ros2/fastdds_wsl.xml`: UDPv4 전송 하나만 쓰고 `maxMessageSize` 1400, 내장 전송(공유 메모리 포함) 끔.
  - CLI는 `--no-daemon`(`ros2 topic|service|node list/echo/info`)을 붙이고, `ros2 control` 대신 `/controller_manager/*` 서비스를 직접 부른다(예: `ros2 service call /controller_manager/list_hardware_interfaces controller_manager_msgs/srv/ListHardwareInterfaces`). `topic hz`, `service call`은 그대로 된다.
- 결과(2026-12-16):
  - 20 KB `std_msgs/String`, transient local, 발행 2초 뒤 구독: `wsl_env.sh` 2/2 수신, `LOCALHOST`만 주고 프로필 없음 0/2(이전 점검 4/4 대 0/4).
  - 데모 `headless:=true`가 초기화되고 컨트롤러 4개(`joint_state_broadcaster`, `pose_broadcaster`, `position_controller`, `gripper_controller`)가 활성화됨. 로그에 ERROR 0건. 실시간 배율 1.0(`/clock` 약 490 Hz, timestep 0.002).
  - `--no-daemon` 목록, `service call`, `topic hz`, rclpy 서비스 호출 모두 정상.
