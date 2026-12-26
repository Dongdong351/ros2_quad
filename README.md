# ros2_quad

> AI(Codex, Claude)로 작업할 때는 먼저 AGENTS.md를 읽힌다. (AGENTS.md는 다른 브랜치로 들어온다. 아직 없으면 넘어간다.)

4족 로봇의 ROS 2(Jazzy) 제어기다. MuJoCo 시뮬레이션과 실기체에서 `/cmd_vel`대로 걷는다. 실기체(Jetson)에서 띄우는 방법은 10절에 있다.

- 설계: `docs/DESIGN.md`. 요구사항: `docs/REQUIREMENTS.md`. 전이 조건과 합격 기준: `docs/ACCEPTANCE.md`.
- A 단계(시뮬레이션) 보고서: `docs/reports/01_a_sim.md`. 외부 패키지 목록: `docs/DEPENDENCIES.md`.

아래를 위에서부터 순서대로 따라 하면 로봇이 걷는다. 명령은 그대로 복사해서 붙인다.

## 1. 준비 (한 번)

필요한 것: Ubuntu 24.04(WSL2도 된다), 저장소 접근 권한.

### 1.1 ROS 2 Jazzy

ROS 2 Jazzy가 없으면 공식 안내 <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>에서 "Setup Sources"까지 따라 하고, 아래를 설치한다.

```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-dev-tools
```

### 1.2 이 저장소가 쓰는 패키지

```bash
sudo apt install -y ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-realtime-tools ros-jazzy-control-toolbox \
  ros-jazzy-mujoco-ros2-control ros-jazzy-onnxruntime-vendor \
  ros-jazzy-rosbridge-suite ros-jazzy-twist-mux \
  libeigen3-dev libyaml-cpp-dev nlohmann-json3-dev libssl-dev
```

버전과 라이선스는 `docs/DEPENDENCIES.md`에 있다.

### 1.3 저장소 받기

```bash
git clone git@github.com:Yuil-Robotics/ros2_quad.git ~/ros2_quad
cd ~/ros2_quad
```

- GitHub SSH 키가 없으면 `https://github.com/Yuil-Robotics/ros2_quad.git`로 받는다.
- 이 README가 아직 `main`에 없으면(PR이 합쳐지기 전) `git checkout feat/cmd-vel-walk`를 한 번 더 한다.
- 정책 모델은 저장소의 `models/`에 들어 있다. 지금 쓰는 모델은 `models/s119d_74300`(S119d)이다. 따로 받을 것은 없다. 다음 모델 후보와 시험 방법은 10.10에 있다.

## 2. WSL에서 알아 둘 것 (WSL이 아니면 건너뛴다)

이 README의 명령은 WSL에 맞춰 적었다. 일반 Ubuntu에서도 그대로 돈다.

1. **`source wsl_env.sh`.** ROS를 불러오고, ROS 통신을 이 PC 안으로 제한하고, Fast DDS 메시지 크기를 줄인다. WSL 미러 네트워킹에서는 큰 UDP 패킷이 사라져서, 이것이 없으면 노드끼리 서로를 못 찾는다.
2. **메모리 상한.** 빌드, 시험, launch는 `systemd-run --user --scope -q -p MemoryMax=6G -p MemorySwapMax=0` 뒤에 붙여 실행한다. 메모리가 넘치면 WSL 전체가 죽는데, 이렇게 하면 그 명령만 죽는다. 일반 Ubuntu에서는 이 앞부분을 빼도 된다.
3. **`ros2` CLI는 `--no-daemon`.** `ros2` daemon이 WSL에서 멈춘다. daemon 없이 `ros2 topic echo`를 쓰면 메시지 타입을 같이 적어야 한다. 빼면 "not published yet"이라고만 나온다.

## 3. 터미널마다 (새 터미널을 열 때마다 먼저)

```bash
cd ~/ros2_quad
source wsl_env.sh
source install/setup.bash
```

- `install/setup.bash`는 4절의 빌드를 한 뒤에 생긴다. 빌드 전에는 마지막 줄을 빼고, 빌드한 터미널에서는 빌드 뒤에 한 번 실행한다.
- 이 셋을 하지 않은 터미널에서는 `ros2 launch quad_bringup ...`이 패키지를 못 찾는다.

## 4. 빌드와 시험

```bash
systemd-run --user --scope -q -p MemoryMax=6G -p MemorySwapMax=0 \
  env MAKEFLAGS=-j4 colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
systemd-run --user --scope -q -p MemoryMax=6G -p MemorySwapMax=0 colcon test --parallel-workers 1
colcon test-result --verbose
```

- 마지막 줄 끝에 `Summary: 246 tests, 0 errors, 0 failures, 0 skipped`가 나오면 된다(2026-12-18 기준. 시험이 늘면 수가 바뀐다). 실패나 건너뜀이 하나라도 있으면 합격이 아니다.
- `MAKEFLAGS=-j4`와 `--parallel-workers 1`은 메모리를 아끼려고 붙였다.
- `CMAKE_BUILD_TYPE`을 빼면 최적화 없이 빌드된다. 제어 루프와 정책 추론 시간은 `RelWithDebInfo` 빌드로 잰다.

## 5. 시뮬레이션 띄우기 (터미널 1)

```bash
systemd-run --user --scope -q -p MemoryMax=6G -p MemorySwapMax=0 \
  ros2 launch quad_bringup sim.launch.py headless:=true
```

- 이 터미널은 그대로 둔다. 끌 때는 여기서 Ctrl+C를 누른다.
- `headless:=true`를 빼면 MuJoCo 뷰어 창이 뜬다. 창을 띄우면 제어 루프가 밀리므로 측정과 검사는 headless로 한다.
- 시작하면 로그에 경고 두 가지가 나온다. 둘 다 무시한다.
  - `Using the legacy anti-windup technique is deprecated`: `mujoco_ros2_control`의 경고다.
  - `Could not enable FIFO RT scheduling policy ... (Operation not permitted)`: 개발 PC에는 실시간 우선순위 권한이 없다. 시뮬레이션에는 상관없다.
- 로봇은 엎드린 자세로 시작한다. 컨트롤러가 뜨면(몇 초) 상태는 INIT(안전검사)에서 시작하고, 검사가 0.2초 연속 통과하면 PASSIVE(힘 빼고 엎드림)가 된다.

## 6. 걷게 하기 (터미널 2)

새 터미널을 열고 3절의 세 줄을 먼저 한다.

### 6.1 상태 보기

```bash
ros2 topic echo --no-daemon --once /quad_state quad_msgs/msg/QuadState
```

`state`의 숫자 뜻:

| 숫자 | 상태 | 뜻 |
|---|---|---|
| 8 | INIT | 안전검사. 요청을 거절한다 |
| 0 | PASSIVE | 엎드려 힘을 뺀 상태 |
| 1 | STAND_UP | 일어나는 중(약 4.0초) |
| 2 | STAND | 서 있음 |
| 3 | ALIGN_JOIN | 보행 자세로 옮기고 정책으로 넘어가는 중(약 3.4초) |
| 4 | WALK | 걷는 중. `/cmd_vel`을 따른다 |
| 5 | RETURN | 서는 자세로 돌아오는 중(1.5초) |
| 6 | SIT_DOWN | 앉는 중(약 4.0초) |
| 7 | ERROR | 고장 또는 소프트 정지. 댐핑만 건다 |

`goal_mode`는 마지막으로 받아들인 요청이고, `last_stop_detail`은 마지막 정지 사유다.

### 6.2 WALK 요청

`state`가 0(PASSIVE)이 된 뒤에 보낸다.

```bash
ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 2}"
```

- `mode`: 0 PASSIVE(앉기), 1 STAND(서기), 2 WALK(걷기), 3 DAMPING(소프트 정지), 4 CLEAR(Error 해제).
- 응답의 `accepted=True`는 받아들였다는 뜻이고, 도착했다는 뜻이 아니다. 로봇은 STAND_UP → STAND → ALIGN_JOIN → WALK를 스스로 거친다. 약 12초 걸린다. 6.1의 명령으로 `state`가 4가 될 때까지 본다.

### 6.3 `/cmd_vel` 보내기

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
```

- `-r 10`으로 1초에 10번 계속 보낸다. `/cmd_vel`이 실제 시간 0.5초 동안 오지 않으면 명령을 0으로 본다. 한 번만 보내면 0.5초 뒤 멈춘다.
- 쓰는 값은 `linear.x`(앞뒤), `linear.y`(좌우), `angular.z`(회전)뿐이다. 한계는 앞뒤 ±0.6 m/s, 좌우 ±0.4 m/s, 회전 ±0.6981 rad/s(40°/s)다.
- 앞뒤·좌우 속도의 크기가 0.15 m/s 이하이면 정책이 0으로 본다(`linear.x`와 `linear.y`를 합친 크기다). 예: `{linear: {x: 0.1}}`로는 제자리걸음만 한다. 회전에는 이 규칙이 없다.
- 명령은 WALK에서만 쓴다. WALK 전부터 보내도 WALK에 들어간 뒤 0에서 천천히 올라간다.

걷는지 확인(터미널 3, 3절의 세 줄을 먼저):

```bash
ros2 topic echo --no-daemon --once /sim/odom nav_msgs/msg/Odometry --field twist.twist.linear
```

`x`가 0.3에 가까우면 걷고 있다(세계 좌표의 속도다. 처음 방향 그대로 앞으로 걸으면 x와 같다).

### 6.4 멈추기

1. 터미널 2에서 Ctrl+C로 `/cmd_vel`을 끊는다. 0.5초 동안 새 `/cmd_vel`이 없으면 목표 속도가 0이 되고, 속도 명령은 변화율 한계를 따라 줄어 0이 된다(0.3 m/s에서 약 0.23초). 로봇은 WALK인 채 제자리걸음을 한다.
2. 서게 한다: `ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 1}"`. 명령이 0으로 0.5초 지나면 RETURN을 거쳐 STAND가 된다.
3. 앉게 한다: `ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 0}"`. SIT_DOWN을 거쳐 PASSIVE가 된다.

WALK에서 바로 0을 보내도 된다. 로봇이 RETURN, STAND, SIT_DOWN을 차례로 거친다.

### 6.5 소프트 정지와 해제

```bash
ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 3}"
```

어느 상태에서든 그 틱에 ERROR가 된다. 로봇은 힘이 빠져 주저앉는다. 해제:

```bash
ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 4}"
```

- 해제는 ERROR에 들어온 뒤 처음 0.2초 동안과, 관절이 아직 움직이는 동안에는 버려진다. 응답이 `accepted=True`여도 그렇다. 6.1로 봐서 아직 7이면 1초쯤 뒤 다시 보낸다.
- 해제되면 ERROR → INIT → PASSIVE로 간다. PASSIVE에서 다시 6.2부터 하면 된다.

## 7. 요청이 안 먹힐 때

- **INIT에서는 DAMPING 말고 모든 요청을 거절한다.** 응답이 `accepted=False`이고 이유가 `message`에 있다. PASSIVE가 된 뒤 다시 보낸다.
- **ERROR에서는 STAND, WALK를 거절한다.** 먼저 해제(`mode: 4`)한다.
- **조건이 안 맞는 요청은 기다리지 않고 취소된다.** 예: IMU가 끊긴 채 STAND를 요청하면 `goal_mode`가 지금 상태로 돌아가고, 터미널 1 로그에 `조건이 맞지 않아 목표 요청 1개를 취소했습니다`가 나온다. 조건이 돌아와도 로봇은 움직이지 않는다. 다시 요청한다.
- **움직이는 중(STAND_UP, ALIGN_JOIN, RETURN, SIT_DOWN)에 온 요청**은 목표만 바꾼다. 그 동작이 끝난 뒤 따른다.
- **INIT에서 멈춰 있으면** `/diagnostics`의 `waiting_for`를 본다. 이 값은 INIT 동안에만 나온다. 5초가 지나면 `INIT_TIMEOUT`으로 ERROR가 되고, 그때부터 `waiting_for`는 비고 `fault`의 `INIT_TIMEOUT`만 남는다. 원인을 고친 뒤 해제(`mode: 4`, 6.5)하면 INIT으로 돌아가고, 아직 기다리는 것이 있으면 `waiting_for`에 다시 나온다.

```bash
ros2 topic echo --no-daemon --once /diagnostics diagnostic_msgs/msg/DiagnosticArray
```

`waiting_for`의 값: `joints`(관절 피드백), `motor_mode`(모터 구동 모드), `imu`, `policy`(정책 준비). 비어 있으면 기다리는 것이 없다. 1초에 한 번 나온다.

## 8. 검사 스크립트

5절의 launch를 띄운 채 다른 터미널에서 실행한다. 검사마다 launch를 새로 띄운다. 끝에 `OK`가 나오면 통과이고, 실패하면 이유를 출력하고 종료 코드 1로 끝난다.

```bash
ros2 run quad_bringup check_stand.py   # 기립, 소프트 정지와 해제, 착석
ros2 run quad_bringup check_walk.py    # 보행
```

합격 시험(V-10~V-17)은 launch를 스스로 띄우고 내리므로, 5절의 launch 없이 실행한다. 전체는 약 55분 걸린다.

```bash
systemd-run --user --scope -q -p MemoryMax=6G -p MemorySwapMax=0 \
  ros2 run quad_bringup acceptance.py --only V-13
```

`--only`를 빼면 전부 돈다. 결과는 화면에 나오고, `--out 결과.json`을 붙였을 때만 JSON 파일로도 쓴다. `docs/notes/a-sim-results.md`는 그 JSON과 화면 출력을 보고 사람이 쓴 기록이다.

가짜 하드웨어(`mock_components/GenericSystem`)로 인터페이스만 확인할 때:

```bash
systemd-run --user --scope -q -p MemoryMax=6G -p MemorySwapMax=0 ros2 launch quad_bringup mock.launch.py
```

```bash
ros2 run quad_bringup check_interfaces.py
```

## 9. Python 도구 (필요할 때만)

MJCF와 URDF를 대조하는 `check_mjcf.py`와, 정책 시험의 정답 자료를 다시 만드는 `src/quad_policy/test/make_reference.py`만 가상환경을 쓴다. 빌드, 시험, 보행에는 필요 없다.

```bash
sudo apt install -y python3-venv
python3 -m venv ~/.venvs/quad_policy
~/.venvs/quad_policy/bin/pip install mujoco==4.1.0 onnxruntime==1.24.3
~/.venvs/quad_policy/bin/python src/quad_description/test/check_mjcf.py
```

`check_mjcf.py`는 수치를 출력한 뒤 `OK`를 낸다.

## 10. 실기체에서 실행하기 (Jetson)

2026-12-21 밤에 실기체가 이 절차로 서고 걸었다. 상태 보기, 요청, `/cmd_vel`은 6절과 같다. 여기에는 실기체에서 다른 것만 적는다.

### 10.1 먼저 지킬 것

| 지킬 것 | 이유 |
|---|---|
| 로봇이 눈에 보이는 곳에서만 띄운다 | 모터가 실제로 힘을 낸다 |
| 비상정지 버튼을 손 닿는 곳에 둔다 | 비상정지는 Jetson 전원까지 끊는다. 누르기 전에 한 일은 미리 push해 둔다 |
| Mac이나 PC의 터미널에서 ssh로 들어가 띄운다. VS Code 터미널은 쓰지 않는다 | VS Code 터미널은 실시간 우선순위 한도가 0이다. `ulimit -r`이 95여야 한다 |
| launch는 전경으로 띄운다. 끝에 `&`를 붙이지 않는다 | 백그라운드로 띄우면 Ctrl+C가 전달되지 않아 모터가 켜진 채 남는다 |
| 예전 Rust 제어기(`quadruped-robot`)와 같이 돌리지 않는다 | 한 버스에 명령이 둘이면 안 된다. 돌고 있으면 launch가 기동 검사에서 거부한다 |
| 로봇은 바닥에 엎드려 다리를 접은 자세에서 시작한다 | 일어서기가 이 자세에서 출발한다 |
| Jetson에서 `sudo apt update`, `sudo apt upgrade`를 하지 않는다 | 커널이 올라가면 3D LiDAR 드라이버가 깨진다 |
| Jetson에서 빌드는 `colcon build --parallel-workers 2`. 로봇이 켜져 있을 때는 빌드하지 않는다 | 부하가 정책 추론을 늦춘다 |

### 10.2 검사만 하기 (모터를 켜지 않는다)

```bash
ros2 launch quad_bringup robot.launch.py
```

CAN 버스 4개와 모터 12개, IMU를 검사하고 멈춘다. 모터는 꺼진 채다. 배선이나 전원을 만진 뒤에는 이것부터 한다. 검사에 실패하면 어느 모터인지 로그에 나온다.

### 10.3 켜고 걷기

터미널 1:

```bash
ros2 launch quad_bringup robot.launch.py hardware_state:=active controller:=true
```

- 모터가 켜지고 댐핑만 걸린다. 로봇은 움직이지 않는다. `state`가 8(INIT)을 거쳐 0(PASSIVE)이 된다.
- 그다음은 터미널 2에서 6절과 같다: 6.1 상태 보기, 6.2 요청(`mode` 1 서기, 2 걷기), 6.3 `/cmd_vel`, 6.4 멈추기, 6.5 소프트 정지와 해제.

| 6절과 다른 점 | 내용 |
|---|---|
| 일어서기 시간 | 8~12초. 다리를 몸 아래로 모은 뒤 발을 내린다 |
| 첫 속도 | `{linear: {x: 0.2}}`부터 본다 |
| `/sim/odom` | 없다. 눈으로 본다 |
| 소프트 정지(`mode` 3) | 서 있을 때 넣으면 로봇이 주저앉는다. 비상용이다. 보통은 6.4의 순서로 앉힌다 |

### 10.4 끄기

1. 앉힌다: `mode` 0. `state`가 0(PASSIVE)이 될 때까지 기다린다.
2. 터미널 1에서 Ctrl+C. 모터에 댐핑을 건 뒤 끈다.

Ctrl+C를 못 쓰게 됐으면 다른 터미널에서 끈다:

```bash
ros2 control set_hardware_component_state quad inactive
```

제어 프로그램만 죽거나 멈추면 `can_watchdog`가 그 프로그램이 보내던 댐핑을 대신 보낸다. 로봇은 천천히 주저앉는다(DESIGN 14.8, 2026-12-23 실기체에서 눕힌 상태와 서 있는 상태로 확인). launch 전체가 꺼지면 모터는 명령이 1초 동안 없으면 스스로 꺼진다(실기체에서 확인).

### 10.5 매달아서 볼 때

- 매단 상태에서는 서기(`mode` 1)까지만 한다.
- 매단 채로 앉히지(`mode` 0) 않는다. PASSIVE는 힘을 빼는 상태라서 다리가 몸 안쪽으로 말려 들어가고, `JOINT_LIMIT`로 ERROR가 된다.
- 그렇게 됐으면 Ctrl+C로 끄고, 다리를 펴서 바닥에 내린 뒤 다시 띄운다.

### 10.6 안 될 때

| 증상 | 할 일 |
|---|---|
| `state`가 7(ERROR) | `ros2 topic echo --no-daemon --once /quad_state quad_msgs/msg/QuadState --field last_stop_detail`로 사유를 본다. 원인을 없앤 뒤 `mode` 4로 해제한다 |
| 비상정지를 눌렀거나 모터 전원이 나갔다 | 전원을 넣고 10.2부터 다시 한다 |
| launch가 "실시간 우선순위" 경고를 낸다 | VS Code 터미널에서 띄운 것이다. 끄고 ssh 터미널에서 다시 띄운다 |
| 기동 검사가 "다른 프로세스의 명령"으로 거부한다 | Rust 제어기나 다른 CAN 도구가 돌고 있다. 그것을 끈다 |
| 걷다가 `POLICY_LATE`로 ERROR | Jetson에 부하가 걸렸다. 빌드나 무거운 프로그램을 끈다 |

점검 도구(`can_listen`, `can_timeout_read`, `joint_record`, `imu_monitor`)의 쓰는 법은 `docs/notes/b-jetson-procedure.md`에 있다. 실기체에서 읽은 값은 `docs/notes/b-hardware-map.md`에 있다.

### 10.7 TP 앱으로 조종하기

터미널 3(10.3의 로봇 launch를 띄운 뒤):

```bash
ros2 launch quad_bringup tp_bridge.launch.py
```

- `rosbridge`(WebSocket, 포트 9090)와 `twist_mux`를 띄운다. 다른 포트는 `port:=9091`처럼 준다.
- 앱(로봇 Wi-Fi에 붙은 노트북, 태블릿)은 `ws://<Jetson IP>:9090`에 붙는다.
- 이것을 띄우면 `/cmd_vel`은 `twist_mux`가 낸다. 6.3의 `ros2 topic pub /cmd_vel ...`과 TP 앱을 같이 쓰지 않는다. 두 명령이 섞인다.
- 앱이 멈추면 `/cmd_vel`도 바로 끊긴다. 0.5초 뒤 제어기가 명령을 0으로 본다(6.3과 같다).

| 앱이 할 수 있는 것 | 이름 |
|---|---|
| 보내기(publish) | `/cmd_vel_teleop` (`geometry_msgs/msg/Twist`) |
| 받기(subscribe) | `/quad_state`, `/battery_state`, `/odom`, `/cmd_vel`(테스트 대시보드 지도 위 표시), `/camera/color/image_raw/compressed`(테스트 대시보드 카메라) |
| 서비스 호출 | `/set_locomotion_mode`, `/navigate_to_pose/_action/cancel_goal`(Nav2 목표 취소) |

그 밖의 것(`/cmd_vel`에 직접 보내기, `/controller_manager/*`, 파라미터, 다른 토픽과 서비스)은 rosbridge가 거부하고 경고 로그를 낸다. 앱에는 오류가 오지 않는다. 메시지 형식은 `docs/INTERFACES.md`의 "TP app link"에 있다.

### 10.8 SLAM과 Nav2

`docs/slam/README.md`를 따른다. `scripts/run_mapping.sh`와 `scripts/run_localization.sh`는 LiDAR 드라이버와 robot_state_publisher가 이미 떠 있으면 다시 띄우지 않는다(로봇 launch가 낸 것을 쓴다). Nav2의 속도는 `/cmd_vel_nav` → `twist_mux`(10.7의 `tp_bridge`) → `/cmd_vel`로 가고, TP 앱이 항상 우선한다.

### 10.9 한 번에 켜기 (기본 bringup)

10.3, 10.7, 카메라, LiDAR 드라이버, 대시보드 화면, 지도 화면을 launch 하나로 켠다. 10.1의 규칙은 같다(ssh 터미널, 전경).

```bash
ros2 launch quad_bringup bringup.launch.py                # 모터 켬, 제어기, TP 브리지, 카메라, LiDAR, 배터리 전압, 대시보드, 지도 화면
ros2 launch quad_bringup bringup.launch.py motors:=false  # 검사만 한다. 모터는 꺼진 채다
```

| 인자 | 기본 | 내용 |
|---|---|---|
| `motors` | `true` | `false`면 10.2와 같다(검사만) |
| `tp` | `true` | rosbridge와 `twist_mux`(10.7) |
| `camera` | `true` | RealSense와 압축 릴레이(`quad_camera`) |
| `lidar` | `true` | Livox 드라이버(`/livox/lidar`, `/livox/imu`). SLAM은 켜지 않는다 |
| `power` | `true` | 배터리 전압 `/battery_state`(`quad_power_bridge`). 5초마다 전원 보드(`can6`)를 조회한다. 비밀번호 없는 sudo 규칙이 한 번 필요하다(`command.md` 8절) |
| `dashboard` | `true` | 대시보드 화면 서버(포트 8080, `dashboard/dist`). 브라우저에서 `http://<Jetson IP>:8080`. 먼저 `dashboard/README.md`대로 빌드해 둔다 |
| `viewer` | `true` | 지도 화면(포트 8768, `scripts/map_viewer.sh --bind 0.0.0.0 --goals --set-pose`). 대시보드 SLAM 페이지가 쓴다. 로그인이 없어 같은 네트워크의 누구나 Nav2 목표를 보내고 로봇 위치를 바꿀 수 있다. 시연 때는 전용 Wi-Fi를 쓰거나 `false`로 끈다 |

- `robot.launch.py`의 인자(`bus_fl:=can2`, `imu_device:=...`, `can_watchdog:=false`)는 그대로 줄 수 있다. `can_watchdog`는 기본 `true`다(10.4).
- Ctrl+C 한 번으로 전부 꺼진다. 모터도 꺼진다. 로봇을 앉힌 뒤에 누른다(10.4).
- 그 뒤에 필요한 것만 따로 켠다: `scripts/run_mapping.sh` 또는 `scripts/run_localization.sh <지도>`, 이어서 `scripts/run_nav2.sh`.

### 10.10 보행 모델 후보 시험

지금 쓰는 모델은 S119d다. 아래 후보 4개를 실기에서 하나씩 걸려 보고, 기록을 비교해서 다음 모델을 고른다. **고르기 전까지 기본값은 S119d 그대로다.**

| `policy:=` 값 | 모델 | 상태 | 만든 쪽 설명(시뮬 기준) |
|---|---|---|---|
| `s119d_74300` | S119d | 지금 쓰는 모델(기본값) | 비교 기준 |
| `s145d_76800` | S145d | 후보, 실기 미검증 | 후보 1순위(종합). 방향 흔들림이 S119d의 절반 이하, 착지가 더 부드러움 |
| `s175d_77100` | S175d | 후보, 실기 미검증 | 후보 2순위(균형형). 보행 리듬이 고름. 좌우 이동 중 흔들림은 큼 |
| `s182d_76900` | S182d | 후보, 실기 미검증 | 후보 3순위(흔들림 최소). 착지 충격은 후보 중 가장 큼 |
| `s173d_77731` | S173d | 후보, 실기 미검증 | 후보 4순위(착지 충격 최소). 좌우 흔들림(roll)이 큼 |
| `s92d_65206` | S92d | 이전 모델 | 필요하면 비교용 |

- 후보는 모두 S119d와 입출력, 기준 자세, 게인이 같다. 모델 파일만 다르다. 자세한 설명은 `models/<값>/README.md`에 있다.
- 만든 쪽이 적은 주의: 후보는 S119d보다 5~8 % 느리다. 0.8 m/s 이상 전진은 무릎 모터 속도 한계(15 rad/s)에 가깝다.

시험 순서(모델마다 같은 순서, 같은 바닥, 같은 명령으로 한다):

```bash
# 터미널 1: 모델을 골라 켠다. bringup.launch.py에도 같은 인자를 줄 수 있다
ros2 launch quad_bringup robot.launch.py hardware_state:=active controller:=true policy:=s145d_76800

# 터미널 2: 기록한다. 모델 이름은 제어기에서 읽어 폴더 이름에 넣는다. 끝낼 때 Ctrl+C
scripts/record_walk_test.sh            # bags/walk_test/s145d_76800_<날짜_시각>
scripts/record_walk_test.sh tile       # 끝에 메모를 붙인다: ..._tile

# 다 끝난 뒤(로봇을 끄고): 기록마다 한 줄씩 표로 뽑는다
source scripts/env.sh && python3 scripts/walk_test_report.py > walk_test.md
```

- 모델을 바꾸려면 로봇을 앉히고 터미널 1을 끈 뒤(10.4) 다른 `policy:=` 값으로 다시 켠다.
- 속도 명령은 6.3처럼 고정값으로 주고 몇 초 이상 유지한다. 표는 명령이 바뀐 뒤 1초를 버리고, 직진(vx만)과 제자리 회전(wz만) 구간만 센다. 조이스틱처럼 값이 계속 바뀌면 그 칸은 `-`가 된다. 기록 자체는 그대로 남는다.
- 실제 속도(`vx actual/cmd`)는 SLAM이 떠 있어 `/odom`이 나올 때만 나온다(10.8). 없으면 그 칸은 `-`다.
- 표의 숫자는 실기 기록끼리 비교하는 값이다. 모델 README의 시뮬 표와는 계산 방법이 달라 바로 견줄 수 없다. 정의는 `scripts/walk_test_report.py` 맨 위에 있다.
- 기록(`bags/`)은 커밋하지 않는다.
- 시뮬레이션(5절)도 `policy:=` 인자를 받는다.
