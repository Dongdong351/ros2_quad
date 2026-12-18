# ros2_quad

> AI(Codex, Claude)로 작업할 때는 먼저 AGENTS.md를 읽힌다. (AGENTS.md는 다른 브랜치로 들어온다. 아직 없으면 넘어간다.)

4족 로봇의 ROS 2(Jazzy) 제어기다. MuJoCo 시뮬레이션에서 `/cmd_vel`대로 걷는다. 실기체(`quad_hardware`)는 아직 없다.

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
- 정책 모델은 저장소의 `models/s92d_65206`에 들어 있다. 따로 받을 것은 없다.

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
| 1 | STAND_UP | 일어나는 중(약 9.9초) |
| 2 | STAND | 서 있음 |
| 3 | ALIGN_JOIN | 보행 자세로 옮기고 정책으로 넘어가는 중(약 1.9초) |
| 4 | WALK | 걷는 중. `/cmd_vel`을 따른다 |
| 5 | RETURN | 서는 자세로 돌아오는 중(2초) |
| 6 | SIT_DOWN | 앉는 중(3.5초) |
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
- 쓰는 값은 `linear.x`(앞뒤), `linear.y`(좌우), `angular.z`(회전)뿐이다. 한계는 앞뒤·좌우 ±0.4 m/s, 회전 ±0.5236 rad/s(30°/s)다.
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
