# ros2

4족 로봇 ROS 2(Jazzy) 제어기. 설계는 `docs/DESIGN.md`.

아래 명령은 모두 저장소의 `ros2/` 디렉터리에서, 적힌 순서대로 실행한다.

## 준비 (한 번)

ROS 2 Jazzy(`ros-jazzy-ros-base`, `ros-dev-tools`)가 설치되어 있어야 한다. 그다음 패키지:

```bash
sudo apt install -y ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-realtime-tools \
  ros-jazzy-mujoco-ros2-control ros-jazzy-mujoco-ros2-control-demos ros-jazzy-onnxruntime-vendor \
  libeigen3-dev libyaml-cpp-dev nlohmann-json3-dev libssl-dev
```

`quad_policy`는 ONNX Runtime(`ros-jazzy-onnxruntime-vendor`, CPU)으로 추론한다. 정책 모델은 저장소의 `models/s92d_65206`이다. 가상환경은 Python 도구만 쓴다. MuJoCo Python은 `check_mjcf.py`가, ONNX Runtime Python은 시험 정답 자료를 다시 만드는 `src/quad_policy/test/make_reference.py`가 쓴다.

```bash
python3 -m venv ~/.venvs/quad_policy
~/.venvs/quad_policy/bin/pip install mujoco==4.1.0 onnxruntime==1.24.3
```

## 터미널마다

```bash
source wsl_env.sh
```

`wsl_env.sh`는 ROS를 불러오고, Fast DDS 메시지 크기를 줄이며, ROS 통신을 이 PC 안으로 제한한다. WSL 미러 네트워킹에서는 127.0.0.1로 가는 큰 UDP 패킷이 사라져, 이것 없이는 노드끼리 서로를 못 찾는다. 빌드한 뒤에는 `source install/setup.bash`도 한다.

`ros2` CLI의 daemon은 이 환경에서 멈추므로 `ros2 topic list --no-daemon`처럼 `--no-daemon`을 붙인다.

## 빌드와 시험

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
colcon test && colcon test-result --verbose
~/.venvs/quad_policy/bin/python src/quad_description/test/check_mjcf.py
```

- `CMAKE_BUILD_TYPE`을 빼면 최적화 없이 빌드된다. 제어 루프와 정책 추론 시간은 `RelWithDebInfo` 빌드로 잰다.
- 정책 모델 시험은 저장소의 `models/s92d_65206`을 읽는다. 건너뛰는 시험은 없다.
- `check_mjcf.py`는 MJCF를 URDF와 대조하고 수치를 출력한 뒤 `OK`를 낸다.

## 실행

launch는 한 터미널에서 띄우고, 검사 스크립트는 다른 터미널(위 "터미널마다"와 `source install/setup.bash`를 한 뒤)에서 실행한다. 검사가 끝나면 launch를 Ctrl+C로 끈다. 검사마다 launch를 새로 띄운다.

가짜 하드웨어(`mock_components/GenericSystem`)로 인터페이스 확인:

```bash
ros2 launch quad_bringup mock.launch.py
```

```bash
ros2 run quad_bringup check_interfaces.py
```

MuJoCo 시뮬레이션. `headless:=true`를 빼면 뷰어 창이 뜨지만 제어 루프가 밀리므로 측정과 검사는 headless로 한다. 정책은 설치된 `share/quad_bringup/models/s92d_65206`이 기본이다. `policy_package:=""`를 주면 보행 없이(WALK 요청 거절) 뜬다.

```bash
ros2 launch quad_bringup sim.launch.py headless:=true
```

기립·소프트 정지·착석 검사:

```bash
ros2 run quad_bringup check_stand.py
```

새로 띄운 launch에서 보행 검사:

```bash
ros2 run quad_bringup check_walk.py
```

두 검사 모두 단계마다 수치를 한 줄씩 내고 마지막에 `OK`를 출력한다. 실패하면 이유를 출력하고 종료 코드 1로 끝난다. 결과 기록은 `docs/notes/wsl-results.md`.
