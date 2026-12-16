# ros2

4족 로봇 ROS 2(Jazzy) 제어기. 설계는 `docs/DESIGN.md`.

## 환경

WSL 셸마다 먼저 실행한다.

```bash
source ros2/wsl_env.sh
```

WSL 미러 네트워킹에서는 127.0.0.1로 가는 큰 UDP 패킷이 사라져 노드끼리 서로를 못 찾는다. 이 스크립트가 ROS를 불러오고, Fast DDS 메시지 크기를 줄이며, ROS 통신을 이 PC 안으로 제한한다.

## 빌드와 시험

`ros2/`에서 실행한다.

```bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select <패키지> && colcon test-result --verbose
```
