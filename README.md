# ros2

4족 로봇 ROS 2(Jazzy) 제어기. 설계는 `docs/DESIGN.md`.

## 환경

WSL 셸마다 먼저 실행한다.

```bash
source ros2/wsl_env.sh
```

WSL 미러 네트워킹에서는 127.0.0.1로 가는 큰 UDP 패킷이 사라져 노드끼리 서로를 못 찾는다. 이 스크립트가 ROS를 불러오고, Fast DDS 메시지 크기를 줄이며, ROS 통신을 이 PC 안으로 제한한다.

## 빌드와 시험

`ros2/`에서 실행한다. `quad_policy`는 LibTorch(CPU)를 쓴다. LibTorch는 PyTorch 휠에 들어 있는 것을 쓰고, 그 CMake 경로를 빌드할 때 넘긴다(`~/.venvs/quad_policy`의 `torch 2.12.1+cpu`, `docs/notes/env-check.md` "Torch (Step 4)").

```bash
colcon build --symlink-install \
  --cmake-args -DCMAKE_PREFIX_PATH="$(~/.venvs/quad_policy/bin/python -c 'import torch; print(torch.utils.cmake_prefix_path)')"
source install/setup.bash
colcon test --packages-select <패키지> && colcon test-result --verbose
```

- 실행할 때 `LD_LIBRARY_PATH`는 필요 없다. 빌드 결과에 LibTorch 경로(RPATH)가 들어간다. 따라서 휠을 옮기거나 지우면 다시 빌드해야 한다.
- LibTorch의 CMake 설정이 `library kineto not found` 경고를 낸다. 휠에 프로파일러 라이브러리가 없어서이며 무시해도 된다.

`quad_policy`의 정책 모델 시험은 정책 패키지 디렉터리를 환경변수로 받는다. 없으면 그 시험들은 건너뛴다(SKIPPED).

```bash
QUAD_POLICY_PACKAGE=/mnt/c/Users/user/dev/policy/c14_model_20968_20261116 \
  colcon test --packages-select quad_policy && colcon test-result --verbose
```
