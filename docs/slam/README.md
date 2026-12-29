# 3D SLAM과 Nav2 (GLIM, CPU 전용)

> **2026-12-22 `~/chung/ros2_ws`에서 이 저장소로 옮겼습니다.** 바뀐 점:
>
> | 전 | 지금 |
> |---|---|
> | 패키지 `yuil_slam`, `yuil_bringup` | `quad_slam` (`mapping.launch.py`, `mapping.rviz` 포함) |
> | `yuil_navigation` | `quad_navigation` |
> | `yuil_description` (Gen2 URDF + Livox 프레임) | 없앰. 보정된 `livox_frame`, `livox_imu`는 `quad_description/urdf/quad.urdf.xacro`로 옮김. robot_state_publisher는 로봇 전체에 하나 |
> | ROS 도메인 103 | **7** (제어기, 카메라, TP 앱과 같음) |
> | `cmd_vel_bridge.py`(Rust 제어기 TCP 30002), `drive:=true` | 없앰. Nav2는 `/cmd_vel_nav`로 내고 `twist_mux`가 `/cmd_vel`로 넘김. **TP 앱이 항상 우선** |
> | `~/chung/ros2_ws/scripts`, `docs` | `scripts/`, `docs/slam/` |
>
> 로봇을 `bringup.launch.py`(루트 README 10.9)로 켜 두면 LiDAR 드라이버와 robot_state_publisher가 이미 떠 있습니다. `run_mapping.sh`와 `run_localization.sh`는 이를 확인해 다시 띄우지 않습니다. 아래 본문에는 옮기기 전 설명(Rust 제어기, 도메인 103)이 남아 있는 곳이 있습니다. 이 표가 우선합니다.


Livox Mid-360S(내장 IMU)와 GLIM으로 Jetson Orin NX에서 6DoF 오도메트리, 3D 지도, loop closure를 실행합니다. 기존 Rust RT 보행 제어기는 바꾸지 않으며, SLAM은 별도 프로세스로 CPU 5–7에서만 실행됩니다. Nav2는 실행 중인 SLAM 위에 올립니다 (8절).

## 1. 최초 설치 (한 번)

```bash
cd ~/ros2_quad
./scripts/install_dependencies.sh   # sudo: GLIM 1.2.2 CPU 빌드 (koide3 PPA). 내용은 docs/DEPENDENCIES.md
./scripts/build.sh                  # colcon, CPU 5-7에서만 빌드
```

Livox 드라이버와 위치 추정 패키지는 외부 소스입니다. `quad.repos`에 고정한 버전을 `./scripts/fetch_external.sh`로 `src/external/`에 받고(git에는 올리지 않음), `./scripts/build.sh`가 함께 빌드합니다. 처음 한 번과 `quad.repos`가 바뀔 때 실행합니다.

## 2. 지도 작성

```bash
./scripts/run_mapping.sh                    # 드라이버 + URDF + GLIM + /odom
./scripts/run_mapping.sh map_name:=lab1     # 이름 지정
./scripts/run_mapping.sh start_driver:=false   # Livox 드라이버가 이미 실행 중일 때
```

또는 직접 실행합니다.

```bash
source scripts/env.sh        # ROS + livox underlay + 이 WS, 도메인 7
ros2 launch quad_slam mapping.launch.py
ros2 launch quad_slam sensors.launch.py      # 센서 + TF만
ros2 launch quad_slam slam.launch.py         # GLIM만 (센서 토픽이 이미 있을 때)
```

시작 직후 약 3초 동안 센서를 움직이지 않습니다 (GLIM IMU 초기화). 기존 보행 제어기를 실행하지 않아도 동작합니다.

**로봇이 걸을 바닥 위에서 시작합니다. 시작한 뒤 다른 높이로 옮기지 않습니다.** 지도의 원점은 시작할 때의 LiDAR 위치입니다. 원점에서 3 m 안의 점만 보고, 원점보다 0.03–0.60 m 낮은 구간(서 있을 때 LiDAR 높이는 실제 지도 둘에서 0.41, 0.45 m)에서 점이 가장 많은 층을 바닥으로 찾습니다. 높이는 그 ±0.06 m 안에서 지도 전체의 점으로 다듬습니다(2026-12-26 변경, 실제 무대에서는 확인 전). 무대 위에서 시작하면 더 넓은 홀 바닥이나 탁자 상판이 아니라 무대가 바닥입니다.

- 원점 둘레 3 m에 점이 100개 이상인 2 cm 층이 없으면 예전처럼 지도 전체에서 점이 가장 많은 층을 씁니다.
- 둘이 다르면 `grid_map_node.py`, `map_change_node.py`, `map_preview.py`가 두 높이를 함께 출력합니다(`... is NOT used`).
- 세우고 시작합니다. 0.6 m 무대에서는 엎드려 시작해도 아래 바닥이 약 -0.75 m라 구간 밖이지만, 약 0.45 m보다 낮은 무대에서 엎드려 시작하면 아래 바닥도 구간에 들어와 잘못 고를 수 있습니다. 약 0.2 m보다 낮은 단에서는 서서 시작해도 그럴 수 있습니다.

## 3. 지도 저장

GLIM은 **종료할 때** 지도를 저장합니다.

```bash
./scripts/save_map.sh        # 실행 중인 GLIM에 SIGINT → 저장 대기 → map.ply export
# 또는 run_mapping 터미널에서 Ctrl+C 후: ./scripts/save_map.sh maps/3d/<map_name>
```

결과는 `maps/3d/<map_name>/`에 저장됩니다: `glim_dump/`(GLIM 원본, pose graph, 스캔별 pose), `map.ply`, `glim_config/`, `metadata.json`. 형식은 `docs/ARCHITECTURE.md`를 참고합니다.

`map.ply`로 내보낼 때 로봇이 걸어간 공간(경로에서 반경 0.3 m, 바닥 위 0.1 m부터 LiDAR 높이 + 0.1 m까지)의 점은 지웁니다. LiDAR 높이는 경로 옆 0.3~1.0 m의 바닥 점에서 잽니다(2026-12-29: 지도가 기울어 나와도 걸어간 길의 바닥이 지워지지 않게). LiDAR가 로봇 자기 다리를 찍기 때문입니다.

RViz 없이 이미지로 확인할 수 있습니다 (상면도는 바닥 위 0.2–1.8 m 높이의 벽, 빨간 선은 이동 경로).

```bash
python3 scripts/map_preview.py maps/3d/<map_name>          # 저장된 지도 → map_top.png, map_side.png
source scripts/env.sh && python3 scripts/map_preview.py --live /tmp/preview   # 실행 중인 SLAM (/map_3d)
```

`--live`는 첫 서브맵이 완성된 뒤에만 동작합니다. 서브맵은 센서가 움직여 키프레임이 쌓여야 만들어지므로, 정지 상태에서는 전역 지도가 발행되지 않습니다.

브라우저 대시보드에서 **저장된 지도**와 **실시간 SLAM**을 3D로 봅니다. CPU 4–7에서 실행되며, SLAM과 같은 ROS 환경(`scripts/env.sh`, 도메인 7)을 씁니다. SLAM보다 먼저 켜 두어도 됩니다.

`bringup.launch.py`(루트 README 10.9)가 이 뷰어를 `--bind 0.0.0.0 --goals --set-pose`로 함께 켭니다. `viewer:=false`를 주면 켜지 않습니다. 아래 명령은 bringup 없이 쓰거나 `viewer:=false`일 때만 필요합니다. 이미 떠 있으면 포트 8768이 사용 중이라 두 번째는 실패합니다.

```bash
./scripts/map_viewer.sh --bind 0.0.0.0          # 모든 네트워크에서 접속. 시작 시 접속 주소를 모두 출력
./scripts/map_viewer.sh --bind 192.168.100.216  # 이 Wi-Fi 주소에서만 접속 (2026-12-16 기준, 네트워크가 바뀌면 달라짐)
./scripts/map_viewer.sh                         # Jetson에서만 접속: http://127.0.0.1:8768/
python3 -I scripts/map_viewer.py --self-test
```

Wi-Fi가 바뀌면 IP도 바뀝니다. `--bind 0.0.0.0`으로 실행하면 IP와 상관없이 접속할 수 있고, 시작할 때 현재 주소가 출력됩니다. IP는 `hostname -I`로도 확인합니다. 같은 네트워크에서는 IP 대신 `http://yuilsw.local:8768/`로도 접속됩니다 (Jetson의 avahi mDNS). 일부 회사·공용 Wi-Fi는 mDNS나 기기 간 통신을 막으니, 그때는 IP로 접속하거나 네트워크 관리자에게 확인합니다.

- **저장된 지도**: `maps/3d/*/map.ply`와 `glim_dump/traj_lidar.txt` 이동 경로(빨간 선). `?map=<map_name>` 주소로 특정 지도를 바로 엽니다.
- **실시간 SLAM**: `/map_3d` 전역 지도, `/glim_ros/aligned_points_corrected` 현재 스캔(흰색), `/glim_ros/lidar_pose_corrected` 로봇 위치(주황)와 이동 경로. 0.5초마다 갱신하고 `?live` 주소로 바로 엽니다. 전역 지도는 로봇이 움직여 첫 서브맵이 완성된 뒤 나타나며, 그 전에는 현재 스캔만 보입니다. SLAM을 다시 시작하면(자세 출력이 5초 이상 끊기면) 경로와 이전 지도를 지웁니다. "지나간 경로 지우기" 버튼은 그려진 경로와 이동 거리만 지우고 그 자리부터 다시 그립니다(`--goals` 없이도 동작, 로봇에는 아무것도 보내지 않음). 지도 제목 줄에는 Nav2가 보내는 속도 명령(`/cmd_vel_nav`: 전진, 좌우(+가 왼쪽), 회전(+가 왼쪽))이 나옵니다. 1초 동안 명령이 없으면 "Nav2 명령 없음", 화면이 2초 동안 갱신되지 않으면 "Nav2 명령 확인 불가"로 흐려집니다. `twist_mux`를 거치기 전 값이라, 조이스틱이 우선하거나 WALK가 아니면 로봇은 이대로 움직이지 않습니다(실기 확인 전). `map_changes:=true`로 Nav2를 켜면 저장 지도와 달라진 곳을 빨간색(없어짐)과 초록색(새로 생김) 칸으로 그립니다(8절, 화면 확인 전).
- **로봇 축** (2026-12-29 추가, 브라우저 확인 전): 로봇 위치 점에서 몸체(`base_link`)의 세 축을 그립니다. x(앞) 빨강, y(왼쪽) 초록, z(위) 파랑. 길이는 0.9 m이고 축소해도 화면에서 40픽셀보다 작아지지 않습니다. 방향은 LiDAR 자세에서 `/tf_static`의 장착 각도를 되돌려 구합니다. 시작점은 로봇 점과 같은 LiDAR 위치입니다(`base_link`보다 약 0.5 m 앞).
- **클릭으로 목표 주기**: `./scripts/map_viewer.sh --bind 0.0.0.0 --goals`로 켜면 실시간 화면에 "지도 클릭으로 목표 주기"와 "목표 취소 (정지)"가 나타납니다. 체크한 뒤 지도를 클릭하고 지도 위에 뜨는 "보내기"를 누르면 Nav2 목표로 보냅니다. 테스트 대시보드(`dashboard/`) 2페이지에서도 같은 화면을 씁니다(`tp_bridge.launch.py`가 켜져 있고 제어기가 WALK면 로봇이 걷습니다). 이 옵션을 켜면 페이지에 접속할 수 있는 누구나 로봇을 움직일 수 있습니다. bringup은 이 옵션을 켜므로 시연 때는 전용 Wi-Fi를 쓰거나 `viewer:=false`로 끕니다.
- **왕복** (2026-12-26 추가, Nav2와 실기 확인 전): 지도를 클릭하면 뜨는 막대에서 횟수(기본 3, 1–20)를 정하고 "왕복 시작"을 누릅니다. 누른 순간의 로봇 위치가 A, 클릭한 곳이 B이고(A에서 1 m 이상, 50 m 이내), A → B → A가 한 번입니다. 진행 중이던 목표를 취소하고 2초 뒤 출발하며, 양 끝에서 2초 쉽니다. Nav2가 도착을 알려야만 다음 목표를 보냅니다. 지도 제목 줄에 상태(`왕복 2/3 · B로 가는 중`)가, 지도에 A(하늘색)와 B(보라색)가 나옵니다. **페이지를 닫아도 계속됩니다.** 저장 지도 위치 추정(`run_localization.sh`)이 켜져 있어야 하고, 지도 작성 중에는 시작되지 않습니다.
  - 아래 중 하나라도 생기면 왕복이 끝나고, 다시 시작할 때까지 목표를 보내지 않습니다. 이유는 제목 줄에 `왕복 중단: …`으로 나옵니다.

    | 언제 | 끝내는 것 |
    |---|---|
    | 항상 | "목표 취소 (정지)", 화면에서 보낸 새 목표, "내 위치 지정", 조이스틱(`/cmd_vel_teleop`), 로봇이 WALK를 벗어남(대시보드 STOP, [일어서기], 소프트 정지), Nav2가 꺼짐 |
    | 걷는 중 | Nav2가 목표를 거절, 취소, 포기함. 다른 곳에서 보낸 목표(`nav_goal.sh`)로 바뀜 |
    | 다음 목표를 보내기 직전 | 위치 추정이 `Tracking`이 아님, 로봇 위치나 `/quad_state`가 끊김, 다른 목표가 실행 중 |

  - 양 끝에서 쉬는 2초 동안에는 취소할 목표가 없어 `nav_goal.sh cancel`로는 끝나지 않습니다. "목표 취소 (정지)"나 STOP을 씁니다.
- **저장 지도 위치 추정**: `./scripts/run_localization.sh <지도>`를 켜면 같은 실시간 화면에 저장 지도(`/initial_map`)가 뜨고, 로봇 위치·경로·현재 스캔이 그 지도 좌표로 그려집니다. 위치를 찾기 전에는 로봇과 스캔이 나타나지 않습니다. 켤 때마다 지도 전체에서 위치를 새로 찾고(탐색 자체는 5–10초쯤으로 예상하며 실기 확인 전입니다. `Localized from a map search.`가 나올 때까지 로봇을 움직이지 않습니다), 잘 맞지 않으면 틀린 자리를 잡는 대신 거부합니다. 위치를 못 잡으면 로봇을 조금 움직이거나 돌린 뒤 다시 켭니다.
- **탐색용 벽 지도** (2026-12-26 추가, 저장한 주행 기록으로만 시험, 실기 확인 전): 위치를 처음 찾을 때 쓰는 2D 지도입니다. 바닥 위 1.5 m부터 3.5 m까지(천장이 낮으면 천장 0.5 m 아래까지) 점이 있는 칸만 남깁니다. 벽을 알아보는 것이 아니라 **높이로 자르는 것**입니다. 벽과 기둥은 남고 책상, 크레인(5.6 m), 천장은 빠지지만, 높은 선반, 키 큰 기계, 문, 유리, 서 있는 사람의 머리도 남습니다.
  - `run_localization.sh`가 처음 한 번 지도 옆 `<지도>/search_grid/`에 자동으로 만들고(1초 이내), 지도 파일이나 기준값이 바뀌면 다시 만듭니다. 강제로 다시 만들려면 `source scripts/env.sh && ./scripts/make_search_grid.py <지도> --force`를 실행합니다.
  - 천장이 너무 낮거나(약 2.5 m 이하), 칸의 25% 넘게 검거나, 벽이 거의 없으면 만들지 않습니다. 그때는 이유와 `WARNING: no walls grid`를 알리고 예전 방식(패키지 자동 지도)으로 켭니다. 켜지기는 하지만 위치를 못 찾는 일이 더 많습니다.
  - **새 지도를 만들면** `search_grid/search_grid.png`를 열어 확인합니다. 검은 선이 실제 벽과 기둥이어야 하고, 건물 일부가 잘려 있으면 안 됩니다. 바닥 높이, 천장 높이, 쓴 높이 구간, 자른 범위는 `metadata.json`에 있습니다.
  - 높은 이동식 선반, 기계, 쌓아 둔 짐을 크게 옮겼으면 지도를 다시 만듭니다. 천장이 낮은 곳은 아직 주행 기록으로 시험하지 않았습니다.
- **위치가 틀렸을 때** (2026-12-26 변경, 실기 확인 전): 스캔 점의 80% 이상이 지도에서 0.5 m 안에 있어야 그 위치를 받아들입니다(맞는 위치 92% 이상, 0.9 m 틀린 위치 약 45%). 그보다 적으면 거부하고, 지도에서 위치를 다시 찾습니다. 그동안 로봇 위치는 오도메트리(움직인 거리 계산)로만 이어지므로 화면의 위치가 틀릴 수 있습니다. 로봇이 자동으로 멈추지는 않으니 Nav2 목표를 취소하고 기다립니다.

  | 지도 화면의 상태 | 뜻 | 할 일 |
  |---|---|---|
  | `Tracking` | 스캔이 지도와 맞음 | 없음 |
  | `Weak: poor match` | 스캔이 지도와 잘 맞지 않음 | 스캔 점의 20% 넘게 지도와 어긋남. 잠깐이면 정상일 수 있음(사람이 가까이 둘러쌀 때). 계속되면 목표를 취소 |
  | `Odometry only: check pose` | 5초쯤 맞는 스캔이 없음. 약 15초가 되고 연속 50번 거부되면 다시 찾기 시작 | 로봇을 세우고 기다림. 흰색 스캔이 벽과 겹치는지 확인 |

  - 다시 찾은 위치는 두 번의 탐색 결과가 서로 맞아야 적용합니다. 모두 약 30–35초로 예상하며(계산값), CPU가 바쁘면 더 걸립니다.
  - 1분이 지나도 `Tracking`으로 돌아오지 않거나 로그에 `reinitialization gave up`이 나오면(12번 실패) "내 위치 지정"으로 알려 줍니다.
  - 비슷하게 생긴 다른 자리는 `Tracking`으로 보일 수 있습니다. 흰색 스캔이 벽과 어긋나면 상태와 관계없이 손으로 바로잡습니다.
  - 기준값은 `scripts/localization_quickstart.py`에 있습니다(지도 `office_1222`와 주행 기록 하나로 정함). 새 장소나 사람이 많은 곳에서는 `/alignment_status`의 `inlier_ratio`를 다시 확인합니다.
- **내 위치 지정**: 저장 지도 위치 추정이 위치를 못 찾고 멈췄거나(`Could not localize automatically`) 엉뚱한 곳을 잡았을 때 손으로 알려 줍니다. `./scripts/map_viewer.sh --bind 0.0.0.0 --goals --set-pose`로 켜면 위치 추정이 도는 동안에만 지도 위쪽에 분홍색 "내 위치 지정" 버튼이 나타납니다.
  - 로봇을 세워 둔 채(STAND) 버튼을 누르고, 로봇이 있는 곳을 누른 채 로봇이 바라보는 방향으로 드래그한 뒤 "이 위치로 지정"을 누릅니다. 진행 중인 Nav2 목표는 먼저 취소됩니다. 흰색 스캔이 지도의 벽과 겹치는지 확인하고, 어긋나면 다시 드래그합니다.
  - 자동 탐색이 끝난 뒤에 씁니다. 탐색 중(길면 약 35초)에 보내면 뒤이은 탐색 결과가 덮어쓸 수 있습니다.
  - **"지도 클릭으로 목표 주기"와 다릅니다.** 목표 클릭은 로봇을 그곳으로 걷게 하고, 위치 지정은 로봇이 지금 어디 있는지만 알려 줍니다. 두 모드는 동시에 켜지지 않습니다.
  - 높이는 지도 바닥 + 0.36 m(서 있을 때 `base_link`)입니다. 로그에서 얻은 값이라 실측하면 `--base-height`로 바꿉니다.
  - 로그인이 없어 같은 네트워크의 누구나 위치를 바꿀 수 있습니다. 시연 때는 전용 Wi-Fi를 씁니다. 실기에서는 아직 확인하지 않았습니다.
- 드래그로 회전, 오른쪽 또는 Shift 드래그로 이동, 휠로 확대합니다. 높이별로 색을 칠합니다. 천장 자르기와 원거리 이상점 숨기기(0.5–99.5 백분위 밖 1 m 이상)는 화면에서만 적용되며 지도 파일은 바뀌지 않습니다.
- 실시간 보기가 비어 있으면 대시보드의 ROS 도메인이 SLAM과 같은지 확인합니다 (`SLAM_ROS_DOMAIN_ID`).

## 4. 외부 PC에서 보기 (RViz2)

같은 서브넷에서 다음을 실행합니다.

```bash
export ROS_DOMAIN_ID=7 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
rviz2 -d <ros2_quad>/src/yuil_dog/quad_slam/config/mapping.rviz
```

Fixed frame은 `map`이고 `/map_3d`, `/glim_ros/aligned_points_corrected`, `/odom`, TF를 표시합니다. 외부 PC가 없어도 SLAM은 Jetson에서 그대로 실행됩니다. Jetson에서 직접 보려면 `rviz:=true`를 사용하지만 CPU를 추가로 씁니다.

## 5. Bag 기록 / 재생

```bash
./scripts/record_bag.sh [name]                 # /livox/lidar /livox/imu /tf_static → bags/<name> (MCAP)
./scripts/replay_bag.sh bags/<name> [rate]     # 드라이버 없이 전체 파이프라인 재생 → maps/3d/replay_*
```

## 6. 성능 측정

```bash
./scripts/benchmark.sh 300 glim_only                       # CPU 0에서 tegrastats + 프로세스 샘플링
./scripts/benchmark.sh 300 rl_and_glim --proc <제어기 실행파일명> glim_rosnode
```

결과는 `docs/benchmarks/`에 저장됩니다. 측정 결과와 절차는 `docs/BENCHMARK.md`에 있습니다.

## 7. 환경 변수 (scripts/env.sh)

| 변수 | 기본값 | 의미 |
|---|---|---|
| `SLAM_ROS_DOMAIN_ID` | 7 | 제어기와 같은 도메인. robot_state_publisher는 `robot.launch.py`가 낸다. SLAM 스크립트는 이미 떠 있으면 다시 띄우지 않는다 |
| `SLAM_DISCOVERY_RANGE` | SUBNET | 외부 RViz 허용. 테스트 시 LOCALHOST |
| `SLAM_CPUS` | 5-7 | SLAM 프로세스 CPU |
| `NAV_CPUS` | 4-7 | Nav2와 지도 화면 CPU |
| `LIVOX_PREFIX` | `~/robot_ws/install/livox_ros_driver2` | 이 작업 공간에 드라이버 빌드가 없을 때만 쓰는 예전 빌드 |
| `GLIM_PREFIX` | (없음) | sudo 없이 `dpkg -x`로 푼 GLIM 경로 (평가용) |

## 8. Nav2 (실행 중인 SLAM 위에서)

GLIM이 내는 `map→odom→base_link`를 그대로 쓰므로 **SLAM을 끄지 않은 채** Nav2를 올립니다. 이 방법은 지도 작성과 주행을 한 세션에서 합니다. 저장한 지도로 위치를 맞춰 주행하려면 아래의 `run_localization.sh`를 씁니다.

```bash
./scripts/run_mapping.sh map_name:=<이름>   # 터미널 1: SLAM. TP로 걸어 다니며 지도를 만든다
./scripts/run_nav2.sh                       # 터미널 2: Nav2. 속도는 /cmd_vel_nav → twist_mux → /cmd_vel
./scripts/nav_goal.sh 1.5                   # 터미널 3: 지금 위치에서 앞으로 1.5 m (왼쪽 m, 회전 °는 선택)
./scripts/nav_goal.sh cancel                # 목표 취소 → 정지

```

**저장한 지도로 주행하기** (새로 지도를 그리지 않음): `run_mapping.sh` 대신 위치 추정을 켜고 나머지는 같습니다.

```bash
./scripts/run_localization.sh ~/ros2_quad/maps/3d/<map_name>   # 터미널 1: 서 있는 상태로, 지도 구역 안에서
./scripts/run_nav2.sh                                                        # 터미널 2: "Localized ..." 가 나온 뒤
```

위치 추정기가 `map→glim_map`을, GLIM(오도메트리만)이 `glim_map→odom→base_link`를 냅니다. `/map`은 저장 지도에서 만들어집니다. 엎드린 상태의 시작 탐색은 시험하지 않았으므로 세운 뒤에 켭니다. 직전에 저장된 위치는 쓰지 않습니다.

위치 추정 모드에서는 CPU를 줄이려고 위치 추정기의 스캔 복셀을 0.5 m로, GLIM의 스캔당 점을 7000개로 씁니다(지도 작성은 10000개 그대로). 2026-12-26에 바꿨고 실기 확인 전입니다.

외부 PC의 RViz2에서는 `2D Goal Pose`로 목표를 주고 `/map`, `/plan`, `/global_costmap/costmap`, `/local_costmap/costmap`을 봅니다.

| 구성 | 역할 |
|---|---|
| `grid_map_node.py` | `/map_3d` → `/map`(2D 격자, 0.1 m). 바닥 위 0.15–0.80 m의 점이 장애물. 현재 스캔에서 같은 높이 구간만 뽑아 `/nav/obstacle_points`로 낸다(최대 5 Hz). 전역 지도가 나오기 전(로봇이 움직이기 전)에는 현재 스캔만으로 지도를 만든다 |
| `quad_camera` `camera.launch.py` | RealSense D435if와 압축 릴레이. 뎁스 장애물과 대시보드 카메라에 필요하다. `ros2 launch quad_camera camera.launch.py` |
| `depth_obstacles.launch.py` (`depth:=true` 기본) | RealSense 뎁스 `/camera/depth/image_rect_raw` → `image_proc` 축소(0.25배, 160x120, 최근접) → `depth_image_proc` 점군 `/nav/depth/points` → `grid_map_node.py`가 같은 바닥 높이 구간(0.15–0.80 m)만 `/nav/depth_obstacle_points`로(최대 5 Hz). Nav2 장애물 층의 두 번째 입력(3 m까지). 3D 지도에는 넣지 않는다. 뎁스가 1초 넘게 끊기면 Nav2가 멈추므로, 카메라 없이 주행하려면 뎁스를 끈다: `./scripts/run_nav2.sh depth:=false` |
| Nav2 | NavFn 계획 + Regulated Pure Pursuit 추종(0.40 m/s, 제자리 회전 0.6 rad/s, 후진 없음. 2026-12-26에 올림, 실기 확인 전). 설정은 `quad_navigation/config/nav2.yaml` |
| `localization_safety_gate` (`lidar_localization_ros2` 패키지, `safety_gate:=true`) | 저장 지도 위치 추정이 이상하면 Nav2 속도를 0으로 막는다. `/quad_cmd_vel_nav_raw`(Nav2) → 게이트 → `/cmd_vel_nav`. 아래 "위치 추정 이상 시 정지" 참고 |
| `twist_mux` (`quad_bringup` `tp_bridge.launch.py`) | `/cmd_vel_teleop`(TP 앱, 우선순위 100)과 `/cmd_vel_nav`(Nav2, 10) 중 높은 쪽을 `/cmd_vel`로. TP 앱이 보내는 동안 Nav2 명령은 무시된다. `tp_bridge`가 꺼져 있으면 Nav2는 로봇을 움직이지 못한다 |

주의:

- **대시보드를 켜 둔 채 주행합니다**: 조이스틱을 움직이면 즉시 조이스틱이 우선하고 Nav2 명령은 무시됩니다. 대시보드(`dashboard/`)는 움직이기 시작할 때 Nav2 목표도 취소하므로, 조이스틱을 놓아도 Nav2가 다시 움직이지 않습니다(2026-12-26). 따로 있는 TP 앱은 고치지 않았습니다. TP 앱에서는 조이스틱을 놓으면 0.5초 뒤 Nav2 명령이 다시 적용됩니다.
- **정지 방법**: 대시보드 STOP 바 터치(STAND로 서고 Nav2 목표 취소), [일어서기], `nav_goal.sh cancel`, `run_nav2.sh` 터미널에서 Ctrl+C. STOP 바를 왼쪽으로 밀면 소프트 정지로 주저앉습니다. Nav2가 죽으면 제어기가 0.5초 뒤 속도를 0으로 봅니다. Wi-Fi가 끊기면 대시보드의 정지는 닿지 않으므로 비상정지 버튼을 든 사람이 로봇 옆에 있어야 합니다.
- **평평한 바닥 전용**: 계단·경사·낮은 턱은 구분하지 못합니다. 바닥보다 0.3 m 넘게 낮은 곳은 지도에 찍힌 경우에만 장애물입니다(아래 "무대에서"). 0.15 m보다 낮은 물체와 0.80 m보다 높은 물체(책상 상판 등)는 장애물로 보지 않습니다.
- **무대에서** (2026-12-26, 가상 지도로만 시험, 실제 무대 확인 전): `./scripts/run_nav2.sh allow_unknown:=false`로 켭니다. **지도만 보고 막는 것이며, 주행 중에 무대 끝을 감지하는 기능은 없습니다. 운용 계획의 물리적 안전 조치는 그대로 필요합니다.**
  - 바닥보다 0.3 m 넘게 낮은 점만 3개 이상 있는 칸이 10칸 이상 붙어 있으면 아래층 바닥(무대 아래 홀)으로 보고 `/map`에서 장애물로 칠합니다. 더 작은 무리는 반사 잡음으로 보고 무시합니다.
  - 무대 끝 바로 너머의 가려진 띠(끝까지 거리의 약 1.5배)도 막습니다: 아래층 바닥에서 4 m 안의 미확인 칸은 모두 장애물입니다. 실시간 스캔이 이 칸을 빈 공간으로 바꾸지 못합니다. `apply_map_changes:=true`여도 막힌 채입니다.
  - **아래층 바닥이 4 m 안에 찍힌 곳만 막힙니다.** 지도를 만들 때 무대 끝에서 약 1 m 안쪽을 따라 끝까지 걸어 아래 바닥이 보이게 합니다. 무대 위에서 한 번도 보지 못한 곳도 막히므로 무대 전체를 다닙니다. 저장한 뒤 `grid_map_node.py --ply`(아래 "점검")로 띠가 검게 이어졌는지 확인합니다.
  - 무대 가까운 홀의 탁자와 의자는 띠 너머에서 빈 공간과 장애물이 섞여 보일 수 있습니다. 띠가 막혀 있는 한 무대에서 그곳으로 가는 경로는 나오지 않습니다. 무대에 거의 붙은 탁자(0.3 m 이내)는 띠를 이을 수 있으니 치웁니다.
  - `allow_unknown:=false`는 유일한 보호는 아니지만 계속 권합니다. 아래 바닥이 찍히지 않아 미확인으로 남은 곳을 계획기가 지나지 않게 합니다.
  - 남는 위험: 막힌 칸은 계획기만 압니다. 경로를 따라 걷는 쪽(지역 costmap)은 `/map`을 보지 않아, 경로에서 벗어나거나 모퉁이를 질러가도 무대 끝 때문에 멈추지 않습니다. 끝에서 돌거나 끝을 보고 서면 몸 앞쪽(중심에서 0.58 m)이 끝을 넘을 수 있습니다. 미확인으로 남은 곳은 `false`여도 실시간 스캔이 빈 공간으로 바꿀 수 있습니다. 목표는 끝에서 1 m 이상 안쪽에 줍니다.
- **뒤쪽은 보이지 않습니다**: LiDAR가 앞을 향해 있어 후진과 무시야 복구 동작(spin, backup)은 뺐습니다. 막히면 costmap을 지우고 기다립니다.
- **위치 추정 이상 시 정지** (2026-12-26, 실기 확인 전): 저장 지도 위치 추정이 켜져 있으면 `run_nav2.sh`가 안전 게이트를 자동으로 켭니다. 켤 때 `safety gate: ON` 또는 `OFF`가 나옵니다.
  - 멈추는 때: 지도와 맞는 스캔이 5초 동안 없을 때(0.4 m/s면 그동안 약 2 m를 걷습니다), LiDAR가 1초 끊길 때, 위치 추정기가 죽어 상태가 3초 없을 때, 스캔 처리가 멈추거나 시각이 거꾸로 갈 때.
  - 다시 가는 때: 2초 동안 정상이면 **스스로 다시 걷습니다**. Nav2 목표는 그대로 남아 있기 때문입니다. 로봇에 다가가기 전에 목표를 취소하세요. 오래 멈추면 Nav2가 목표를 포기할 수 있습니다(15초 동안 0.3 m를 못 가면 실패로 보고 다시 시도합니다).
  - 보는 법: 지도 화면 제목 줄에 `위치 추정 이상: Nav2 정지 중`. 이유는 `ros2 topic echo /diagnostics --field status`의 `localization_safety_gate: safety gate`.
  - 조이스틱은 막지 않습니다. 왕복 주행은 멈춘 동안 다음 구간을 보내지 않고 끝납니다.
  - 끄기: `./scripts/run_nav2.sh safety_gate:=false`. 지도 작성 모드(`run_mapping.sh`)에는 위치 추정기가 없어 게이트 없이 켜집니다. 모드를 바꾸면 Nav2도 다시 켜세요.
  - 한계: 위치 추정기가 맞다고 받아들인 틀린 위치는 잡지 못합니다.
- Nav2는 SLAM의 `/odom`이 나올 때까지 기다렸다가 시작합니다. Nav2 프로세스는 CPU 4–7에서만 실행됩니다.

점검: `python3 -I src/quad_navigation/scripts/grid_map_node.py --self-test`, 저장된 지도를 격자 그림으로 보려면 `... grid_map_node.py --ply maps/3d/<이름>/map.ply out.png`.

### 저장 지도와 달라진 곳 찾기 (1단계: 알리기, 2단계: `/map`에 반영)

`map_change_node.py`가 현재 스캔(초당 1개)을 저장 지도와 비교해 0.2 m 칸 단위로 알립니다. 1단계만 켜면 저장 지도, 위치 추정, `/map`, 주행은 바뀌지 않습니다. 기본은 꺼짐이고, 저장 지도 위치 추정 중에만 동작합니다. 변경 검출은 기록된 bag 하나(162초)로 확인했고, `/alignment_status`로 거르는 부분과 실기는 아직 확인하지 않았습니다.

```bash
./scripts/run_nav2.sh map_changes:=true
```

지도 화면(실시간)은 없어진 칸을 빨간색, 새로 생긴 칸을 초록색으로 지도 점보다 앞에 그리고 칸 수를 보여 줍니다. "달라진 곳 표시"로 끌 수 있고, "천장 자르기"와 "원거리 이상점 숨기기"는 이 칸에도 적용되므로 높은 곳이 안 보이면 천장 자르기를 "끄기"로 올립니다(화면 확인 전).

| 토픽 (5초마다, `map` 좌표) | 뜻 |
|---|---|
| `/quad_map_changes/removed` | 지도에 있는데 레이저가 10번 뚫고 지나간 칸. 다시 보이면 빠진다 |
| `/quad_map_changes/added` | 지도에 없는데 10번 이상, 60초 넘게 보인 칸. 뚫고 지나간 것이 쌓이면 빠진다 |

위치 추정기의 `/alignment_status`가 5초 내내 `ok`이고 `inlier_ratio`가 0.9 이상일 때의 스캔만 씁니다. 거부되거나 1초 넘게 끊기면 다시 5초를 기다립니다. 로그의 `scans skipped (pose not trusted)`가 쓰지 않은 스캔 수이고, `/alignment_status`가 오지 않으면 경고가 나옵니다. 로그의 `non-floor scan points within 0.5 m of the map`은 참고 값이고 위치 확인이 아닙니다. 위치가 맞아도 지도에 없는 구조물이 많으면 낮습니다(기록된 bag에서 최저 43%).

한계:

- 직접 보이는 곳만, LiDAR에서 0.6–12 m 안만 판단합니다. 가려진 곳은 그대로 둡니다.
- 약 0.2 m보다 작은 변화와 바닥 위 0.2 m 아래는 보지 못합니다. 지도에 있던 물건에서 0.5 m 안에 새로 놓인 것도 찾지 못합니다.
- 60초 넘게 가만히 있는 사람은 새 물건으로 셉니다.
- 위치 추정기가 받아들인 작은 위치 오차(약 0.3 m)는 걸러지지 않습니다. 위치가 다시 맞을 때까지 벽을 따라 없어진 칸이 잘못 나올 수 있습니다.
- 멀리 있는 가는 구조물(지붕 트러스 등)이 없어진 것으로 나올 수 있습니다.
- 지도에 없던 구역(열린 문 너머 등)은 새로 생긴 것으로 나옵니다.

점검: `python3 -I src/quad_navigation/scripts/map_change_node.py --self-test`.

#### 2단계: 변화를 `/map`에 반영 (기본 꺼짐)

자체 점검(가상 지도)만 했습니다. 실제 Nav2와 실기는 확인 전입니다.

```bash
./scripts/run_nav2.sh map_changes:=true apply_map_changes:=true
```

`grid_map_node.py`가 위의 두 토픽을 받아 `/map`을 다시 만듭니다. 결과가 달라졌을 때만, 5초에 한 번까지 냅니다. 로그에 장애물에서 풀린 칸 수와 새로 장애물이 된 칸 수가 나옵니다.

| 경우 | `/map` |
|---|---|
| 없어진 칸 | 그 0.2 m 칸 안의 장애물 점만 뺀다. 같은 0.1 m 칸에 바닥 위 0.20 m보다 높은 점이 하나라도 남으면 계속 장애물(더 낮은 점은 아래 한계 참고) |
| 물건이 빠진 자리 | 지도에 바닥이 보였던 칸과 그 바로 옆만 빈 공간, 나머지는 미확인. 기본 설정(`allow_unknown:=true`)에서 Nav2는 미확인 칸으로도 경로를 낸다 |
| 새로 생긴 칸 | 중심이 바닥 위 0.15–0.80 m면 걸치는 0.1 m 칸을 모두 장애물로 |

- 바뀌지 않는 것: 저장 지도 파일, 위치 추정, `/map`의 크기와 원점.
- `apply_map_changes:=true`만 켜면 변화가 오지 않아 `/map`은 저장 지도 그대로입니다.
- 되돌리기: `apply_map_changes` 없이 Nav2를 다시 켭니다.
- 변화는 저장하지 않습니다. Nav2를 켤 때마다 저장 지도에서 다시 시작합니다. 감지 노드만 죽으면 마지막 상태가 남습니다.
- **잘못 "없어짐"이 되면 Nav2가 실제 장애물을 지나는 경로를 냅니다.** 그때 로봇을 멈추는 것은 실시간 장애물 층(LiDAR, 뎁스)뿐입니다.
- LiDAR가 뚫고 볼 수 있는 곳만 풀립니다. 로봇 바로 앞의 낮은 물건은 LiDAR에 보이지 않습니다.
- 감지는 바닥 위 0.2 m까지를 바닥으로 보아 0.15–0.20 m 높이의 점은 판단하지 못합니다. 이 점은 같은 0.1 m 칸의 더 높은 점이 모두 없어지면 함께 빠집니다. 더 높은 점이 없는 칸은 그 점이 든 0.2 m 칸이 없어졌다고 알려질 때만 빠집니다(치운 물건의 가장자리). 따로 놓인 낮은 턱이나 전선 덮개는 치워도 계속 장애물입니다.

대안: 위치 추정 패키지에 같은 일을 하는 `map_change_detector.py`가 들어 있습니다(설치됨, 설명은 `src/external/lidar_localization_ros2/docs/perception.md`). 묶음별 상자와 JSON 보고서까지 냅니다. 2026-12-26에 같은 기록으로 비교했을 때 찾아낸 변화는 같았고, CPU는 110초 대 32초였습니다(스캔마다 처리, 칸 0.5 m, 주기 설정 없음). 입력을 솎으려면 `topic_tools` 설치가 필요합니다. 지금은 녹화 기록의 대조 확인용으로만 씁니다. CPU 여유가 생기면(예: GLIM을 GPU로 옮길 때) 다시 검토합니다.

```bash
ros2 run lidar_localization_ros2 map_change_detector.py --input /livox/lidar --map ~/ros2_quad/maps/3d/office_1222/map.ply \
    --report /tmp/map_changes.json --max-height-m 8.0   # 위치 추정이 켜져 있을 때
```

## 문서

- [HANDOVER.md](HANDOVER.md): 인수인계용 안내서(2026-12-29). SLAM을 처음 보는 사람은 이것부터 읽습니다.

- `docs/ENVIRONMENT_ANALYSIS.md`: 기존 환경과 재사용 판단
- `docs/SENSOR_CONFIGURATION.md`: jetson_slam 센서 설정, 좌표 변환, 검증
- `docs/ARCHITECTURE.md`: 노드, TF, 토픽, 지도 형식
- `docs/DEPENDENCIES.md`: 버전, 커밋, 라이선스, GTSAM 충돌 대응
- `docs/BENCHMARK.md`: 측정 결과와 남은 측정
