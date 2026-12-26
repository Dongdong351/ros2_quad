# 실행 명령 모음

로봇(Jetson)에서 자주 쓰는 명령을 순서대로 모았다. 자세한 설명은 `README.md` 10절과 `docs/slam/README.md`에 있다.

## 0. 터미널 준비

터미널마다 한 번 실행한다.

```bash
cd ~/ros2_quad && source install/setup.bash
```

- 로봇 launch는 Mac이나 PC의 터미널에서 **ssh로 들어가서** 띄운다. VS Code 터미널은 쓰지 않는다(README 10.1).
- `ulimit -r`이 95인지 확인한다.

| 주소 | 내용 |
|---|---|
| `http://192.168.150.199:8080` | 대시보드 (조종, 카메라) |
| `http://192.168.150.199:8768` | 지도 화면 (대시보드 SLAM 페이지와 같다) |

## 1. 로봇 켜기 (터미널 1)

```bash
ros2 launch quad_bringup bringup.launch.py
```

| 덧붙이는 인자 | 뜻 |
|---|---|
| `camera:=false lidar:=false` | 카메라와 LiDAR 없이. SLAM을 안 쓸 때 |
| `motors:=false` | 기동 검사만. 모터를 켜지 않는다 |
| `can_watchdog:=false` | 감시 프로그램 없이 |
| `power:=false` | 배터리 전압 조회와 수신 없이 |
| `dashboard:=false` | 대시보드 화면 서버 없이 |
| `viewer:=false` | 지도 화면 없이. 목표와 위치 지정도 막힌다(4번) |

켠 뒤 로그에서 볼 것:

- `감시 시작: can2 can3 can4 can5`
- `[can2] 무장: ...` 같은 줄이 버스마다 하나씩, 모두 4줄
- `활성화 거부`가 없을 것

그다음 대시보드에서 STAND로 세운다.

## 2. 저장 지도로 위치 잡기 (터미널 2)

로봇을 세운 상태(STAND)에서 켠다. 켜고 몇 초는 움직이지 않는다.

```bash
./scripts/run_localization.sh ~/ros2_quad/maps/3d/office_1222
```

- 매번 지도 탐색으로 시작한다. 센서와 SLAM을 켜는 데 약 20초, 탐색에 5~10초쯤 걸린다(예상, 실기 확인 전). `Localized from a map search.`가 나올 때까지 로봇을 움직이지 않는다.
- 탐색은 바닥 위 1.5 m부터 3.5 m까지(낮은 천장이면 천장 0.5 m 아래까지)만 남긴 지도로 한다. 벽과 기둥이 주로 남는다. 지도 폴더의 `search_grid/`에 자동으로 만들어지며, `search_grid.png`로 볼 수 있다. `WARNING: no walls grid`가 나오면 예전 방식으로 켜진 것이라 위치를 못 찾는 일이 더 많다.
- 맞춤이 나쁘면 틀린 위치를 잡지 않고 멈춘다. 그럴 때는 로봇을 조금 옮기거나 돌려서 다시 켠다.
- 엎드린 상태에서 켜야 하면 끝에 LiDAR 높이 `0.13`을 붙인다. 이 상태의 탐색은 시험하지 않았으니, 못 찾으면 세워서 다시 켠다.

## 3. Nav2 (터미널 3)

위치가 잡힌 뒤에 켠다. 먼저 켜면 Nav2가 포기한다.

```bash
./scripts/run_nav2.sh
```

`Managed nodes are active`가 나오면 준비된 것이다. 뎁스 카메라 없이 켤 때는 `./scripts/run_nav2.sh depth:=false`.

- 켤 때 `safety gate: ON`이 나와야 한다. 위치 추정이 이상하면 Nav2 속도를 0으로 막는다. 실기 확인 전.
- 막히면 지도 화면 제목 줄에 `위치 추정 이상: Nav2 정지 중`이 나온다. 조이스틱은 그대로 된다.
- 위치 추정이 2초 동안 정상이면 **스스로 다시 걷는다**. 원하지 않으면 목표를 취소한다.
- 위치를 잃고 멈추기까지 5초가 걸린다(0.4 m/s면 약 2 m).
- 저장 지도와 달라진 곳을 주행 지도(`/map`)에도 반영: `./scripts/run_nav2.sh map_changes:=true apply_map_changes:=true`. 되돌리려면 옵션 없이 다시 켠다. 실기 확인 전.
- 무대에서: `./scripts/run_nav2.sh allow_unknown:=false`. 지도에 찍힌 무대 아래 바닥과 그 둘레 4 m의 미확인 칸은 `/map`에서 늘 막히고, 이 옵션은 나머지 미확인 칸으로도 경로를 내지 않게 한다. 지도만 보고 막는 것이라 **주행 중에 무대 끝을 감지하지 못한다**. 끝에 가까운 목표를 주지 말고 물리적 안전 조치를 그대로 둔다(`docs/slam/README.md` 8절). 실제 무대 확인 전.
- 게이트 없이 켜기: `./scripts/run_nav2.sh safety_gate:=false`. 지도 작성 중에는 자동으로 꺼진다(`safety gate: OFF`).

## 4. 지도 화면과 목표

지도 화면은 bringup(1번)이 함께 켠다. 대시보드 SLAM 페이지를 열면 된다.

`viewer:=false`로 켰을 때만 다른 터미널(터미널 4)에서 직접 켠다. 이미 떠 있으면 포트 8768이 사용 중이라 두 번째는 실패한다.

```bash
./scripts/map_viewer.sh --bind 0.0.0.0 --goals --set-pose
```

- 목표 주기: "지도 클릭으로 목표 주기" 체크 → 지도 클릭 → "보내기". 로봇이 **WALK**여야 걷는다.
- 왕복: 지도를 클릭한 뒤 횟수(기본 3, 1~20)를 정하고 "왕복 시작". 지금 자리(A)와 클릭한 곳(B)을 오가고 A에서 끝난다. 저장 지도 위치 추정이 `Tracking`이고 로봇이 **WALK**여야 시작한다. **화면을 닫아도 계속 걷는다.** Nav2와 실기 확인 전.
- 왕복 멈추기: "목표 취소 (정지)", 대시보드 STOP, 조이스틱. 멈춘 왕복은 다시 이어지지 않는다. 양 끝에서 2초 쉬는 동안에는 `nav_goal.sh cancel`이 듣지 않으니 위의 방법을 쓴다.
- 지도 제목 줄의 "Nav2 명령": Nav2가 지금 보내는 속도(전진, 좌우, 회전. 좌우와 회전은 +가 왼쪽). 명령이 없으면 "Nav2 명령 없음". 조이스틱을 쓰는 동안에는 로봇이 이 값대로 움직이지 않는다. 실기 확인 전.
- "달라진 곳 표시": Nav2를 `./scripts/run_nav2.sh map_changes:=true`로 켰을 때, 저장 지도에서 없어진 곳은 빨간색, 새로 생긴 곳은 초록색으로 나온다. 높은 곳이 안 보이면 "천장 자르기"를 "끄기"로 올린다. 화면 확인 전.
- "지나간 경로 지우기": 그려진 이동 경로와 이동 거리를 비운다.
- 내 위치 지정: 위치를 못 찾았거나 틀렸을 때 쓴다. 자동 탐색이 끝난 뒤 로봇을 세워 둔 채, "내 위치 지정" → 로봇이 있는 곳을 누른 채 바라보는 방향으로 드래그 → "이 위치로 지정". 흰색 스캔이 벽과 겹치는지 확인한다. 위치 추정이 켜져 있을 때만 버튼이 보인다. 실기 확인 전.
- 목표 클릭은 위치 지정이 아니다. 로봇이 그곳으로 걷는다.
- 로그인이 없어 bringup이 켜져 있는 동안 같은 네트워크의 누구나 목표와 위치를 보낼 수 있다. 시연 때는 전용 Wi-Fi를 쓰거나 `viewer:=false`로 켠다. 직접 켤 때 `--goals`를 빼면 목표를, `--set-pose`를 빼면 위치 지정을 할 수 없다.

터미널에서 목표를 줄 수도 있다. 지금 로봇 위치 기준이다.

```bash
./scripts/nav_goal.sh 1          # 앞으로 1 m
./scripts/nav_goal.sh 1.5 -1 90  # 앞 1.5 m, 오른쪽 1 m, 왼쪽을 보게
./scripts/nav_goal.sh cancel     # 목표 취소
```

## 5. 멈추는 방법

| 방법 | 결과 |
|---|---|
| 대시보드 STOP 터치 | STAND로 서고 Nav2 목표를 취소한다 |
| 대시보드 [일어서기] (STAND) | 속도가 0으로 줄고 선다. 상태가 STAND로 바뀌는지 확인한다 |
| `./scripts/nav_goal.sh cancel` | Nav2 목표만 취소한다. 로봇은 WALK인 채 제자리걸음 |
| 조이스틱으로 움직임 | 움직이기 시작할 때 Nav2 목표를 취소한다. 놓은 뒤 Nav2가 다시 움직이지 않는다 |
| STOP을 왼쪽으로 밀기 (소프트 정지) | 주저앉는다. 비상용 |
| 비상정지 버튼 | 전원이 모두 끊긴다. Jetson도 꺼진다 |

- STOP 터치 뒤에는 로봇이 STAND에 있다. Nav2 목표를 다시 주려면 먼저 WALK로 바꾼다.
- 앉아 있을 때 STOP을 터치해도 일어서지 않는다. Nav2 목표만 취소한다.
- 카메라가 1초 넘게 끊기면 Nav2가 멈춘다. 카메라 없이 쓰려면 3번의 `depth:=false`로 켠다.

터미널에서 STAND를 보내려면:

```bash
ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 1}"
```

모드 번호: 0 PASSIVE, 1 STAND, 2 WALK, 3 소프트 정지, 4 CLEAR(고장 해제).

Wi-Fi가 끊기면 대시보드와 원격 터미널의 정지는 모두 닿지 않는다. 비상정지 버튼을 든 사람이 로봇 옆에 있어야 한다.

## 6. 끄기

켠 순서의 반대로 끈다.

1. 터미널 3, 2에서 Ctrl+C (지도 화면을 직접 켰으면 터미널 4 먼저)
2. 대시보드에서 로봇을 앉힌다
3. 터미널 1에서 Ctrl+C. 1초 뒤 다리가 풀린다

서 있는 상태에서 터미널 1을 끄면 모터가 바로 꺼져 로봇이 주저앉는다.

## 7. 새 지도 만들기

로봇을 켠 뒤(1번), 위치 추정 대신 지도 그리기를 켠다.

```bash
./scripts/run_mapping.sh map_name:=<이름>   # 대시보드로 걸어 다니며 지도를 만든다
./scripts/save_map.sh                       # 다른 터미널에서. 지도를 저장하고 map.ply로 내보낸다
```

지도는 `maps/3d/<이름>/`에 생긴다.

로봇이 걸을 바닥(무대라면 무대 위)에 세운 채 시작한다. 시작한 뒤 다른 높이로 옮기지 않는다. 시작한 면이 지도의 바닥이 된다. 무대에서는 끝에서 약 1 m 안쪽을 따라 걸어 아래 바닥이 지도에 찍히게 한다. 찍히지 않은 쪽의 끝은 막히지 않는다.

## 8. 상태 확인

```bash
ros2 topic echo --once /quad_state                 # 상태, 고장 코드, 주기 초과, 정책 지연
sudo ~/powerboard_logs/pbread --query              # 배터리 전압과 전류 (root 필요)
ip -details -statistics link show can5             # CAN 오류 카운터 (can2~can5)
```

- `/quad_state`의 `state`: 0 PASSIVE, 1 STAND_UP, 2 STAND, 3 ALIGN_JOIN, 4 WALK, 5 RETURN, 6 SIT_DOWN, 7 ERROR, 8 INIT.
- 배터리는 49 V 근처에서 멈추고 충전한다(2026-12-23에 정한 임시 기준. 실제 차단 전압은 TBD).
- 대시보드의 25°C 표시는 고정 값이다. 실제 값이 아니다.

### 배터리 전압

bringup이 5초마다 전원 보드를 조회해 대시보드에 전압을 보여 준다. 처음 한 번만 비밀번호 없는 sudo 규칙을 추가한다.

```bash
echo 'yuilsw ALL=(root) NOPASSWD: /home/yuilsw/powerboard_logs/pbread --query --cycles 1' | sudo tee /etc/sudoers.d/quad-powerboard
sudo chmod 440 /etc/sudoers.d/quad-powerboard
sudo visudo -cf /etc/sudoers.d/quad-powerboard
sudo -k -n /home/yuilsw/powerboard_logs/pbread --query --cycles 1   # 확인: 비밀번호를 묻지 않고 값이 나와야 한다
```

- 주의: `pbread` 파일은 이 사용자가 고칠 수 있다. 그래서 이 규칙이 있으면 이 사용자로 도는 프로그램은 파일을 바꿔 root가 될 수 있다(Rust 제어기의 기존 규칙도 같다).
- 한 번만 읽을 때는 `sudo ~/powerboard_logs/pbread --query`를 그대로 쓸 수 있다.
- 조회 없이 듣기만 하려면 `ros2 launch quad_power_bridge power_bridge.launch.py query:=false`. bringup에서 모두 빼려면 `power:=false`.

`-- V`가 계속 나오면:

- launch 로그에서 `power_query` 줄을 본다. 조회가 실패하면 다음 주기에 다시 시도하고, 3번 잇달아 실패하면 멈춘다.
- `sudo systemctl restart robstride-can@can6.service`를 실행하고 launch를 다시 켠다(로봇을 앉힌 뒤에 끈다).

## 9. 문제가 생겼을 때

| 증상 | 할 일 |
|---|---|
| `Package 'quad_bringup' not found` | 그 터미널에서 0번 명령을 실행한다 |
| 위치가 엉뚱한 곳에 잡힘 | 목표를 취소하고 로봇을 세운다. 지도와 맞는 스캔 점이 80%보다 적으면 상태가 `Weak: poor match`, 이어서 `Odometry only: check pose`로 바뀌고 스스로 다시 찾으니 약 30–35초 기다린다(실기 확인 전). 1분이 지나도 그대로거나, `Tracking`인데 흰색 스캔이 벽과 어긋나면 지도 화면의 "내 위치 지정"으로 바로잡는다(4번). 안 되면 위치 추정을 끄고 로봇을 조금 옮기거나 돌려 다시 켠다 |
| 지도 화면이 안 열림 | 터미널 1 로그의 `map_viewer` 줄을 본다. 포트 8768을 다른 뷰어가 쓰고 있었으면 그것을 끄고 4번 명령으로 켠다 |
| 지도 화면에 목표 버튼이 없음 | 옵션 없이 직접 켠 뷰어다. 끄고 4번 명령으로 다시 켠다 |
| 고장(ERROR)으로 주저앉음 | 대시보드 CLEAR. 안 되면 터미널 1을 껐다 켠다 |
| 제어 프로그램이 죽음 | 감시 프로그램이 댐핑을 유지해 천천히 내려앉는다. 터미널 1을 Ctrl+C로 끄고 다시 켠다 |
| `활성화 거부`에 `can_watchdog`가 나옴 | launch 전체를 끄고 다시 켠다 |

## 10. 빌드와 시험

로봇이 꺼져 있을 때만 한다.

```bash
pgrep -af 'quadruped-robot|ros2_control_node'      # 아무것도 안 나와야 한다
./scripts/build.sh --packages-up-to <패키지>
colcon test --packages-select <패키지> && colcon test-result --verbose
cd ~/ros2_quad/dashboard && npm ci && npm run build   # 대시보드를 고쳤을 때
```

`quad_hardware` 시험은 가상 CAN이 필요하다. 재부팅하면 사라지므로 다시 만든다.

```bash
sudo modprobe vcan
for i in 0 1 2 3; do sudo ip link add dev vcan$i type vcan && sudo ip link set up vcan$i; done
```
