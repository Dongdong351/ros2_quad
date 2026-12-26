# 테스트 대시보드

브라우저로 여는 테스트용 대시보드. TP 앱(`~/chung/tp-ros2/tauri`)을 복사해 만들었다.

| 페이지 | 내용 |
|---|---|
| 연결 (`#/`) | IP, rosbridge 포트(기본 9090). IP 기본값은 페이지를 연 주소 |
| 1. 제어 (`#/control`) | TP 앱 기능 그대로(조이스틱, 일어서기·앉기, 모션 플래너, STOP 바, 상태). 카메라는 ROS 토픽 `/camera/color/image_raw/compressed`를 같은 rosbridge 연결로 받는다 |
| 2. SLAM (`#/slam`) | 3D 지도 뷰어(`scripts/map_viewer.py`, 포트 8768, `?live`)를 iframe으로 띄운다. 지도 클릭으로 Nav2 목표. 지도 위쪽에 속도 명령(`/cmd_vel`: 전진, 좌우, 회전)이 떠 있다. 1초 동안 명령이 없으면 0.00으로 흐려지고 "명령 없음"이 보인다 |

## 빌드

로봇이 돌고 있을 때는 빌드하지 않는다(Jetson 부하).

`rc-joystick`(git 의존성)은 설치할 때 `yarn`을 부른다. `yarn`이 PATH에 없으면 한 번만 이렇게 한다(Node 22에 있는 corepack, yarn 1.22.22):

```bash
corepack enable --install-directory ~/.local/bin yarn   # ~/.local/bin이 PATH에 있어야 한다
```

```bash
cd ~/ros2_quad/dashboard && npm install && npm run build   # 처음
cd ~/ros2_quad/dashboard && npm ci && npm run build        # 그다음
```

## 실행

먼저 `ros2 launch quad_bringup tp_bridge.launch.py`가 떠 있어야 한다(README 10.7).

```bash
python3 -m http.server 8080 --directory ~/ros2_quad/dashboard/dist   # bringup.launch.py를 쓰면 자동으로 뜬다(dashboard:=false로 끔)
```

브라우저에서 `http://<Jetson IP>:8080`을 연다.

## 클릭 자율주행 (2페이지)

지도를 클릭하고 "보내기"를 누르면 로봇이 그 지점으로 걷는다. 다음이 모두 떠 있어야 한다.

| 무엇 | 명령 |
|---|---|
| 위치 추정 또는 지도 작성(SLAM) | docs/slam/README.md |
| Nav2 | `./scripts/run_nav2.sh` |
| TP 브리지(twist_mux) | `ros2 launch quad_bringup tp_bridge.launch.py` |
| 지도 뷰어(목표, 위치 지정 허용) | `bringup.launch.py`가 켠다. `viewer:=false`면 `./scripts/map_viewer.sh --bind 0.0.0.0 --goals --set-pose` |
| 제어기 | WALK 상태 |

- 뷰어에서 "지도 클릭으로 목표 주기"를 체크 → 지도 클릭 → "보내기". "목표 취소 (정지)"로 멈춘다.
- 제어 화면 조이스틱이 항상 Nav2보다 우선한다. 조이스틱이나 모션 플래너로 움직이기 시작하면 Nav2 목표를 취소하므로, 놓아도 Nav2가 다시 움직이지 않는다. 그 뒤 뷰어에서 새 목표를 보내면 다시 걷는다(의도한 동작).
- STOP 바 터치: 명령 0 + STAND 요청 + Nav2 목표 취소. 앉아 있거나 앉는 중, ERROR, INIT이면 STAND는 요청하지 않는다. 왼쪽으로 밀기: 소프트 정지(주저앉음) + Nav2 목표 취소.
- Wi-Fi가 끊기면 대시보드의 정지는 로봇에 닿지 않는다. 비상정지 담당자가 로봇 옆에 있어야 한다.
- 로그인이 없어 뷰어 페이지를 여는 누구나 로봇을 움직이고 로봇 위치를 바꿀 수 있다. 시연 때는 전용 Wi-Fi를 쓰거나 `viewer:=false`로 끈다.

## 조이스틱 최대 속도

| 축 | 조이스틱 끝까지 | 모션 플래너 |
|---|---|---|
| 전진 x | 0.6 m/s | 0.3 m/s |
| 좌우 y | 0.4 m/s | 0.3 m/s |
| 회전 yaw | 40 °/s | 30 °/s |

조이스틱 상한은 제어기 상한(`src/quad_bringup/config/quad_core.yaml`)과 같다. 값은 `src/services/ros.ts`에 있다.
