# 인터페이스 (팀 사이의 약속)

패키지와 팀 사이에 오가는 토픽, 서비스, TF를 한곳에 적는다. 내가 내는 것을 바꾸면 이 파일을 같은 커밋에서 고치고, "받는 쪽" 담당에게 알린다.

- 메시지의 필드는 `.msg`, `.srv` 파일 자체가 원본이다. 여기에는 다시 적지 않는다.
- 제어 계층의 자세한 동작은 `docs/DESIGN.md` 9절이다.
- "미정"은 아직 아무도 정하지 않은 것이다. 정하는 사람이 채운다.

## 공통 규칙

| 항목 | 규칙 |
|---|---|
| 접두어 | 새 패키지와 직접 만든 메시지는 `quad` (`quad_msgs`) |
| 좌표계 | REP-103(x 앞, y 왼쪽, z 위), REP-105(`map` → `odom` → `base_link`) |
| 관절 이름 | `{FL,FR,RL,RR}_{hip_roll,hip_pitch,knee_pitch}`. URDF와 같다 |
| 관절 순서 | 어디서나 `[FL, FR, RL, RR] × [hip_roll, hip_pitch, knee_pitch]`. 모터 ID 1~12와 같은 순서 |
| QoS | 기본값(신뢰성 보장, 깊이 10)으로 시작한다. 센서처럼 다르게 쓰면 표의 비고에 적는다 |
| 메시지 | 표준 메시지를 먼저 쓴다. 표준으로 안 될 때만 `quad_msgs`에 만든다 |

## 제어 계층 ↔ 나머지

| 이름 | 종류 · 타입 | 주기 | 내는 쪽 | 받는 쪽 | 비고 |
|---|---|---|---|---|---|
| `/cmd_vel` | 토픽 · `geometry_msgs/Twist` | 명령마다 | `twist_mux` | `quad_controller` | `linear.x`, `linear.y`, `angular.z`만 쓴다. 500 ms 동안 안 오면 0. Walk 상태에서만 반영. `TwistStamped`로 바꿀지는 미정 |
| `/set_locomotion_mode` | 서비스 · `quad_msgs/SetLocomotionMode` | 요청마다 | TP 앱, AI 계층 | `quad_controller` | 아래 "모드 요청" 참고 |
| `/quad_state` | 토픽 · `quad_msgs/QuadState` | 50 Hz | `quad_controller` | TP 앱, AI 계층, 대시보드 | 상태, 고장 코드, 마지막 정지 사유 |
| `/joint_states` | 토픽 · `sensor_msgs/JointState` | 최대 500 Hz | `joint_state_broadcaster` | AI 계층, 대시보드 | |
| `/dynamic_joint_states` | 토픽 · `control_msgs/DynamicJointState` | 위와 같음 | `joint_state_broadcaster` | 대시보드 | 모터 온도, 고장, 모드 |
| `/imu/data` | 토픽 · `sensor_msgs/Imu` | 250 Hz | `imu_sensor_broadcaster` | AI 계층 | iAHRS IMU |
| `/diagnostics` | 토픽 · `diagnostic_msgs/DiagnosticArray` | 1 Hz | 제어 계층, `quad_power_bridge` | 대시보드 | 모터 과열 경고도 여기 |
| `/quad_debug` | 토픽 · `quad_msgs/QuadDebug` | 50 Hz | `quad_controller` | 대시보드 | 개발용 |
| `/battery_state` | 토픽 · `sensor_msgs/BatteryState` | 1 Hz | `quad_power_bridge` | TP 앱 | |
| `/power_status` | 토픽 · `quad_msgs/PowerStatus` | 1 Hz | `quad_power_bridge` | 대시보드, AI 계층 | |
| `/robot_description`, `/tf` (관절) | — | — | `robot_state_publisher` | 모두 | `base_link` 아래 다리 링크 |

제어 계층은 `/odom`과 `odom → base_link`를 내지 않는다. AI 계층의 LiDAR 관성 오도메트리가 낸다.

### 모드 요청과 상태 (받는 쪽이 알아야 할 것)

- `/set_locomotion_mode`는 "가고 싶은 상태"를 요청한다. 중간 단계는 제어기가 알아서 거친다. 예: Passive에서 `MODE_WALK`를 요청하면 일어서서 걷기 상태까지 간다.
- `accepted = true`는 요청을 받았다는 뜻이고 도착했다는 뜻이 아니다. 도착은 `/quad_state.state`로 확인한다.
- `/cmd_vel`은 `state == STATE_WALK`일 때만 다리를 움직인다. 다른 상태에서 보낸 속도는 무시된다.
- 고장이 나면 `STATE_ERROR`로 간다. 빠져나오려면 `MODE_CLEAR`를 요청한다. 정지 사유는 `last_stop_code`, `last_stop_detail`에 남는다.
- `MODE_DAMPING`은 소프트 정지다. 물리 비상정지(E-stop)를 대신하지 않는다.

## AI 계층 안

충민, Tuan이 채운다. 지금은 `docs/ARCHITECTURE.md` 3, 5절에서 옮긴 것뿐이다.

| 이름 | 종류 · 타입 | 주기 | 내는 쪽 | 받는 쪽 | 비고 |
|---|---|---|---|---|---|
| `/odom` | 토픽 · `nav_msgs/Odometry` | 미정 | LiDAR 관성 오도메트리 | Nav2, TP 앱(속도) | `odom → base_link` TF도 같이 낸다 |
| `map → odom` | TF | 미정 | SLAM·위치 추정 | Nav2 | |
| `/cmd_vel_teleop` | 토픽 · `geometry_msgs/Twist` | 명령마다 | TP 앱(rosbridge) | `twist_mux` | |
| Nav2 속도 출력 | 토픽 · `geometry_msgs/Twist` | 미정 | Nav2 | `twist_mux` | 이름 미정 |
| 사람 추종 속도 출력 | 토픽 · 미정 | 미정 | Following Server | `twist_mux` | 이름 미정 |
| 제스처 정지 잠금 | 토픽 · 미정 | 미정 | 제스처 인식 | `twist_mux` | 이름과 타입 미정 (ARCHITECTURE 8절 8번) |
| VLN 목표 | 액션 또는 토픽 · 미정 | 요청마다 | VLN | Nav2 | |
| 카메라 영상 | 토픽 · `sensor_msgs/Image` | 미정 | RealSense 드라이버 | 사람 추적, 제스처, VLN | 이름 미정 |
| 점군 | 토픽 · `sensor_msgs/PointCloud2` | 미정 | Livox 드라이버 | SLAM | 이름 미정 |

`twist_mux` 우선순위: TP 앱 > 내비게이션(Nav2, 사람 추종). 제스처 정지는 출력을 잠근다.
