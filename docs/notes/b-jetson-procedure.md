# B 실기체: Jetson 실험 절차 (초안)

동완이 코드를 Jetson에 가져가 실험할 때의 순서. 앞 단계가 합격해야 다음으로 간다. 도구 이름과 명령은 구현이 끝나면 채운다(`TBD`).

로봇을 움직이는 단계(★)는 동완이 현장에서 시작하고, 비상정지를 손에 든 사람이 있어야 한다.

## 0. 들고 가기 전 (WSL)

- [ ] `feat/quad-hardware`의 `quad_hardware` 단위 시험과 가상 CAN 시험 통과
- [ ] V-20 네 경우(모터 무응답, 남은 고장, `canTimeout` 꺼짐, 다른 프로세스의 CAN 사용)를 가상 CAN에서 재현해 기동 거부 확인
- [ ] W-3 기준값을 정할 방법 합의(아래 3단계에서 읽은 값을 보고 정한다)

## 1. Jetson 준비 (토크 없음)

- [ ] 충민과 시간 합의. Rust 제어기 `quadruped-robot`이 꺼져 있는지 확인: `pgrep -a quadruped-robot`이 비어 있어야 한다
- [ ] 저장소 받기와 빌드(`~/ros2_quad`, 브랜치 `feat/quad-hardware`). 2026-12-21에 34초, 시험 25개 통과:

  ```bash
  cd ~/ros2_quad && git switch feat/quad-hardware && git pull
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-up-to quad_hardware --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
  source install/setup.bash
  colcon test --packages-select quad_hardware && colcon test-result --verbose
  ```

  시험은 가상 버스 `vcan0`~`vcan3`을 쓴다. 없으면 건너뜀으로 나온다(합격이 아니다). 재부팅하면 사라지므로 다시 올린다:

  ```bash
  sudo modprobe vcan
  for i in 0 1 2 3; do sudo ip link add dev vcan$i type vcan && sudo ip link set vcan$i up; done
  ```

- [ ] 실시간 권한: `ulimit -r`이 95여야 한다(RT-03. `limits.d` 설정은 2026-12-21에 넣었다). VS Code 터미널에서 0이면 일반 ssh 터미널에서 띄운다(`b-handoff.md` 3.1)
- [ ] CAN 상태: `ip -details link show can2`~`can5`가 UP, 1 000 000 bit/s, 오류 카운터 0
- [ ] IMU: `/dev/iahrs`가 있고 `dialout` 그룹으로 열린다

기록: 커밋 해시, `ulimit -r`, CAN 비트레이트와 오류 카운터.

## 2. 버스 듣기 (토크 없음, 보내지 않음)

- [ ] 각 버스를 5초 듣는다. 도구는 아무것도 보내지 않는다. Rust가 꺼져 있으면 호스트 명령이 보이지 않아야 한다(종료 코드 0):

  ```bash
  ros2 run quad_hardware can_listen 5 can2 can3 can4 can5 | tee ~/can_listen_$(date +%m%d_%H%M).txt; echo "종료 코드 ${PIPESTATUS[0]}"
  ```

  종료 코드: 0 호스트 명령 없음, 1 감지, 2 사용법·열기 실패. "전체 프레임 0"이나 "마지막 OS 오류" 줄이 있으면 그 버스가 내려갔는지 본다
- [ ] Rust를 켠 상태에서 같은 도구를 돌려 "다른 프로세스 감지"가 되는지 본다(V-20의 넷째 경우)

기록: 버스별 수신 프레임 수, 감지 결과.

## 3. `canTimeout` 읽기 (토크 없음)

- [ ] **전원을 껐다 켠 직후에 읽는다.** 유형 18로 쓴 값은 전원을 끄면 사라지고 기본값은 0(꺼짐)이다. 비상정지는 Jetson까지 전원을 끊으므로, 비상정지 뒤의 값이 실제로 쓰게 될 값이다
- [ ] 12개 모터에 유형 17로 `canTimeout`(0x7028)만 읽는다. 도구가 버스에 내는 프레임은 이 읽기 요청뿐이다(모터당 최대 3개). 보내기 전에 0.3초 듣고, 호스트 명령이 보이면 아무것도 보내지 않는다:

  ```bash
  pgrep -a quadruped-robot    # 비어 있어야 한다
  ros2 run quad_hardware can_timeout_read can2:1,2,3 can3:4,5,6 can4:7,8,9 can5:10,11,12 | tee ~/can_timeout_$(date +%m%d_%H%M).txt; echo "종료 코드 ${PIPESTATUS[0]}"
  ```

  종료 코드: 0 전부 응답(값이 0이어도 0), 1 무응답·송신 실패·읽기 실패 있음, 2 사용법·열기 실패, 3 다른 프로세스 감지로 거부. 응답의 상태가 0이 아니면 "읽기 실패"로 나온다(매뉴얼 4.1.6: 0x00 성공, 0x01 실패)
- [ ] 모터 무응답이 있으면 여기서 멈춘다

기록: 모터별 값. → 동완이 W-3 기준값을 정한다. 정하기 전에는 4단계 이후로 가지 않는다.

## 4. 기계 한계 측정 CAL-01 (토크 없음, 손으로)

- [ ] 도구 실행. 버스에 나가는 것은 정지 프레임(유형 4, 고장 해제 없음)뿐이다. 꺼진 모터가 이 프레임에 각도로 답한다. 토크 명령을 보내지 않는다:

  ```bash
  pgrep -a quadruped-robot    # 비어 있어야 한다
  ros2 run quad_hardware joint_record ~/joint_record_$(date +%m%d_%H%M).txt can2:1,2,3 can3:4,5,6 can4:7,8,9 can5:10,11,12
  ```

  화면은 0.5초마다 다리마다 한 줄이다: 지금 각도 [이번 실행의 최소 ~ 최대]. 관절을 하나씩 양 끝까지 움직이면 범위가 넓어진다. 다 움직였으면 Enter 한 번으로 끝낸다(모터별 시작·최소·최대·범위 표를 화면과 파일에 남긴다). 글자 + Enter는 끝내지 않고 그 순간을 이름표와 함께 기록한다. Ctrl+C로 끝내면 표가 남지 않는다. 최소·최대가 바뀌면 5초마다 파일에 중간 저장한다(전원이 끊겨도 남는다)

  어디까지 움직이나: 기구적 끝이 아니라 "다치지 않고 갈 수 있는 끝"까지다. 기구적 멈춤, 선이 팽팽해지기 전, 다리와 몸체가 닿기 직전 중 먼저 걸리는 곳에서 멈춘다. 한 바퀴 넘게 돌리지 않는다(모터 각도는 전원을 켠 때를 기준으로 이어진다)
- [ ] 관절마다 양 끝까지 손으로 움직이고 Enter로 기록
- [ ] 같은 시간에 V-22의 앞부분: 관절 12개 방향 부호(W-8)를 손으로 움직여 확인, 몸체를 기울여 IMU 축과 사원수 순서(W-11) 확인

  IMU 확인 도구. IMU에 나가는 것은 접속 명령 5개뿐이다. 0.5초마다 한 줄: 사원수로 구한 중력 방향, 가속도로 구한 중력 방향, 둘 사이 각도, 각속도. 가만히 둔 채 둘 사이 각도가 10도를 넘으면 `!!`가 붙는다(사원수 성분 순서나 축이 틀린 것이다):

  ```bash
  ros2 run quad_hardware imu_monitor ~/imu_check_$(date +%m%d_%H%M).txt /dev/iahrs
  ```

  볼 것: 수평에서 중력 방향 약 [0, 0, −1]. 코를 내리면 x가 +. 오른쪽을 내리면 y가 −. 자세마다 글자 + Enter로 기록한다(예: `코 내림`). `q` + Enter로 끝낸다

기록: 관절별 최소·최대각 → W-1. 관절별 부호 일치 여부. IMU 기울기별 중력 방향.

## 5. 기동 거부 V-20 (토크 없음)

- [ ] 모터 하나의 전원 또는 버스를 뺀 상태에서 기동 → 거부, 어느 모터인지 알림
- [ ] `canTimeout`이 기준과 다른 경우 → 거부(실제 값을 바꾸지 않으므로, 기준값 파라미터를 일부러 틀리게 줘서 확인)
- [ ] Rust를 켠 상태에서 기동 → 거부, 프로세스 이름 알림. Rust를 끄지 않는다
- [ ] 남은 고장: 자연히 생긴 경우만 확인. 일부러 만들지 않는다

기록: 경우별 거부 여부와 알림 내용.

## 6. 루프 시간 V-21 일부 (토크 없음)

- [ ] `joint_state_broadcaster`만 얹고 10분: `TBD`. 함께 도는 프로세스(카메라, can6 모니터)는 켠 상태
- [ ] `read()`+`write()` 시간과 전체 루프 시간의 중앙값, 99백분위, 최대값, 관절별 피드백 누락률

기록: 표. 전체 합격 판정(`quad_controller`와 정책 포함)은 A가 merge된 뒤 다시 잰다.

## 7. ★ `canTimeout` 동작 확인 (매단 상태)

- [ ] 모터를 kp 0 댐핑으로 켠 뒤 명령을 끊고, 기준 시간 안에 모터가 Reset으로 가는지 본다
- [ ] 로봇이 어떻게 내려앉는지 본다(DESIGN 14.5 "확인 필요")

기록: 모터별 정지까지 걸린 시간.

## 이 뒤

8단계(매단 상태 기립, V-23·V-24)는 A의 `quad_controller`가 필요하다. A가 merge된 뒤 이 절차를 이어 쓴다.
