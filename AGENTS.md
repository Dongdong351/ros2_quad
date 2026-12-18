# AGENTS.md

이 저장소에서 일하는 AI(Codex, Claude)와 사람이 함께 지키는 규칙이다. 짧게 유지한다. 규칙을 바꾸려면 이 파일을 고친다.

## 이 저장소

4족 로봇의 ROS 2(Jazzy) 소프트웨어 전체가 들어 있다. 제어, SLAM·내비게이션, 비전·VLN을 한 저장소에서 만든다.

| 문서 | 내용 |
|---|---|
| `README.md` | 설치, 빌드, 실행 |
| `docs/ARCHITECTURE.md` | 전체 구조, 결정 기록(7절), 열린 문제(8절) |
| `docs/INTERFACES.md` | 팀 사이의 약속: 토픽, 서비스, TF, 좌표계 |
| `docs/HARDWARE.md` | 장치, 연결, 포트, 장치 이름 |
| `docs/ros2활용방침.md` | ROS 2 개발 방침 |
| `docs/DESIGN.md`, `docs/REQUIREMENTS.md`, `docs/ACCEPTANCE.md` | 제어 계층의 설계, 요구사항, 합격 기준 |

## 담당

자기 코드는 자기가 책임진다. 남의 패키지를 고치는 것은 막지 않는다. 다만 AI는 고치기 전에 "이 패키지는 ○○ 담당"이라고 사용자에게 알리고, 그 수정은 따로 커밋한다.

| 패키지 | 담당 |
|---|---|
| `quad_core`, `quad_policy`, `quad_controller`, `quad_hardware`, `quad_sim`, `quad_power_bridge` | 동완 (제어) |
| SLAM, 내비게이션, LiDAR·IMU 드라이버 (옮겨 올 예정) | 충민 (SLAM·SW) |
| 카메라, 사람 추적, 제스처, VLN (옮겨 올 예정) | Tuan (VLN·Vision) |
| `quad_msgs`, `quad_description`, `quad_bringup` | 공용. 고치면 다른 담당에게 알린다 |

새 패키지를 만들면 이 표에 한 줄 더한다.

## git 습관

가장 피할 것은 오래 숨겨 두었다가 한꺼번에 올리는 큰 커밋이다. 나중에 합치기 어렵다. 그래서 git 잡일은 AI가 먼저 챙긴다.

- 브랜치: 되도록 사람마다 하나(`dongwan`, `chungmin`, `tuan`)를 쓴다. 강제는 아니다. 기능이 되면 main에 merge한다. PR과 검토는 필수가 아니다.
- 작업을 시작할 때 AI는 `git status`와 마지막 push를 확인한다. 커밋하지 않은 변경이 쌓여 있으면 먼저 커밋하고 push하자고 말한다.
- 한 가지가 돌아가면 커밋하고 자기 브랜치에 push한다. 자기 브랜치라면 시키지 않아도 해도 된다.
- 하루가 끝나면 덜 됐어도 자기 브랜치에 push한다. 자기 브랜치는 깨져 있어도 된다.
- 자기 브랜치가 main에서 1주 넘게 떨어져 있으면 main에 합치자고 제안한다.
- 커밋 메시지는 한국어 한 줄로 무엇을 왜 했는지 쓴다.
- `git add -A`, `git add .` 대신 파일 이름으로 add하고, 커밋 전에 `git status`를 본다.

main에 합치는 순서:

```bash
git switch main && git pull
git merge <내 브랜치>        # 충돌이 남의 파일에서 나면 멈추고 그 담당에게 묻는다
colcon build                # 깨지면 main에 push하지 않는다
git push
git switch <내 브랜치> && git merge main
```

## 하지 않는 것

자기 것만 망가지는 실수는 괜찮다. 아래는 남에게 번지므로 하지 않는다.

- main에 `push --force`, `reset --hard`, rebase. 남의 브랜치 삭제
- 빌드가 깨진 상태로 main에 push
- 큰 파일과 기록 데이터 커밋: rosbag, 지도·점군, 학습 가중치, 데이터셋, 영상. 5 MB가 넘는 파일은 커밋하기 전에 사람에게 묻는다(`models/`의 정책 모델은 예외). 막는 목록은 `.gitignore`에 있다
- 비밀 커밋: 비밀번호, 토큰, 키 파일, `.env`
- AI가 Jetson에서 실행하기: AI는 Jetson에 ssh로 들어가 읽기만 한다. 빌드, launch, 스크립트 실행, 설치, 삭제, 설정 변경은 사람이 한다
- AI가 실기체에 명령 보내기: 실기체를 움직이는 일은 사람이 한다

## ROS 2 규칙

자세한 것은 `docs/ros2활용방침.md`. AI가 자주 놓치는 것만 적는다.

- 표준 패키지와 표준 메시지를 먼저 찾는다. 직접 만들기 전에 왜 기존 것으로 안 되는지 사용자에게 말한다.
- 외부 패키지의 소스를 이 저장소에 복사해서 고치지 않는다. apt로 설치하거나 원본 저장소를 버전 고정으로 쓴다.
- 토픽, 서비스, 메시지, TF를 추가하거나 바꾸면 같은 커밋에서 `docs/INTERFACES.md`도 고치고, 그것을 쓰는 담당에게 알린다.
- 포트, IP, 장치 이름, 한계값 같은 하드웨어 사실을 추측하지 않는다. `docs/HARDWARE.md`에 없으면 사람에게 묻는다.
- 이름: 새 패키지와 토픽의 접두어는 `quad`. 좌표계는 REP-103, REP-105를 따른다. 관절 이름과 순서는 `docs/INTERFACES.md`에 있다.
- 각 패키지는 자기 `launch/`를 가진다. 로봇 전체 launch는 `quad_bringup`이 그것들을 불러온다.

## 빌드와 확인

- 명령은 `README.md`대로 한다.
- "다 됐다"고 하기 전에 고친 패키지를 빌드하고 시험한다: `colcon build --packages-up-to <패키지>`, `colcon test --packages-select <패키지>`. 실패하면 출력 그대로 보고한다.
- 결정이 바뀌면 `docs/ARCHITECTURE.md` 7절 표에 날짜, 결정, 이유를 한 줄 더한다.

## 문서 쓰는 법

한국어로 짧은 문장을 쓴다. 표를 즐겨 쓴다. 정해지지 않은 것은 "미정"이라고 적고 추측으로 채우지 않는다.
