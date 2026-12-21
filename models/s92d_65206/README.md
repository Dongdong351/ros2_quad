# S92d / model_65206 정책 패키지 (테스트 버전)

| 파일 | 형식 | 입출력 |
|---|---|---|
| `policy.pt` | TorchScript student (원본 export) | float32 `[batch,450] → [batch,12]` |
| `policy.onnx` | 같은 정책의 ONNX (opset 17) | 입력 `obs` float32 `[batch,450]` → 출력 `actions` float32 `[batch,12]`, batch 크기 가변 |

- TorchScript와 ONNX의 출력 차이는 최대 1e-6입니다.
- 학습 체크포인트, 시뮬레이터, 실기 제어기 소스는 포함하지 않았습니다.

## S80d (2026-12-03 실기 시험) 대비

**실기 제어기 쪽은 바꿀 것이 없습니다.** 정책 파일만 교체하면 됩니다. 아래 항목은 S80d와 모두 같습니다.
- 관절 순서
- 기준 자세 0 / ∓0.6 / ±0.3 (시작 자세, action 기준, 관측 기준 모두 같은 값)
- Kp 60 / 85 / 70, Kd 3.5 / 3.0 / 3.0, 토크 상한 30 / 60 / 60 Nm
- `action_scale` 0.25
- 정책 50 Hz, PD 200 Hz
- 입력 450차원, 관측 스케일, 명령 deadzone (xy 0.15 m/s)

`real_controller_config.json`은 S80d와 `model` 항목만 다릅니다.

## S80d 이후 학습 변경점 (S80d → S86d → S90d → S91d → S92d, 각 1시간)

**랜덤화 (실기 차이 대응)**
- 지연: 액션 15–50 ms + 다리마다 ±10 ms, 관측 0–15 ms (실기 추정 약 40 ms)
- 발 마찰 0.4–1.0 (바닥 multiply 결합, 실효 마찰 = 발 마찰)
- 관절 마찰 ×0.3–1.2, armature ×0.5–1.2
- 페이로드 −1–+10 kg, 에피소드마다 새로 뽑음 (몸통 질량 31–42 kg)
- 몸통 무게중심 x ±4 cm, y ±3 cm, z −2–+5 cm
- 모터 게인(Kp/Kd) 랜덤화는 넣지 않았습니다. 넣으면 전진 추종이 무너져서 S90d에서 뺐습니다.

**보상**
- 착지 벌점을 발 디딤 1회당 상한 5로 제한 (S91d). 무거운 상태에서 "발을 안 딛는 게 이득"이 되던 문제를 막습니다.
- 0.45 m/s 이상 명령에서 속도 부족 벌점 (S92d)

자세한 내용은 `s74_vs_s92d_real_changes.json`에 있습니다.

## 시뮬 성능

학습과 같은 충돌 모델(prim MJCF)에서 304조건 + 11 프로브로 평가했습니다. 지연 40 ms를 실기 추정 등가로 봅니다.

| 항목 (지연 40 ms) | S80d | S92d |
|---|---|---|
| 실패 조건 | 0 | 0 |
| 이동 속도 RMSE (저속 / 전체) [m/s] | 0.044 / 0.055 | 0.073 / 0.083 |
| 전진 0.2 / 0.4 / 0.8 m/s 추종 | 0.20 / 0.40 / 0.68 | 0.18 / 0.43 / 0.73 |
| 직진 중 방향 오차 p95 | 6.8° | 6.6° |
| 착지 수직 속도 p95, 중속 | – | 0.38 m/s |
| 스윙 높이, 전진 0.4 m/s | 51 mm | 48 mm |
| 전력 | 90 W | 76 W |
| 마찰 0.3: 실패 / RMSE | 4 / 0.047 | 4 / 0.120 |
| **10 kg 페이로드**: 실패 / RMSE | 0 / 0.100 | 0 / **0.079** |
| 10 kg: 방향 오차 p95 / 착지 / 전력 | 12.6° / 0.51 / 108 W | **5.7° / 0.37 / 92 W** |

### 실기 명령 범위 (0.4 m/s, 0.4 rad/s 이하) 확인

| 명령 vx / vy / wz | S80d (지연 40) | S92d (지연 40) |
|---|---|---|
| 0.2 / 0 / 0 | 0.20 | 0.18 |
| 0.4 / 0 / 0 | 0.40 | 0.43 |
| −0.3 / 0 / 0 | −0.25 | −0.23 |
| 0 / 0.2 / 0 | 0.20 | 0.20 |
| 0 / 0 / ±0.4 | ±0.39 | 0.38 / −0.41 |
| 0.4 / 0 / 0.4 | 0.39 / 0.38 | 0.42 / 0.37 |
| 0.3 / 0.2 / −0.3 | 0.30 / 0.19 / −0.27 | 0.33 / 0.22 / −0.29 |

넘어짐은 없었고, 정지 후 미끄러짐도 없었습니다(1 mm/s 이하).

### 알려진 한계

- **정지 상태에서 출발할 때 가속이 S80d보다 느립니다.** 0.4 m/s 명령에서 첫 1초 평균 속도가 0.27 m/s입니다(S80d 0.33). 1 m/s 명령은 최종 속도까지 약 4초가 걸리고, 0.75 m/s에서 멈춥니다.
- 고속(0.8 m/s 이상)에서 착지할 때 발이 앞으로 쓸리는 수평 속도가 큽니다.
- 마찰 0.3에서 추종 오차가 S80d보다 큽니다.
- 0.1 m/s 명령은 deadzone(0.15) 안이라 정지합니다. S80d와 같습니다.

전체 수치는 `evaluation_summary.json`에 있습니다.

## 실기 제어기 변환

```bash
python3 sim2real_policy/tools/extract_moe_policy.py <이 폴더> -o rust/files/models/policy_moe_s92d_65206.bin
```

## 확인

```bash
python3 verify.py                       # 체크섬, 기준 자세, PD, 토크 상한
python3 verify.py --inference --onnx    # + TorchScript와 ONNX CPU 추론 비교
./run.sh /path/to/yuil_moe_cts --headless --duration 10 --vx 0.3   # MuJoCo sim2sim
```

## 파일

| 파일 | 내용 |
|---|---|
| `policy.pt` / `policy.onnx` | 정책 (TorchScript / ONNX) |
| `real_controller_config.json` | 실기 이식용 참고 설정. 기준 자세, PD, 토크 곡선, 입력 구성, ONNX 입출력 이름 |
| `s74_vs_s92d_real_changes.json` | S74 대비 변경점과 계보 |
| `policy.json` / `policy_contract.json` | 원본 export 계약 |
| `variant.json` | 학습 설정 |
| `inference_reference.json` | CPU 추론 기준 입출력 |
| `evaluation_summary.json` | 지연 0 / 20 / 40 / 60 ms 평가 + 마찰 0.3 / 10 kg 강건성 요약 |
| `manifest.json` | 출처와 해시 |
| `SHA256SUMS` | 파일 체크섬 |
