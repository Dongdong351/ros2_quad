# S119d / model_74300 정책 패키지 (2026-12-18, 실기 미검증)

실기 테스트 1순위 후보입니다. 저속 추종과 출발 반응이 가장 좋습니다.

| 파일 | 형식 | 입출력 |
|---|---|---|
| `policy.pt` | TorchScript student (원본 export) | float32 `[batch,450] → [batch,12]` |
| `policy.onnx` | 같은 정책의 ONNX (opset 17) | 입력 `obs` float32 `[batch,450]` → 출력 `actions` float32 `[batch,12]`, batch 크기 가변 |
| `policy_moe_s119d_74300.bin` | 실기 Rust 제어기용 QMOE | 제어기 `--policy` 인자 |

- TorchScript와 ONNX의 출력 차이는 최대 1e-6입니다.
- 계보: S92d → S93d…S108d → S109d → S112d → S113d → S114d/74249 → **S119d/74300** (학습률 2e-5 미세조정)
- 학습 체크포인트, 시뮬레이터, 실기 제어기 소스는 포함하지 않았습니다.

## S92d 이후 학습 변경점 (각 1시간)

- 명령 샘플러 균형화, 정지 상태 출발 강화, 방향 유지 강화 (S93d–S102d)
- 접지 중 발바닥 미끄러짐 벌점, 후진 시 앞발 ×3 (S104d) — 후진할 때 앞발이 두 번 딛던 현상 제거
- **모터 게인 랜덤화** Kp ×0.9–1.1, Kd ×0.8–1.2 (S106d) — 실기 게인 오차 대응
- **발 마찰 0.3–1.0** (S108d; S92d는 0.4–1.0) — 미끄러운 바닥 대응
- 속도 부족 벌점 −6 → −9 (S112d)
- 지연·페이로드·관절 마찰·무게중심 랜덤화는 S92d와 같습니다.

자세한 내용은 `s74_vs_s119d_real_changes.json`에 있습니다.

## 시뮬 성능 (지연 40 ms, 실기 추정 등가)

학습과 같은 충돌 모델(prim MJCF)에서 304조건 + 11 프로브로 평가했습니다.

| 항목 | S92d (실기 검증) | S114d | S119d |
|---|---|---|---|
| 실패 조건 (304) | 0 | 0 | 0 |
| 이동 속도 RMSE (저속 / 전체) [m/s] | .073 / .083 | .064 / .063 | **.062 / .060** |
| 직진 중 방향 오차 p95 [°] | 6.6 | **4.8** | 5.6 |
| 착지 충격 (50 ms) [N·s] | 3.90 | **3.26** | 3.47 |
| 착지 속도 (보행 / 회전) [m/s] | .224 / .211 | .217 / **.185** | .225 / .186 |
| 스윙 높이 (보행) [mm] | 50 | 47 | 47 |
| 마찰 0.3 실패 / 10 kg 실패 | 4 / 0 | **0 / 0** | **0 / 0** |

### 실기 명령 범위 추종 (실제 vx / vy / wz)

| 명령 vx / vy / wz | S92d | S114d | S119d |
|---|---|---|---|
| 0.2 / 0 / 0 | 0.18 | 0.19 | **0.20** |
| 0.4 / 0 / 0 | 0.43 | 0.41 | 0.41 |
| −0.2 / 0 / 0 | −0.16 | −0.17 | **−0.18** |
| 0 / 0.2 / 0 | 0.20 | 0.21 | 0.22 |
| 0 / 0 / 0.2 | 0.20 | 0.18 | 0.18 |
| 0 / 0 / 0.3 | 0.29 | 0.29 | 0.29 |
| 0.3 / 0.1 / 0.2 | 0.32 / 0.12 / 0.19 | 0.30 / 0.09 / 0.19 | 0.31 / 0.09 / 0.20 |

정지 명령에서 넘어짐·미끄러짐은 없었습니다. 실기 제어기의 최대 명령은 0.4 m/s, 30°/s입니다.

### 알려진 한계

- 착지 충격(3.47 N·s)은 S114d(3.26)보다 약간 높습니다. S92d(3.90)보다는 낮습니다.
- 0.1 m/s 명령은 deadzone(0.15) 안이라 정지합니다.

## 실기 제어기

**실기 제어기 쪽은 바꿀 것이 없습니다.** S92d(2026-12-07 실기 검증)와 아래 항목이 모두 같아서 정책 파일만 교체하면 됩니다.
- 관절 순서, 기준 자세 0 / ∓0.6 / ±0.3 (시작 자세, action 기준, 관측 기준 모두 같은 값)
- Kp 60 / 85 / 70, Kd 3.5 / 3.0 / 3.0, 토크 상한 30 / 60 / 60 Nm
- `action_scale` 0.25, 정책 50 Hz, PD 200 Hz
- 입력 450차원, 관측 스케일, 명령 deadzone (xy 0.15 m/s)

`real_controller_config.json`은 S92d와 `model` 항목만 다릅니다.

실기 제어기용 QMOE 파일 `policy_moe_s119d_74300.bin`이 함께 들어 있습니다. policy.pt를 변환한 것이고, `inference_reference.json`의 8개 입력과 비교한 최대 오차는 7e-7입니다. 직접 다시 만들 때는 아래 명령을 씁니다.

```bash
python3 sim2real_policy/tools/extract_moe_policy.py <이 폴더> -o rust/files/models/policy_moe_s119d_74300.bin
```

실기 제어기 MuJoCo 자동 시험(기립 → 0.3 m/s 보행 → 하강, 명령 지연 40 ms): 끝까지 완료, 보행 0.295 m/s, 높이 0.420 m, 다리 오류 0, 정책 중단 0.

## 확인

```bash
python3 verify.py                       # 체크섬, 기준 자세, PD, 토크 상한
python3 verify.py --inference --onnx    # + TorchScript와 ONNX CPU 추론 비교
./run.sh /path/to/yuil_moe_cts --headless --duration 10 --vx 0.3   # MuJoCo sim2sim
```

## 파일

| 파일 | 내용 |
|---|---|
| `policy.pt` / `policy.onnx` | 정책 (TorchScript / ONNX opset 17, 입력 `obs` [batch,450] → 출력 `actions` [batch,12]) |
| `policy_moe_s119d_74300.bin` | 실기 Rust 제어기용 QMOE 정책 |
| `real_controller_config.json` | 실기 이식용 참고 설정. 기준 자세, PD, 토크 곡선, 입력 구성, ONNX 입출력 이름 |
| `s74_vs_s119d_real_changes.json` | S74 대비 변경점과 계보 |
| `policy.json` / `policy_contract.json` | 원본 export 계약 |
| `variant.json` | 학습 설정 |
| `inference_reference.json` | CPU 추론 기준 입출력 |
| `evaluation_summary.json` | 지연 0 / 20 / 40 / 60 ms 평가 + 마찰 0.3 / 10 kg 강건성 요약 |
| `manifest.json` | 출처와 해시 |
| `SHA256SUMS` | 파일 체크섬 |
