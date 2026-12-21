# A 단계: 시뮬레이션에서 `/cmd_vel`대로 걷기 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task (구현 에이전트는 `model: opus`, 메인 세션은 감독). Steps use checkbox (`- [ ]`) syntax for tracking.
>
> **동완이 "시작해"라고 하기 전에는 구현하지 않는다.**

**Goal:** 팀원이 README만 보고 MuJoCo에서 s92d 로봇을 띄워 `/cmd_vel`로 걷게 할 수 있다.

**Architecture:** 지금 구조(ros2_control, `quad_core`, 정책 스레드)는 그대로 둔다. 추론 엔진을 ONNX Runtime으로, 모델을 s92d로 바꾸고, 상태 머신에 Init과 명확한 전이 조건을 넣는다. 합격은 `docs/ACCEPTANCE.md`의 V-01~V-18로만 판정한다.

**Tech Stack:** ROS 2 Jazzy, ros2_control 4.50.0, control_toolbox 4.11.1, onnxruntime_vendor 0.1.1(ONNX Runtime 1.24.3), mujoco_ros2_control 0.1.4, C++20, GoogleTest.

**Spec:** `docs/ACCEPTANCE.md`(전이 조건, 합격 기준), `docs/REQUIREMENTS.md`, `docs/DESIGN.md`. 서로 다르면 REQUIREMENTS가 이긴다.

## Global Constraints

- Rust 코드를 복사하지 않는다. 호환 계층도 두지 않는다(DEV-09).
- Jetson·JetPack·CUDA 전용 패키지를 쓰지 않는다(DEV-08). 새 의존은 amd64와 arm64에 모두 있어야 한다.
- 외부 패키지의 원본을 고치지 않는다(DEV-02).
- `tick()`과 `update()`에서 메모리 할당, 잠금 대기, 파일·네트워크 입출력, 예외 전파, 로그 출력을 하지 않는다(ARCH-08).
- 요구사항에 적힌 수치는 설정 파일에 둔다. `quad_core.yaml`과 `default_config()`는 같아야 한다(`QuadCoreYamlEqualsDefaultConfig`가 확인).
- 토픽·서비스의 이름은 바꾸지 않는다(PUB-10).
- 기존 enum 번호를 바꾸지 않는다. 새 값은 뒤에 붙인다.
- 빌드·시험·launch는 모두 `systemd-run --user --scope -q -p MemoryMax=6G -p MemorySwapMax=0 <명령>` 안에서, `source wsl_env.sh` 뒤에 실행한다.
- 합격 기준을 낮추지 않는다. 실패하면 멈추고 보고한다.
- `quad_hardware`, `quad_power_bridge`는 이 계획에서 건드리지 않는다.
- 실제 로봇과 Jetson에 접속하지 않는다.

## Review Focus

1. Init이 시간 초과로 Error가 된 뒤 원인이 사라지고 해제하면, 다시 Init을 거쳐 Passive에 닿아야 한다 → 작업 2
2. 한 틱 사이에 요청이 여러 개 오면(STAND, WALK, STAND) 마지막 것만 따른다 → 작업 5
3. 로봇이 움직이는 동안 해제를 계속 눌러도 멈추기 전에는 Error에 머문다 → 작업 2
4. 정책 폴더 경로나 해시가 틀리면 프로세스는 죽지 않고, 무엇이 틀렸는지 로그로 알 수 있어야 한다 → 작업 1
5. `/cmd_vel`을 Walk 전부터 보내고 있어도 로봇이 튀지 않고 0에서 천천히 빨라진다 → 작업 4

## 파일 구조

| 파일 | 할 일 |
|---|---|
| `src/quad_policy/src/onnx_engine.cpp` (새로), `torch_engine.cpp` (삭제) | 추론 엔진 |
| `src/quad_bringup/config/policy/moe_s92d_65206.yaml` (새로), `moe_c14_20968.yaml` (삭제) | 모델 규격 |
| `src/quad_core/{include,src}` | 상태, 고장, 전이, 제한기 |
| `src/quad_controller/src/quad_controller.cpp`, `src/diagnostics.cpp` (새로) | 입력 연결, 서비스, `/quad_state`, `/diagnostics` |
| `src/quad_msgs/msg/QuadState.msg` | `STATE_INIT`, 새 고장 번호, 과열 필드 삭제 |
| `src/quad_bringup/scripts/` | `check_stand.py`, `check_walk.py` 수정, `acceptance.py` (새로) |
| `docs/reports/01_a_sim.md` (새로), `docs/DEPENDENCIES.md` (새로) | 보고서, 의존성 목록 |

---

### Task 1: ONNX Runtime과 s92d

요구사항: POL-01, 02, 09, 10, 11, 13. 합격: V-08.

**Files:**
- Create: `src/quad_policy/src/onnx_engine.cpp`, `src/quad_bringup/config/policy/moe_s92d_65206.yaml`, `src/quad_policy/test/reference_s92d.json`
- Modify: `src/quad_policy/{CMakeLists.txt,package.xml}`, `include/quad_policy/engine.hpp`, `src/policy.cpp`, `test/{make_reference.py,test_policy.cpp,test_spec.cpp,test_observation.cpp,support.hpp}`, `src/quad_controller/{CMakeLists.txt,test/test_quad_controller.cpp}`, `src/quad_bringup/{CMakeLists.txt,launch/sim.launch.py}`, `README.md`
- Delete: `src/quad_policy/src/torch_engine.cpp`, `src/quad_policy/test/reference_c14.json`, `src/quad_bringup/config/policy/moe_c14_20968.yaml`

**Interfaces:**
- Produces: `std::unique_ptr<Engine> make_onnx_engine(const std::filesystem::path& model_file, int input_dim, int output_dim, std::string* error)` (`make_torch_engine`과 같은 계약). `load_policy()`의 모양은 그대로다.
- Produces: 설치 경로 `share/quad_bringup/models/s92d_65206/`. launch 인자 `policy_package`의 기본값이 이 경로다. 빈 문자열을 주면 정책 없이 뜬다.

- [ ] **Step 1: 정답 자료를 만든다.** `make_reference.py`가 `policy.pt` 대신 `policy.onnx`를 `onnxruntime.InferenceSession(..., providers=["CPUExecutionProvider"])`로 읽게 바꾼다. 입력 이름과 출력 이름은 세션에서 읽는다. `Rules`, `COMMANDS`, `STEPS`, `SEED`는 고치지 않는다. 패키지의 정답 8개와 `atol=1e-5`로 먼저 대조한다.

```bash
~/.venvs/quad_policy/bin/pip install onnxruntime==1.24.3
~/.venvs/quad_policy/bin/python src/quad_policy/test/make_reference.py models/s92d_65206 --out src/quad_policy/test/reference_s92d.json
```

- [ ] **Step 2: 시험을 s92d와 ONNX로 바꾼다.** 모델이 저장소에 있으므로 `QUAD_POLICY_PACKAGE`와 `GTEST_SKIP`을 없애고, CMake가 `QUAD_MODEL_DIR`(`models/s92d_65206`)를 넘긴다.

```cpp
TEST(PolicyModel, NetworkMatchesPackageInference);      // 8개 전부, |action - expected| <= 1e-5 (V-08)
TEST(PolicyModel, InferenceOnAnotherThreadUsesOneThread);  // 지금 시험 그대로: during == before + 1
TEST(PolicyModel, FullPathMatchesFixtureTrace);         // 40스텝, 관측 1e-5, 액션·목표각 1e-4
TEST(PolicyModel, HashMismatchFailsToLoad);             // nullptr, error에 "sha256"
TEST(PolicyModel, MissingModelFileNamesThePath) {       // Review Focus 4
  std::string error;
  EXPECT_EQ(load_policy(QUAD_POLICY_YAML, "/no/such/dir", &error), nullptr);
  EXPECT_NE(error.find("/no/such/dir"), std::string::npos) << error;
}
TEST(PolicyModel, WrongInputDimensionFailsToLoad);      // make_onnx_engine(model, 449, 12, &error) == nullptr
```

`test_spec.cpp`는 YAML의 기준각, 한계, 게인, 배율, 불감대를 `reference_s92d.json`의 `contract`와 비교한다(지금 c14 시험과 같은 방식).

- [ ] **Step 3: 빌드가 실패하는 것을 확인한다.** Expected: `make_onnx_engine` 미정의.

- [ ] **Step 4: `make_onnx_engine`을 구현한다.** CPU, `SetIntraOpNumThreads(1)`, `SetInterOpNumThreads(1)`, `ORT_SEQUENTIAL`. 입력·출력 텐서는 생성할 때 한 번 만들고 `infer()`에서 다시 쓴다. 만들 때 0 입력으로 한 번 실행해 차원을 확인한다(워밍업 겸용). CMake는 `find_package(onnxruntime_vendor REQUIRED)`와 `onnxruntime::onnxruntime`, `package.xml`은 `<depend>onnxruntime_vendor</depend>`. Torch 관련 줄과 주석을 모두 지운다.

- [ ] **Step 5: `moe_s92d_65206.yaml`을 쓴다.** 기준각 FL·RL `[0, -0.6, 0.3]`, FR·RR `[0, 0.6, -0.3]`. kp `60/85/70`, kd `3.5/3.0/3.0`. `sha256: 5848251e4ead47ab145cea29ef0352aafd0475a7c69efea68c5e2576644d259e`. 나머지는 c14 파일과 같다(계약이 같은 것을 test_spec이 확인한다).

- [ ] **Step 6: launch와 설치.** `quad_bringup`이 `models/s92d_65206`을 `share/quad_bringup/models/`에 설치하고, `sim.launch.py`의 기본값과 규격 파일을 s92d로 바꾼다.

- [ ] **Step 7: 전체 시험.** Run: `colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo && colcon test && colcon test-result --verbose`. Expected: 실패 0, **건너뜀 0**. `grep -ri torch src README.md`가 아무것도 내지 않는다.

- [ ] **Step 8: 시뮬레이션에서 걷는지 본다.** Run: `ros2 launch quad_bringup sim.launch.py headless:=true`, 이어서 `ros2 run quad_bringup check_walk.py`. Expected: 모든 단계 OK. 실패하면 조정하지 말고 관측 부호, 게인, 적용 지연(3틱) 순으로 원인을 찾아 보고한다.

- [ ] **Step 9: Commit** — `추론 엔진을 ONNX Runtime으로, 모델을 s92d로 바꿈`

---

### Task 2: Init 상태, 기계 한계, Error 해제

요구사항: FSM-01, 02, 11, 18~22, 24, SAF-02, 05, 06, 09, 12, 13, 19, 20, 22. 전이: T-01, T-02, T-12, T-14.

**Files:**
- Modify: `src/quad_core/include/quad_core/{types,config,core,safety_monitor}.hpp`, `src/quad_core/src/{config,core,safety_monitor}.cpp`, `src/quad_controller/src/config_loader.cpp`, `src/quad_bringup/config/quad_core.yaml`
- Test: `src/quad_core/test/{support.hpp,test_core_init.cpp (새로),test_core_stand.cpp,test_core_policy.cpp,test_safety_monitor.cpp,test_config.cpp}`, `src/quad_controller/test/test_config_loader.cpp`

**Interfaces (Produces):**

```cpp
enum class State : uint8_t { Passive = 0, StandUp, Stand, AlignJoin, Walk, Return, SitDown, Error, Init };   // Init = 8
// Fault: IkFailed(13) 뒤에 CanBusError = 14, InitTimeout = 15, StandUpFailed = 16
// TickInput에 추가
std::array<bool, kNumLegs> bus_fault{};
bool policy_ready{true};
// Status에 추가. Init이 무엇을 기다리는지. 0이면 기다리는 것이 없다
enum InitWait : uint8_t { kWaitJoints = 1, kWaitMotorMode = 2, kWaitImu = 4, kWaitPolicy = 8 };
uint8_t init_waiting{};
// Config에 추가
JointArray machine_lower{}, machine_upper{};
double init_hold_s{0.2}, init_timeout_s{5.0};
// SafetyLimits: joint_limit_margin 삭제, 추가:
double settle_window_s{0.2};
// 두 파일이 함께 쓰는 판정
bool imu_ok(const ImuSample& imu, const SafetyLimits& limits);   // 나이 <= imu_stale_s, 사원수 크기 0.9~1.1
```

기계 한계의 기본값(W-1의 시뮬레이션용 값, 2026-12-16 설정). 주석에 "시뮬레이션 전용, 실기체는 CAL-01로 잰다"고 적는다.

```
lower: [-0.53, -2.19, -0.10,  -0.62, -1.49, -2.10,  -0.62, -2.19, -0.10,  -0.53, -1.49, -2.10]
upper: [ 0.62,  1.49,  2.10,   0.53,  2.19,  0.10,   0.53,  1.49,  2.10,   0.62,  2.19,  0.10]
```

- [ ] **Step 1: 실패하는 시험을 쓴다** (`test_core_init.cpp`. 조건마다 하나씩 빼 본다, V-02)

```cpp
TEST(CoreInit, T01_PassesAfterHoldTime);           // 100틱 연속 정상이면 Passive. 99틱째는 Init
TEST(CoreInit, T01_AnyMissingConditionBlocks);     // 피드백 없음, q가 NaN, 모드 0, IMU 나이 초과, 사원수 0, policy_ready=false: 각각 Init에 머물고 init_waiting의 해당 비트가 켜짐
TEST(CoreInit, T01_InterruptedHoldStartsOver);     // 50틱 정상 → 1틱 비정상 → 다시 100틱 필요
TEST(CoreInit, OutputIsDampingOnly);               // kp 0, kd == damping_kd
TEST(CoreInit, T02_TimeoutIsInitTimeout);          // 2500틱 뒤 Error, InitTimeout
TEST(CoreInit, T12_RealFaultsStillGoToError);      // 모터 고장, 버스 오류, 기계 한계 밖(피드백이 온 관절), 루프 초과
TEST(CoreInit, T13_SoftStopGoesToError);
TEST(CoreInit, GoalRequestIsDropped);              // Init 중의 Stand 요청은 Passive가 된 뒤에도 실행되지 않음
TEST(CoreInit, TimeoutThenRecoveryPasses);         // Review Focus 1
TEST(CoreInit, T14_ClearGoesToInitNotPassive);
TEST(CoreInit, T14_ClearWhileMovingStaysInError);  // Review Focus 3. 매 틱 clear_request, 속도 0.5 rad/s
TEST(CoreInit, T14_NoiseDoesNotBlockClear);        // 평균 0, 표준편차 0.08 rad/s 잡음(시드 고정). 요청 100번 중 100번 통과
TEST(CoreStand, LyingPoseOutsideOperatingLimitsIsNotAFault);
// 무릎 ±1.97 rad에서 시작: Passive에서 고장 없음, 기립의 첫 목표 == 실측각 (FSM-18)
```

- [ ] **Step 2: 실패를 확인한다.** Expected: 컴파일 실패(`State::Init` 없음).

- [ ] **Step 3: 구현한다.** 정해 둔 것:
  - 안전 감시: Init에서는 `age_ticks`가 기준을 넘었거나 `q`·`dq`가 비유한값인 관절을 "아직 안 옴"으로 보고 그 관절의 나머지 검사를 건너뛴다. 모드 ≠ 2도 고장이 아니다. 버스 오류는 모든 상태에서 본다. 기울기와 사원수는 Init, Passive, Error에서 보지 않는다. 표는 ACCEPTANCE 2.4절.
  - `JointLimit`과 최종 출력 자르기, 댐핑의 목표각, 기립 시작각은 `machine_*`을 쓴다. `joint_lower/upper`(운용 한계)는 준비 자세·기립 자세의 검증에만 쓴다.
  - 정지 판정: 고정 크기 고리 버퍼에 매 틱 `dq`를 넣고, 해제 요청이 온 틱에만 관절별 평균을 새로 더해 구한다(누적 합은 쓰지 않는다). 창이 덜 찼거나 비유한값이 있으면 정지가 아니다. 기준은 `clear_velocity_threshold` 0.1.
  - Error 해제는 `enter(State::Init)`. Core의 처음 상태도 Init.
  - `validate()`: 운용 한계가 기계 한계 안에 있어야 한다. 시간 값은 모두 0보다 크고, `settle_window_s / dt <= 250`.

- [ ] **Step 4: 기존 시험을 새 시작 상태에 맞춘다.** `support.hpp`와 `Rig`에 `reach_passive()`를 두고 쓴다. 시험의 뜻은 바꾸지 않는다. `StartsPassiveWithDampingOnly`, `ClearReturnsToPassiveAndKeepsLastStop`, `JointLimitUsesMargin`은 새 동작으로 고친다.

- [ ] **Step 5: 통과를 확인한다.** Run: `colcon test --packages-select quad_core quad_controller`. Expected: 실패 0.

- [ ] **Step 6: Commit** — `상태 머신에 Init을 넣고 기계 한계와 운용 한계를 나눔`

---

### Task 3: 요청 취소와 기립 확인

요구사항: FSM-03, 04, 09, 10, 17, 25, 26, SAF-18. 전이: T-03~T-11.

**Files:** Modify: `src/quad_core/{include/quad_core/{types,config,core}.hpp,src/{config,core}.cpp}`, `config_loader.cpp`, `quad_core.yaml`. Test: `test_core_stand.cpp`, `test_core_policy.cpp`

**Interfaces:**
- Consumes: `imu_ok()`, `TickInput::policy_ready`, `Fault::StandUpFailed` (작업 2)
- Produces: `Status::cancelled_request_count`(`uint32_t`, 누적), `Config::stand_error_max`(`double`, 기본 0.22 rad. c14 시뮬레이션 처짐 0.12 + 0.1. 작업 6에서 다시 잰다)

- [ ] **Step 1: 실패하는 시험을 쓴다**

```cpp
TEST(CoreStand, T03_StandRequestWithoutImuIsCancelled);
// Passive, IMU 나이 1초, Stand 요청: Passive 유지, goal == Passive, cancelled_request_count == 1.
// 그 뒤 IMU가 정상이 되어도 1000틱 동안 Passive
TEST(CorePolicy, T05_WalkRequestWithoutImuIsCancelled);   // Stand에서 같은 확인. goal == Stand
TEST(CorePolicy, T05_WalkRequestBeforePolicyReadyIsCancelled);
TEST(CoreStand, T04_BlockedLegIsStandUpFailed);
// 관절 하나의 실측각을 목표에서 0.30 rad 떨어뜨려 고정: Stand-up의 끝에서 Error, StandUpFailed, fault_joint가 그 관절
TEST(CoreStand, T04_DroopWithinLimitReachesStand);        // 차이 0.15 rad: Stand
TEST(CorePolicy, T09_SettleNeedsHalfASecondOfZeroCommand);
```

- [ ] **Step 2: 실패를 확인한다.**
- [ ] **Step 3: 구현한다.** 취소는 `transition()`에서 목표를 지금 머무는 상태의 목표로 되돌리는 것이다. 기립 확인은 마지막 틱의 목표각(`last_q_`)과 그 다음 틱의 실측각을 비교한다.
- [ ] **Step 4: 통과를 확인한다.** Run: `colcon test --packages-select quad_core`. Expected: 실패 0.
- [ ] **Step 5: Commit** — `조건이 안 맞는 요청은 취소하고 기립이 실제로 됐는지 확인`

---

### Task 4: 속도 명령

요구사항: CMD-01~07, PUB-05, RT-07.

**Files:** Modify: `src/quad_core/{CMakeLists.txt,package.xml,include/quad_core/command_filter.hpp,src/{command_filter,core}.cpp}`, `src/quad_policy/{include/quad_policy/observation.hpp,src/observation.cpp}`, `src/quad_controller/src/quad_controller.cpp`. Test: `test_command_filter.cpp`, `test_core_policy.cpp`, `test_observation.cpp`, `test_quad_controller.cpp`

**Interfaces:**
- `CommandFilter`의 공개 모양은 바꾸지 않는다. 안에서 `std::array<control_toolbox::RateLimiter<double>, 3>`을 쓴다.
- Produces: `std::array<double, 3> quad_policy::apply_command_deadzone(std::array<double, 3> command, double deadzone_xy)`. 관측 조립과 `/quad_state`가 같은 함수를 쓴다.

- [ ] **Step 1: 실패하는 시험을 쓴다**

```cpp
// SignReversalOfEqualMagnitudeUsesAccelLimit를 아래로 바꾼다. vx 0.4에서 -0.4로
TEST(CommandFilter, SignReversalDeceleratesToZeroThenAccelerates) {
  // 0보다 클 때 한 틱 변화 == -2 * 0.66 * 0.002, 0보다 작을 때 == -0.66 * 0.002 (허용 1e-12)
}
TEST(CommandFilter, ReachesExactlyZero);          // 0.4, 0.4, 0.5236에서 명령이 끊기면 400틱 안에 세 축 모두 |v| <= 1e-6
TEST(CorePolicy, CommandSentBeforeWalkRampsFromZero);   // Review Focus 5. Passive 때부터 vx 0.4: Walk 첫 틱의 명령 <= 0.66 * 0.002
TEST(QuadController, StateShowsCommandAfterDeadzone);   // (0.10, 0.05, 0.3) → (0, 0, 0.3)
TEST(QuadController, CommandAgeUsesSteadyClock);        // ROS 시각을 1시간 뒤로 돌려도 새 명령은 새 명령, 500 ms 지난 명령은 0
```

- [ ] **Step 2: 실패를 확인한다.**
- [ ] **Step 3: 구현한다.** 제한기 인자 순서는 `RateLimiter(-max, max, -a, a, -r*a, r*a)`(r = `decel_ratio`)다. 시간 초과, 비활성, 비유한값은 제한기 **앞에서** 목표를 0으로 만든다. CMake는 `control_toolbox::rate_limiter`만 연결한다. 이 타깃으로 안 되면 `control_toolbox::control_toolbox`를 쓰고 이유를 적는다. `core.cpp`의 "정확히 0" 비교는 `|v| <= 1e-6`으로 바꾼다. 수신 시각은 `std::chrono::steady_clock`.
- [ ] **Step 4: 통과를 확인한다.** Run: `colcon test --packages-select quad_core quad_policy quad_controller`. Expected: 실패 0.
- [ ] **Step 5: Commit** — `속도 명령 제한기를 control_toolbox::RateLimiter로 바꿈`

---

### Task 5: 컨트롤러 연결, 메시지, 진단

요구사항: CMD-08~11, FSM-19, 23, PUB-03(고장 코드와 Init 대기 이유), PUB-04, 10, SIM-06. 조합표 2.5절(V-03).

**Files:** Modify: `src/quad_msgs/msg/QuadState.msg`, `src/quad_controller/{src/quad_controller.cpp,include/quad_controller/quad_controller.hpp,CMakeLists.txt,package.xml}`, `src/quad_bringup/{launch/mock.launch.py,scripts/check_interfaces.py}`. Create: `src/quad_controller/{include/quad_controller/diagnostics.hpp,src/diagnostics.cpp}`. Test: `test_quad_controller.cpp`, `test_diagnostics.cpp` (새로)

**Interfaces:**
- Consumes: 작업 2·3의 `Status`
- `QuadState.msg`: `STATE_INIT=8`, `FAULT_CAN_BUS_ERROR=14`, `FAULT_INIT_TIMEOUT=15`, `FAULT_STAND_UP_FAILED=16` 추가. `motor_overheat_warning`, `max_motor_temperature` 삭제
- Produces: `diagnostic_msgs::msg::DiagnosticStatus make_status(const DiagnosticSnapshot&)`. 이름 `quad_controller: state`. 수준은 Error면 ERROR, Init이거나 온도 ≥ 135 °C면 WARN, 나머지는 OK. 값: `state`, `fault`, `last_stop`, `waiting_for`(joints, motor_mode, imu, policy), `cancelled_requests`, `loop_overruns`, `policy_deadline_misses`, `max_motor_temperature`
- 버스 오류 상태 `bus_{FL,FR,RL,RR}/fault`는 `has_motor_status`가 참일 때만 요구한다. 시뮬레이션에서는 0으로 채운다

- [ ] **Step 1: 실패하는 시험을 쓴다**

```cpp
TEST_F(QuadControllerTest, InitRejectsEverythingButSoftStop);   // PASSIVE, STAND, WALK, CLEAR: accepted == false
TEST_F(QuadControllerTest, RequestTableMatchesAcceptance);      // ACCEPTANCE 2.5절의 50칸을 표로 두고 전부 확인 (V-03)
TEST_F(QuadControllerTest, LastOfSeveralRequestsInOneTickWins); // Review Focus 2
TEST_F(QuadControllerTest, BusFaultReachesCore);                // bus_RL/fault = 1 → CAN_BUS_ERROR
TEST_F(QuadControllerTest, ReactivationStartsInInit);
TEST(Diagnostics, InitNamesWhatItWaitsFor);                     // init_waiting == kWaitImu → WARN, waiting_for == "imu"
TEST(Diagnostics, ErrorIsErrorLevelWithStopReason);
TEST(Diagnostics, OverheatIsWarningNotError);
```

- [ ] **Step 2: 실패를 확인한다.**
- [ ] **Step 3: 구현한다.** `/diagnostics`는 비실시간 1 Hz 타이머에서 낸다. 실시간 쪽은 `LatestSlot<DiagnosticSnapshot>`에 쓰기만 한다. 취소된 요청 수가 늘면 같은 타이머가 로그를 남긴다.
- [ ] **Step 4: 통과를 확인한다.** Run: `colcon test`, `ros2 launch quad_bringup mock.launch.py` + `ros2 run quad_bringup check_interfaces.py`. Expected: 실패 0, 건너뜀 0, `OK`.
- [ ] **Step 5: Commit** — `모드 요청 규칙, /quad_state, /diagnostics를 새 상태 머신에 맞춤`

---

### Task 6: 무작위 시험과 전이 목록

합격: V-01~V-07. 요구사항: ARCH-04~08, SAF-01, 02, 17, 22.

**Files:** Create: `src/quad_core/test/test_core_random.cpp`, `src/quad_core/test/test_core_faults.cpp`. Modify: `test_core_rt.cpp`, `src/quad_core/CMakeLists.txt`

**Interfaces:**
- Produces: 시험이 `build/quad_core/transitions.txt`에 실제로 지나간 전이를 `Passive StandUp`처럼 한 줄에 하나씩 정렬해 쓴다. 작업 8의 G3 확인에 쓴다.

- [ ] **Step 1: 시험을 쓴다**

```cpp
TEST(CoreFaults, EveryStateTimesEveryFault);
// ACCEPTANCE 2.4절을 표로 둔다. 상태 9개 × 고장 전부 + 소프트 정지. 검사하는 조합은 그 틱에 Error·kp 0·kd > 0, 아닌 조합은 상태 유지 (V-04)
TEST(CoreRandom, MillionTicksKeepInvariants);
// 시드 1~10, 각 10만 틱. 무작위 요청, 센서 잡음, 드문 고장·NaN·끊김, 정책 지연·누락.
// 매 틱: 출력 유한, 목표각이 기계 한계 안, kp·kd >= 0, 전이가 T-01~T-14 중 하나, Error·Init·Passive의 kp == 0. 실패하면 시드와 틱을 출력 (V-05)
TEST(CoreRandom, EveryTransitionIsVisited);   // 위 실행이 T-01~T-14를 모두 한 번 이상 지남
TEST(CoreRt, TickDoesNotAllocate);            // 기존 시험에 Init, 해제, 취소 경로를 더함 (V-07)
// V-06(연속성)은 기존 TargetsAndGainsAreContinuous, TargetsContinuousAcrossJoinAndReturn에 엎드린 실측 자세(무릎 1.97)에서의 기립을 더한다
```

- [ ] **Step 2: 돌린다.** Run: `colcon test --packages-select quad_core`. Expected: 실패 0. 무작위 시험이 60초를 넘으면 보고한다.
- [ ] **Step 3: 시험이 실제로 잡는지 확인한다.** 임시로 (a) T-14를 Passive로, (b) 최종 자르기를 없애 보고 각각 실패하는 것을 확인한 뒤 되돌린다.
- [ ] **Step 4: Commit** — `모든 상태의 고장 시험과 무작위 시험을 추가`

---

### Task 7: 시뮬레이션 합격 시험

합격: V-10~V-17. 요구사항: SIM-03~05, CMD-02, 03.

**Files:** Create: `src/quad_bringup/scripts/acceptance.py`. Modify: `check_stand.py`, `check_walk.py`, `src/quad_bringup/CMakeLists.txt`. 기록: `docs/notes/a-sim-results.md`

**Interfaces:**
- Produces: `ros2 run quad_bringup acceptance.py [--only V-11] [--out 파일.json]`. 번호마다 launch를 새로 띄우고 내리며, 결과를 `{번호: {pass, values, seconds}}`로 쓴다. 하나라도 실패하면 종료 코드 1.

- [ ] **Step 1: 기존 점검을 Init에 맞춘다.** `check_stand.py`는 소프트 정지 뒤 `ERROR → INIT → PASSIVE`를 확인한다. `/quad_state`에서 지운 필드를 쓰는 곳을 고친다.
- [ ] **Step 2: `acceptance.py`를 쓴다.** 기준은 ACCEPTANCE 3.2절 그대로 상수로 두고 옆에 번호를 적는다. 몸체 속도는 `/sim/odom`의 세계 좌표 속도를 몸체의 요로 돌려 구한다. V-11의 명령은 `(0.2,0,0) (0.4,0,0) (-0.3,0,0) (0,0.3,0) (0,-0.3,0) (0,0,0.4) (0,0,-0.4) (0.3,0.2,-0.3)`이다.
- [ ] **Step 3: 시험이 실패할 수 있는지 확인한다.** V-11의 기준을 0.001로 낮춘 사본에서 실패, 종료 코드 1이 나오는 것을 확인한다.
- [ ] **Step 4: 기립 처짐을 잰다(W-16).** s92d 설정으로 Stand-up 마지막 틱의 12관절 최대 차이를 5회 재서, 최댓값 + 0.1을 `stand_error_max`에 넣고 기록한다.
- [ ] **Step 5: 전체를 돌린다.** Run: `ros2 run quad_bringup acceptance.py --out docs/notes/a-sim-results.json`. V-16이 30분이라 전체 약 1시간이다. Expected: V-10~V-17 모두 pass.
- [ ] **Step 6: 결과를 `docs/notes/a-sim-results.md`에 적는다.** 실패한 실행도 빼지 않는다. `docs/REQUIREMENTS.md`의 상태와 증거 칸을 채운다.
- [ ] **Step 7: 이미 구현된 요구사항을 확인한다.** 아래는 지금 코드에 있고 새로 만들지 않는다. 항목마다 요구사항 문장을 읽고, 그것을 확인하는 시험이나 launch 결과의 이름을 증거 칸에 적는다. 확인하는 시험이 없으면 시험을 더한다.
  ARCH-01, 03, 10 / FSM-05, 06, 07, 08, 12, 13, 14, 15, 16 / SAF-03, 07, 08, 14, 15, 21 / POL-03~08, 12 / PUB-01, 02, 07, 08 / SIM-01, 02
- [ ] **Step 8: Commit** — `시뮬레이션 합격 시험을 추가하고 결과를 기록`

---

### Task 8: 보고서, README, PR 준비

요구사항: DEV-03~07. 합격: V-18(동완 또는 팀원이 확인).

**Files:** Create: `docs/reports/01_a_sim.md`, `docs/DEPENDENCIES.md`. Modify: `README.md`, 모든 `package.xml`, `docs/DESIGN.md`(다르게 만든 곳)

- [ ] **Step 1: README를 처음부터 따라 할 수 있게 고친다.** 설치(apt 한 줄), 빌드, 실행, 걷게 하기(`/set_locomotion_mode`로 WALK, `/cmd_vel` 발행), 정지와 해제, 막혔을 때 `/diagnostics`의 `waiting_for` 보기. WSL 전용 단계는 따로 묶는다.
- [ ] **Step 2: `docs/DEPENDENCIES.md`를 쓴다.** 외부 패키지마다 버전, 라이선스, 쓰는 곳. 버전은 `dpkg -l`로 확인한 값. 올리기 전에 전체 시험을 돌린다고 적는다.
- [ ] **Step 3: 보고서를 쓴다.** 형식은 ACCEPTANCE 4절. 그림은 G1(구조), G2(한 틱), G3(상태), G4(기동), G5(고장). 그림마다 커밋 번호와 파일:줄 표를 붙인다.
- [ ] **Step 4: 그림을 확인한다.** G3의 화살표와 작업 6의 `transitions.txt`를 비교한다(Error로 가는 화살표는 노트로 대신한다). 구현하지 않은 에이전트가 G1~G5를 코드와 대조하고 다른 점을 고친다. mermaid 문법도 검사한다.
- [ ] **Step 5: 깨끗한 폴더에서 README만 따라 한다.** 새로 clone해서 빌드, 시험, 실행, 보행까지. Expected: README에 없는 명령을 쓰지 않고 걷는다.
- [ ] **Step 6: Commit, push.** 커밋 `A 단계 보고서와 README`. 작업 브랜치를 push하고 PR 제목과 본문을 써 둔다. PR은 동완이 웹에서 연다(`gh` 없음). 팀원 확인(V-18)은 그 뒤다.

---

## 이 계획에서 하지 않는 것

실기체와 `quad_hardware`(B 단계), 전원보드, rms 토크 경고(SAF-28), 최소 목표 뒤로 미룬 나머지 요구사항(POL-14 등, ACCEPTANCE 1절), 기립 시퀀스 변경(W-12), git 규칙과 팀원 초대. 정책 스레드의 실시간 우선순위는 실기체에서 정한다.
