# Quad Robot SW Architecture

| Item | Value |
|---|---|
| Status | Draft, converted from the slide deck |
| Source | `Quad_Robot_SW_Architecture_draft_10.pptx` (2026-12-16, English, 6 slides) |
| Korean deck | `4족_로봇_SW_아키텍처_초안_10.pptx` (same content) |
| Related | `docs/REQUIREMENTS.md` (Control layer requirements), `docs/INTERFACES.md` (team interfaces), `docs/HARDWARE.md` (hardware table) |

Section numbers match the slide numbers, so a reference such as `PPT 3` in `REQUIREMENTS.md` points to section 3 here.
Diagrams are Mermaid. Section 7 records the decisions behind the slides; section 8 lists what is still open.

Names used throughout: the robot is "Quad Robot" (Korean: 4족 로봇); short forms `quad robot`, `quad_rob`, `quad`.

---

## 1. Goals

Four capabilities, all built on the ROS 2 ecosystem.

| # | Capability | What it does |
|---|---|---|
| 1 | Autonomous navigation | Map the factory floor and drive to a given point while avoiding obstacles |
| 2 | Person following | Detect a person with the camera and follow at a set distance |
| 3 | Gesture commands | Open palm: stop. Hand wave: go |
| 4 | VLN | Vision-language navigation: say where to go and the robot finds the way |

---

## 2. Hardware configuration

One onboard computer connects all sensors, the 12 joint motors and the power system.

```mermaid
flowchart LR
  TP["TP app<br/>operator device"]
  subgraph LEFT["Sensors"]
    LIDAR["3D LiDAR<br/>Livox Mid-360S · built-in IMU"]
    CAM["Depth camera<br/>Intel RealSense D435if"]
    IMU["IMU<br/>iAHRS · 250 Hz"]
    AUD["Voice I/O<br/>microphone · speaker"]
  end
  JET["Onboard computer<br/>NVIDIA Jetson Orin"]
  subgraph RIGHT["Actuation and power"]
    MOT["Joint motors ×12<br/>RobStride RS03/RS04"]
    PB["Power board<br/>power distribution"]
    BAT["Battery<br/>BMS"]
    ESTOP["E-stop<br/>cuts all power"]
  end
  TP <-->|"Wi-Fi hotspot"| JET
  LIDAR <-->|"Ethernet"| JET
  CAM <-->|"USB 3.0"| JET
  IMU <-->|"USB-UART"| JET
  AUD <-->|"Audio (type TBD)"| JET
  JET <-->|"USB-CAN ×4 · can2–can5"| MOT
  JET <-->|"USB-CAN · can6"| PB
  JET <-->|"onboard CAN · SPI can1"| BAT
  ESTOP -->|"power cut-off"| BAT
```

### Onboard computer

| Item | Value |
|---|---|
| Module | NVIDIA Jetson Orin (8-core CPU, 16 GB RAM) |
| OS | Ubuntu 24.04, PREEMPT_RT kernel, JetPack 7.2.1 |
| Built in | Wi-Fi · Bluetooth, 5G modem, NVMe SSD 128 GB |

### Devices

| Device | Model | Link to the Jetson | Notes |
|---|---|---|---|
| 3D LiDAR | Livox Mid-360S | Ethernet | Built-in IMU |
| Depth camera | Intel RealSense D435if | USB 3.0 | |
| IMU | iAHRS | USB-UART | 250 Hz |
| Voice I/O | Microphone, speaker | Audio (connection type TBD, section 8) | Voice commands for VLN |
| Joint motors ×12 | RobStride RS03/RS04 | USB-CAN ×4, `can2`–`can5`, 1 Mbit/s | 3 motors per bus: `can2` FL, `can3` FR, `can4` RL, `can5` RR |
| Power board | | USB-CAN, `can6`, 941 kbit/s | Power distribution |
| Battery | BMS | Onboard CAN (SPI), `can1`, 250 kbit/s | BMS not used for now (section 7) |
| E-stop | | Hard-wired, no software | Cuts all power. Wiring point TBD (section 8) |
| TP app | Operator device | Wi-Fi hotspot of the robot | |

---

## 3. Overall architecture

Real-time gait control in the Control layer; perception, navigation and AI in the AI layer (ROS 2).
Two boundaries: **Quad Robot** holds everything on the robot; **Jetson Orin** plays the "control board" role and runs both software layers. Sensors and devices sit inside Quad Robot but outside the Jetson. The TP app and the dashboard are off-board.

```mermaid
flowchart TB
  subgraph OFF["Off-board"]
    TP["TP app · operator"]
    DASH["Dashboard · developer"]
  end
  subgraph ROBOT["Quad Robot"]
    LIDAR["3D LiDAR"]
    CAM["Depth camera"]
    AUD["Mic · speaker"]
    subgraph JET["Jetson Orin (control board)"]
      subgraph AI["AI layer · ROS 2 (non-real-time)"]
        PER["Perception<br/>person tracking · gesture recognition"]
        LOC["Localization and map<br/>LiDAR-inertial odometry · 3D/2D SLAM"]
        NAV["Navigation<br/>Nav2 · person following"]
        TASK["Task layer<br/>VLN · goals from language"]
        ONR["On-robot<br/>sensor drivers · /tf · rosbag · rosbridge"]
      end
      subgraph CTRL["Control layer · ros2_control (500 Hz real-time)"]
        QC["QuadrupedController<br/>quad_core + RL gait policy (50 Hz)"]
        SB["Safety and broadcasters<br/>limits · comm loss · fault"]
        HWP["HW plugins<br/>RobStride CAN ×4 · iAHRS IMU"]
      end
      PBR["Power bridge · non-RT<br/>isolated ROS 2 node · 1–10 Hz"]
    end
    MOT["Joint motors ×12"]
    IMU["IMU (iAHRS)"]
    ESTOP["E-stop"]
    PWR["Power system<br/>BMS can1 · power board can6"]
  end
  TP <-->|"Wi-Fi hotspot · WebSocket (rosbridge)"| ONR
  DASH <-->|"Wi-Fi hotspot · WebSocket (rosbridge)"| ONR
  LIDAR --> LOC
  CAM --> PER
  AUD <--> TASK
  AI -->|"commands: /cmd_vel · /set_locomotion_mode"| CTRL
  CTRL -->|"states: /joint_states · /imu/data · /quad_state · /diagnostics"| AI
  PBR -->|"/battery_state · /power_status"| AI
  HWP <--> MOT
  HWP <--> IMU
  PBR <--> PWR
  ESTOP -->|"cuts all power"| PWR
```

### Layers

| Layer | Runs as | Contents |
|---|---|---|
| AI layer | Non-real-time ROS 2 nodes on the Jetson | Perception, localization and map, navigation, task layer (VLN), sensor drivers, `/tf`, rosbag, rosbridge |
| Control layer | `ros2_control_node`, one process on the Jetson, 500 Hz | `QuadrupedController` (with `quad_core` and the RL policy), safety, broadcasters, hardware plugins |
| Power bridge | Isolated ROS 2 node, 1–10 Hz, outside the 500 Hz loop | Reads `can1` BMS and `can6` power board |

### Off-board link

| Direction | Content |
|---|---|
| TP app → robot | Jog, mode, soft stop |
| Robot → TP app | State, battery, warnings, speed |
| Transport | Robot's Wi-Fi hotspot, WebSocket through rosbridge |

### Topics and services at the boundaries

Types marked "custom" are defined in this project. Detailed fields live in the design document.

| Name | Kind · type | From | To |
|---|---|---|---|
| `/cmd_vel` | topic · `geometry_msgs/Twist` (Twist vs TwistStamped open in REQUIREMENTS) | `twist_mux` | `QuadrupedController` |
| `/cmd_vel_teleop` | topic · same as `/cmd_vel` | TP app (via rosbridge) | `twist_mux` |
| `/set_locomotion_mode` | service · custom | TP app, AI layer | `QuadrupedController` |
| `/joint_states` | topic · `sensor_msgs/JointState` | `joint_state_broadcaster` | AI layer, dashboard |
| `/dynamic_joint_states` | topic · `control_msgs/DynamicJointState` | `joint_state_broadcaster` | Dashboard (temperature, fault, mode) |
| `/imu/data` | topic · `sensor_msgs/Imu` | `imu_sensor_broadcaster` | AI layer |
| `/quad_state` | topic · custom | `QuadrupedController` | TP app, AI layer, dashboard |
| `/diagnostics` | topic · `diagnostic_msgs/DiagnosticArray` | Control layer | Dashboard |
| `/battery_state` | topic · `sensor_msgs/BatteryState` | Power bridge | TP app |
| `/power_status` | topic · custom | Power bridge | Dashboard, AI layer |
| `/odom` | topic · `nav_msgs/Odometry` | AI layer (LiDAR-inertial odometry) | Nav2, TP app (speed) |

---

## 4. Control layer

Standard ros2_control structure: the controller plugin runs the gait logic library at 500 Hz.

```mermaid
flowchart LR
  subgraph NODE["ros2_control_node · single process · 500 Hz"]
    CM["controller manager<br/>repeats every 2 ms"]
    R["① read()"]
    U["② update()"]
    W["③ write()"]
    CM --> R --> U --> W
    subgraph QC["QuadrupedController · ros2_control controller plugin"]
      IO["Inputs / outputs<br/>/cmd_vel buffer (stops after 500 ms)<br/>mode service · /quad_state"]
      subgraph CORE["quad_core · C++ gait logic library · unit-testable"]
        S1["① Safety monitor"] --> S2["② State machine"] --> S3["③ IK · trajectory"] --> S4["④ Output blending"]
      end
      RL["RL policy<br/>separate thread · 50 Hz<br/>LibTorch or QMOE"]
      IO <--> CORE
      CORE <--> RL
    end
    BC["Standard broadcasters<br/>joint_state_broadcaster → /joint_states<br/>imu_sensor_broadcaster → /imu/data<br/>/diagnostics"]
  end
  U --> QC
  U --> BC
```

`quad_core` entry point: `tick(state, command, dt) → joint commands`. The four steps run in this order every tick.

### State machine (inside `quad_core`)

```mermaid
stateDiagram-v2
  direction LR
  state "Stand-up" as StandUp
  state "Align · Join (1 s)" as AlignJoin
  state "Return (2 s)" as Ret
  state "Sit-down" as SitDown
  state "Error · Safe damping (kd > 0)" as Err
  [*] --> Init
  Init --> Passive : safety checks passed
  Passive --> StandUp
  StandUp --> Stand
  Stand --> AlignJoin
  AlignJoin --> Walk
  Walk --> Ret
  Ret --> Stand
  Stand --> SitDown
  SitDown --> Passive
  Err --> Init : reset request
```

**Init** was added on 2026-12-17 and is not in the slides yet. The rest of this document still shows the initial structure; the current design is `docs/DESIGN.md`.

Any state, including Init, goes to **Error / Safe damping (kd > 0)** on a fault or soft stop: limits, communication loss, policy error. (Drawn once above instead of an arrow from every state. The exit from Error goes back through Init; see `SAF-19` in `docs/REQUIREMENTS.md`.)

### Hardware plugins

The same controller and settings run on both; one launch argument (`use_sim`) selects the plugin.

| Plugin | Implementation | Hardware |
|---|---|---|
| Real robot | In-house ros2_control hardware plugin | RobStride CAN ×4, iAHRS IMU (250 Hz) |
| Simulation | `mujoco_ros2_control` | MuJoCo model of the robot |

---

## 5. Autonomy and AI layer

Standard ROS 2 packages do mapping and navigation; tracking, gestures and VLN are built in-house.

```mermaid
flowchart LR
  AUD["Mic · speaker"]
  LIDAR["3D LiDAR"]
  CAM["Depth camera"]
  VLN["VLN (in-house)<br/>voice + camera → goal pose"]
  LOC["Localization and mapping (standard)<br/>LiDAR + built-in/iAHRS IMU · SLAM"]
  TRK["Person tracking (in-house)<br/>detect and track the target"]
  GES["Gesture recognition (in-house)<br/>open palm: stop · wave: go"]
  NAV2["Nav2 (standard)<br/>planning · obstacle avoidance"]
  FOL["Following Server (standard)<br/>keeps distance to person"]
  TPJ["TP app (jog)<br/>/cmd_vel_teleop"]
  MUX["twist_mux (standard)<br/>priority: TP app > nav<br/>lock: gesture stop"]
  CTL["Control layer (in-house)<br/>/cmd_vel · ros2_control"]
  AUD <--> VLN
  CAM -.-> VLN
  CAM -.-> TRK
  CAM --> GES
  LIDAR --> LOC
  VLN -->|"goal pose"| NAV2
  LOC --> NAV2
  TRK --> FOL
  NAV2 --> MUX
  FOL --> MUX
  GES -->|"stop / go"| MUX
  TPJ --> MUX
  MUX -->|"/cmd_vel"| CTL
```

| Block | Source | Role |
|---|---|---|
| Localization and mapping | Standard package | LiDAR plus IMU (Mid-360S built-in or iAHRS), SLAM and localization |
| Nav2 | Standard package | Path planning, obstacle avoidance |
| Following Server | Standard package (Nav2) | Keeps a set distance to the tracked person |
| `twist_mux` | Standard package | Picks one velocity source. Priority TP app > navigation. Gesture stop locks the output |
| Person tracking | In-house | Detects and tracks the person to follow |
| Gesture recognition | In-house | Open palm: stop. Hand wave: go |
| VLN | In-house | Voice and camera to a goal pose for Nav2 |

Gesture stop is a software stop through `twist_mux`. It does not replace the physical E-stop.

---

## 6. Operator app and dashboard

The TP app keeps its current layout; each element gets a ROS 2 topic through one bridge on the Jetson.

### TP app screen

| # | Element | Data source | Status |
|---|---|---|---|
| 1 | Battery level (%) | `/battery_state` | Placeholder today |
| 2 | Motor overheat warning (one warning, not per-joint numbers) | `/quad_state` | Placeholder today |
| 3 | Robot state | `/quad_state` | New |
| 4 | Speed | `/odom` | New |
| 5 | Wi-Fi status | Measured by the app | Placeholder today |
| 6 | Soft stop (damping), on the STOP slider | `/set_locomotion_mode` | New |
| 7 | Last stop reason | `/quad_state` | New |
| 8 | Jog sticks, motion planner | `/cmd_vel_teleop` | Wired today |
| 9 | Stand up, sit down | `/set_locomotion_mode` | Wired today |
| 10 | Camera background | Camera image topic | Later (in the design, left out of the first implementation) |

"Wired today" and "placeholder today" refer to the existing Tauri TP app in `tauri/` (battery 80 %, temperature 25 °C and Wi-Fi 500 mb/s are hard-coded there).

### Dashboard (developer)

| Item | Value |
|---|---|
| Purpose | Development graphs only. Not shown in demos |
| Main use | Torque monitoring: torque vs rated, RMS, peak; temperature, overload, kp / kd |
| Viewer | PlotJuggler / Foxglove layout first; the existing TORQUE tab in `quad-dashboard-server/` is the fallback |
| Topics | `/joint_states`, `/dynamic_joint_states`, `/quad_state`, debug topic for kp / kd and policy I/O (`/quad_debug` in REQUIREMENTS) |

### Link

| Item | Value |
|---|---|
| Network | Robot's Wi-Fi hotspot (the robot is the access point) |
| Bridge | `rosbridge` on the Jetson |
| On-robot sources | Control layer: `/quad_state`, `/joint_states`, mode service. Power bridge: `/battery_state`, `/power_status`. AI layer: `/cmd_vel_teleop` → `twist_mux`, `/odom`, camera |

---

## 7. Decisions (2026-12-15 ~ 16)

Decisions taken while drawing the slides. The slides show the result; the reasons are kept here.
New decisions are added as rows at the bottom of this table (date in the Topic or Reason column).

| Topic | Decision | Reason or note |
|---|---|---|
| Target | The architecture shows only the final ROS 2 structure. No transition or bridge plan | Build-up order is the team's own business |
| Control layer | ros2_control; gait logic in a pure C++ library (`quad_core`) run by a controller plugin | Unit-testable without ROS or the robot |
| Hardware layout | Jetson plays the control-board role; sensors and devices are outside it | Matches the team platform architecture (AI PC + control board) |
| Power bridge | Separate ROS 2 node, outside the 500 Hz loop | Kept apart from the control node for safety |
| TP app | Kept. Elements as in section 6. 3D pose view removed. Camera background stays in the design but not in the first implementation | Joint numbers (position, velocity, torque, temperature) are for the dashboard, not the operator |
| Motor temperature in the TP app | One overheat warning instead of numbers | Nobody watches the dashboard during a demo |
| TP app additions | Speed, Wi-Fi status, soft stop (damping) | Camera video, 3D map and obstacle-avoidance toggle not for now |
| Battery level | Power-board voltage, averaged over a few seconds, converted with a piecewise lookup table | The BMS has a bug and is not usable. Switch the source to the BMS later on the same topic |
| Dashboard | Development graphs only; PlotJuggler / Foxglove first, TORQUE tab as fallback | |
| Network | Robot Wi-Fi hotspot | Same as past demos; works anywhere without site Wi-Fi |
| Bridge | rosbridge only | |
| RViz2 | Removed from the design | RViz2 needs DDS on the client; DDS stays on the Jetson |
| Joint limits (2026-12-21) | Machine limits: hip roll and hip pitch keep the old values (URDF limit ± 0.1 rad). Knee becomes [0.00, 2.00] rad (mirror for right legs) | Measured on the robot by hand, torque off. Knees have hard stops at about 0.08 and 1.95-1.98 rad. Hips have no hard stop, so software must limit them. Not in the code yet |
| Joint signs and zero (2026-12-21) | Motor angles are used as joint angles. No sign or zero correction | Same URDF and same mapping as the old Rust controller, which walked on the real robot. The folded pose read on 2026-12-21 matches |
| Motor CAN timeout (2026-12-21) | The start-up check expects `canTimeout` = 20000 (1 s) on all 12 motors | Read from the robot on 2026-12-21: all 12 motors hold 20000. The value is stored in the motor. The plugin only reads it |
| Stand-up from the folded rest pose (2026-12-22) | Port the Rust `go2_rise`: start from the folded rest pose (`~/robot-rest-go2.json`), feet move 0.26 m down, 0.025 m back and 0.009 m inward over 9 s; join 2.5 s. Policy S92d → S119d (same contract) | The Rust controller (run.sh) stands this way on the real robot. Still different from Rust: min-jerk time law (Rust: ramp, cruise, ramp); ROS 2 moves to the policy default pose before the join (Rust joins from the stand pose); no near-rest check before enable. ready_pose is checked against the machine limits (folded knees are outside the operating limits, FSM-18) |
| Faster stand and sit (2026-12-22) | `rise_s` 3.2, `sit_s` 3.5, `join_s` 1.5, `return_s` 1.5, `align_max_acceleration` 2.0. Measured on the robot: STAND_UP 4.04 s, ALIGN_JOIN 3.36 s, RETURN 1.50 s, SIT_DOWN 4.00 s. Passive to Walk about 7.4 s, Walk to Passive about 5.5 s. No fault | The Rust timing (9 s rise, 2.5 s join) was too slow for the demo. The 6 s and 3.2 s runs were both smooth. ALIGN_JOIN is now limited by `align_max_velocity` 0.5 (align 1.85 s) |
| Soft-stop damping (2026-12-22) | `damping_kd` 25/50/50 (hip roll / hip pitch / knee). Was 12/20/20 (= `stand_kd`) | Tested on the robot on the hanger: a soft stop lowers the 52 kg body in about 2.5 s, knee at most 0.8 rad/s, from Stand and from Walk. 5.0 (MuJoCo) fell nearly freely. Also used in Passive and in the gain ramps |
| Recovery after a fault (2026-12-22) | Restart the ROS 2 launches (Ctrl+C `tp_bridge`, then `robot.launch.py`; move the legs by hand while the motors are off if needed; launch again). CLEAR is not the recovery path. No Jetson reboot | Damping exists only to land safely, and it does. CLEAR is dropped while any fault is still detected in Error (a rebooted motor, a hip past its machine limit after a damped collapse), so it often cannot work. Report: `docs/reports/02_real_robot_checks.md` |
| SLAM in this repo (2026-12-22) | `~/chung/ros2_ws` moved here as `quad_slam` (with the mapping launch) and `quad_navigation`; scripts in `scripts/`, docs in `docs/slam/`. `yuil_description` dropped: the calibrated `livox_frame`/`livox_imu` joints are in `quad_description`. SLAM uses ROS domain 7 (was 103) | The SLAM code was in no git repo. Nav2 must reach the ROS 2 controller, so one domain; two robot_state_publishers on one domain would give two `/robot_description` |
| TP app first (2026-12-22) | Nav2 publishes `/cmd_vel_nav`; `twist_mux` passes TP (`/cmd_vel_teleop`, priority 100) over Nav2 (10) to `/cmd_vel`. The Rust TCP bridge (`cmd_vel_bridge.py`, `drive:=true`) is removed | The TP app is the safety operator: when it commands, other inputs are ignored. Nav2 used to publish `/cmd_vel`, which the ROS 2 controller reads directly |
| rosbridge access (2026-12-22) | rosbridge exposes only: publish `/cmd_vel_teleop`; subscribe `/quad_state`, `/battery_state`, `/odom`; call `/set_locomotion_mode`. No `rosapi`. List in `docs/INTERFACES.md` | The operator Wi-Fi link is a trust boundary. A client must not publish `/cmd_vel` directly or reach `/controller_manager/*` and parameters |
| rosbridge camera (2026-12-22) | rosbridge also allows subscribe `/camera/color/image_raw/compressed` (read only, ~10 Hz with `throttle_rate`) | For the test dashboard (`dashboard/`): camera from the ROS RealSense node, not the old WebRTC server on port 9000 |
| Command limits raised (2026-12-22) | `/cmd_vel` limits vx 0.4 → 0.6 m/s, vy 0.4 (same), wz 30 → 40 deg/s, in `quad_core.yaml` and the S119d `command_limits`. Acceleration and Nav2 speeds unchanged | To check speed changes from the TP app and direct control. Still inside the S119d training range (1.0, 0.5, 1.0) |
| External source packages (2026-12-23) | `quad.repos` pins `lidar_localization_ros2`, `ndt_omp_ros2` and `livox_ros_driver2` to fixed commits. `scripts/fetch_external.sh` clones them into `src/external/` (ignored by git). They build in this workspace. `scripts/run_localization.sh` moved here from `~/chung/lidarloc_ws` | They lived in two other workspaces outside any repo, and no document named the localizer or its version. The source is not copied into this repo (AGENTS.md) |
| CAN errors that recover are only counted (2026-12-23) | `quad_hardware` only counts error frames that are not bus-off, and failed sends. Bus-off error frames and socket read errors still latch the bus fault (whole robot to Error). A lost motor is caught by the feedback age limit (20 ms). That fault keeps the motors on with damping | On 2026-12-23 one CRC error frame on the rear-right bus (can5) switched that leg off and the robot fell. CAN retransmits such frames by itself. The bus counters are now logged when the hardware stops, so we can see which condition latched |
| Locked memory of the control process (2026-12-23) | `robot.launch.py` starts `ros2_control_node` with `MALLOC_ARENA_MAX=8`. The memlock limit (1949 MB) is not changed | `lock_memory` counts reserved address space, not used memory: 1867 MB locked for 331 MB used, because glibc reserves 64 MB per malloc arena (24 arenas for 30 threads). On the robot the next thread went over the limit and `quad_controller` failed to configure. With 4 arenas the mock launch locked 520 MB. To check on the robot: loop overruns do not grow (fewer arenas can make threads wait in `malloc`) |
| Base bringup (2026-12-23) | `quad_bringup` `bringup.launch.py` starts the base of the robot in one launch: `robot.launch.py` (motors on and controller by default; `motors:=false` for checks only), `tp_bridge.launch.py`, the camera (`quad_camera`) and the Livox driver. SLAM and Nav2 start separately. `run_mapping.sh` and `run_localization.sh` do not start a second driver or `robot_state_publisher` | One command for the state everyone works from. The LiDAR driver was started by the SLAM scripts, and `run_localization.sh` started a second `robot_state_publisher` next to `robot.launch.py`. `robot.launch.py` is unchanged: alone it still keeps the motors off |
| Camera package (2026-12-23) | New package `quad_camera` (owner Tuan): the relay node from `~/yuil_dog_camera_ws` `yuil_dog_camera_relay` (code unchanged) and `camera.launch.py` (same settings as `robot_camera_216.launch.py`, plus `depth_qos: DEFAULT`). `yuil_dog_vision_bringup` is not moved | The camera code was in no git repo. Its bringup package needs four packages that are not on the robot and has a second `twist_mux` that writes `/cmd_vel`. The standard `compressed_image_transport` plugin is not installed on the Jetson, and the relay also limits the rate and quantizes depth for Wi-Fi |
| Depth camera use (2026-12-22) | Map: LiDAR only (GLIM). Nav2 obstacles: LiDAR + RealSense depth. Depth image → `depth_image_proc` points → height filter → second source of the costmap obstacle layers. `camera_link` sits at the URDF `camera` link (CAD value, not calibrated) | GLIM is LiDAR-IMU only; mixing depth points breaks scan de-skewing. The head LiDAR misses low and near obstacles in front; depth covers them |
| A CAN bus fault never switches motors off (2026-12-23) | `quad_hardware` never sends stop (type 4) to the motors of a faulted bus (bus-off or socket read error); it keeps sending the controller's command. `quad_core` is in Error, so that command is damping (kp 0, per-joint `damping_kd`). The bus fault is no longer latched: it clears when a motor on that bus sends feedback again, from the next tick on. `quad_core` still goes to Error and stays there until CLEAR. A bus dead for more than 1 s (`canTimeout`) still ends with the motor switching itself off | Executive feedback: a CAN fault must not shut the motors down; whatever goes wrong, the robot sinks slowly or holds still. On the morning of 2026-12-23 one leg went limp after a CAN fault and the robot fell. Not yet checked on the robot (실기 확인 전) |
| Motors stay damped if the control process dies (2026-12-23) | New ROS-free program `can_watchdog` (`quad_hardware`), started by `robot.launch.py` with `hardware_state:=active` (`can_watchdog:=false` leaves it out). It listens to the four buses. When a bus that was running the motors gets no command from the control process for 100 ms, it resends that process's last damping frames (kp 0) on that bus every 10 ms, until the control process sends again. A stop (type 4) from the control process disarms it. It never builds a command and never sends enable, stop or parameter frames. It is the one allowed other sender for HW-20 (`other_controller_names`). DESIGN 14.8, SAF-29 | User and executive goal: software must never make the robot go limp. If `ros2_control_node` died or stalled, the motors switched themselves off after `canTimeout` (1 s); this was the last software path. Killing the whole launch or losing Jetson power still ends with the 1 s timeout. Checked on the robot 2026-12-23: the control process was killed with `kill -9`, once lying (Passive) and once standing (Stand). The watchdog took over all four buses after 100 ms and the standing robot sank slowly. It did not send during normal standing and walking (about 4 minutes). Not checked: a kill while walking |
| Dashboard stop also stops Nav2 (2026-12-26) | rosbridge also allows the service `/navigate_to_pose/_action/cancel_goal`. Dashboard STOP touch = `MODE_STAND` + cancel the Nav2 goal. Manual motion cancels the Nav2 goal | With the joystick at rest a STOP touch sent nothing, and Nav2 kept driving. After the joystick was released, Nav2 drove again after 0.5 s. Not checked on the robot |
| Saved-map localization always starts from a map search (2026-12-26) | `run_localization.sh` passes `--no-restore-saved-pose` and `--global-registration-score-gate 0.2`. A poor match is refused, not accepted | On 2026-12-23 21:39 the search accepted a look-alike place 16 m away (fitness 0.27; correct matches are 0.009-0.03) because the default gate 6.0 passes almost anything. The wrong pose was saved and restored three times. 0.2 comes from five starts on one map. Not checked on the robot |
| Nav2 stops when the depth camera is lost; wider inflation (2026-12-26) | `nav2.yaml`: `expected_update_rate: 1.0` on the depth source of both costmaps, `inflation_radius` 0.70, `cost_scaling_factor` 2.5. `depth:=false` drops the depth source | The head LiDAR does not see the near front, so depth is the only sensor there. Paths passed close to obstacles on 2026-12-23 and the footprint needs 0.64 m to turn in place. Starting values. Not checked on the robot |
| Nav2 scan obstacles use the odom frame (2026-12-26) | `grid_map_node.py` treats `/glim_ros/aligned_points_corrected` as `odom` coordinates before converting to `map` | GLIM 1.2.2 labels that cloud with the map frame, but the points are odometry coordinates. The loop-closure correction is only in the TF `map→odom`. No effect in saved-map localization (no loop closure there). Not checked with a bag |
| Battery shown in volts (2026-12-26) | The `quad_power_bridge` node is a passive listener on `can6` (it never transmits). Its launch runs the root tool `pbread --query` every 5 s through a password-free sudo rule. The node publishes the voltage on `/battery_state`. The test dashboard shows volts, not percent | The BMS is not validated. The power board answers only to queries, and the query tool is root-only by design. After 3 failed queries in a row the launch stops asking, because the tool may have taken `can6` down. Without queries the dashboard shows `-- V`. Not checked on the robot |
| Robot pose set by hand in the map viewer (2026-12-26) | `map_viewer.py --set-pose` (off by default) adds "내 위치 지정": press and drag on the map, confirm, and it publishes `/initialpose`. It cancels the Nav2 goal first. Shown only while saved-map localization runs | When the automatic map search fails, the localizer waits for `/initialpose`, and the team uses the web viewer, not RViz. The floor height comes from the map points, because `/map` exists only while Nav2 runs. `base_link` height 0.36 m comes from logs, not a ruler. No login, so use a dedicated Wi-Fi at a demo. Not checked on the robot |
| Bringup starts the map viewer (2026-12-26) | `bringup.launch.py` runs `scripts/map_viewer.sh --bind 0.0.0.0 --goals --set-pose` by default. `viewer:=false` leaves it out | Operate from the dashboard only: no RViz, no extra terminal. Cost: no authentication, so anyone on the robot's network can send a Nav2 goal or move the robot's believed pose while bringup runs. At a demo use a dedicated Wi-Fi or `viewer:=false`. Not checked on the robot |
| Nav2 speeds raised (2026-12-26) | `nav2.yaml`: `desired_linear_vel` 0.25 → 0.40 m/s, `rotate_to_heading_angular_vel` 0.4 → 0.6 rad/s. Other Nav2 values unchanged | The user wants faster navigation. Within the controller limits (0.6 m/s, 0.698 rad/s), above the 0.3 m/s walked for long on the robot. Not yet checked on the robot |
| A wrong pose is refused and searched again (2026-12-26) | `run_localization.sh` starts the localizer through `scripts/localization_quickstart.py`: a scan is accepted when at least 80% of its points lie within 0.5 m of the map (`min_inlier_ratio` 0.8, `score_threshold` 1.0; before: mean squared distance up to 6.0), new search after 15 s without an accepted scan and 50 rejects in a row (was 30 s and 200). `--global-search-nice 19` | Test on the robot at 10:09: a pose set wrong on purpose was shown as "Tracking" with 45% of the points on the map, and the pose was never reset. Right poses have 92% or more (one replayed walk, 0 of 1460 scans rejected). The mean squared distance overlaps between right and wrong poses. The package's quickstart has no flag for these values. They come from one map and one bag. The new values are not checked on the robot |
| Start search uses a walls-only grid (2026-12-26) | `scripts/make_search_grid.py` makes `<map>/search_grid/` from map points 1.5 m above the floor up to 3.5 m or 0.5 m below the ceiling, whichever is lower. It refuses a map where more than 25% of the known cells are occupied. `run_localization.sh` makes it when needed and searches with the same height band of the scan. If it cannot be made: a warning and the package's automatic grid | In the automatic grid 73% of the occupied cells had only points above 3.5 m (roof), so nearly every place fitted. Offline, same 16 scans: right answer 9 → 16, 2.3 → 0.7 s per query. In rooms with a 3 m ceiling a fixed 3.5 m edge marked 93-99% of the cells. One map, one bag; a low-ceiling site is not tested. Not checked on the robot |
| Lower SLAM load, core 4 for Nav2 (2026-12-26) | Nav2 and the map viewer may use cores 4-7 (`NAV_CPUS` in `scripts/env.sh`). GLIM and the localizer stay on 5-7. Localizer scan voxel 0.25 → 0.5 m. GLIM 10000 → 7000 points per scan, in localization mode only (mapping keeps 10000) | While driving, the SLAM cores were 97% full and the localizer dropped 3 of 10 scans; core 4 was at 39%. Offline, one 162 s bag on map office_1222: voxel 0.5 m gives localizer CPU -39%, 0 rejected scans, pose within 2.5 cm (95%, max 13.3 cm) of before; 7000 points give GLIM CPU -15%, pose within 0.4 cm (95%, max 2.3 cm). Heavy SLAM threads on core 4 could crowd `can_watchdog` and the control process's normal-priority threads. Not checked on the robot (실기 확인 전) |
| Power-board query retries (2026-12-26) | `power_query_loop.sh` tries again at the next period after a failed query. It stops only after 3 failures in a row | On 2026-12-26 at 13:12 one unanswered query ended the loop, and the dashboard lost the battery voltage for the rest of the run. Not checked on the robot |
| Nav2 obstacle input at most 5 Hz (2026-12-26) | `grid_map_node.py` processes at most 5 scans and 5 depth clouds per second. Before, it processed every message (10 Hz and 15 Hz) | The node used 25-27% of a core while driving. The costmaps use only the newest observation at each update (local costmap 5 Hz), so the extra work was thrown away. Offline replay of one 162 s bag (scans only, no depth): output 9.8 → 5.0 Hz, node CPU time 25 → 22 s. The saving is small: halving the processed scans removed only 12% of the node's CPU time, so the per-scan work is a small part of its load. Where the rest goes is not measured yet. Not checked on the robot (실기 확인 전) |
| GLIM stays on the CPU (2026-12-26) | GLIM odometry keeps the CPU build (`config_odometry_cpu.json`). The GPU build is not installed | The division head asked not to use the GPU; it is kept free for vision and VLN models. GLIM uses about 70% of one core while driving, which the CPU carries |
| Nav2 velocity command in the map viewer (2026-12-26) | `map_viewer.py` subscribes to `/cmd_vel_nav` and shows it in the map's title bar. The dashboard panel and the rosbridge `/cmd_vel` subscribe permission, added earlier the same day, are removed | The operator wants to see what Nav2 commands in the 3D SLAM view. The viewer is already a ROS node, so nothing new crosses the Wi-Fi trust boundary. Not checked on the robot (실기 확인 전) |
| Saved map stays fixed, changes in a separate layer (2026-12-26) | The reference map is never modified and localization uses only it. Differences are collected in a separate layer. Step 1 is detection only: `map_change_node.py` publishes `/quad_map_changes/added` and `/quad_map_changes/removed`. Off by default (`map_changes:=true` in `nav2.launch.py`) | Correcting the map while the pose may be wrong would lock the error into the map. Only scans taken while the localizer accepts the pose (`/alignment_status`) are used: the share of scan points near the map was 43% at worst with a right pose and missed about half of the wrong ones (one 162 s bag). Detection found the moved crane in that bag, and the node with the `/alignment_status` check ran on a replay of it (141 updates, 15 skipped at start). Alternative that exists: `map_change_detector.py` in `lidar_localization_ros2` (installed) does the same job with regions and a JSON report. On the same replay it found the same changes but used 110 s of CPU against 32 s (it processes every scan, 0.5 m voxels, no rate setting; thinning its input needs `topic_tools`, not installed). Use it as an offline cross-check, and look at it again if CPU becomes free (for example if GLIM moves to the GPU). Not checked on the robot (실기 확인 전) |
| Shuttle drive from the map viewer (2026-12-26) | `map_viewer.py` can drive the robot back and forth between its start point and a clicked point, 1 to 20 laps. It is a client of the Nav2 action `navigate_to_pose` and sends the next leg only after Nav2 reports arrival. Any cancel, failure, joystick input or leaving WALK ends it, and it never resumes by itself | The operator asked for a point-to-point back-and-forth demo. The viewer page need not stay open for it to continue, so the lap limit bounds an unattended run. During the 2 s pause at each end there is no goal to cancel, so the viewer also watches `/quad_state` and `/cmd_vel_teleop` to see the dashboard STOP and the joystick. Not checked with Nav2 or on the robot yet (실기 확인 전) |
| Localization safety gate on Nav2's velocity (2026-12-26) | The localizer package's `localization_safety_gate.py` sits between Nav2 (`/quad_cmd_vel_nav_raw`) and `/cmd_vel_nav`. It sends zero velocity while localization is unhealthy and passes commands again after 2 s of health. `run_nav2.sh` turns it on when saved-map localization runs; mapping runs without it. The joystick is not gated | A lost pose must not walk the robot. Limits: it stops only after 5 s without an accepted scan (about 2 m at 0.4 m/s), and a wrong pose that the localizer accepts is not caught. Not checked on the robot (실기 확인 전) |
| Nav2 `max_angular_accel` 1.5 → 4.0 (2026-12-26) | `quad_navigation/config/nav2.yaml` | Nav2 limits the turn command to the measured rate ± `max_angular_accel` × 0.1 s. With 1.5 a turn in place started at 0.15 rad/s and took 0.9-1.8 s to reach 0.6 rad/s (robot recordings, 2026-12-26). The controller's own `wz_accel` (1.5 rad/s²) still limits the real acceleration. Not checked on the robot (실기 확인 전) |
| `/map` can follow the confirmed map changes (2026-12-26) | Step 2 of the change layer. With `apply_map_changes:=true` (off by default, needs `map_changes:=true`) `grid_map_node.py` builds `/map` from the reference map minus the removed voxels plus the added voxels. The reference map is untouched. The size and origin of `/map` stay the same. A freed cell is free only where the map saw floor there or right next to it, otherwise unknown | A place where a mapped object was removed stayed blocked for the planner. If the size or origin changed, Nav2 would clear the whole costmap. Risk: a false "removed" lets the planner route through a real obstacle, and only the live obstacle layers stop the robot. Not checked with Nav2 or on the robot (실기 확인 전) |
| The floor is where the robot started (2026-12-26) | Anchor = the densest 2 cm layer 0.03 to 0.60 m below the map origin (the LiDAR at the start of mapping; standing 0.41 and 0.45 m above the floor on two real maps), from points within 3 m of the origin, at least 100 points. Floor = the densest layer of the whole map within 0.06 m of the anchor. No anchor: the densest layer of the whole map, as before. Same rule in `grid_map_node.py`, `map_change_node.py`, `map_viewer.py` (also used by `make_search_grid.py`), `export_map.py`, `map_preview.py`. In `/map`, lower ground is occupied: cells with 3 or more points more than 0.3 m below the floor and no floor or obstacle point, in groups of 10 or more. Unknown cells within 4 m of lower ground are occupied too. New launch argument `allow_unknown` in `nav2.launch.py` (default `true`, as before); `false` forbids planning through unknown cells | On a stage the larger hall floor was taken as the floor (synthetic reproduction, 0.6 m stage: middle of the stage 76% unknown, 20% occupied) and Nav2 could not drive. In the demo hall the table tops are only 0.12-0.15 m above the stage level and as large as the stage, so the floor is looked for near the start only. The strip behind a stage edge is hidden from the LiDAR; as unknown it would be ray-traced free by the live obstacle layer, occupied cells are not. Limits: an edge is closed only where lower ground was mapped within 4 m, so walk about 1 m inside the edge while mapping. Never-seen cells on the stage within 4 m of lower ground are blocked too. a lying start on a platform lower than about 0.45 m, or a standing start on one lower than about 0.2 m, can still pick the wrong layer. This is map-based only: nothing senses a stage edge while driving. Only the planner knows the closed cells: the local costmap does not use `/map`, so the path follower does not stop at an edge. `allow_unknown:=false` is still recommended on a stage, for edges where no lower ground was mapped. Not checked on a real stage (실기 확인 전) |
| Localizer rebuilds its local map in the background (2026-12-29) | `scripts/localization_quickstart.py` sets `local_map_async_rebuild: true` (package default false). | On map `factory_3f` (2.7 M points, all within the 80 m local-map radius) each rebuild, one per 10 m walked, blocked the localizer for 1.8 s. The safety gate stopped Nav2 (cloud input timeout 1.0 s) and Nav2 dropped its path: 5 stops in one 45 m drive. Offline replay (bag `testbed_1226`, map `office_1222`): longest gap between processed scans 0.91 s → 0.27 s, all scans accepted in both, same CPU, memory 227 → 239 MB, pose within 0.4 cm (median) and 2.9 cm (95%) of the old setting. Not checked on the robot or on `factory_3f` yet |
| Nav2 scan obstacles leave out the robot's own body (2026-12-29) | `grid_map_node.py` drops scan points within 0.6 m of the LiDAR before publishing `/nav/obstacle_points` (same value as `map_change_node.py`). | On the robot the LiDAR saw the front legs 0.57 to 0.65 m ahead of `base_link`, just outside the Nav2 footprint: 528 "collision ahead" warnings and a 42 s stall in a 191 m drive. After the change, same route: 0% of scans with such points, 197 warnings (the rest from the depth camera), longest turn in place 4.9 s. New objects closer than 0.6 m to the LiDAR are now marked only by the depth camera |
| Nav2 looks farther ahead on the path (2026-12-29) | `nav2.yaml`: `lookahead_time` 1.5 → 3.0, `min_lookahead_dist` 0.4 → 0.6, `max_lookahead_dist` 0.9 → 1.5. At 0.40 m/s the lookahead is 1.2 m (before 0.6 m). | The robot wiggled left and right about every 3 s. Replaying the recorded poses and plans through the pure-pursuit formula: a sign flip every 4.3 s at 0.6 m, every 16 s at 1.2 m. Plan smoothing and less replanning made no difference there. Not checked on the robot |
| Nav2 turns in place less often (2026-12-29) | `nav2.yaml`: `rotate_to_heading_min_angle` 0.6 → 0.9 rad (34 → 52 deg). | After the longer lookahead the robot still stopped to turn 14 times in 166 m. 11 of them followed a replan that bent the path 37 to 80 deg near the robot (obstacle points 0.7 m ahead, mostly from the depth camera). Bends under 52 deg are now followed while walking. Not checked on the robot |
| Depth obstacle points drop small near blobs (2026-12-29) | `grid_map_node.py` `on_depth`: in the 160x120 depth cloud, pixels nearer than 1.2 m from the lens are dropped when their connected group (pixels nearer than 1.5 m) has fewer than 20 pixels. No state, no delay, 0.7 ms a call. | The sun or a bright window gives small false near blobs (99% under 20 pixels) that stopped Nav2 and bent the path. Recordings of 2026-12-26: images with obstacle points straight ahead 100% → 1.1% (direct sun), 66.8% → 0.4% (side sun); real points kept 99.3 to 100% (a person, a wall, points matching the LiDAR); a 3 cm pole and a 2 cm chair leg 0.7 m ahead are kept in every image (drawn into recorded images). Not kept: things showing less than about 3.2 cm square at 0.7 m (a 1 cm rod, a bar end), and a 3 cm x 20 cm post was lost for up to 2.6 s in direct sun. Temporal persistence does not work (standing in direct sun the false pixels persist), and the RealSense driver filters smooth and fill but do not remove small islands (not tested: no full-size depth was recorded). No recording has a real object in the box straight ahead, so that part is from synthetic objects. Check on the robot: face the sun, put a chair leg and a 20 cm post 0.6 m in front of the nose, both must appear in `/nav/depth_obstacle_points` |
| Nav2 speed 0.60 m/s (2026-12-29) | `nav2.yaml`: `desired_linear_vel` 0.40 → 0.60 m/s. It equals the controller's limit (`vx_max` 0.6). The lookahead becomes 1.5 m (capped), the collision look-ahead 0.9 m (1.5 s). | Operator's request for the demo video. Not checked on the robot with Nav2 |
| A short joint feedback loss stops the walk command, not the robot (2026-12-29) | `quad_core`: feedback older than 10 ticks (20 ms, `safety.feedback_hold_ticks`) ramps the velocity command to zero, the state stays (Walk: the policy keeps running with a zero command), and `last_stop_code` and a warning report it. The command passes again after 1.0 s of good feedback (`safety.feedback_hold_release_s`). Older than 150 ticks (0.3 s, `safety.feedback_age_limit_ticks`, before: 10) is the fault `JOINT_FEEDBACK_LOST` with damping, as before. INIT and CLEAR still need 10 ticks or less. A stand-up request in Passive is cancelled during the loss and that 1.0 s. All other faults are unchanged | Decided by Dongwan. On 2026-12-29 the rear-right CAN bus gave no frames for about 17 to 20 ms while walking (60 frames missing, the other three buses lost none, bus error counters 0) and recovered by itself, but the robot went to Error and sank. In normal walking the feedback age is 0 ticks 99.998% of the time, 1 tick at most. Risk: during a loss the policy sees the last values of those joints for up to 0.3 s. Not checked on the robot |

---

## 8. Open items

Control-layer open items (inference engine, model, fault handling, thresholds and so on) are tracked in `REQUIREMENTS.md`, "아직 정해지지 않은 것". Architecture-level items:

| # | Item | Note |
|---|---|---|
| 1 | E-stop wiring: battery output or power board | Slide 2 draws E-stop → battery, slide 3 draws E-stop → power system. Ask the electrical owner |
| 2 | Microphone and speaker connection: USB, 3.5 mm (AUX) or Bluetooth | Check with `aplay -l` and `arecord -l` on the Jetson, then replace "Audio" in section 2 |
| 3 | PlotJuggler over rosbridge | PlotJuggler's WebSocket plugins target its own bridge and `foxglove_bridge`; compatibility with rosbridge not verified |
| 4 | Battery lookup table | Needs the pack's full and empty voltages |
| 5 | Jetson module | Device tree says Orin Nano, but 8 cores / 16 GB match Orin NX 16 GB |
| 6 | LiDAR | Device is Mid-360S; ROS driver support for Mid-360S not verified |
| 7 | TP device | Tablet or PC not stated |
| 8 | Gesture lock topic for `twist_mux` | Name and type not fixed |
| 9 | Depth camera in the 3D map (SLAM) | Today the map is LiDAR only and depth goes only to the Nav2 costmaps (section 7, 2026-12-22). Adding depth to the map is wanted later. GLIM takes one point cloud topic (LiDAR) + IMU only, so it needs another method. Plan talked through 2026-12-26 (not started, after the 2027-01-04 demo): keep GLIM as it is and add depth points to the map only, placed with the GLIM pose, range under about 3 m. Mixing depth points into the GLIM input is not planned (it would enter the pose estimate; camera position is a CAD value, depth error grows with range, false pixels of item 11). First: measure the camera position on the robot. TBD |
| 10 | Next walking policy | Candidates in `models/`: S145d, S175d, S182d, S173d (added 2026-12-26, not tested on the real robot). Test each on the real robot, compare the logs, then choose (`README.md` 10.10). Until then the default stays S119d. TBD |
| 11 | Depth camera facing the sun or a bright window | Measured 2026-12-26 on the robot (recordings in `~/quad_logs/2026-12-26_localization/`: `sun_test_*`, `nav_debug_*`, pictures `sun_test_frames.png`, `depth_blob_frames.png`). With the sun or a sunlit window in view, the RealSense depth image gets small groups of pixels at a false 0.2 to 0.9 m. They become obstacle points 0.5 m in front of the robot, and Nav2 stops with "collision ahead" and creeps. Share of depth frames with such pixels: sun straight ahead 100%, sun from the side 20 to 31%, sun behind 0%. Looking at a sunlit floor or wall is fine (no false obstacle, but no depth there either). The LiDAR cannot cover for it: tilted 73.8°, its blind cone points forward, so within about ±30° of straight ahead it sees only the first metre (0.3 m high objects: 0.2 m from the nose). Not fixed, by the operator's decision (indoor driving is the target now). Ideas if it comes back: drop depth points nearer than 1.0 m from the lens (`obstacle_min_range`) and accept a point only after it is seen in consecutive frames, both of which narrow the only front sensor; noise filters or exposure in the camera driver (`quad_camera`, owner Tuan); routes that do not face windows. TBD **Update 2026-12-29:** a filter is in (section 7, "Depth obstacle points drop small near blobs"). Offline on the 2026-12-26 recordings it removes almost all of these points. Not checked on the robot. Still open: false blobs of 20 pixels and more or beyond 1.2 m pass, and real things that show less than about 3 cm square at 0.7 m are dropped too |
| 12 | Mapping (GLIM) breaks in a long corridor | Seen 2026-12-26 on the 3rd floor, two runs. Run 1 (`maps/3d/floor3_test`, 16:35): good for the first 29 m, then broke about 35 m from the start, in the corridor from the factory building to the office (height went up to +14.7 m). Run 2 (`floor3_test2`, 16:54, log `~/quad_logs/2026-12-26_localization/map_watch_1655.csv`): in the corridor the robot walks forward and the map climbs, +0.43 m over 7 m (about 3.5 deg); 17 position jumps faster than the robot can walk in 7 minutes. Likely cause (not tested): the LiDAR is tilted forward and sees a ring of floor, side walls and ceiling; in a corridor all of these run along the walking direction, so the distance walked is not observable. Not needed for the 2027-01-04 demo (one stage). To fix later: record the corridor once with `scripts/record_bag.sh`, then test offline. Candidates (2026-12-26, none tried): the `glim_ext` module that keeps the height of nearby submaps the same (stops the climbing, not the sliding along the corridor; do not use on a map with two floor heights such as a stage); a distance-walked constraint from the legs through GLIM's callback (no ready module; needs the velocity estimate of the control layer); the depth camera does not help here. `glim_ext` says of itself that its code is not well maintained, and it does not state which GLIM versions it works with. Not fixed. TBD |
| 13 | Run 2 map is also wrong in the factory hall | Same run as item 12 (picture `~/quad_logs/2026-12-26_localization/floor3_test2_live_1703.png`, path in `maps/3d/floor3_test2/glim_dump/traj_lidar.txt`). The hall is drawn three or more times at different angles. The saved path shows the start was good: the robot stood still for 30 s, then walked 26 m in a straight line at about 0.57 m/s, and the first jump came 86 s after the start, 26.5 m from the start point (height jumped from 0.38 to 1.4 m). Run 1 broke at a similar distance. So the hall was drawn again on a pose that was already wrong; it is the same fault as item 12, not a second one. CAN had 0 errors and GLIM used about 60% of one core, so not load. Before the demo, on the 4th-floor stage: look at the map before any Nav2 run. TBD |
| 14 | Wi-Fi when the robot moves between the factory building and the office | Seen 2026-12-26. The Jetson stays on the first access point of `Yuilrobo_Guest` and does not move to a nearer one: signal fell from -53 dBm to -91 dBm, joystick commands stopped arriving and the robot stood still (the 0.5 s command timeout worked). The operator's phone changed to `Yuilrobo_3F` in the corridor, which also cuts the dashboard for a few seconds. No problem expected on one stage. For wide-area driving: roaming on the Jetson and operator devices fixed to one network. TBD |
| 15 | Maps come out tilted by about 0.9 deg | Measured 2026-12-29. Standing still for 10 s (bag `testbed_1226`, no SLAM): the up direction from the LiDAR's IMU and the normal of the floor seen by the LiDAR differ by 0.90 deg, (+0.0047, -0.0009, -0.0150) in the LiDAR frame. Maps `factory_3f` (0.83 deg) and `floor3_test` (0.73 deg) show the same vector, so it is a fixed offset inside the sensor (accelerometer bias or IMU-to-LiDAR angle), not the robot's posture and not drift. GLIM levels the map with this IMU, so the far end of a 60 m map is 0.6 m too high. Two older small maps do not fit (`office_1222` 0.24 deg, `test_1221` 0.70 deg in another direction): not known whether the value changes from day to day. Driving is not affected: the Nav2 grid follows the tilted floor since 2026-12-29. Plan (not started, needed only when new maps are made): measure the value at several power-ups; if it is steady, put it into `T_lidar_imu` of the GLIM config; if not, measure it from the floor at each mapping start. TBD |
