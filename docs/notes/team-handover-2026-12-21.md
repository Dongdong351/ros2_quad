# Handover: the robot now runs on the ROS 2 controller

Date: 2026-12-21 (night). From: Dongwan. To: Chungmin, Tuan.
Dongwan is out of the office on 2026-12-22 and on holiday for about one week from 2026-12-23.
You take over development while Dongwan is away. This document is all you need to start.

## 1. Summary

- The real robot stood up and walked with the ROS 2 controller tonight. Before, it ran on the Rust controller.
- Branch: `feat/quad-hardware`. Not merged into `main` yet.
- How to run it: `README.md` section 10. Read 10.1 (rules) first.
- The old Rust code is still on the Jetson (`~/quadruped-robot-sim2real`). Nothing was deleted. Do not run both controllers at the same time.

## 2. What was tested on the real robot

| Test | Result |
|---|---|
| Start-up check (4 CAN buses, 12 motors, IMU), motors off | Pass |
| Motors on, damping only | Pass. 500 Hz, no lost replies, no CAN errors |
| Controller killed with `kill -9` | Pass. Motors turned off by themselves after about 1 s |
| Stand up, hanging | Pass. 12 s |
| Stand up, on the floor | Pass. 8 s. Body tilt under 1 degree. Knee torque 15 to 20 N·m |
| Walk forward 0.2 m/s | Pass. 17 s |
| Turn in place 0.3 rad/s | Pass. 23 s |
| Walk → stand → sit | Pass |
| Soft stop (`mode` 3) while standing | Works, but the robot drops fast. See 4 |
| Total time in WALK | About 7 minutes. No fault |

Highest values while walking: hip pitch torque 38 N·m, knee torque 28 N·m (limit 120), knee speed 11 rad/s (fault at 14.5), motor temperature 32 °C.

## 3. Not tested

| Not tested | Note |
|---|---|
| Speed above 0.2 m/s, walking sideways | Limits in the controller: ±0.4 m/s, ±0.52 rad/s |
| Walking longer than a few minutes | Watch motor temperature |
| Slopes, stairs, rough floor | |
| Running together with LiDAR, SLAM, camera programs | CPU load can make the policy late. See 4 |
| Low battery | |

## 4. Known problems

| Problem | What happens | What to do |
|---|---|---|
| Soft stop drops the robot fast | `mode` 3 or any fault while standing: the 52 kg body falls almost freely | Use soft stop for emergencies only. To stop normally: `mode` 1, then `mode` 0 |
| Policy can be late | In 7 minutes of walking the policy missed its deadline 26 times. 3 misses in a row make a `POLICY_LATE` fault and the robot drops | Do not build or run heavy programs on the Jetson while the robot walks |
| Hanging robot in PASSIVE | The legs roll inward under the body. `JOINT_LIMIT` fault | When hanging, stand only. Do not sit. See README 10.5 |
| E-stop cuts the Jetson power too | Unsaved work is lost | Commit and push before you move the robot |
| VS Code terminal has no real-time priority | The launch only warns | Launch from a normal ssh terminal. `ulimit -r` must be 95 |
| Knee motors (ids 3, 6, 9, 12) send warning `0x20000000` every cycle | Nothing. The Rust controller ignored it too | Ignore |
| `quad_hardware` does not publish `/diagnostics` yet | No CAN or IMU statistics on the topic | Use `/quad_state` and `/dynamic_joint_states` |
| Some limits are still simulation values | Knee machine limit in code is 2.10 rad, measured 2.00. Stand-up error limit is 0.198 rad | Not a problem in tonight's tests. Dongwan fixes after the holiday |
| The IMU port (`/dev/iahrs`) is used by `quad_hardware` while the launch runs | Another program cannot open it | Read the IMU topic instead. See `docs/INTERFACES.md` |

## 5. First job for you: test the fix branch on the robot

Branch `feat/policy-rt-damping` has two fixes for the first two problems in section 4.
They were written after the robot tests. Dongwan could not test them on the robot.

| Fix | Status |
|---|---|
| Policy thread gets real-time priority 80 and its own core (core 2) | Built and unit-tested. **Not tested on the robot** |
| Damping gain 5 → 12 (hip roll), 20 (hip pitch, knee). Same values as the stand gain | Built and unit-tested. **Not tested on the robot** |

What the branch changes (checked against the finished branch, 360 tests pass, 3 of them new):

| Change | Where | Note |
|---|---|---|
| New `quad_controller` parameters `policy.thread_priority` (0 = normal thread, 1 to 98 = SCHED_FIFO) and `policy.cpu` (-1 = any core, else one core) | Code: `src/quad_controller/src/policy_runner.cpp`, `quad_controller.cpp` | Defaults are 0 and -1, the old behaviour. Simulation uses the defaults |
| Real-robot values: priority 80, core 2 | `src/quad_bringup/launch/robot.launch.py` (the `--controller-ros-args` line) | The control loop is priority 90 on core 1 (`config/robot.yaml`). Cores 1 to 3 are isolated on this Jetson |
| If the priority or core cannot be set | — | The thread runs as before. The log shows one error: `policy thread: policy.thread_priority or policy.cpu could not be set` |
| `damping_kd` 5 → 12, 20, 20 per leg | `src/quad_core/src/config.cpp` and `src/quad_bringup/config/quad_core.yaml`. The two must be equal. A test checks it | Used in INIT, PASSIVE and ERROR |
| The hardware plugin's own damping 5 → 20, one value for all 12 joints | `src/quad_description/urdf/quad.ros2_control.xacro` (`hardware:=real` only) | Used before the controller sends commands and when a command is not valid. Hip roll gets 20 here, not 12 |

To try another damping value, change these three places together.

The simulation was not run with the new damping gain. The check `check_stand.py` (README section 8) may fail on this branch: it expects the joints to stop within 3 s after a soft stop, and with gain 20 the body goes down slower. If so, make the wait in the check longer.

`feat/quad-hardware` is the code that walked on 2026-12-21. The programs installed on the Jetson (`install/`) are built from it.

Test steps. Two people. One person keeps a hand on the e-stop.

1. Robot off (no launch running). Build the fix branch:
   ```bash
   cd ~/ros2_quad && git switch feat/policy-rt-damping
   source /opt/ros/jazzy/setup.bash && colcon build --parallel-workers 2 && source install/setup.bash
   ```
2. Start the robot (README 10.3). Check the policy thread:
   ```bash
   ps -L -o tid,cls,rtprio,psr,comm -p $(pgrep -f controller_manager/ros2_control_node) | grep FF
   ```
   Pass: two lines. Priority 90 on core 1 (control loop) and priority 80 on core 2 (policy).
   Fail: the launch log says `policy thread: ... could not be set`.
3. Damping test. Stand (`mode` 1). Keep the rope loose as a safety line. Send soft stop (`mode` 3).
   Pass: the body goes down clearly slower than a free fall. In simulation, gain 20 took about 2 s to go down. Gain 5 took 0.4 s.
   Then wait until the legs stop, and clear with `mode` 4.
   Note: in PASSIVE the legs are now harder to move by hand. This is expected.
4. Walk test. Read the count, walk for 3 minutes, read it again:
   ```bash
   ros2 topic echo --no-daemon --once /quad_state quad_msgs/msg/QuadState --field policy_deadline_miss_count
   ```
   Pass: the count stays near 0. Before the fix it was 26 in 7 minutes.
5. If all pass, merge and push:
   ```bash
   git switch feat/quad-hardware && git merge feat/policy-rt-damping
   colcon build --parallel-workers 2 && git push
   ```
6. If something fails, go back and write what you saw in `docs/notes/b-handoff.md`:
   ```bash
   git switch feat/quad-hardware && colcon build --parallel-workers 2
   ```

## 6. Quick start

Full steps: `README.md` section 10.

```bash
# Terminal 1 (ssh, not VS Code). The robot lies on the floor with legs folded.
cd ~/ros2_quad && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch quad_bringup robot.launch.py hardware_state:=active controller:=true

# Terminal 2
ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 1}"   # stand
ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 2}"   # walk
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"           # Ctrl+C to stop moving
ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 1}"   # back to stand
ros2 service call /set_locomotion_mode quad_msgs/srv/SetLocomotionMode "{mode: 0}"   # sit
# Then Ctrl+C in terminal 1. Motors turn off.
```

## 7. Where things are

| Thing | Where |
|---|---|
| Run steps for the real robot | `README.md` section 10 |
| Topics and services for your code | `docs/INTERFACES.md` |
| Values read from the robot (CAN map, joint limits, IMU) | `docs/notes/b-hardware-map.md` |
| Check tools (`can_listen`, `can_timeout_read`, `joint_record`, `imu_monitor`) | `docs/notes/b-jetson-procedure.md` |
| Work notes and the list of things left for later | `docs/notes/b-handoff.md` |
| Logs from tonight (rosbags, 2 GB, not in git) | Jetson: `~/quad_logs/` |

## 8. Changes on the Jetson tonight

| Change | Why |
|---|---|
| `/etc/security/limits.d/99-realtime.conf`: `yuilsw - rtprio 95` | Real-time priority for the control loop |
| Installed `ros-jazzy-onnxruntime-vendor` (no `apt update`, no `apt upgrade`) | The policy needs it |
| Stopped `map_viewer.py` (Chungmin's) once | To clear background programs before the robot tests. Start it again when you need it |
| `~/ros2_quad` has a local git name (`Dongdong351`) | Commits from this folder use Dongwan's name |
| 2026-12-22: installed `ros-jazzy-rosbridge-suite` 2.7.1 and `ros-jazzy-twist-mux` 4.5.0 (no `apt update`, no `apt upgrade`) | TP app link (`tp_bridge.launch.py`, README 10.7) |
| 2026-12-23: stopped and disabled the user service `yuil-dog-camera.service` (`systemctl --user`). It started the camera from `~/yuil_dog_camera_ws` at login and restarted it when killed. The unit file is still there | The camera now starts only from `bringup.launch.py` (`quad_camera`). Two camera nodes on one RealSense dropped the images to about 2.5 Hz. Turn it on again: `systemctl --user enable --now yuil-dog-camera.service` |

## 9. What is left to do

Do them in this order if you can. `quad_core`, `quad_controller` and `quad_hardware` belong to Dongwan. You may change them while Dongwan is away. Commit each change separately.

| # | Job | Note |
|---|---|---|
| 1 | Test the fix branch on the robot and merge it | Section 5 |
| 2 | Merge `feat/quad-hardware` into `main` | Steps in `AGENTS.md` ("Merge into main"). `main` has 1 new document commit. No conflict expected |
| 3 | Try more on the robot: 0.3 to 0.4 m/s, sideways, longer walks | Section 3. Watch motor temperature and `policy_deadline_miss_count` |
| 4 | `quad_hardware` publishes CAN, joint and IMU statistics on `/diagnostics` | Design: `docs/DESIGN.md` |
| 5 | Put the measured knee limit ([0.00, 2.00] rad) into `quad_core`, then check again in simulation | Values: `docs/notes/b-hardware-map.md` section 7. Simulation runs on the dev PC. `mujoco_ros2_control` is not on the Jetson |
| 6 | Check joint limits before the motors turn on | Not written yet |
| 7 | Do not start when the real-time priority cannot be set | Now the launch only warns |
| 8 | PASSIVE while hanging: the legs roll inward | Section 4. No fix designed yet |
| 9 | Measure the loop time for 10 minutes | |
| 10 | Decide which CAN error frames count as a fault | Now every error frame latches a bus fault |
| 11 | IMU sample was 28.6 ms old once while walking (fault at 100 ms) | Cause not checked |
| 12 | `quad_power_bridge` | Not started |
