# Handover: the robot now runs on the ROS 2 controller

Date: 2026-12-21 (night). From: Dongwan. To: Chungmin, Tuan.
Dongwan is away for one week from 2026-12-22.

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

## 5. Fix in progress (do not use yet)

Branch `feat/policy-rt-damping` has two fixes for the first two problems in section 4.

| Fix | Status |
|---|---|
| Policy thread gets real-time priority 80 and its own core (core 2) | Built and unit-tested. **Not tested on the robot** |
| Damping gain 5 → 12 (hip roll), 20 (hip pitch, knee) | Built and unit-tested. **Not tested on the robot** |

Dongwan tests this branch on the robot after the holiday. Use `feat/quad-hardware` until then.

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
