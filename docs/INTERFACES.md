# Interfaces (agreements between teams)

Topics, services and TF between packages and teams. All in one place.
If you change something you publish: update this file in the same commit. Tell the owners in the "To" column.

- The fields of a message are in its `.msg` or `.srv` file. They are not copied here.
- Details of the control layer: `docs/DESIGN.md` section 9 (Korean).
- "TBD" means nobody has decided yet. The person who decides fills it in.

## Common rules

| Item | Rule |
|---|---|
| Prefix | New packages and our own messages start with `quad` (`quad_msgs`) |
| Frames | REP-103 (x forward, y left, z up). REP-105 (`map` → `odom` → `base_link`) |
| Joint names | `{FL,FR,RL,RR}_{hip_roll,hip_pitch,knee_pitch}`. Same as the URDF |
| Joint order | Always `[FL, FR, RL, RR] × [hip_roll, hip_pitch, knee_pitch]`. Same order as motor ID 1–12 |
| QoS | Start with the default (reliable, depth 10). If you use something else (for example for sensors), write it in "Note" |
| Messages | Use a standard message first. Add one to `quad_msgs` only when no standard message works |

## Control layer ↔ others

| Name | Kind · type | Rate | From | To | Note |
|---|---|---|---|---|---|
| `/cmd_vel` | topic · `geometry_msgs/Twist` | per command | `twist_mux` | `quad_controller` | Uses only `linear.x`, `linear.y`, `angular.z`. No message for 500 ms → treated as 0. Used only in the Walk state. Change to `TwistStamped`: TBD |
| `/set_locomotion_mode` | service · `quad_msgs/SetLocomotionMode` | per request | TP app, AI layer | `quad_controller` | See "Mode requests" below |
| `/quad_state` | topic · `quad_msgs/QuadState` | 50 Hz | `quad_controller` | TP app, AI layer, dashboard, map viewer | State, fault code, last stop reason. The map viewer ends its shuttle when the state is not `STATE_WALK` |
| `/joint_states` | topic · `sensor_msgs/JointState` | up to 500 Hz | `joint_state_broadcaster` | AI layer, dashboard | |
| `/dynamic_joint_states` | topic · `control_msgs/DynamicJointState` | same | `joint_state_broadcaster` | dashboard | Motor temperature, fault, mode |
| `/imu/data` | topic · `sensor_msgs/Imu` | 250 Hz | `imu_sensor_broadcaster` | AI layer | iAHRS IMU |
| `/diagnostics` | topic · `diagnostic_msgs/DiagnosticArray` | 1 Hz | control layer, `quad_power_bridge` | dashboard | Motor overheat warning is here too |
| `/quad_debug` | topic · `quad_msgs/QuadDebug` | 50 Hz | `quad_controller` | dashboard | For development |
| `/battery_state` | topic · `sensor_msgs/BatteryState` | about every 5 s | `quad_power_bridge` | TP app, test dashboard | `voltage` only, from the power board status replies on `can6`. The node only listens. `power_bridge.launch.py` (part of bringup) runs the root tool `pbread --query` every 5 s. This needs a password-free sudo rule (`command.md` section 8). No rule, or a failed query → no message. `percentage` is NaN (BMS not validated). Other unmeasured values are NaN too |
| `/power_status` | topic · `quad_msgs/PowerStatus` | 1 Hz | `quad_power_bridge` | dashboard, AI layer | |
| `/robot_description`, `/tf` (joints) | — | — | `robot_state_publisher` | all | Leg links under `base_link` |

The control layer does not publish `/odom` or `odom → base_link`. The LiDAR-inertial odometry in the AI layer publishes them.

### Mode requests and states (what users of these must know)

- `/set_locomotion_mode` asks for the state you want to reach. The controller goes through the steps in between. Example: in Passive, ask `MODE_WALK` → the robot stands up, then walks.
- `accepted = true` means "request received". It does not mean "arrived". Check arrival with `/quad_state.state`.
- `/cmd_vel` moves the legs only when `state == STATE_WALK`. In other states it is ignored.
- On a fault the robot goes to `STATE_ERROR`. To leave it, ask `MODE_CLEAR`. The stop reason stays in `last_stop_code` and `last_stop_detail`.
- A short loss of joint feedback (more than 20 ms) is not a fault. The state stays the same and `fault_code` stays 0. The velocity command goes to zero until feedback has been good for 1 s. `last_stop_code` becomes 1 (`JOINT_FEEDBACK_LOST`) and `last_stop_detail` names the joint, so these two can change without `STATE_ERROR`. A loss of more than 0.3 s is a fault. In Passive, a request to stand or walk during the loss or that 1 s is cancelled: `accepted` is still `true`, but `goal_mode` goes back to Passive. Ask again.
- `MODE_DAMPING` is a soft stop. It does not replace the physical E-stop.

## Inside the AI layer

Chungmin and Tuan fill this in. For now it only has what is in `docs/ARCHITECTURE.md` sections 3 and 5.

| Name | Kind · type | Rate | From | To | Note |
|---|---|---|---|---|---|
| `/odom` | topic · `nav_msgs/Odometry` | TBD | `quad_slam` (`odom_bridge`, from GLIM) | Nav2, TP app (speed) | GLIM publishes TF `odom → base_link` |
| `map → odom` | TF | TBD | SLAM, localization | Nav2 | |
| `/initialpose` | topic · `geometry_msgs/PoseWithCovarianceStamped`, frame `map` | per command | Map viewer (`scripts/map_viewer.py`), only when started with `--set-pose` (`bringup.launch.py` does this by default; `viewer:=false` turns it off). Also the localizer's own start and recovery nodes | Saved-map localizer (`scripts/run_localization.sh`) | Robot pose set by hand. It is the `base_link` pose: z = floor height of the map + 0.36 m (`--base-height`; from logs, not measured). The viewer cancels the Nav2 goal first. No login: with `--set-pose` anyone on the network can send it. Use a dedicated Wi-Fi at a demo |
| `/cmd_vel_teleop` | topic · `geometry_msgs/Twist` | per command | TP app (rosbridge) | `twist_mux`, map viewer | Any message ends the map viewer's shuttle |
| `/cmd_vel_nav` | topic · `geometry_msgs/Twist` | per command. 10 Hz zeros while the gate stops Nav2 | Nav2 (`quad_navigation`). With `safety_gate:=true`: `localization_safety_gate` | `twist_mux`, map viewer (`scripts/map_viewer.py`, display only) | Priority 10. Nav2 never publishes `/cmd_vel` itself |
| `/quad_cmd_vel_nav_raw` | topic · `geometry_msgs/Twist` | per command | Nav2 (`quad_navigation`), only with `safety_gate:=true` | `localization_safety_gate` (`lidar_localization_ros2`) | The gate passes it to `/cmd_vel_nav` while the localizer is healthy (`/diagnostics`), else it sends zero. `scripts/run_nav2.sh` turns the gate on when saved-map localization runs. The joystick is not gated |
| `/localization_safety_gate/allowed` | topic · `std_msgs/Bool` | on change | `localization_safety_gate`, only with `safety_gate:=true` | Map viewer (`scripts/map_viewer.py`: warning, ends a shuttle before its next leg) | `false`: Nav2 is stopped. The reason is on `/diagnostics` (`localization_safety_gate: safety gate`). QoS: reliable, transient local, depth 1 |
| `/navigate_to_pose` | action · `nav2_msgs/NavigateToPose`, frame `map` | per shuttle leg | Map viewer (`scripts/map_viewer.py`), only with `--goals` | Nav2 (`bt_navigator`) | Client for the shuttle (A → B → A, 1-20 laps). It also reads `/navigate_to_pose/_action/status` and calls `/navigate_to_pose/_action/cancel_goal`. The next leg is sent only after `SUCCEEDED`. Single goals still go through the topic `/goal_pose`. Not checked with Nav2 yet |
| `/quad_map_changes/added`, `/quad_map_changes/removed` | topic · `sensor_msgs/PointCloud2`, frame `map` | every 5 s | `quad_navigation` (`map_change`), only with `map_changes:=true` and a saved map | Map viewer (`scripts/map_viewer.py`, display only). `quad_navigation` (`grid_map`), only with `apply_map_changes:=true`: puts them into `/map` | Centres of 0.2 m voxels that differ from the saved map. `added`: new things. `removed`: things that are gone. Uses scans only while `/alignment_status` (localizer) accepts the pose. QoS: reliable, transient local, depth 1 |
| Person following velocity output | topic · TBD | TBD | Following Server | `twist_mux` | Name TBD |
| Gesture stop lock | topic · TBD | TBD | gesture recognition | `twist_mux` | Name and type TBD (ARCHITECTURE section 8, item 8) |
| VLN goal | action or topic · TBD | per request | VLN | Nav2 | |
| Camera image | topic · `sensor_msgs/Image` | TBD | RealSense driver | person tracking, gesture, VLN | Name TBD. The test dashboard (`dashboard/`) reads `/camera/color/image_raw/compressed` (`sensor_msgs/CompressedImage`, JPEG, from the relay node in `quad_camera`) through rosbridge. Start: `ros2 launch quad_camera camera.launch.py` |
| Depth image | topic · `sensor_msgs/Image` + `sensor_msgs/CameraInfo` | 15 Hz | RealSense driver (`/camera`) | Nav2 obstacle layers (`quad_navigation` `depth_obstacles.launch.py`) | `/camera/depth/image_rect_raw` (640x480, 16UC1 mm, frame `camera_depth_optical_frame`) and `/camera/depth/camera_info`. QoS: reliable, volatile (`depth_qos: DEFAULT` in `quad_camera` `camera.launch.py`). Not used for the 3D map |
| `camera → camera_link` | TF (fixed) | — | `robot_state_publisher` (`quad_description`) | Nav2, vision | Hangs the driver's `camera_link → camera_depth_frame → ...` on the robot. Zero offset from the CAD `camera` link, not calibrated |
| Point cloud | topic · `sensor_msgs/PointCloud2` | TBD | Livox driver | SLAM | Name TBD |

`twist_mux` priority: TP app (100) > navigation (Nav2 10, person following TBD). While the TP app sends, every lower input is ignored; 0.5 s after it stops, the next one is used. `twist_mux` runs in `quad_bringup` `tp_bridge.launch.py`: without it nothing reaches `/cmd_vel` except a direct publish. Gesture stop locks the output.

## TP app link (rosbridge)

Started by `quad_bringup/launch/tp_bridge.launch.py` (README 10.7). Config: `quad_bringup/config/twist_mux.yaml`.

| Item | Value |
|---|---|
| URL | `ws://<Jetson IP>:9090` (rosbridge v2 JSON protocol) |
| Publish | `/cmd_vel_teleop` only. `twist_mux` forwards it to `/cmd_vel` (timeout 0.5 s, priority 100) |
| Subscribe | `/quad_state`, `/battery_state`, `/odom`, `/camera/color/image_raw/compressed` only. The camera topic is for the test dashboard (`dashboard/`, about 10 Hz with `throttle_rate` 100) |
| Call service | `/set_locomotion_mode` and `/navigate_to_pose/_action/cancel_goal` (cancel a Nav2 goal) only. Sending a goal is refused |
| Everything else | Refused by rosbridge (`topics_pub_glob`, `topics_sub_glob`, `services_glob`, `actions_glob`). Warning in the rosbridge log. No error is sent to the app |
| `rosapi` | Not started. No topic list, no parameters |

Messages the app sends (JSON):

| Purpose | Message |
|---|---|
| Advertise (once) | `{"op":"advertise","topic":"/cmd_vel_teleop","type":"geometry_msgs/msg/Twist"}` |
| Jog (repeat at 10-20 Hz while the stick is held) | `{"op":"publish","topic":"/cmd_vel_teleop","msg":{"linear":{"x":0.3,"y":0.0,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":0.5}}}` |
| Mode request | `{"op":"call_service","id":"m1","service":"/set_locomotion_mode","type":"quad_msgs/srv/SetLocomotionMode","args":{"mode":1}}` → `{"op":"service_response","service":"/set_locomotion_mode","id":"m1","result":true,"values":{"accepted":true,"message":"..."}}` |
| Cancel every Nav2 goal | `{"op":"call_service","id":"c1","service":"/navigate_to_pose/_action/cancel_goal","type":"action_msgs/srv/CancelGoal","args":{}}`. If Nav2 is not running, the response has `"result":false` |
| State | `{"op":"subscribe","id":"s1","topic":"/quad_state","type":"quad_msgs/msg/QuadState","throttle_rate":100}` (100 ms → about 10 Hz) |

- Stop sending → no `/cmd_vel`. After 0.5 s the controller treats the command as 0.
- Test dashboard (`dashboard/`): STOP touch = zero command + `MODE_STAND` + cancel the Nav2 goal. `MODE_STAND` is sent only in states 1-5 (`STAND_UP` to `RETURN`), so a sitting robot does not stand up. Manual motion (joystick or motion planner) also cancels the Nav2 goal each time it starts, so Nav2 does not resume after release.
- A new goal or a new shuttle from the map viewer after release drives the robot again. This is intended. A shuttle that was running does not resume.
- All of this needs Wi-Fi. If the link is down, no stop from the dashboard arrives. The E-stop holder stays next to the robot.
- Known gap: a client can still advertise a service server with a name from the "Call service" row (rosbridge 2.7.1 uses one glob for call and advertise). Do not let unknown devices join the robot's Wi-Fi.
