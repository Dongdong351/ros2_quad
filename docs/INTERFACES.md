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
| `/quad_state` | topic · `quad_msgs/QuadState` | 50 Hz | `quad_controller` | TP app, AI layer, dashboard | State, fault code, last stop reason |
| `/joint_states` | topic · `sensor_msgs/JointState` | up to 500 Hz | `joint_state_broadcaster` | AI layer, dashboard | |
| `/dynamic_joint_states` | topic · `control_msgs/DynamicJointState` | same | `joint_state_broadcaster` | dashboard | Motor temperature, fault, mode |
| `/imu/data` | topic · `sensor_msgs/Imu` | 250 Hz | `imu_sensor_broadcaster` | AI layer | iAHRS IMU |
| `/diagnostics` | topic · `diagnostic_msgs/DiagnosticArray` | 1 Hz | control layer, `quad_power_bridge` | dashboard | Motor overheat warning is here too |
| `/quad_debug` | topic · `quad_msgs/QuadDebug` | 50 Hz | `quad_controller` | dashboard | For development |
| `/battery_state` | topic · `sensor_msgs/BatteryState` | 1 Hz | `quad_power_bridge` | TP app | |
| `/power_status` | topic · `quad_msgs/PowerStatus` | 1 Hz | `quad_power_bridge` | dashboard, AI layer | |
| `/robot_description`, `/tf` (joints) | — | — | `robot_state_publisher` | all | Leg links under `base_link` |

The control layer does not publish `/odom` or `odom → base_link`. The LiDAR-inertial odometry in the AI layer publishes them.

### Mode requests and states (what users of these must know)

- `/set_locomotion_mode` asks for the state you want to reach. The controller goes through the steps in between. Example: in Passive, ask `MODE_WALK` → the robot stands up, then walks.
- `accepted = true` means "request received". It does not mean "arrived". Check arrival with `/quad_state.state`.
- `/cmd_vel` moves the legs only when `state == STATE_WALK`. In other states it is ignored.
- On a fault the robot goes to `STATE_ERROR`. To leave it, ask `MODE_CLEAR`. The stop reason stays in `last_stop_code` and `last_stop_detail`.
- `MODE_DAMPING` is a soft stop. It does not replace the physical E-stop.

## Inside the AI layer

Chungmin and Tuan fill this in. For now it only has what is in `docs/ARCHITECTURE.md` sections 3 and 5.

| Name | Kind · type | Rate | From | To | Note |
|---|---|---|---|---|---|
| `/odom` | topic · `nav_msgs/Odometry` | TBD | LiDAR-inertial odometry | Nav2, TP app (speed) | Also publishes TF `odom → base_link` |
| `map → odom` | TF | TBD | SLAM, localization | Nav2 | |
| `/cmd_vel_teleop` | topic · `geometry_msgs/Twist` | per command | TP app (rosbridge) | `twist_mux` | |
| Nav2 velocity output | topic · `geometry_msgs/Twist` | TBD | Nav2 | `twist_mux` | Name TBD |
| Person following velocity output | topic · TBD | TBD | Following Server | `twist_mux` | Name TBD |
| Gesture stop lock | topic · TBD | TBD | gesture recognition | `twist_mux` | Name and type TBD (ARCHITECTURE section 8, item 8) |
| VLN goal | action or topic · TBD | per request | VLN | Nav2 | |
| Camera image | topic · `sensor_msgs/Image` | TBD | RealSense driver | person tracking, gesture, VLN | Name TBD |
| Point cloud | topic · `sensor_msgs/PointCloud2` | TBD | Livox driver | SLAM | Name TBD |

`twist_mux` priority: TP app > navigation (Nav2, person following). Gesture stop locks the output.
