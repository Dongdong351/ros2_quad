# Analysis tools

Tools to look at a recorded navigation run or a saved map. They do not talk to the robot. They do not change the recording or the map.

They are rough tools, made quickly on 2026-12-29 during robot tests.

## Record a run

Start Nav2 first. Then run this in another terminal. Stop with Ctrl+C.

```bash
cd ~/ros2_quad && source scripts/env.sh
taskset -c 0,4 ros2 bag record -s mcap -o ~/quad_logs/<folder>/nav_run_$(date +%H%M%S) \
  /rosout /alignment_status /localization/pose_with_covariance /cmd_vel_nav /quad_cmd_vel_nav_raw \
  /localization_safety_gate/allowed /quad_state /battery_state /nav/depth_obstacle_points /nav/obstacle_points \
  /plan /diagnostics /tf /tf_static /odom
```

## Tools

Run them in this order, for example `taskset -c 0,4 python3 scripts/analysis/nav_report.py <bag_dir>`.

| Order | Tool | What it tells you |
|---|---|---|
| 1 | `nav_report.py <bag_dir>` | Goals, warnings by kind, safety gate, localization quality. **Run it first**: it writes `summary.pkl` into the bag folder and the tools below read it |
| 2 | `wobble.py <bag_dir>` | Left-right wobble, turns in place, how much the plan changes |
| 2 | `spins.py <bag_dir>` | The cause of each turn in place |
| 2 | `front.py <bag_dir> [HH:MM:SS HH:MM:SS]` | At "collision ahead" warnings: were the points in front from the LiDAR or from the depth camera |
| 2 | `lookahead_sim.py <bag_dir>` | Estimate of the turn command for other lookahead distances |
| any | `map_check.py <map_dir> <out_dir>` | Checks a saved 3D map before driving. Writes a picture. Needs no bag |
| - | `rawbag.py` | Not run directly. The other tools use it to read the bag |

## Limits

| Limit | Detail |
|---|---|
| Fixed values in the code | Speed, lookahead, angles and distances come from the runs of 2026-12-29 (0.40 m/s). `nav2.yaml` has changed since. Each script lists its values at the top |
| MCAP only, not compressed | `rawbag.py` cannot read compressed bags. It can read a file cut off by a power loss |
| One file per bag | `rawbag.py` reads only the first `.mcap` file in the folder. It loads the whole file into memory |
| Needs a real run | A bag without poses, Nav2 commands or plans can stop a tool with an error. `front.py` also fails if the run had no "collision ahead" warning |
| `nan` in `spins.py` | The goal was sent before the recording started. Start the recording before you send the goal |
| Uses the Jetson CPU | Keep `taskset -c 0,4`. Better: run them when the robot is off |
