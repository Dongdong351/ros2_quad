#!/usr/bin/env bash
# Usage: run_localization.sh <map_dir|map.ply> [lidar_height_m]
# Localize on a saved 3D map (no new mapping): Livox driver + URDF TF, GLIM as odometry only, and
# lidar_localization_ros2 (src/external, quad.repos) searching/tracking the robot in the map.
# TF: map -(localizer)-> glim_map -(GLIM)-> odom -(GLIM)-> base_link.  Ctrl+C stops everything.
set -eo pipefail
map="${1:?usage: $0 <map_dir|map.ply> [lidar_height_m]}"
[[ -d "$map" ]] && map="${map%/}/map.ply"
[[ -f "$map" ]] || { echo "no map file: $map" >&2; exit 1; }
height="${2:-0.45}"   # LiDAR height above the floor when starting: about 0.45 standing, 0.13 lying

source "$(dirname "$0")/env.sh"

# Same GLIM config as mapping, with mapping off (odometry only) and its "map" frame renamed so the
# localizer can own the real map frame.
tmp="$(mktemp -d)"
cp -r "$WS/src/quad_slam/config/glim/." "$tmp/"
sed -i -E 's/"enable_(local|global)_mapping": true/"enable_\1_mapping": false/; s/"map_frame_id": "map"/"map_frame_id": "glim_map"/' "$tmp/config_ros.json"
if grep -q '_mapping": true' "$tmp/config_ros.json" || ! grep -q '"map_frame_id": "glim_map"' "$tmp/config_ros.json"; then
    echo "could not switch the GLIM config to odometry-only; check config_ros.json" >&2; exit 1
fi

pids=()
cleanup() { kill -INT "${pids[@]}" 2>/dev/null || true; wait 2>/dev/null || true; rm -rf "$tmp"; }
trap cleanup EXIT

# Next to bringup.launch.py the LiDAR driver and robot_state_publisher already run: start only what is missing.
sensor_args=()
pgrep -f livox_ros_driver2_node >/dev/null && sensor_args+=(start_driver:=false)
pgrep -f robot_state_publisher >/dev/null && sensor_args+=(start_description:=false)
taskset -c "$SLAM_CPUS" ros2 launch quad_slam sensors.launch.py "${sensor_args[@]}" > "$tmp/sensors.log" 2>&1 &
pids+=($!)
sleep 8   # driver up before GLIM starts its 3 s IMU initialization (keep the robot still)
LD_LIBRARY_PATH="$GLIM_LIB_PATH:$LD_LIBRARY_PATH" OMP_NUM_THREADS=3 taskset -c "$SLAM_CPUS" \
    ros2 run glim_ros glim_rosnode --ros-args -r __node:=glim_ros \
    -p config_path:="$tmp" -p dump_path:="$tmp/dump" > "$tmp/glim.log" 2>&1 &
pids+=($!)
# /odom for Nav2 (scripts/run_nav2.sh), same bridge as mapping.
taskset -c "$SLAM_CPUS" ros2 run quad_slam odom_bridge --ros-args -r __node:=odom_bridge \
    -r glim_odom:=/glim_ros/odom -r odom:=/odom > "$tmp/odom_bridge.log" 2>&1 &
pids+=($!)
sleep 8

cd "$tmp"
# The --global-* options are the package's settings for a LiDAR mounted near obstacle height.
# Score gate: a search candidate scores 1 - fitness/gate and must reach 0.6 at start, 0.15 in later recovery. The
# default gate 6.0 lets nearly anything pass; 0.2 rejects fitness above 0.08 at start and 0.17 in recovery.
# Map office_1222, 2026-12-22..23: correct matches had fitness 0.009-0.03; a look-alike place 16 m away had 0.27-0.6
# and was accepted (12-23 21:39, two queries in a row agreed on it).
# shortcut: 0.2 comes from five starts on one map, re-check on a new site.
# No saved pose: its check has its own threshold (6.0) that quickstart.py does not expose, and that wrong pose was
# restored three times in a row. So every start is a global search.
# 12 attempts, about 35 s (estimate, 3 s each; default 6): on 2026-12-26 09:27 a start failed although the gate worked:
# only the last of six queries had the right place among its 32 candidates (fitness 0.027; the others' best, 4.4-11.6, were
# refused), and a start needs two agreeing answers (2 of the last 5). The gate, not this count, keeps a wrong place out.
# 64 candidates (2026-12-26): a scan with under 512 band points (nearly every search on this robot) already gets at
# least 32 (SPARSE_BAND_MAX_CANDIDATES), so 16 and 32 are the same. The coarse 2D score barely separates places here (60%
# of the room's known cells are occupied): on 12-26 the right place was missing from 16 of 18 queries, and it scored
# 0.951-0.958 in several others, near the cutoff. NDT separates clearly and the gate refuses bad fits: more costs time.
# shortcut: 64 only widens the net, the real fix is a walls-only occupancy grid.
taskset -c "$SLAM_CPUS" ros2 run lidar_localization_ros2 quickstart.py --map "$map" \
    --profile mid360 --no-rviz --cloud-topic /livox/lidar --imu-topic /livox/imu \
    --lidar-frame livox_frame --imu-frame livox_imu --base-frame base_link --odom-frame glim_map \
    --odom-tf-prediction --no-publish-lidar-tf --sensor-height "$height" \
    --occupancy-inflate-radius-m 0.2 --global-z-min 0.0 --global-max-scan-points 1024 \
    --global-max-candidates 64 --refine-global-candidates \
    --global-registration-score-gate 0.2 --no-restore-saved-pose --max-global-attempts 12
