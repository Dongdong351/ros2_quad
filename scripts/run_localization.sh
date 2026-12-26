#!/usr/bin/env bash
# Usage: run_localization.sh <map_dir|map.ply> [lidar_height_m]
# Localize on a saved 3D map (no new mapping): Livox driver + URDF TF, GLIM as odometry only, and
# lidar_localization_ros2 (src/external, quad.repos) searching/tracking the robot in the map.
# TF: map -(localizer)-> glim_map -(GLIM)-> odom -(GLIM)-> base_link.  Ctrl+C stops everything.
set -eo pipefail
map="${1:?usage: $0 <map_dir|map.ply> [lidar_height_m]}"
[[ -d "$map" ]] && map="${map%/}/map.ply"
[[ -f "$map" ]] || { echo "no map file: $map" >&2; exit 1; }
map="$(realpath "$map")"   # the localizer is started from another directory
height="${2:-0.45}"   # LiDAR height above the floor when starting: about 0.45 standing, 0.13 lying

source "$(dirname "$0")/env.sh"

# Walls-only grid for the start search, next to the map: made on first use and when the map changed (under 1 s).
if search="$(taskset -c "$SLAM_CPUS" python3 "$WS/scripts/make_search_grid.py" "$map" --lidar-height "$height")"; then
    read -r z_min z_max grid <<< "$search"
    search_args=(--occupancy-map "$grid" --global-z-min "$z_min" --global-z-max "$z_max"
        --global-sparse-band-min-points 0 --global-max-candidates 16)
    echo "start search: walls grid $grid, scan band $z_min..$z_max m from base_link"
else
    search_args=(--occupancy-inflate-radius-m 0.2 --global-z-min 0.0 --global-max-candidates 64)
    echo "WARNING: no walls grid (reason above). Using the package's automatic grid: the start search finds the robot less often." >&2
fi
if awk -v h="$height" 'BEGIN { exit !(h < 0.3) }'; then
    echo "WARNING: starting with the robot lying down is not tested with this search. If it finds nothing, stand up and start again." >&2
fi

# Same GLIM config as mapping, with mapping off (odometry only) and its "map" frame renamed so the
# localizer can own the real map frame.
tmp="$(mktemp -d)"
cp -r "$WS/src/quad_slam/config/glim/." "$tmp/"
sed -i -E 's/"enable_(local|global)_mapping": true/"enable_\1_mapping": false/; s/"map_frame_id": "map"/"map_frame_id": "glim_map"/' "$tmp/config_ros.json"
if grep -q '_mapping": true' "$tmp/config_ros.json" || ! grep -q '"map_frame_id": "glim_map"' "$tmp/config_ros.json"; then
    echo "could not switch the GLIM config to odometry-only; check config_ros.json" >&2; exit 1
fi
# Localization mode only (mapping keeps 10000): fewer points per scan. Offline replay 2026-12-26: GLIM CPU -15%, pose
# within 0.4 cm (95%) of the 10000-point result.
sed -i 's/"random_downsample_target": 10000/"random_downsample_target": 7000/' "$tmp/config_preprocess.json"
if ! grep -q '"random_downsample_target": 7000' "$tmp/config_preprocess.json"; then
    echo "WARNING: could not lower GLIM's points per scan; check config_preprocess.json. Continuing with more CPU load." >&2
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
# That was with the automatic grid; the walls grid below should need far fewer.
# Walls grid (2026-12-26, offline on one bag; not checked on the robot): make_search_grid.py marks only cells with map
# points from 1.5 m above the floor up to 3.5 m, or up to 0.5 m below a lower ceiling, and --global-z-min/-max take the
# same band from the scan (relative to base_link). It refuses a map where that band is mostly occupied.
# The package's automatic grid measures heights from each cell's lowest point, so roof-only cells became obstacles: 73%
# of its occupied cells here had no point below 3.5 m, and nearly every place fitted. Same 16 scans, automatic grid with
# 64 candidates -> walls grid with 16: right place among the candidates 9 -> 16, right answer after NDT 9 -> 16, 2.3 -> 0.7 s
# per query. The 2D score alone put the right place first in 41 of 41 scans.
# --global-sparse-band-min-points 0 is needed: below 512 band points (always here) the package would start the band at 0.
# shortcut: one map, one bag, one day. Tall movable things and glass are still in the grid, and starts in other parts of
# the building are untested. Re-check with a new map (look at search_grid/search_grid.png).
# localization_quickstart.py (2026-12-26, not checked on the robot): the package's quickstart.py with our acceptance
# rule (80% of the scan's points within 0.5 m of the map) and re-localization trigger. quickstart.py writes its parameter
# file anew on every start and has no flag for them.
# For the operator: a wrong pose is now refused. The status shows "Weak: poor match", then "Odometry only: check pose".
# After about 15 s the localizer asks for a new search; the pose is reset once two searches agree, about 30-35 s in all
# (estimate, longer when the CPU is busy). After 12 failed attempts it gives up: set the pose by hand in the map viewer.
# --global-search-nice 19: a search gives way to GLIM and the localizer on the shared SLAM cores.
taskset -c "$SLAM_CPUS" python3 "$WS/scripts/localization_quickstart.py" --map "$map" \
    --profile mid360 --no-rviz --cloud-topic /livox/lidar --imu-topic /livox/imu \
    --lidar-frame livox_frame --imu-frame livox_imu --base-frame base_link --odom-frame glim_map \
    --odom-tf-prediction --no-publish-lidar-tf --sensor-height "$height" \
    "${search_args[@]}" --global-max-scan-points 1024 --refine-global-candidates \
    --global-registration-score-gate 0.2 --no-restore-saved-pose --max-global-attempts 12 \
    --global-search-nice 19
