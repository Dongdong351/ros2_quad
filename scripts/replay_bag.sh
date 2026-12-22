#!/usr/bin/env bash
# Usage: replay_bag.sh <bag_dir> [rate] [launch args...]
# Plays only /livox/lidar and /livox/imu (TF comes from our robot_state_publisher, not the bag) into the
# full mapping pipeline without the Livox driver, then stops GLIM so it writes its dump.
set -eo pipefail
set -m   # job control: otherwise bash starts the background launch with SIGINT ignored
source "$(dirname "$0")/env.sh"
bag="$(realpath "$1")"; rate="${2:-1.0}"; shift 2 || shift $#
ros2 launch quad_slam mapping.launch.py start_driver:=false use_sim_time:=true \
    cpus:="$SLAM_CPUS" glim_lib_path:="$GLIM_LIB_PATH" map_name:="replay_$(basename "$bag")_$(date +%H%M%S)" "$@" &
launch_pid=$!
trap 'kill -INT $launch_pid 2>/dev/null; wait $launch_pid || true' EXIT
sleep 5
taskset -c "$SLAM_CPUS" ros2 bag play "$bag" --clock --rate "$rate" --topics /livox/lidar /livox/imu
sleep 3   # let GLIM drain its queues before shutdown
