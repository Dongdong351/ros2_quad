#!/usr/bin/env bash
# Start 3D mapping. Extra args go to the launch file, e.g. start_driver:=false rviz:=true map_name:=lab1
# Ctrl+C stops it; GLIM then writes maps/3d/<map_name>/glim_dump. Export a PLY with scripts/save_map.sh.
set -eo pipefail
source "$(dirname "$0")/env.sh"
# Next to bringup.launch.py the LiDAR driver and robot_state_publisher already run: do not start second ones.
pgrep -f livox_ros_driver2_node >/dev/null && set -- start_driver:=false "$@"
pgrep -f robot_state_publisher >/dev/null && set -- start_description:=false "$@"
exec ros2 launch quad_slam mapping.launch.py cpus:="$SLAM_CPUS" glim_lib_path:="$GLIM_LIB_PATH" "$@"
