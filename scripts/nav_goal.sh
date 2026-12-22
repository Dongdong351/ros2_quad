#!/usr/bin/env bash
# Send one Nav2 goal relative to where the robot is now.  Usage: nav_goal.sh <forward m> [left m] [turn deg]
#   nav_goal.sh 2        2 m straight ahead        nav_goal.sh 1.5 -1 90   1.5 m ahead, 1 m right, facing left
#   nav_goal.sh cancel   cancel the running goal (the robot stops)
set -eo pipefail
source "$(dirname "$0")/env.sh"
if [[ "${1:-}" == "cancel" ]]; then
    exec ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
fi
[[ $# -ge 1 ]] || { sed -n 2,4p "$0"; exit 1; }
read -r qz qw < <(python3 -c "import math,sys; a=math.radians(float(sys.argv[1]))/2; print(math.sin(a), math.cos(a))" "${3:-0}")
# frame base_link with stamp 0: Nav2 converts it to the map frame with the latest transform.
exec ros2 action send_goal --feedback /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: base_link}, pose: {position: {x: $1, y: ${2:-0}}, orientation: {z: $qz, w: $qw}}}}"
