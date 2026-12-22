#!/usr/bin/env bash
# Start Nav2 on the running SLAM (scripts/run_mapping.sh) or on saved-map localization
# (~/chung/lidarloc_ws/run_localization.sh); one of them must already be up. Extra args go to the launch file.
# Velocity goes to /cmd_vel_nav. The robot walks only when tp_bridge.launch.py (twist_mux) runs and the controller
# is in WALK; the TP app always overrides Nav2 (docs/INTERFACES.md).
# All Nav2 processes inherit the SLAM CPU set, so they never run on the RT control cores.
set -eo pipefail
source "$(dirname "$0")/env.sh"
# Nav2 gives up for good if the SLAM transforms are missing when it starts, so wait for SLAM output first.
echo "waiting for SLAM (/odom)..."
until timeout 5 ros2 topic echo /odom --once >/dev/null 2>&1; do
    echo "  no /odom yet: is run_mapping.sh or run_localization.sh running (same ROS domain)?"
done
exec taskset -c "$SLAM_CPUS" ros2 launch quad_navigation nav2.launch.py "$@"
