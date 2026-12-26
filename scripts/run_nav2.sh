#!/usr/bin/env bash
# Start Nav2 on the running SLAM (scripts/run_mapping.sh) or on saved-map localization
# (scripts/run_localization.sh); one of them must already be up. Extra args go to the launch file.
# Velocity goes to /cmd_vel_nav. The robot walks only when tp_bridge.launch.py (twist_mux) runs and the controller
# is in WALK; the TP app always overrides Nav2 (docs/INTERFACES.md).
# All Nav2 processes inherit NAV_CPUS (scripts/env.sh), so they never run on the RT control cores.
set -eo pipefail
source "$(dirname "$0")/env.sh"
# Nav2 gives up for good if the SLAM transforms are missing when it starts, so wait for SLAM output first.
echo "waiting for SLAM (/odom)..."
until timeout 5 ros2 topic echo /odom --once >/dev/null 2>&1; do
    echo "  no /odom yet: is run_mapping.sh or run_localization.sh running (same ROS domain)?"
done
# With saved-map localization a gate stops Nav2's velocity while localization is unhealthy. Mapping has no localizer, and
# the gate would hold the robot forever. run_localization.sh is matched too: /odom comes about 8 s before its localizer.
if [[ " $*" == *" safety_gate:="* ]]; then
    gate=false; echo "safety gate: as given on the command line"
elif pgrep -f 'lidar_localization_node|run_localization\.sh' >/dev/null; then
    gate=true; echo "safety gate: ON (saved-map localization is running). Nav2 is stopped while localization is unhealthy."
else
    gate=false; echo "safety gate: OFF (no saved-map localizer, mapping mode). A lost position does not stop Nav2."
fi
exec taskset -c "$NAV_CPUS" ros2 launch quad_navigation nav2.launch.py safety_gate:="$gate" "$@"
