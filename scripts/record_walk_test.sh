#!/usr/bin/env bash
# Usage: record_walk_test.sh [note]   -> bags/walk_test/<policy>_<date>_<time>[_<note>] (MCAP). Ctrl-C stops.
# Records one real walking run for scripts/walk_test_report.py.
set -eo pipefail
source "$(dirname "$0")/env.sh"
# The policy the controller really loaded, never typed by hand: a mislabeled bag would ruin the comparison.
spec="$(timeout 15 ros2 param get --hide-type /quad_controller policy.spec_file 2>&1)" || true
if [[ ! "$spec" =~ /moe_([A-Za-z0-9_]+)\.yaml$ ]]; then
    echo "Cannot read the policy of /quad_controller. Is the controller running? Got: ${spec:-nothing}" >&2
    exit 1
fi
policy="${BASH_REMATCH[1]}"
note="${1//[^[:alnum:]_.-]/_}"   # part of a folder name
out="$WS/bags/walk_test/${policy}_$(date +%Y%m%d_%H%M%S)${note:+_$note}"
mkdir -p "$WS/bags/walk_test"
echo "policy: $policy"
echo "output: $out"
# zstd_fast: the 12-26 run was 110 MB a minute raw (74 % /dynamic_joint_states at 500 Hz) and compresses about 9x.
exec taskset -c "$SLAM_CPUS" ros2 bag record -s mcap --storage-preset-profile zstd_fast -o "$out" \
    /cmd_vel /quad_state /quad_debug /joint_states /dynamic_joint_states /imu/data /odom /diagnostics /battery_state
