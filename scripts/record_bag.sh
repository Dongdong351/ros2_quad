#!/usr/bin/env bash
# Usage: record_bag.sh [name] [extra topics...]   -> bags/<name> (MCAP). Records raw sensor input for replay.
set -eo pipefail
source "$(dirname "$0")/env.sh"
name="${1:-sensors_$(date +%Y%m%d_%H%M%S)}"; shift || true
exec taskset -c "$SLAM_CPUS" ros2 bag record -s mcap -o "$WS/bags/$name" \
    /livox/lidar /livox/imu /tf_static "$@"
