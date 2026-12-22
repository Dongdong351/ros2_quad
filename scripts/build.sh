#!/usr/bin/env bash
# Build the yuil_dog packages on the SLAM CPUs only, so compilation never competes with RT control (CPU 1-4).
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$WS"
exec taskset -c "$SLAM_CPUS" colcon build --parallel-workers 1 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
