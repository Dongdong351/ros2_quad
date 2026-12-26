#!/usr/bin/env bash
# Usage: map_viewer.sh [--bind 0.0.0.0] [--port 8768] [--goals] [--set-pose]
# Browser 3D viewer: saved maps/3d/*/map.ply and the running GLIM map (/map_3d). Runs on NAV_CPUS (env.sh).
set -eo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
source "$WS/scripts/env.sh"   # ROS for the live view (same domain as the SLAM)
# -P instead of -I: keeps the ROS PYTHONPATH but still never imports from the scripts directory.
exec taskset -c "$NAV_CPUS" python3 -P "$WS/scripts/map_viewer.py" "$@"
