#!/usr/bin/env bash
# Usage: save_map.sh [map_dir]
# GLIM serializes its map only on shutdown. If glim_rosnode is running, it is stopped with SIGINT (same as
# Ctrl+C) and we wait for the dump. Then the dump is exported to map.ply next to it.
set -eo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
pid="$(pgrep -u "$USER" -f 'lib/glim_ros/glim_rosnode' | head -1 || true)"
if [[ -n "$pid" ]]; then
    echo "stopping glim_rosnode (pid $pid); waiting for map serialization..."
    kill -INT "$pid"
    while kill -0 "$pid" 2>/dev/null; do sleep 1; done
fi
map_dir="${1:-$(ls -dt "$WS"/maps/3d/*/ 2>/dev/null | head -1)}"
[[ -d "$map_dir/glim_dump" ]] || { echo "no glim_dump in '$map_dir'" >&2; exit 1; }
python3 -I "$WS/scripts/export_map.py" "$map_dir/glim_dump" "$map_dir/map.ply"
