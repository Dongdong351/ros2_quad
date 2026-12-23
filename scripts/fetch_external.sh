#!/usr/bin/env bash
# Clone the external source packages at the versions pinned in quad.repos into src/external/ (not committed).
# Run once after cloning this repo and again when quad.repos changes. Then build with scripts/build.sh.
set -eo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
vcs import --input "$WS/quad.repos" "$WS/src"
# livox_ros_driver2 has no package.xml in git: its own build.sh copies the ROS 2 files. Same two steps here.
L="$WS/src/external/livox_ros_driver2"
cp -f "$L/package_ROS2.xml" "$L/package.xml"
rm -rf "$L/launch" && cp -r "$L/launch_ROS2" "$L/launch"
echo "external packages are in $WS/src/external. Build: scripts/build.sh"
