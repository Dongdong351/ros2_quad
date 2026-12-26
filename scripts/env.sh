# Common environment for ros2_quad scripts. Source it; do not execute.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LIVOX_PREFIX="${LIVOX_PREFIX:-$HOME/robot_ws/install/livox_ros_driver2}"
# ~/.bashrc sources all of ~/robot_ws (an older rtabmap SLAM). Keep only its Livox driver.
# Drop robot_ws from the environment. The Livox driver is built here (quad.repos, scripts/fetch_external.sh);
# the old ~/robot_ws build is used only while this workspace has none.
_yuil_strip() { printf '%s' "$1" | tr ':' '\n' | grep -v -e '/robot_ws/install' -e '^$' | paste -sd: ; }
for _v in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH COLCON_PREFIX_PATH; do
    export "$_v=$(_yuil_strip "${!_v:-}")"
done
set +u
source /opt/ros/jazzy/setup.bash
[[ -d "$WS/install/livox_ros_driver2" ]] || source "$LIVOX_PREFIX/share/livox_ros_driver2/local_setup.bash"
GLIM_LIB_PATH=/usr/local/lib   # koide3 PPA puts GTSAM 4.3 / gtsam_points here
if [[ -n "${GLIM_PREFIX:-}" ]]; then
    # Optional no-sudo evaluation: GLIM .debs unpacked with `dpkg -x <deb> $GLIM_PREFIX` (see docs/DEPENDENCIES.md).
    export AMENT_PREFIX_PATH="$GLIM_PREFIX/opt/ros/jazzy:$AMENT_PREFIX_PATH"
    export LD_LIBRARY_PATH="$GLIM_PREFIX/opt/ros/jazzy/lib:$LD_LIBRARY_PATH"
    GLIM_LIB_PATH="$GLIM_PREFIX/usr/local/lib:$GLIM_PREFIX/usr/lib/aarch64-linux-gnu"
fi
if [[ -f "$WS/install/local_setup.bash" ]]; then source "$WS/install/local_setup.bash"; fi
# Same DDS domain as the controller, camera and TP app (7): Nav2 and the controller must see each other.
# robot.launch.py owns robot_state_publisher; start the SLAM with start_description:=false next to it.
export ROS_DOMAIN_ID="${SLAM_ROS_DOMAIN_ID:-7}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${SLAM_DISCOVERY_RANGE:-SUBNET}"   # SUBNET: external RViz PC can join
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_NAMESPACE ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
SLAM_CPUS="${SLAM_CPUS:-5-7}"
# Nav2 and the map viewer (light, bursty) may also use general core 4. GLIM and the localizer (heavy threads) stay on SLAM_CPUS so they cannot crowd the control process's non-real-time threads and can_watchdog, which run on the general cores at normal priority.
NAV_CPUS="${NAV_CPUS:-4-7}"
