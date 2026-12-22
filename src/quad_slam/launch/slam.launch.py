"""GLIM (CPU only) + /odom bridge. Map dump is written to <maps_dir>/<map_name>/glim_dump on shutdown (Ctrl+C)."""
import datetime
import json
import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _setup(context):
    cfg = lambda name: context.launch_configurations[name]  # noqa: E731
    share = get_package_share_directory("quad_slam")
    config_dir = os.path.join(share, "config", "glim")
    map_dir = os.path.join(os.path.expanduser(cfg("maps_dir")), cfg("map_name"))
    if os.path.exists(os.path.join(map_dir, "glim_dump")):
        raise RuntimeError(f"{map_dir}/glim_dump already exists; choose another map_name")
    os.makedirs(map_dir, exist_ok=True)
    # Keep the exact configuration next to the map it produced.
    shutil.copytree(config_dir, os.path.join(map_dir, "glim_config"), dirs_exist_ok=True)
    with open(os.path.join(map_dir, "metadata.json"), "w") as f:
        json.dump({
            "created": datetime.datetime.now().astimezone().isoformat(),
            "host": os.uname().nodename,
            "glim_config": config_dir,
            "urdf": os.path.join(get_package_share_directory("quad_description"), "urdf", "quad.urdf.xacro"),
            "cpus": cfg("cpus"),
            "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", ""),
        }, f, indent=2)

    cpus = cfg("cpus")
    n_cpus = 0
    for part in cpus.split(","):  # "5-7" or "0,5-7"
        first, _, last = part.partition("-")
        n_cpus += int(last or first) - int(first) + 1
    sim = {"use_sim_time": cfg("use_sim_time").lower() == "true"}
    env_ld = ":".join(x for x in (cfg("glim_lib_path"), os.environ.get("LD_LIBRARY_PATH", "")) if x)
    return [
        Node(
            package="glim_ros", executable="glim_rosnode", name="glim_ros", output="screen",
            prefix=f"taskset -c {cpus}",
            parameters=[{"config_path": config_dir, "dump_path": os.path.join(map_dir, "glim_dump")}, sim],
            remappings=[("/glim_ros/map", "/map_3d")],
            # ros-jazzy-gtsam 4.2 (rtabmap) shares the soname libgtsam.so.4 with GLIM's GTSAM 4.3:
            # put GLIM's library dir first for this process only.
            additional_env={"LD_LIBRARY_PATH": env_ld, "OMP_NUM_THREADS": str(n_cpus)},
            sigterm_timeout="120",  # graph + submap serialization on shutdown
        ),
        Node(
            package="quad_slam", executable="odom_bridge", name="odom_bridge", output="screen",
            prefix=f"taskset -c {cpus}", parameters=[sim],
            remappings=[("glim_odom", "/glim_ros/odom"), ("odom", "/odom")],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("cpus", default_value="5-7", description="CPUs for SLAM (RT control uses 1-4)"),
        DeclareLaunchArgument("maps_dir", default_value="~/ros2_quad/maps/3d"),
        DeclareLaunchArgument("map_name", default_value=datetime.datetime.now().strftime("map_%Y%m%d_%H%M%S")),
        DeclareLaunchArgument("glim_lib_path", default_value="/usr/local/lib",
                              description="Directory with GLIM's libgtsam.so.4 (koide3 PPA installs to /usr/local/lib)"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_setup),
    ])
