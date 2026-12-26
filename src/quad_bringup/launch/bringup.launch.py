"""Base bringup of the real robot in one launch: motors and controller, TP bridge, camera, LiDAR driver, battery
voltage, dashboard.

  ros2 launch quad_bringup bringup.launch.py                # motors on, controller, sensors
  ros2 launch quad_bringup bringup.launch.py motors:=false  # start-up checks only, motors stay off

Parts can be left out: tp:=false camera:=false lidar:=false power:=false dashboard:=false. Arguments of robot.launch.py
(bus_fl:=..., imu_device:=...) pass through. SLAM and Nav2 are not started here: scripts/run_mapping.sh or
scripts/run_localization.sh, then scripts/run_nav2.sh (docs/slam/README.md). Same rules as robot.launch.py
(README 10.1): ssh terminal, foreground.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = LaunchConfiguration
    launch_file = lambda package, name: PathJoinSubstitution([FindPackageShare(package), "launch", name])  # noqa: E731
    return LaunchDescription([
        DeclareLaunchArgument("motors", default_value="true", choices=["true", "false"],
                              description="true: enable the 12 motors and start quad_controller. false: checks only"),
        DeclareLaunchArgument("tp", default_value="true", description="rosbridge and twist_mux (tp_bridge.launch.py)"),
        DeclareLaunchArgument("camera", default_value="true", description="RealSense and its compressed relay"),
        DeclareLaunchArgument("lidar", default_value="true", description="Livox driver (/livox/lidar, /livox/imu)"),
        DeclareLaunchArgument("power", default_value="true",
                              description="Battery voltage on /battery_state (reads the power board on can6 every 5 s)"),
        DeclareLaunchArgument("dashboard", default_value="true",
                              description="Serve the test dashboard on port 8080 (it talks to rosbridge: needs tp)"),
        # dashboard/ is not a ROS package, so it is found by path. Build it first: dashboard/README.md.
        DeclareLaunchArgument("dashboard_dir", default_value=os.path.expanduser("~/ros2_quad/dashboard/dist")),
        IncludeLaunchDescription(launch_file("quad_bringup", "robot.launch.py"), launch_arguments={
            "hardware_state": PythonExpression(["'active' if '", cfg("motors"), "' == 'true' else 'inactive'"]),
            "controller": cfg("motors")}.items()),
        IncludeLaunchDescription(launch_file("quad_bringup", "tp_bridge.launch.py"), condition=IfCondition(cfg("tp"))),
        IncludeLaunchDescription(launch_file("quad_camera", "camera.launch.py"), condition=IfCondition(cfg("camera"))),
        # robot.launch.py already runs robot_state_publisher: the driver only, on the SLAM CPUs (sensors.launch.py).
        IncludeLaunchDescription(launch_file("quad_slam", "sensors.launch.py"), condition=IfCondition(cfg("lidar")),
                                 launch_arguments={"start_description": "false"}.items()),
        IncludeLaunchDescription(launch_file("quad_power_bridge", "power_bridge.launch.py"),
                                 condition=IfCondition(cfg("power"))),
        ExecuteProcess(cmd=["python3", "-m", "http.server", "8080", "--directory", cfg("dashboard_dir")],
                       condition=IfCondition(cfg("dashboard")), output="screen"),
    ])
