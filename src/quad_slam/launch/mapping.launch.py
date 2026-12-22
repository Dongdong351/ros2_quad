"""Full 3D mapping bringup: Livox driver + robot_state_publisher + GLIM (CPU) + /odom bridge (+ optional RViz)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = LaunchConfiguration
    slam_launch = lambda f: PathJoinSubstitution([FindPackageShare("quad_slam"), "launch", f])  # noqa: E731
    args = [
        DeclareLaunchArgument("start_driver", default_value="true", description="false if a Livox driver already runs"),
        DeclareLaunchArgument("start_description", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false", description="Onboard RViz (prefer an external PC)"),
        DeclareLaunchArgument("cpus", default_value="5-7"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
    ]
    passthrough = {"cpus": cfg("cpus")}
    return LaunchDescription(args + [
        IncludeLaunchDescription(slam_launch("sensors.launch.py"), launch_arguments={
            **passthrough, "start_driver": cfg("start_driver"), "start_description": cfg("start_description")}.items()),
        # maps_dir / map_name / glim_lib_path are forwarded automatically when given on the command line.
        IncludeLaunchDescription(slam_launch("slam.launch.py"), launch_arguments={
            **passthrough, "use_sim_time": cfg("use_sim_time")}.items()),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
             arguments=["-d", PathJoinSubstitution([FindPackageShare("quad_slam"), "config", "mapping.rviz"])],
             parameters=[{"use_sim_time": cfg("use_sim_time")}],
             condition=IfCondition(cfg("rviz"))),
    ])
