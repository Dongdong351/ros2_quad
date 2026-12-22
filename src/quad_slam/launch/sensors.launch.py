"""Livox Mid-360S driver (PointCloud2 with per-point timestamps + built-in IMU) and robot_state_publisher.

Driver parameters follow chung/jetson_slam/real.launch.py. Set start_driver:=false when a driver is
already running (one driver per sensor: a second one would fight over the UDP ports).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("start_driver", default_value="true"),
        DeclareLaunchArgument("start_description", default_value="true"),
        DeclareLaunchArgument("cpus", default_value="5-7"),
        DeclareLaunchArgument("lidar_config", default_value=PathJoinSubstitution(
            [FindPackageShare("quad_slam"), "config", "livox", "MID360s_config.json"])),
        Node(
            package="livox_ros_driver2", executable="livox_ros_driver2_node", name="livox_lidar_publisher",
            output="screen", condition=IfCondition(cfg("start_driver")),
            prefix=["taskset -c ", cfg("cpus"), " "],
            parameters=[{
                "xfer_format": 0,        # PointCloud2 PointXYZRTLT: keeps per-point 'timestamp' (float64 ns)
                "multi_topic": 0, "data_src": 0, "publish_freq": 10.0, "output_data_type": 0,
                "frame_id": "livox_frame",
                "user_config_path": ParameterValue(cfg("lidar_config"), value_type=str),
            }],
        ),
        # Only for SLAM without the robot launch: robot.launch.py already runs robot_state_publisher on the same
        # URDF, and two of them would publish two /robot_description (start_description:=false then).
        Node(
            package="robot_state_publisher", executable="robot_state_publisher", output="screen",
            condition=IfCondition(cfg("start_description")),
            prefix=["taskset -c ", cfg("cpus"), " "],
            parameters=[{"robot_description": ParameterValue(Command(["xacro ", PathJoinSubstitution(
                [FindPackageShare("quad_description"), "urdf", "quad.urdf.xacro"])]), value_type=str)}],
        ),
    ])
