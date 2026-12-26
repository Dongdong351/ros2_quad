"""Battery voltage from the power board on can6 -> /battery_state. Receive-only (scripts/battery_state_node.py)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("interface", default_value="can6"),
        Node(package="quad_power_bridge", executable="battery_state_node.py", name="battery_state", output="screen",
             parameters=[{"interface": LaunchConfiguration("interface")}]),
    ])
