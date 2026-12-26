"""Battery voltage from the power board on can6 -> /battery_state.

battery_state_node.py only listens. The board answers only to queries, so power_query_loop.sh runs the root tool pbread
every query_period seconds. It needs a password-free sudo rule (command.md section 8). query:=false: listen only.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix


def generate_launch_description():
    cfg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("interface", default_value="can6"),
        DeclareLaunchArgument("query", default_value="true", description="Query the board with pbread (sudo)"),
        DeclareLaunchArgument("query_period", default_value="5.0", description="Seconds between queries"),
        # Keep the symlink path: pbread refuses to query when it runs under its real name.
        DeclareLaunchArgument("pbread", default_value=os.path.expanduser("~/powerboard_logs/pbread")),
        Node(package="quad_power_bridge", executable="battery_state_node.py", name="battery_state", output="screen",
             parameters=[{"interface": cfg("interface")}]),
        ExecuteProcess(cmd=[PathJoinSubstitution([FindPackagePrefix("quad_power_bridge"), "lib", "quad_power_bridge",
                                                  "power_query_loop.sh"]), cfg("pbread"), cfg("query_period")],
                       name="power_query", output="screen", condition=IfCondition(cfg("query"))),
    ])
