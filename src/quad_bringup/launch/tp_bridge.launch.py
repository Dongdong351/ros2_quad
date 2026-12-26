"""TP app link: rosbridge (WebSocket) + twist_mux. Start after robot.launch.py (README 10.7)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    twist_mux_config = PathJoinSubstitution([FindPackageShare("quad_bringup"), "config", "twist_mux.yaml"])

    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="9090", description="rosbridge WebSocket port"),
        # The Wi-Fi link is a trust boundary: a client reaches only these names (docs/INTERFACES.md).
        # Format "['a', 'b']" is what rosbridge_server 2.7.1 parses (parse_glob_string).
        # rosapi is not started; rosbridge itself adds '/rosapi/*' to services_glob, so those calls find no server.
        Node(
            package="rosbridge_server",
            executable="rosbridge_websocket",
            name="rosbridge_websocket",
            parameters=[{
                "port": LaunchConfiguration("port"),
                "topics_pub_glob": "['/cmd_vel_teleop']",
                "topics_sub_glob": "['/quad_state', '/battery_state', '/odom', '/cmd_vel', '/camera/color/image_raw/compressed']",
                # cancel_goal: STOP and manual driving cancel the Nav2 goal. Sending a goal stays blocked.
                "services_glob": "['/set_locomotion_mode', '/navigate_to_pose/_action/cancel_goal']",
                # "[]" would still let a client advertise any action (advertise_action skips an empty list),
                # so use a name that matches nothing.
                "actions_glob": "['/quad_tp_no_actions']",
            }],
            output="both",
        ),
        Node(
            package="twist_mux",
            executable="twist_mux",
            parameters=[twist_mux_config],
            remappings=[("cmd_vel_out", "/cmd_vel")],
            output="both",
        ),
    ])
