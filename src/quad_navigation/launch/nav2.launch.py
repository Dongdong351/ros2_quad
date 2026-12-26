"""Nav2 on the running GLIM SLAM (start mapping first: scripts/run_mapping.sh).

Velocity goes out on /cmd_vel_nav. twist_mux (quad_bringup tp_bridge.launch.py) passes it to /cmd_vel at a lower
priority than the TP app, so the TP app always wins. Without tp_bridge running, Nav2 cannot move the robot.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    config = lambda name: PathJoinSubstitution([FindPackageShare("quad_navigation"), "config", name])  # noqa: E731
    sim = {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}
    # depth:=false drops the depth source from both costmaps: its expected_update_rate would keep Nav2 stopped
    params = RewrittenYaml(config("nav2.yaml"), {
        "observation_sources": IfElseSubstitution(LaunchConfiguration("depth"), "scan depth", "scan")})
    nav2 = lambda package, executable, extra=None: Node(  # noqa: E731
        package=package, executable=executable, output="screen",
        parameters=[params, sim, extra or {}], remappings=[("cmd_vel", "/cmd_vel_nav")])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("depth", default_value="true", description="RealSense depth as a second obstacle source"),
        DeclareLaunchArgument("map_changes", default_value="false",
                              description="report differences from the saved map (detection only, no effect on Nav2)"),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("quad_navigation"), "launch", "depth_obstacles.launch.py"]),
            condition=IfCondition(LaunchConfiguration("depth"))),
        Node(package="quad_navigation", executable="grid_map_node.py", output="screen", parameters=[sim]),
        Node(package="quad_navigation", executable="map_change_node.py", output="screen", parameters=[sim],
             condition=IfCondition(LaunchConfiguration("map_changes"))),
        nav2("nav2_controller", "controller_server"),
        nav2("nav2_planner", "planner_server"),
        nav2("nav2_behaviors", "behavior_server"),
        nav2("nav2_bt_navigator", "bt_navigator", {
            "default_nav_to_pose_bt_xml": config("navigate_no_blind_moves.xml"),
            "default_nav_through_poses_bt_xml": config("navigate_no_blind_moves.xml")}),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen", parameters=[config("nav2.yaml"), sim]),
    ])
