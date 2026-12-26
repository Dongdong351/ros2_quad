"""Nav2 on the running GLIM SLAM (start mapping first: scripts/run_mapping.sh).

Velocity goes out on /cmd_vel_nav. twist_mux (quad_bringup tp_bridge.launch.py) passes it to /cmd_vel at a lower
priority than the TP app, so the TP app always wins. Without tp_bridge running, Nav2 cannot move the robot.
safety_gate:=true (scripts/run_nav2.sh sets it with saved-map localization): Nav2 publishes /quad_cmd_vel_nav_raw and
the localizer package's gate passes it to /cmd_vel_nav, or sends zero velocity while localization is unhealthy.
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
        "observation_sources": IfElseSubstitution(LaunchConfiguration("depth"), "scan depth", "scan"),
        "allow_unknown": LaunchConfiguration("allow_unknown")})  # only the planner has this key; becomes a YAML boolean
    cmd_vel = IfElseSubstitution(LaunchConfiguration("safety_gate"), "/quad_cmd_vel_nav_raw", "/cmd_vel_nav")
    nav2 = lambda package, executable, extra=None: Node(  # noqa: E731
        package=package, executable=executable, output="screen",
        parameters=[params, sim, extra or {}], remappings=[("cmd_vel", cmd_vel)])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("depth", default_value="true", description="RealSense depth as a second obstacle source"),
        DeclareLaunchArgument("allow_unknown", default_value="true",
                              description="the planner may cross unknown cells; false on a stage"),
        DeclareLaunchArgument("map_changes", default_value="false",
                              description="report differences from the saved map (detection only, no effect on Nav2)"),
        DeclareLaunchArgument("apply_map_changes", default_value="false",
                              description="put the reported differences into /map; needs map_changes:=true"),
        DeclareLaunchArgument("safety_gate", default_value="false",
                              description="stop Nav2's velocity while saved-map localization is unhealthy or absent"),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("quad_navigation"), "launch", "depth_obstacles.launch.py"]),
            condition=IfCondition(LaunchConfiguration("depth"))),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("lidar_localization_ros2"), "launch",
                                  "localization_safety_gate.launch.py"]),
            launch_arguments={"cmd_vel_in": "/quad_cmd_vel_nav_raw", "cmd_vel_out": "/cmd_vel_nav", "stamped": "false",
                              "use_sim_time": LaunchConfiguration("use_sim_time")}.items(),
            condition=IfCondition(LaunchConfiguration("safety_gate"))),
        Node(package="quad_navigation", executable="grid_map_node.py", output="screen", parameters=[
            sim, {"apply_map_changes": ParameterValue(LaunchConfiguration("apply_map_changes"), value_type=bool)}]),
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
