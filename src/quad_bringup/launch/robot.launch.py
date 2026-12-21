"""quad robot on the real hardware (quad_hardware/QuadSystem). First steps only: joint_state_broadcaster.

ros2 launch quad_bringup robot.launch.py [hardware_state:=inactive|active]
    [bus_fl:=can2 bus_fr:=can3 bus_rl:=can4 bus_rr:=can5 imu_device:=/dev/iahrs]

hardware_state:=inactive (default) runs the start-up checks and leaves the motors off.
Turn them on:  ros2 control set_hardware_component_state quad active
Turn them off: ros2 control set_hardware_component_state quad inactive
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

BUSES = {"bus_fl": "can2", "bus_fr": "can3", "bus_rl": "can4", "bus_rr": "can5"}  # docs/HARDWARE.md


def control_node(context):
    state = LaunchConfiguration("hardware_state").perform(context)
    if state not in ("inactive", "active"):
        raise ValueError(f"hardware_state must be inactive or active: {state!r}")
    controllers = PathJoinSubstitution([FindPackageShare("quad_bringup"), "config", "controllers.yaml"])
    robot = PathJoinSubstitution([FindPackageShare("quad_bringup"), "config", "robot.yaml"])
    parameters = [controllers, robot]
    if state == "inactive":
        # Configure (start-up checks) but do not activate: activation enables the 12 motors.
        parameters.append({"hardware_components_initial_state.inactive": ["quad"]})
    # Reads robot_description from the /robot_description topic.
    return [Node(package="controller_manager", executable="ros2_control_node", parameters=parameters, output="both")]


def generate_launch_description():
    xacro_args = [" hardware:=real"]
    for name in [*BUSES, "imu_device"]:
        xacro_args += [f" {name}:=", LaunchConfiguration(name)]
    robot_description = ParameterValue(
        Command([
            "xacro ",
            PathJoinSubstitution([FindPackageShare("quad_description"), "urdf", "quad.urdf.xacro"]),
            *xacro_args,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description="SocketCAN interface of this leg")
          for name, default in BUSES.items()],
        DeclareLaunchArgument("imu_device", default_value="/dev/iahrs", description="IMU serial device"),
        DeclareLaunchArgument("hardware_state", default_value="inactive",
                              description="inactive: start-up checks only, motors off. active: enable the motors"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="both",
        ),
        OpaqueFunction(function=control_node),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster"],
            output="both",
        ),
    ])
