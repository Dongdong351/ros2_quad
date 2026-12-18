"""quad robot on mock_components/GenericSystem. Source <repo>/wsl_env.sh first on WSL."""
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_description = ParameterValue(
        Command([
            "xacro ",
            PathJoinSubstitution([FindPackageShare("quad_description"), "urdf", "quad.urdf.xacro"]),
            " hardware:=mock",
        ]),
        value_type=str,
    )
    controllers = PathJoinSubstitution([FindPackageShare("quad_bringup"), "config", "controllers.yaml"])
    quad_core = PathJoinSubstitution([FindPackageShare("quad_bringup"), "config", "quad_core.yaml"])

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="both",
        ),
        # Reads robot_description from the /robot_description topic.
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[controllers],
            output="both",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster"],
            output="both",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "imu_sensor_broadcaster",
                "--controller-ros-args", "-r /imu_sensor_broadcaster/imu:=/imu/data",
            ],
            output="both",
        ),
        # Real-robot defaults: command_prefix "", has_motor_status true.
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["quad_controller", "--param-file", quad_core],
            output="both",
        ),
    ])
