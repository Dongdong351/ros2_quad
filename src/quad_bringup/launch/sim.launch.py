"""quad robot in MuJoCo (mujoco_ros2_control), starting from keyframe `ready`. Source ros2/wsl_env.sh first on WSL.

ros2 launch quad_bringup sim.launch.py [headless:=true]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_description = ParameterValue(
        Command([
            "xacro ",
            PathJoinSubstitution([FindPackageShare("quad_description"), "urdf", "quad.urdf.xacro"]),
            " hardware:=mujoco headless:=", LaunchConfiguration("headless"),
        ]),
        value_type=str,
    )
    controllers = PathJoinSubstitution([FindPackageShare("quad_bringup"), "config", "controllers.yaml"])
    quad_core = PathJoinSubstitution([FindPackageShare("quad_bringup"), "config", "quad_core.yaml"])

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", description="Run MuJoCo without its window"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description, "use_sim_time": True}],
            output="both",
        ),
        # The MuJoCo variant of ros2_control_node (env-check.md Q6). Reads /robot_description; the controller manager
        # passes use_sim_time on to the controllers.
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            parameters=[controllers, {"use_sim_time": True}],
            output="both",
        ),
        # One spawner activates the controllers one by one in this order: mit_sim before quad_controller, which
        # writes mit_sim's references.
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "--controller", "joint_state_broadcaster",
                "--controller", "imu_sensor_broadcaster",
                "--controller-ros-args", "-r /imu_sensor_broadcaster/imu:=/imu/data",
                "--controller", "mit_sim",
                "--controller", "quad_controller", "--param-file", quad_core,
                # "=": a separate value starting with -p would be read as the spawner's own -p (--param-file).
                "--controller-ros-args=-p command_prefix:=mit_sim/ -p has_motor_status:=false",
            ],
            output="both",
        ),
    ])
