"""quad robot on the real hardware (quad_hardware/QuadSystem).

1. Start-up checks only, motors off:
   ros2 launch quad_bringup robot.launch.py
   Turn them on:  ros2 control set_hardware_component_state quad active
   Turn them off: ros2 control set_hardware_component_state quad inactive
2. Motors on and the controller (imu_sensor_broadcaster, quad_controller with the s119d policy):
   ros2 launch quad_bringup robot.launch.py hardware_state:=active controller:=true

Other arguments: bus_fl:=can2 bus_fr:=can3 bus_rl:=can4 bus_rr:=can5 imu_device:=/dev/iahrs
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
    controller = LaunchConfiguration("controller").perform(context)
    if controller not in ("true", "false"):
        raise ValueError(f"controller must be true or false: {controller!r}")
    if controller == "true" and state != "active":
        # quad_controller claims command interfaces, which inactive hardware does not give: it would never activate.
        raise ValueError("controller:=true needs hardware_state:=active (the controller cannot run on inactive "
                         "hardware). Use: robot.launch.py hardware_state:=active controller:=true")
    controllers = PathJoinSubstitution([FindPackageShare("quad_bringup"), "config", "controllers.yaml"])
    robot = PathJoinSubstitution([FindPackageShare("quad_bringup"), "config", "robot.yaml"])
    parameters = [controllers, robot]
    if state == "inactive":
        # Configure (start-up checks) but do not activate: activation enables the 12 motors.
        parameters.append({"hardware_components_initial_state.inactive": ["quad"]})
    # Reads robot_description from the /robot_description topic.
    # lock_memory (robot.yaml) counts the whole address space against the memlock limit (1949 MB here), and glibc
    # reserves 64 MB per malloc arena, about one per thread: 1867 MB locked for 331 MB really used, and the next
    # thread failed with "Resource temporarily unavailable" (2026-12-23). 8 arenas: about 0.8 GB locked.
    nodes = [Node(package="controller_manager", executable="ros2_control_node", parameters=parameters, output="both",
                  additional_env={"MALLOC_ARENA_MAX": "8"})]
    if controller == "true":
        share = FindPackageShare("quad_bringup").perform(context)
        quad_core = f"{share}/config/quad_core.yaml"
        spec = f"{share}/config/policy/moe_s119d_74300.yaml"
        package = f"{share}/models/s119d_74300"
        # The spawner splits these arguments at whitespace.
        if any(c.isspace() for c in share):
            raise ValueError(f"quad_bringup share path must not contain whitespace: {share!r}")
        nodes += [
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
                arguments=[
                    "quad_controller", "--param-file", quad_core,
                    # "=": a separate value starting with -p would be read as the spawner's own -p (--param-file).
                    # Policy thread SCHED_FIFO 80, below the loop's 90 (robot.yaml), on isolated core 2: real robot only.
                    f"--controller-ros-args=-p policy.spec_file:={spec} -p policy.package_dir:={package} "
                    "-p policy.thread_priority:=80 -p policy.cpu:=2",
                ],
                output="both",
            ),
        ]
    return nodes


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
        DeclareLaunchArgument("controller", default_value="false",
                              description="true: also imu_sensor_broadcaster and quad_controller (needs hardware_state:=active)"),
        # First: a bad argument stops the launch before any node starts.
        OpaqueFunction(function=control_node),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="both",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster"],
            output="both",
        ),
    ])
