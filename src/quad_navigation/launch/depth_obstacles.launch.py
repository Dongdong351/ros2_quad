"""RealSense depth → point cloud for the Nav2 obstacle layers (the 3D map stays LiDAR only).

  /camera/depth/image_rect_raw (640x480) → image_proc resize (x0.25, nearest) → /nav/depth/image_raw (160x120)
  → depth_image_proc point_cloud_xyz → /nav/depth/points → grid_map_node.py (floor height band)
  → /nav/depth_obstacle_points → Nav2 obstacle_layer source `depth`

Both nodes are lazy: they subscribe only while something listens to their output, so with no camera nothing blocks.
"""
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time", default="false"), value_type=bool)}
    intra = [{"use_intra_process_comms": True}]
    return LaunchDescription([
        ComposableNodeContainer(
            name="nav_depth_container", namespace="", package="rclcpp_components",
            executable="component_container", output="screen",
            composable_node_descriptions=[
                # Full resolution is ~4.6 M points/s; 160x120 at 15 Hz is ~0.3 M. Nearest keeps real depth values
                ComposableNode(
                    package="image_proc", plugin="image_proc::ResizeNode", name="nav_depth_resize",
                    parameters=[sim, {"use_scale": True, "scale_height": 0.25, "scale_width": 0.25,
                                      "interpolation": 0}],  # 0 = cv::INTER_NEAREST
                    remappings=[("image/image_raw", "/camera/depth/image_rect_raw"),
                                ("image/camera_info", "/camera/depth/camera_info"),
                                ("resize/image_raw", "/nav/depth/image_raw"),
                                ("resize/camera_info", "/nav/depth/camera_info")],
                    extra_arguments=intra),
                ComposableNode(
                    package="depth_image_proc", plugin="depth_image_proc::PointCloudXyzNode", name="nav_depth_points",
                    parameters=[sim],
                    remappings=[("image_rect", "/nav/depth/image_raw"),  # camera_info: /nav/depth/camera_info
                                ("points", "/nav/depth/points")],
                    extra_arguments=intra),
            ]),
    ])
