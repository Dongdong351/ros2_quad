"""RealSense D435if and the compressed Wi-Fi relay on the robot Jetson.

Same settings as robot_camera_216.launch.py in ~/yuil_dog_camera_ws (2026-12-17), plus depth_qos.
Topics: /camera/color/image_raw, /camera/depth/image_rect_raw, /camera/aligned_depth_to_color/image_raw (640x480, 15 Hz)
and the relay's /camera/color/image_raw/compressed and /camera/aligned_depth_to_color/image_raw/compressedDepth.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            namespace='',
            name='camera',
            output='screen',
            parameters=[{
                'camera_name': 'camera',
                'enable_color': True,
                'enable_depth': True,
                'align_depth.enable': True,
                'enable_infra1': False,
                'enable_infra2': False,
                'enable_gyro': False,
                'enable_accel': False,
                'rgb_camera.color_profile': '640,480,15',
                'depth_module.depth_profile': '640,480,15',
                # The driver's default (SYSTEM_DEFAULT) makes the depth image TRANSIENT_LOCAL while its camera_info is
                # VOLATILE. A node that reads both with one QoS (image_proc resize in quad_navigation) then gets no
                # camera_info. DEFAULT makes both RELIABLE + VOLATILE.
                'depth_qos': 'DEFAULT',
            }],
        ),
        Node(
            package='quad_camera',
            executable='camera_relay_node',
            name='yuil_camera_relay',
            output='screen',
            parameters=[{
                'rgb_topic': '/camera/color/image_raw',
                'depth_topic': '/camera/aligned_depth_to_color/image_raw',
                'jpeg_quality': 65,
                'png_compression': 2,
                'max_fps': 12.0,
                'rgb_max_fps': 15.0,
                'depth_max_fps': 8.0,
                'depth_quant_mask': 65528,  # 0xFFF8 -> 8 mm granularity cuts Wi-Fi PNG payload ~2x+
                'depth_max_mm': 7000,
            }],
        ),
    ])
