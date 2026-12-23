#!/usr/bin/env python3
"""Relay local raw RealSense RGB/Depth frames into standard CompressedImage over Wi-Fi."""

import struct
import time
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image


def quantize_depth_mm(
    depth: np.ndarray,
    quant_mask: int = 0xFFF8,
    max_depth_mm: int = 7000,
) -> np.ndarray:
    """Zero out-of-range noise and mask low LSBs to boost lossless PNG compression."""
    out = np.array(depth, dtype=np.uint16, copy=True)
    if max_depth_mm > 0:
        out[out > max_depth_mm] = 0
    mask = int(quant_mask) & 0xFFFF
    if mask not in (0, 0xFFFF):
        out &= np.uint16(mask)
    return out


class CameraRelayNode(Node):
    """Compress raw RGB and 16UC1 aligned depth locally on the robot Jetson."""

    def __init__(self) -> None:
        super().__init__('yuil_camera_relay')
        self.declare_parameter('rgb_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('jpeg_quality', 65)
        self.declare_parameter('png_compression', 2)
        self.declare_parameter('max_fps', 12.0)
        self.declare_parameter('rgb_max_fps', 15.0)
        self.declare_parameter('depth_max_fps', 8.0)
        self.declare_parameter('depth_quant_mask', 0xFFF8)
        self.declare_parameter('depth_max_mm', 7000)

        rgb_topic = self.get_parameter('rgb_topic').value
        depth_topic = self.get_parameter('depth_topic').value
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        self.png_compression = int(self.get_parameter('png_compression').value)
        max_fps = float(self.get_parameter('max_fps').value)
        rgb_max_fps = float(self.get_parameter('rgb_max_fps').value)
        depth_max_fps = float(self.get_parameter('depth_max_fps').value)
        if rgb_max_fps <= 0.0:
            rgb_max_fps = max_fps
        if depth_max_fps <= 0.0:
            depth_max_fps = max_fps
        self.min_rgb_period = 0.85 / max(1.0, rgb_max_fps)
        self.min_depth_period = 0.85 / max(1.0, depth_max_fps)
        self.depth_quant_mask = int(self.get_parameter('depth_quant_mask').value)
        self.depth_max_mm = int(self.get_parameter('depth_max_mm').value)

        self.bridge = CvBridge()
        self.last_rgb_t = 0.0
        self.last_depth_t = 0.0

        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.rgb_pub = self.create_publisher(CompressedImage, f'{rgb_topic}/compressed', pub_qos)
        self.depth_pub = self.create_publisher(
            CompressedImage, f'{depth_topic}/compressedDepth', pub_qos
        )

        self.create_subscription(Image, rgb_topic, self._on_rgb, sub_qos)
        self.create_subscription(Image, depth_topic, self._on_depth, sub_qos)
        self.get_logger().info(
            f'CameraRelayNode ready: {rgb_topic} (<= {rgb_max_fps:.1f} Hz, q={self.jpeg_quality}) '
            f'& {depth_topic} (<= {depth_max_fps:.1f} Hz, png={self.png_compression}, '
            f'mask=0x{self.depth_quant_mask:04X}, max_mm={self.depth_max_mm})'
        )

    def _on_rgb(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self.last_rgb_t < self.min_rgb_period:
            return
        self.last_rgb_t = now
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            ok, buf = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if not ok:
                return
            out = CompressedImage()
            out.header = msg.header
            out.format = 'bgr8; jpeg compressed bgr8'
            out.data = buf.tobytes()
            self.rgb_pub.publish(out)
        except Exception as exc:
            self.get_logger().warn(f'RGB encode failed: {exc}', throttle_duration_sec=5.0)

    def _on_depth(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self.last_depth_t < self.min_depth_period:
            return
        self.last_depth_t = now
        try:
            raw_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            depth = quantize_depth_mm(
                raw_depth,
                quant_mask=self.depth_quant_mask,
                max_depth_mm=self.depth_max_mm,
            )
            ok, buf = cv2.imencode(
                '.png', depth, [int(cv2.IMWRITE_PNG_COMPRESSION), self.png_compression]
            )
            if not ok:
                return
            header = struct.pack('<iff', -1, 0.0, 0.0)
            out = CompressedImage()
            out.header = msg.header
            out.format = '16UC1; compressedDepth png'
            out.data = header + buf.tobytes()
            self.depth_pub.publish(out)
        except Exception as exc:
            self.get_logger().warn(f'Depth encode failed: {exc}', throttle_duration_sec=5.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraRelayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
