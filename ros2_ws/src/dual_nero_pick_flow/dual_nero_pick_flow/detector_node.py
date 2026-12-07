#!/usr/bin/env python3
"""Publish a simple OpenCV HSV object-detection contract for the pick flow."""
from __future__ import annotations

import json
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .depth_core import depth_gate_in_bbox
from .detection_core import detect_hsv_blob, draw_overlay


class OpenCvObjectDetector(Node):

    def __init__(self) -> None:
        super().__init__('opencv_object_detector')
        self.declare_parameter(
            'image_topic', '/camera_right_wrist/color/image_raw')
        self.declare_parameter(
            'depth_topic',
            '/camera_right_wrist/aligned_depth_to_color/image_raw')
        self.declare_parameter(
            'detection_topic', '/pick_flow/object_detection')
        self.declare_parameter(
            'debug_topic', '/pick_flow/object_detection/debug')
        self.declare_parameter('object_id', 'hsv_target')
        self.declare_parameter('hsv_lower', [0, 100, 80])
        self.declare_parameter('hsv_upper', [10, 255, 255])
        self.declare_parameter('hsv_lower_2', [170, 100, 80])
        self.declare_parameter('hsv_upper_2', [179, 255, 255])
        self.declare_parameter('grasp_zone', [0.25, 0.25, 0.75, 0.75])
        self.declare_parameter('min_area_ratio', 0.005)
        self.declare_parameter('require_depth', True)
        self.declare_parameter('depth_timeout_sec', 0.20)
        self.declare_parameter('depth_roi_inset_ratio', 0.15)
        self.declare_parameter('target_depth_m', 0.12)
        self.declare_parameter('depth_tolerance_m', 0.015)
        self.declare_parameter('minimum_depth_valid_ratio', 0.50)
        self.declare_parameter('publish_debug', True)

        gp = self.get_parameter
        self._image_topic = str(gp('image_topic').value)
        self._depth_topic = str(gp('depth_topic').value)
        self._detection_topic = str(gp('detection_topic').value)
        self._debug_topic = str(gp('debug_topic').value)
        self._object_id = str(gp('object_id').value)
        self._hsv_lower = [int(value) for value in gp('hsv_lower').value]
        self._hsv_upper = [int(value) for value in gp('hsv_upper').value]
        self._hsv_lower_2 = [int(value) for value in gp('hsv_lower_2').value]
        self._hsv_upper_2 = [int(value) for value in gp('hsv_upper_2').value]
        self._grasp_zone = [float(value) for value in gp('grasp_zone').value]
        self._min_area_ratio = float(gp('min_area_ratio').value)
        self._require_depth = bool(gp('require_depth').value)
        self._depth_timeout = float(gp('depth_timeout_sec').value)
        self._depth_inset_ratio = float(
            gp('depth_roi_inset_ratio').value)
        self._target_depth = float(gp('target_depth_m').value)
        self._depth_tolerance = float(gp('depth_tolerance_m').value)
        self._minimum_depth = self._target_depth - self._depth_tolerance
        self._maximum_depth = self._target_depth + self._depth_tolerance
        self._minimum_depth_valid_ratio = float(
            gp('minimum_depth_valid_ratio').value)
        self._publish_debug = bool(gp('publish_debug').value)

        self._bridge = CvBridge()
        self._depth_image = None
        self._depth_time = 0.0
        self._last_depth_warning = 0.0
        self._detection_pub = self.create_publisher(
            String, self._detection_topic, 10)
        self._debug_pub = self.create_publisher(Image, self._debug_topic, 2)
        self.create_subscription(
            Image, self._image_topic, self._on_image, qos_profile_sensor_data)
        if self._require_depth:
            self.create_subscription(
                Image, self._depth_topic, self._on_depth,
                qos_profile_sensor_data)

        self._last_log = 0.0
        self.get_logger().info(
            f'OpenCV detector ready: image={self._image_topic}, '
            f'depth={self._depth_topic if self._require_depth else "disabled"}, '
            f'output={self._detection_topic}, zone={self._grasp_zone}, '
            f'target_depth={self._target_depth:.3f} m, '
            f'tolerance=±{self._depth_tolerance:.3f} m')

    def _on_depth(self, message: Image) -> None:
        try:
            image = self._bridge.imgmsg_to_cv2(
                message, desired_encoding='passthrough')
            if image.dtype == np.uint16:
                depth = image.astype(np.float64) * 0.001
            elif image.dtype == np.float32 or image.dtype == np.float64:
                depth = image.astype(np.float64)
            else:
                raise ValueError(f'unsupported depth dtype {image.dtype}')
        except Exception as exc:  # noqa: BLE001
            now = time.monotonic()
            if now - self._last_depth_warning > 2.0:
                self._last_depth_warning = now
                self.get_logger().error(f'Depth conversion failed: {exc}')
            return
        self._depth_image = depth
        self._depth_time = time.monotonic()

    def _depth_for_bbox(self, bbox, now: float):
        if not self._require_depth:
            return True, True, None, 1.0
        if (
            self._depth_image is None
            or now - self._depth_time > self._depth_timeout
        ):
            if now - self._last_depth_warning > 2.0:
                self._last_depth_warning = now
                self.get_logger().warn(
                    'Depth is unavailable; object detection will not trigger')
            return False, False, None, 0.0
        result = depth_gate_in_bbox(
            self._depth_image,
            bbox,
            self._depth_inset_ratio,
            self._minimum_depth,
            self._maximum_depth,
            self._minimum_depth_valid_ratio,
        )
        return (
            result.valid,
            result.in_range,
            result.depth_m,
            result.valid_ratio,
        )

    def _on_image(self, message: Image) -> None:
        try:
            image = self._bridge.imgmsg_to_cv2(
                message, desired_encoding='bgr8')
            result = detect_hsv_blob(
                image,
                self._hsv_lower,
                self._hsv_upper,
                self._grasp_zone,
                self._min_area_ratio,
                self._hsv_lower_2,
                self._hsv_upper_2,
            )
        except Exception as exc:  # noqa: BLE001 - keep camera callbacks alive
            now = time.monotonic()
            if now - self._last_log > 2.0:
                self._last_log = now
                self.get_logger().error(f'OpenCV detection failed: {exc}')
            return

        now = time.monotonic()
        depth_valid = True
        depth_in_range = True
        depth_m = None
        depth_valid_ratio = 1.0
        if result.bbox is not None:
            (
                depth_valid,
                depth_in_range,
                depth_m,
                depth_valid_ratio,
            ) = self._depth_for_bbox(result.bbox, now)
        grasp_ready = (
            result.detected
            and result.in_grasp_zone
            and depth_valid
            and depth_in_range
        )

        payload = {
            'stamp': {
                'sec': int(message.header.stamp.sec),
                'nanosec': int(message.header.stamp.nanosec),
            },
            'object_id': self._object_id,
            'detected': result.detected,
            'in_grasp_zone': result.in_grasp_zone,
            'confidence': result.confidence,
            'area_ratio': result.area_ratio,
            'bbox': list(result.bbox) if result.bbox is not None else None,
            'center_px': (
                list(result.center_px)
                if result.center_px is not None else None),
            'depth_m': depth_m,
            'target_depth_m': self._target_depth,
            'depth_tolerance_m': self._depth_tolerance,
            'depth_error_m': (
                None if depth_m is None else depth_m - self._target_depth),
            'depth_valid': depth_valid,
            'depth_in_range': depth_in_range,
            'depth_valid_ratio': depth_valid_ratio,
            'grasp_ready': grasp_ready,
        }
        self._detection_pub.publish(String(data=json.dumps(payload)))
        if self._publish_debug:
            overlay = draw_overlay(image, result, self._grasp_zone)
            depth_text = (
                'depth=invalid' if depth_m is None else f'depth={depth_m:.3f}m')
            cv2.putText(
                overlay,
                f'{depth_text} ready={str(grasp_ready).lower()}',
                (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                (0, 255, 0) if grasp_ready else (0, 0, 255), 2)
            debug = self._bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
            debug.header = message.header
            self._debug_pub.publish(debug)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OpenCvObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
