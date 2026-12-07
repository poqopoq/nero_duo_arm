#!/usr/bin/env python3
"""ROS detector using a point-prompted SAM HTTP service."""
from __future__ import annotations

import base64
from io import BytesIO
import json
import threading
import time
import urllib.error
import urllib.request

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .sam_core import (
    draw_sam_overlay,
    mask_stats,
    median_depth_in_mask,
    select_prompt_from_depth,
)


class SamObjectDetector(Node):

    def __init__(self) -> None:
        super().__init__('sam_object_detector')
        self.declare_parameter(
            'image_topic', '/camera_right_wrist/color/image_raw')
        self.declare_parameter(
            'depth_topic',
            '/camera_right_wrist/aligned_depth_to_color/image_raw')
        self.declare_parameter(
            'detection_topic', '/pick_flow/object_detection')
        self.declare_parameter(
            'debug_topic', '/pick_flow/object_detection/debug')
        self.declare_parameter(
            'sam_endpoint', 'http://127.0.0.1:8765/segment')
        self.declare_parameter('sam_timeout_sec', 20.0)
        self.declare_parameter('max_rate_hz', 1.0)
        self.declare_parameter('jpeg_quality', 85)
        self.declare_parameter('object_id', 'sam_object')
        self.declare_parameter('grasp_zone', [0.25, 0.25, 0.75, 0.75])
        self.declare_parameter('min_area_ratio', 0.005)
        self.declare_parameter('target_depth_m', 0.12)
        self.declare_parameter('depth_tolerance_m', 0.015)
        self.declare_parameter('minimum_depth_valid_ratio', 0.50)
        self.declare_parameter('depth_stale_sec', 0.25)
        self.declare_parameter('publish_debug', True)

        gp = self.get_parameter
        self._image_topic = str(gp('image_topic').value)
        self._depth_topic = str(gp('depth_topic').value)
        self._detection_topic = str(gp('detection_topic').value)
        self._debug_topic = str(gp('debug_topic').value)
        self._sam_endpoint = str(gp('sam_endpoint').value)
        self._sam_timeout = float(gp('sam_timeout_sec').value)
        self._max_rate = float(gp('max_rate_hz').value)
        self._jpeg_quality = int(gp('jpeg_quality').value)
        self._object_id = str(gp('object_id').value)
        self._grasp_zone = [float(value) for value in gp('grasp_zone').value]
        self._min_area_ratio = float(gp('min_area_ratio').value)
        self._target_depth = float(gp('target_depth_m').value)
        self._depth_tolerance = float(gp('depth_tolerance_m').value)
        self._minimum_depth_valid_ratio = float(
            gp('minimum_depth_valid_ratio').value)
        self._depth_stale = float(gp('depth_stale_sec').value)
        self._publish_debug = bool(gp('publish_debug').value)
        if self._max_rate <= 0.0:
            raise ValueError('max_rate_hz must be positive')
        if self._jpeg_quality < 1 or self._jpeg_quality > 100:
            raise ValueError('jpeg_quality must be in 1..100')

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._color: np.ndarray | None = None
        self._depth: np.ndarray | None = None
        self._color_time = 0.0
        self._depth_time = 0.0
        self._last_worker_error_log = 0.0

        self._detection_pub = self.create_publisher(
            String, self._detection_topic, 10)
        self._debug_pub = self.create_publisher(Image, self._debug_topic, 2)
        self.create_subscription(
            Image, self._image_topic, self._on_color, qos_profile_sensor_data)
        self.create_subscription(
            Image, self._depth_topic, self._on_depth, qos_profile_sensor_data)
        self._worker = threading.Thread(
            target=self._worker_loop, name='sam-detector-worker', daemon=True)
        self._worker.start()
        self.get_logger().info(
            f'SAM detector ready: image={self._image_topic}, '
            f'depth={self._depth_topic}, sam={self._sam_endpoint}, '
            f'target_depth={self._target_depth:.3f}±'
            f'{self._depth_tolerance:.3f}m, max_rate={self._max_rate:.2f}Hz')

    def destroy_node(self) -> bool:
        self._stop.set()
        if self._worker.is_alive():
            self._worker.join(timeout=2.0)
        return super().destroy_node()

    def _on_color(self, message: Image) -> None:
        try:
            image = self._bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Color conversion failed: {exc}')
            return
        with self._lock:
            self._color = image
            self._color_time = time.monotonic()

    def _on_depth(self, message: Image) -> None:
        try:
            image = self._bridge.imgmsg_to_cv2(
                message, desired_encoding='passthrough')
            if image.dtype == np.uint16:
                depth = image.astype(np.float64) * 0.001
            elif image.dtype in {np.float32, np.float64}:
                depth = image.astype(np.float64)
            else:
                raise ValueError(f'unsupported depth dtype {image.dtype}')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Depth conversion failed: {exc}')
            return
        with self._lock:
            self._depth = depth
            self._depth_time = time.monotonic()

    def _snapshot(self):
        with self._lock:
            now = time.monotonic()
            if self._color is None or now - self._color_time > self._depth_stale:
                return None, None, now
            if self._depth is None or now - self._depth_time > self._depth_stale:
                return self._color.copy(), None, now
            return self._color.copy(), self._depth.copy(), now

    def _call_sam(self, image: np.ndarray, point: tuple[int, int]):
        ok, encoded = cv2.imencode(
            '.jpg', image, [int(cv2.IMWRITE_JPEG_QUALITY), self._jpeg_quality])
        if not ok:
            raise RuntimeError('cannot encode color image')
        payload = json.dumps({
            'image_jpeg_base64': base64.b64encode(
                encoded.tobytes()).decode('ascii'),
            'point': [int(point[0]), int(point[1])],
        }).encode('utf-8')
        request = urllib.request.Request(
            self._sam_endpoint,
            data=payload,
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with urllib.request.urlopen(
                request, timeout=self._sam_timeout) as response:
            data = json.loads(response.read().decode('utf-8'))
        if not data.get('ok'):
            raise RuntimeError(str(data.get('error', 'SAM request failed')))
        mask_bytes = base64.b64decode(data['mask_png_base64'])
        encoded_mask = np.frombuffer(mask_bytes, dtype=np.uint8)
        mask = cv2.imdecode(encoded_mask, cv2.IMREAD_GRAYSCALE)
        if mask is None:
            raise RuntimeError('cannot decode SAM mask')
        return mask, data

    def _worker_loop(self) -> None:
        period = 1.0 / self._max_rate
        while not self._stop.is_set():
            started = time.monotonic()
            color, depth, now = self._snapshot()
            if color is None:
                self._publish_not_ready('color_unavailable')
                self._sleep_remaining(started, period)
                continue
            prompt = None
            if depth is not None:
                prompt = select_prompt_from_depth(
                    depth,
                    self._grasp_zone,
                    self._target_depth,
                    self._depth_tolerance,
                )
            if prompt is None:
                self._publish_not_ready('depth_prompt_unavailable')
                self._sleep_remaining(started, period)
                continue
            try:
                mask, response = self._call_sam(color, prompt)
                stats = mask_stats(
                    mask, self._grasp_zone, self._min_area_ratio)
                depth_valid, depth_m, depth_valid_ratio = median_depth_in_mask(
                    depth, mask, self._minimum_depth_valid_ratio)
                depth_in_range = bool(
                    depth_m is not None
                    and abs(depth_m - self._target_depth)
                    <= self._depth_tolerance
                )
                grasp_ready = bool(
                    stats.detected
                    and stats.in_grasp_zone
                    and depth_valid
                    and depth_in_range
                )
                payload = {
                    'object_id': self._object_id,
                    'segmentation_source': 'sam',
                    'detected': stats.detected,
                    'in_grasp_zone': stats.in_grasp_zone,
                    'confidence': float(response.get('iou_score', 0.0)),
                    'area_ratio': stats.area_ratio,
                    'bbox': list(stats.bbox) if stats.bbox else None,
                    'center_px': list(stats.center_px) if stats.center_px else None,
                    'prompt_px': list(prompt),
                    'depth_m': depth_m,
                    'target_depth_m': self._target_depth,
                    'depth_tolerance_m': self._depth_tolerance,
                    'depth_error_m': (
                        None if depth_m is None else depth_m - self._target_depth),
                    'depth_valid': depth_valid,
                    'depth_in_range': depth_in_range,
                    'depth_valid_ratio': depth_valid_ratio,
                    'sam_inference_ms': float(
                        response.get('inference_ms', 0.0)),
                    'grasp_ready': grasp_ready,
                }
                self._detection_pub.publish(String(data=json.dumps(payload)))
                if self._publish_debug:
                    overlay = draw_sam_overlay(
                        color, mask, stats, self._grasp_zone,
                        prompt, depth_m, grasp_ready)
                    debug = self._bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
                    debug.header.stamp = self.get_clock().now().to_msg()
                    debug.header.frame_id = 'camera_right_wrist_color_optical_frame'
                    self._debug_pub.publish(debug)
            except (urllib.error.URLError, TimeoutError, RuntimeError) as exc:
                if now - self._last_worker_error_log > 2.0:
                    self._last_worker_error_log = now
                    self.get_logger().warn(f'SAM unavailable: {exc}')
                self._publish_not_ready(f'sam_error: {exc}')
            self._sleep_remaining(started, period)

    def _publish_not_ready(self, reason: str) -> None:
        payload = {
            'object_id': self._object_id,
            'segmentation_source': 'sam',
            'detected': False,
            'in_grasp_zone': False,
            'grasp_ready': False,
            'reason': reason,
        }
        self._detection_pub.publish(String(data=json.dumps(payload)))

    def _sleep_remaining(self, started: float, period: float) -> None:
        remaining = period - (time.monotonic() - started)
        if remaining > 0.0:
            self._stop.wait(remaining)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SamObjectDetector()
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
