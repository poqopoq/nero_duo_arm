#!/usr/bin/env python3
"""Fail fast when a camera needed by the VLA bridge is not producing frames."""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


CAMERAS = {
    'base_0_rgb': '/camera_scene/color/image_raw/compressed',
    'left_wrist_0_rgb': '/camera_left_wrist/color/image_raw/compressed',
    'right_wrist_0_rgb': '/camera_right_wrist/color/image_raw/compressed',
}


class CameraFrameChecker(Node):
    def __init__(self) -> None:
        super().__init__('camera_frame_preflight')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.state = {
            key: {'count': 0, 'first': 0.0, 'last': 0.0}
            for key in CAMERAS
        }
        for key, topic in CAMERAS.items():
            self.create_subscription(
                CompressedImage,
                topic,
                lambda _msg, key=key: self._record(key),
                qos,
            )

    def _record(self, key: str) -> None:
        now = time.monotonic()
        item = self.state[key]
        if item['count'] == 0:
            item['first'] = now
        item['count'] += 1
        item['last'] = now


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=6.0)
    parser.add_argument('--min-hz', type=float, default=8.0)
    args = parser.parse_args()

    rclpy.init()
    node = CameraFrameChecker()
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    failed = False
    now = time.monotonic()
    for key, topic in CAMERAS.items():
        item = node.state[key]
        count = int(item['count'])
        if count < 2:
            print(f'ERROR {key}: only {count} frames from {topic}', file=sys.stderr)
            failed = True
            continue
        span = max(1e-6, item['last'] - item['first'])
        rate = (count - 1) / span
        age = now - item['last']
        if rate < args.min_hz:
            print(
                f'ERROR {key}: {rate:.1f} Hz < {args.min_hz:.1f} Hz '
                f'({topic})',
                file=sys.stderr,
            )
            failed = True
            continue
        if age > 1.0:
            print(
                f'ERROR {key}: last frame is {age:.2f}s old ({topic})',
                file=sys.stderr,
            )
            failed = True
            continue
        print(f'OK {key}: {rate:.1f} Hz, last frame {age:.2f}s ago')

    if failed:
        print(
            'Camera preflight failed. Check the corresponding RealSense USB '
            'connection/cable and make sure no stale realsense2_camera process '
            'is contending for the same device.',
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
