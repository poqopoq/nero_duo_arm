#!/usr/bin/python3
"""Report luminance statistics for the three RealSense color streams.

The script consumes the JPEG relay topics so it does not need cv_bridge and can
run alongside the normal camera launch:

    ./deployment/scripts/camera_ae_stats.py --duration 10

Use it while tuning real-sensor auto exposure.  It does not change camera
parameters; it only reports percentiles and clipping ratios.
"""
from __future__ import annotations

import argparse
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


CAMERAS = {
    'scene': '/camera_scene/color/image_raw/compressed',
    'left_wrist': '/camera_left_wrist/color/image_raw/compressed',
    'right_wrist': '/camera_right_wrist/color/image_raw/compressed',
}


def parse_roi(value: str | None) -> tuple[int, int, int, int] | None:
    if value is None:
        return None
    try:
        parts = tuple(int(part) for part in value.split(','))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            'ROI must be four comma-separated integers: left,top,right,bottom'
        ) from exc
    if len(parts) != 4:
        raise argparse.ArgumentTypeError(
            'ROI must be four comma-separated integers: left,top,right,bottom'
        )
    left, top, right, bottom = parts
    if not (0 <= left < right and 0 <= top < bottom):
        raise argparse.ArgumentTypeError(
            'ROI must satisfy 0 <= left < right and 0 <= top < bottom'
        )
    return parts


def luminance_stats(image: np.ndarray, roi: tuple[int, int, int, int] | None):
    if roi is not None:
        left, top, right, bottom = roi
        height, width = image.shape[:2]
        if right > width or bottom > height:
            raise ValueError(
                f'ROI {roi} exceeds image bounds {width}x{height}')
        image = image[top:bottom, left:right]
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    values = gray.reshape(-1)
    return {
        'mean': float(values.mean()),
        'p50': float(np.percentile(values, 50)),
        'p90': float(np.percentile(values, 90)),
        'p95': float(np.percentile(values, 95)),
        'p99': float(np.percentile(values, 99)),
        'high_clip': float((values >= 250).mean() * 100.0),
        'low_clip': float((values <= 5).mean() * 100.0),
    }


class CameraAEStats(Node):
    def __init__(self, roi):
        super().__init__('camera_ae_stats')
        self.roi = roi
        self.stats = {}
        self.counts = {name: 0 for name in CAMERAS}
        self.errors = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name, topic in CAMERAS.items():
            self.create_subscription(
                CompressedImage,
                topic,
                lambda msg, name=name: self._image_cb(msg, name),
                qos,
            )

    def _image_cb(self, msg: CompressedImage, name: str) -> None:
        try:
            data = np.frombuffer(msg.data, dtype=np.uint8)
            image = cv2.imdecode(data, cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError('JPEG decode returned None')
            self.stats[name] = luminance_stats(image, self.roi)
            self.counts[name] += 1
            self.errors.pop(name, None)
        except Exception as exc:  # Keep the other camera streams usable.
            self.errors[name] = str(exc)


def _format_line(name: str, stats: dict | None, count: int, error: str | None):
    if stats is None:
        detail = error or 'no frames received'
        return f'{name:11s} count=0  ERROR {detail}'
    flags = []
    if stats['high_clip'] >= 2.0 or stats['p95'] >= 245.0:
        flags.append('HIGHLIGHT_CLIP')
    if stats['p50'] < 30.0:
        flags.append('DARK')
    elif stats['p50'] > 190.0:
        flags.append('BRIGHT')
    suffix = '  ' + ','.join(flags) if flags else ''
    return (
        f'{name:11s} count={count:<5d} '
        f'mean={stats["mean"]:5.1f} p50={stats["p50"]:5.1f} '
        f'p90={stats["p90"]:5.1f} p95={stats["p95"]:5.1f} '
        f'p99={stats["p99"]:5.1f} hi={stats["high_clip"]:4.2f}% '
        f'lo={stats["low_clip"]:4.2f}%{suffix}'
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--duration', type=float, default=8.0,
        help='seconds to collect frames before printing the summary')
    parser.add_argument(
        '--roi', type=parse_roi, default=None,
        help='optional left,top,right,bottom pixel ROI applied to every camera')
    args = parser.parse_args()

    rclpy.init()
    node = CameraAEStats(args.roi)
    deadline = time.monotonic() + max(0.5, args.duration)
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        print('camera       frames  luminance statistics')
        for name in CAMERAS:
            print(_format_line(
                name,
                node.stats.get(name),
                node.counts[name],
                node.errors.get(name),
            ))
        failed = any(node.counts[name] == 0 for name in CAMERAS)
        node.destroy_node()
        rclpy.shutdown()
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
