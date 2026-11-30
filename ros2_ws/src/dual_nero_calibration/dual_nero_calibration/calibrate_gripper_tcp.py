#!/usr/bin/env python3
"""Interactive pivot calibration for the physical gripper TCP.

The script does not move the robot.  Move the arm manually or with MoveIt so
the chosen physical reference point stays fixed against a pivot, then press
Enter to record each ``world -> link7`` transform.  A least-squares pivot
solve returns the TCP translation in the link7 frame.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import Bool

from .common import (
    default_deployment_dir,
    transform_from_msg,
)
from .gripper_tcp import (
    DEFAULT_TCP_RPY,
    solve_pivot,
    summarize_transform_window,
    urdf_tcp_origin,
)


class GripperTcpCalibration(Node):
    def __init__(self, base_frame: str, link_frame: str, side: str) -> None:
        super().__init__('gripper_tcp_calibration')
        self.base_frame = base_frame
        self.link_frame = link_frame
        self.side = side
        self.freedrive_active: bool | None = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(
            Bool,
            f'/{side}/feedback/freedrive_active',
            self._freedrive_callback,
            10,
        )

    def _freedrive_callback(self, msg: Bool) -> None:
        self.freedrive_active = bool(msg.data)

    def wait_for_transform(self, timeout_sec: float = 10.0) -> None:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.buffer.can_transform(
                    self.base_frame, self.link_frame, rclpy.time.Time()):
                return
        raise RuntimeError(
            f'timed out waiting for TF {self.base_frame} -> {self.link_frame}')

    def capture(self) -> np.ndarray:
        self.wait_for_transform(timeout_sec=2.0)
        # Refresh the TF buffer after the operator moves the arm.  Without this
        # short spin, the latest lookup can return the pose from before motion.
        deadline = time.monotonic() + 0.25
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
        message = self.buffer.lookup_transform(
            self.base_frame, self.link_frame, Time(),
            timeout=Duration(seconds=1.0))
        return transform_from_msg(message.transform)

    def spin_for(self, duration_sec: float) -> None:
        deadline = time.monotonic() + max(0.0, duration_sec)
        while rclpy.ok() and time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            rclpy.spin_once(self, timeout_sec=min(0.02, remaining))

    def _lookup_latest(self) -> np.ndarray | None:
        if not self.buffer.can_transform(
                self.base_frame, self.link_frame, rclpy.time.Time()):
            return None
        message = self.buffer.lookup_transform(
            self.base_frame, self.link_frame, Time(),
            timeout=Duration(seconds=0.1))
        return transform_from_msg(message.transform)

    def capture_stable_window(
            self,
            settle_sec: float,
            window_sec: float,
            min_samples: int,
            max_pos_std_mm: float,
            max_pos_span_mm: float,
            max_rot_std_deg: float,
            timeout_sec: float,
            require_freedrive_inactive: bool) -> tuple[np.ndarray | None, str]:
        deadline = time.monotonic() + timeout_sec
        last_reason = 'no stable window collected'
        while rclpy.ok() and time.monotonic() < deadline:
            self.spin_for(settle_sec)
            if require_freedrive_inactive and self.freedrive_active is not False:
                if self.freedrive_active is None:
                    last_reason = 'freedrive_active topic has not been received'
                else:
                    last_reason = 'freedrive is active'
                self.spin_for(0.2)
                continue

            samples: list[np.ndarray] = []
            window_deadline = time.monotonic() + window_sec
            while rclpy.ok() and time.monotonic() < window_deadline:
                rclpy.spin_once(self, timeout_sec=0.01)
                latest = self._lookup_latest()
                if latest is not None:
                    samples.append(latest)

            if len(samples) < min_samples:
                last_reason = (
                    f'only {len(samples)} TF samples, need {min_samples}')
                continue
            if require_freedrive_inactive and self.freedrive_active is not False:
                last_reason = 'freedrive became active during the window'
                continue

            summary = summarize_transform_window(samples)
            last_reason = (
                f'samples={summary.sample_count} '
                f'pos_std={summary.position_std_m * 1000.0:.3f} mm '
                f'pos_max={summary.position_max_dev_m * 1000.0:.3f} mm '
                f'rot_std={summary.rotation_std_deg:.4f} deg '
                f'rot_max={summary.rotation_max_dev_deg:.4f} deg')
            if (
                summary.position_std_m * 1000.0 > max_pos_std_mm
                or summary.position_max_dev_m * 1000.0 > max_pos_span_mm
                or summary.rotation_std_deg > max_rot_std_deg
            ):
                continue
            return summary.transform, last_reason
        return None, last_reason

    def wait_for_new_orientation(
            self,
            transforms: list[np.ndarray],
            min_rotation_deg: float,
            timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            latest = self._lookup_latest()
            if latest is None:
                continue
            if _nearest_rotation_deg(latest, transforms) >= min_rotation_deg:
                return True
        return False


def _relative_rotation_deg(first: np.ndarray, second: np.ndarray) -> float:
    delta = first[:3, :3].T @ second[:3, :3]
    return float(np.degrees(
        np.linalg.norm(Rotation.from_matrix(delta).as_rotvec())))


def _nearest_rotation_deg(candidate: np.ndarray, transforms: list[np.ndarray]) -> float:
    if not transforms:
        return 180.0
    return min(_relative_rotation_deg(candidate, item) for item in transforms)


def _parse_sample_indices(raw: str) -> set[int]:
    """Parse 1-based sample indices such as ``1,3,6-8``."""
    indices: set[int] = set()
    for token in raw.split(','):
        token = token.strip()
        if not token:
            continue
        try:
            if '-' in token:
                first, last = (int(value) for value in token.split('-', 1))
                if first <= 0 or last < first:
                    raise ValueError
                indices.update(range(first, last + 1))
            else:
                index = int(token)
                if index <= 0:
                    raise ValueError
                indices.add(index)
        except ValueError as exc:
            raise ValueError(
                f'invalid sample index expression {token!r}') from exc
    return indices


def _write_result(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8') as stream:
        yaml.safe_dump(payload, stream, sort_keys=False)


def main() -> int:
    parser = argparse.ArgumentParser(
        description='Fit the physical gripper TCP with a fixed-point pivot.')
    parser.add_argument('--side', required=True, choices=('left', 'right'))
    parser.add_argument('--base-frame', default='world')
    parser.add_argument('--link-frame', default=None,
                        help='Default: <side>_link7')
    parser.add_argument('--samples', type=int, default=12)
    parser.add_argument(
        '--exclude-samples', default='',
        help='Exclude captured poses by 1-based index, e.g. 2,5,9-10')
    parser.add_argument(
        '--auto-stable', action='store_true',
        help='Automatically capture each new pose once its TF window is stable')
    parser.add_argument(
        '--settle-sec', type=float, default=0.8,
        help='Wait this long before evaluating a stable window')
    parser.add_argument(
        '--stable-window-sec', type=float, default=0.8,
        help='Duration of each stability evaluation window')
    parser.add_argument(
        '--min-stable-samples', type=int, default=20,
        help='Minimum TF samples required in one stable window')
    parser.add_argument(
        '--max-pos-std-mm', type=float, default=0.1,
        help='Maximum RMS position deviation in a stable window')
    parser.add_argument(
        '--max-pos-span-mm', type=float, default=0.3,
        help='Maximum position deviation from the window median')
    parser.add_argument(
        '--max-rot-std-deg', type=float, default=0.05,
        help='Maximum RMS rotation deviation in a stable window')
    parser.add_argument(
        '--stable-timeout-sec', type=float, default=15.0,
        help='Maximum time to wait for one stable pose')
    parser.add_argument(
        '--pose-change-timeout-sec', type=float, default=30.0,
        help='Maximum time to wait for a sufficiently different orientation')
    parser.add_argument(
        '--ignore-freedrive-state', action='store_true',
        help='Allow stable capture without a fresh freedrive_active=false state')
    parser.add_argument('--min-new-rotation-deg', type=float, default=5.0,
                        help='Reject poses too similar to every existing pose')
    parser.add_argument('--min-rotation-spread-deg', type=float, default=15.0)
    parser.add_argument('--max-rms-mm', type=float, default=2.0)
    parser.add_argument(
        '--max-pose-error-mm', type=float, default=3.0,
        help='Maximum allowed residual for any one pivot pose')
    parser.add_argument('--max-condition', type=float, default=1.0e5)
    parser.add_argument('--rpy', nargs=3, type=float,
                        default=list(DEFAULT_TCP_RPY),
                        metavar=('ROLL', 'PITCH', 'YAW'),
                        help='Fixed TCP orientation relative to link7 in radians')
    parser.add_argument('--output', default=None)
    parser.add_argument('--strict', action='store_true')
    args = parser.parse_args()

    link_frame = args.link_frame or f'{args.side}_link7'
    rclpy.init()
    node = GripperTcpCalibration(args.base_frame, link_frame, args.side)
    transforms: list[np.ndarray] = []
    try:
        node.wait_for_transform()
        print(f'base={args.base_frame} link={link_frame}')
        print('Move the arm so the physical TCP point stays fixed on a pivot.')
        print('Keep changing orientation; pure translation does not identify TCP.')
        if args.auto_stable:
            print(
                f'Auto-stable capture {args.samples} poses. Align the needle, '
                'exit freedrive, release the arm, and keep it still. '
                'A new stable orientation is captured automatically. '
                'Press Ctrl-C to finish early.')
            while len(transforms) < args.samples:
                transform, reason = node.capture_stable_window(
                    settle_sec=args.settle_sec,
                    window_sec=args.stable_window_sec,
                    min_samples=args.min_stable_samples,
                    max_pos_std_mm=args.max_pos_std_mm,
                    max_pos_span_mm=args.max_pos_span_mm,
                    max_rot_std_deg=args.max_rot_std_deg,
                    timeout_sec=args.stable_timeout_sec,
                    require_freedrive_inactive=not args.ignore_freedrive_state,
                )
                if transform is None:
                    print(
                        f'stable window not accepted: {reason}; retrying')
                    continue
                nearest = _nearest_rotation_deg(transform, transforms)
                if nearest < args.min_new_rotation_deg:
                    print(
                        f'stable pose rejected: only {nearest:.1f} deg change '
                        f'from the nearest pose '
                        f'(need {args.min_new_rotation_deg:.1f}); move to a new '
                        'orientation')
                    print(f'window statistics: {reason}')
                    if not node.wait_for_new_orientation(
                            transforms,
                            args.min_new_rotation_deg,
                            args.pose_change_timeout_sec):
                        print('timed out waiting for a new orientation')
                    continue
                transforms.append(transform)
                print(
                    f'captured {len(transforms)}: '
                    f't=({transform[0, 3]:+.4f}, {transform[1, 3]:+.4f}, '
                    f'{transform[2, 3]:+.4f}) m, '
                    f'new_rotation={nearest:.1f} deg')
                print(f'window statistics: {reason}')
        else:
            print(f'Capture {args.samples} poses. Press Enter to capture, q to finish.')
            while len(transforms) < args.samples:
                answer = input(
                    f'[{len(transforms) + 1}/{args.samples}] '
                    'Enter=capture, q=finish: ')
                if answer.strip().lower() == 'q':
                    break
                transform = node.capture()
                nearest = _nearest_rotation_deg(transform, transforms)
                if nearest < args.min_new_rotation_deg:
                    print(
                        f'rejected: only {nearest:.1f} deg change from the nearest '
                        f'pose (need {args.min_new_rotation_deg:.1f})')
                    continue
                transforms.append(transform)
                print(
                    f'captured {len(transforms)}: '
                    f't=({transform[0, 3]:+.4f}, {transform[1, 3]:+.4f}, '
                    f'{transform[2, 3]:+.4f}) m, new_rotation={nearest:.1f} deg')
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if len(transforms) < 3:
        print(f'need at least 3 poses, got {len(transforms)}', file=sys.stderr)
        return 1

    captured_transforms = list(transforms)
    try:
        excluded_indices = _parse_sample_indices(args.exclude_samples)
    except ValueError as exc:
        print(f'invalid --exclude-samples: {exc}', file=sys.stderr)
        return 1
    invalid_indices = sorted(
        index for index in excluded_indices
        if index < 1 or index > len(captured_transforms))
    if invalid_indices:
        print(
            f'excluded sample indices out of range 1..{len(captured_transforms)}: '
            f'{invalid_indices}', file=sys.stderr)
        return 1
    used_sample_indices = [
        index for index in range(1, len(captured_transforms) + 1)
        if index not in excluded_indices
    ]
    transforms = [
        captured_transforms[index - 1] for index in used_sample_indices
    ]
    if excluded_indices:
        print(f'EXCLUDED_SAMPLE_INDICES {sorted(excluded_indices)}')
    if len(transforms) < 3:
        print(
            f'need at least 3 poses after exclusion, got {len(transforms)}',
            file=sys.stderr)
        return 1

    try:
        result = solve_pivot(transforms)
    except ValueError as exc:
        print(f'pivot solve failed: {exc}', file=sys.stderr)
        return 1

    urdf_origin = urdf_tcp_origin(result.tcp_xyz_link7, args.rpy)
    urdf_rpy = Rotation.from_matrix(
        urdf_origin[:3, :3]).as_euler('xyz')
    checks = {
        'sample_count': result.sample_count >= 3,
        'rotation_spread': (
            result.rotation_spread_deg >= args.min_rotation_spread_deg),
        'pivot_rms': result.rms_m * 1000.0 <= args.max_rms_mm,
        'pivot_max_pose_error': (
            result.max_error_m * 1000.0 <= args.max_pose_error_mm),
        'condition': result.condition_number <= args.max_condition,
    }
    passed = all(checks.values())

    offset_values = [
        *result.tcp_xyz_link7,
        *[float(value) for value in args.rpy],
    ]
    urdf_args = {
        f'{args.side}_tcp_x': float(urdf_origin[0, 3]),
        f'{args.side}_tcp_y': float(urdf_origin[1, 3]),
        f'{args.side}_tcp_z': float(urdf_origin[2, 3]),
    }
    payload = {
        'gripper_tcp': {
            'side': args.side,
            'base_frame': args.base_frame,
            'link_frame': link_frame,
            'samples': result.sample_count,
            'captured_samples': len(captured_transforms),
            'excluded_sample_indices': sorted(excluded_indices),
            'used_sample_indices': used_sample_indices,
            'tcp_xyz_link7_m': [float(value) for value in result.tcp_xyz_link7],
            'tcp_rpy_link7_rad': [float(value) for value in args.rpy],
            'pivot_xyz_base_m': [float(value) for value in result.pivot_xyz_base],
            'driver_tcp_offset': [float(value) for value in offset_values],
            'urdf_args': urdf_args,
            'urdf_tcp_rpy_rad': [float(value) for value in urdf_rpy],
            'pivot_rms_m': result.rms_m,
            'pivot_max_error_m': result.max_error_m,
            'pose_errors_m': [float(value) for value in result.residuals_m],
            'transforms_world_link7': [
                np.asarray(transform, dtype=np.float64).tolist()
                for transform in captured_transforms
            ],
            'rotation_spread_deg': result.rotation_spread_deg,
            'condition_number': result.condition_number,
            'checks': checks,
            'status': 'PASS' if passed else 'WARN',
        }
    }
    output = Path(
        args.output or
        default_deployment_dir('calibration_results') /
        f'gripper_tcp_{args.side}.yaml')
    _write_result(output, payload)

    print(f'OUTPUT {output}')
    print('TCP_XYZ_LINK7_M', [round(float(value), 9)
                             for value in result.tcp_xyz_link7])
    print('DRIVER_TCP_OFFSET', [round(float(value), 9)
                               for value in offset_values])
    print('URDF_ARGS', {key: round(value, 9) for key, value in urdf_args.items()})
    print('PIVOT_RMS_MM', round(result.rms_m * 1000.0, 6))
    print('PIVOT_MAX_ERROR_MM', round(result.max_error_m * 1000.0, 6))
    print('POSE_ERRORS_MM', [
        round(float(value) * 1000.0, 6) for value in result.residuals_m
    ])
    print('ROTATION_SPREAD_DEG', round(result.rotation_spread_deg, 6))
    print('CONDITION', round(result.condition_number, 3))
    for name, ok in checks.items():
        print(f'CHECK {name} {"PASS" if ok else "FAIL"}')
    print('CALIBRATION', 'PASS' if passed else 'WARN')
    if args.strict and not passed:
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
