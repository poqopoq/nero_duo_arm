#!/usr/bin/env python3
"""Fail fast when either OmniPicker gripper has no usable feedback."""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node


SIDES = ('left', 'right')


def _values(msg: DiagnosticArray) -> dict[str, str]:
    if not msg.status:
        return {}
    return {item.key: item.value for item in msg.status[0].values}


class GripperFeedbackChecker(Node):
    def __init__(self, sides: tuple[str, ...]) -> None:
        super().__init__('gripper_feedback_preflight')
        self.latest: dict[str, DiagnosticArray] = {}
        for side in sides:
            self.create_subscription(
                DiagnosticArray,
                f'/{side}_gripper/status',
                lambda msg, side=side: self.latest.__setitem__(side, msg),
                10,
            )


def _check(side: str, msg: DiagnosticArray) -> list[str]:
    values = _values(msg)
    failures: list[str] = []
    if values.get('can_connected') != 'true':
        failures.append('CAN/USB adapter is not connected')
    if values.get('feedback_fresh') != 'true':
        failures.append(
            f"feedback_fresh={values.get('feedback_fresh', 'missing')} "
            f"(age={values.get('feedback_age_sec', 'unknown')}s)")
    if not values.get('feedback_position'):
        failures.append('feedback_position is empty')
    if values.get('fault_reason'):
        failures.append(f"fault_reason={values['fault_reason']}")
    if values.get('estop_latched') == 'true':
        failures.append('emergency stop is latched')
    return failures


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=5.0)
    parser.add_argument(
        '--sides',
        default='left,right',
        help='Comma-separated sides to require: left,right',
    )
    args = parser.parse_args()

    sides = tuple(
        side.strip().lower() for side in args.sides.split(',') if side.strip()
    )
    if not sides or any(side not in SIDES for side in sides):
        parser.error('--sides must contain left and/or right')

    rclpy.init()
    node = GripperFeedbackChecker(sides)
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if all(side in node.latest for side in sides):
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()

    failed = False
    for side in sides:
        msg = node.latest.get(side)
        if msg is None:
            print(
                f"ERROR {side}: no /{side}_gripper/status message received",
                file=sys.stderr,
            )
            failed = True
            continue
        failures = _check(side, msg)
        values = _values(msg)
        if failures:
            print(
                f"ERROR {side}: " + '; '.join(failures),
                file=sys.stderr,
            )
            print(
                f"       endpoint={values.get('endpoint', 'unknown')}",
                file=sys.stderr,
            )
            failed = True
            continue
        print(
            f"OK {side}: position={values['feedback_position']} "
            f"width_mm={values.get('width_mm', 'unknown')} "
            f"enabled={values.get('enabled', 'unknown')}",
        )

    if failed:
        print(
            'Gripper preflight failed. Check gripper 24 V power, CAN/RS485 wiring, '
            'device ID, and that both left/right adapters are actually connected.',
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
