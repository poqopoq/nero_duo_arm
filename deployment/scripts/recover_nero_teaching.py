#!/usr/bin/env python3
"""Exit NERO leader/teaching mode and hold the current joint positions."""

from __future__ import annotations

import argparse
import sys
import time

from pyAgxArm import AgxArmFactory, create_agx_arm_config


def _fresh(message) -> bool:
    return message is not None and getattr(message, 'hz', 0.0) > 0.0


def _wait(message_getter, timeout: float):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = message_getter()
        if _fresh(last):
            return last
        time.sleep(0.05)
    return last if _fresh(last) else None


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Exit NERO teaching/leader mode without moving the arm.')
    parser.add_argument('--interface', required=True, help='CAN interface, e.g. can_right')
    parser.add_argument('--fw-version', default='v121', help='Explicit firmware profile')
    parser.add_argument('--timeout', type=float, default=5.0)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    config = create_agx_arm_config(
        robot='nero',
        comm='can',
        channel=args.interface,
        firmeware_version=args.fw_version,
    )
    arm = AgxArmFactory.create_arm(config)
    try:
        arm.connect()
        arm.set_speed_percent(5)

        normal = _wait(arm.get_joint_angles, 0.5)
        if normal is not None:
            print(f'{args.interface}: already in follower/normal mode '
                  f'({normal.hz:.1f} Hz)')
            return 0

        leader = _wait(arm.get_leader_joint_angles, 1.5)
        if leader is None:
            print(
                f'{args.interface}: neither normal nor leader feedback is available',
                file=sys.stderr,
            )
            return 2

        held = list(leader.msg)
        arm.set_follower_mode()
        normal = _wait(arm.get_joint_angles, args.timeout)
        if normal is None:
            print(
                f'{args.interface}: follower mode requested but normal feedback '
                'did not return',
                file=sys.stderr,
            )
            return 3

        arm.move_j(list(normal.msg))
        time.sleep(0.3)
        print(
            f'{args.interface}: exited teaching mode; '
            f'normal feedback {normal.hz:.1f} Hz; hold target sent '
            f'(leader start {held[0]:+.4f} rad)'
        )
        return 0
    except Exception as exc:  # noqa: BLE001 - user-facing hardware recovery
        print(f'{args.interface}: recovery failed: {exc}', file=sys.stderr)
        return 1
    finally:
        try:
            arm.disconnect()
        except Exception:
            pass


if __name__ == '__main__':
    raise SystemExit(main())
