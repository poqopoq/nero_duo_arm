#!/usr/bin/env python3
"""Read both OmniPicker 3 fingertip sensors over CAN FD.

The two sensors share register ``0x06`` with the gripper controller.  This
tool is read-only and is useful for checking the dual-face reply before
starting the ROS driver.  Stop any process that owns the same CAN adapter
first.
"""
from __future__ import annotations

import argparse
import grp
import os
from pathlib import Path
import shlex
import sys
import time


REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / 'ros2_ws' / 'src' / 'dual_nero_control'))

from dual_nero_control.omnipicker_gripper import (  # noqa: E402
    DEFAULT_BITRATE,
    DEFAULT_DATA_BITRATE,
    TACTILE_QUERY_DATA,
    TACTILE_SUB_ALL,
    CanTransportError,
    SocketCanTransport,
    ZqwlCanTransport,
    decode_tactile_sample,
    tactile_query_frame,
    tactile_raw_u16,
)
from dual_nero_control.zqwl_canfd import (  # noqa: E402
    DEFAULT_SERIAL_BAUD,
    ZqwlError,
)


PORTS = {
    'left': (
        '/dev/serial/by-id/'
        'usb-ZQWL-CANFD_ZQWL-CANFD_6A646D9E210A-if00'
    ),
    'right': (
        '/dev/serial/by-id/'
        'usb-ZQWL-CANFD_ZQWL-CANFD_6A649697220A-if00'
    ),
}
AXES = ('Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz')


def _ensure_dialout_group() -> None:
    try:
        gid = grp.getgrnam('dialout').gr_gid
    except KeyError:
        return
    if gid in os.getgroups() or os.environ.get('GRIPPER_CAN_REEXEC') == '1':
        return
    command = shlex.join([sys.executable, *sys.argv])
    env = dict(os.environ, GRIPPER_CAN_REEXEC='1')
    os.execvpe('sg', ['sg', 'dialout', '-c', command], env)


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description='Read OmniPicker 3 fingertip register 0x06 over CAN FD.')
    parser.add_argument('side', nargs='?', choices=('left', 'right'),
                        default='right')
    parser.add_argument(
        '--transport', choices=('zqwl', 'socketcan'), default='zqwl')
    parser.add_argument('--port', default=None, help='ZQWL serial device')
    parser.add_argument(
        '--interface', default=None,
        help='SocketCAN interface (default: can0 for left, can1 for right)')
    parser.add_argument('--device-id', type=int, default=1)
    parser.add_argument('--rate', type=float, default=20.0,
                        help='poll rate in Hz')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='seconds to run (0 = until Ctrl-C)')
    return parser.parse_args()


def _print_face(title: str, values: tuple[float, ...],
                raw_values: tuple[int, ...]) -> None:
    if values:
        text = ' '.join(
            f'{name}={value:8.3f}' for name, value in zip(AXES, values))
        print(f'{title} [{text}]', flush=True)
    elif raw_values:
        preview = ' '.join(str(value) for value in raw_values[:8])
        print(f'{title} raw_u16[{len(raw_values)}]={preview} ...', flush=True)
    else:
        print(f'{title} no-data', flush=True)


def main() -> int:
    args = _parse_args()
    if not 1 <= args.device_id <= 0x7F:
        print('error: --device-id must be 1..0x7F', file=sys.stderr)
        return 2
    if args.rate <= 0.0 or args.duration < 0.0:
        print('error: --rate must be >0 and --duration must be >=0',
              file=sys.stderr)
        return 2
    if args.transport == 'zqwl':
        _ensure_dialout_group()

    if args.transport == 'zqwl':
        port = args.port or PORTS[args.side]
        transport = ZqwlCanTransport(
            port=port,
            serial_baudrate=DEFAULT_SERIAL_BAUD,
            bitrate=DEFAULT_BITRATE,
            data_bitrate=DEFAULT_DATA_BITRATE,
            fd=True,
        )
        endpoint = port
    else:
        interface = args.interface or (
            'can0' if args.side == 'left' else 'can1')
        transport = SocketCanTransport(interface, fd=True, brs=True)
        endpoint = interface

    period = 1.0 / args.rate
    start = time.monotonic()
    samples = 0
    errors = 0
    try:
        transport.open()
        print(
            f'side={args.side} transport={args.transport} '
            f'endpoint={endpoint} device_id={args.device_id} '
            'mode=CAN-FD 1M/5M BRS', flush=True)
        while args.duration <= 0.0 or time.monotonic() - start < args.duration:
            loop_start = time.monotonic()
            transport.send(tactile_query_frame(
                device_id=args.device_id,
                query=TACTILE_QUERY_DATA,
                sub=TACTILE_SUB_ALL,
                fd=True,
                brs=True,
            ))
            sample = None
            for frame in transport.receive(max(0.03, period)):
                sample = decode_tactile_sample(frame, args.device_id)
                if sample is not None:
                    break
            if sample is None:
                errors += 1
                print('no tactile reply', file=sys.stderr, flush=True)
            else:
                samples += 1
                _print_face('A', sample.face_a,
                            tactile_raw_u16(sample.raw_face_a))
                _print_face('B', sample.face_b,
                            tactile_raw_u16(sample.raw_face_b))
            remaining = period - (time.monotonic() - loop_start)
            if remaining > 0.0:
                time.sleep(remaining)
    except KeyboardInterrupt:
        pass
    except (OSError, ZqwlError, CanTransportError, ValueError) as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 1
    finally:
        transport.close()

    elapsed = max(1e-9, time.monotonic() - start)
    print(f'samples={samples} errors={errors} rate={samples / elapsed:.1f} Hz')
    return 0 if samples > 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
