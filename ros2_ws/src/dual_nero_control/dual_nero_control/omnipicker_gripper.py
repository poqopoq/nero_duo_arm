"""Protocol and CAN-FD transports for AGILINK OmniPicker 3.

The public control protocol is documented in the AGIBOT OmniPicker manual.
A downstream frame uses the configured standard CAN node ID and eight bytes::

    reserved, position, velocity, force, acceleration, deceleration, 0, 0

The upstream status frame uses the same ID::

    fault, state, position, velocity, force, reserved, reserved, reserved

OP3 positions in these frames are one byte.  ``0`` is closed and ``255`` is
fully open.  The ROS-facing command contract remains ``0`` open and
``position_max`` closed to stay compatible with the existing MoveIt setup.
"""
from __future__ import annotations

import select
import socket
import struct
from dataclasses import dataclass
from typing import Protocol

from .zqwl_canfd import CanFrame, ZqwlCanFd, ZqwlError

CAN_POSITION_OPEN = 0xFF
CAN_POSITION_CLOSED = 0x00
CAN_POSITION_MAX = 0xFF
POSITION_MIN = 0
POSITION_MAX = 1000
DEFAULT_BITRATE = 1_000_000
DEFAULT_DATA_BITRATE = 5_000_000
POSITION_QUERY_BASE_ID = 0x01130100

# OmniPicker register protocol, also used by the two on-gripper tactile
# sensors.  The 29-bit CAN identifier is built from product, register, sub
# register, read/write bit and device id.  A data query is one byte: 0 reads
# the current raw frame, 1/2 request sensor metadata.
PRODUCT_ID = 0x01
REG_POSITION = 0x13
SUB_POSITION = 0x01
REG_MIX = 0x14
SUB_MIX = 0x00
MIX_MODE_STROKE = 0x05
REG_TACTILE = 0x06
TACTILE_QUERY_DATA = 0x00
TACTILE_QUERY_COUNT = 0x01
TACTILE_QUERY_POINTS = 0x02
TACTILE_QUERY_LENGTH = 0x03
TACTILE_QUERY_FRAMES = 0x04
TACTILE_SUB_ALL = 0x00
TACTILE_SUB_FACE_A = 0x01
TACTILE_SUB_FACE_B = 0x02
TACTILE_FACE_DATA_LEN = 24
TACTILE_ALL_DATA_LEN = 2 * TACTILE_FACE_DATA_LEN

FAULT_NONE = 0
FAULT_OVERHEAT = 1
FAULT_OVERSPEED = 2
FAULT_INITIALIZATION = 3
FAULT_LIMIT = 4
FAULT_NAMES = {
    FAULT_NONE: 'none',
    FAULT_OVERHEAT: 'overheated',
    FAULT_OVERSPEED: 'speed limit exceeded',
    FAULT_INITIALIZATION: 'initialization fault',
    FAULT_LIMIT: 'limit exceeded',
}

STATE_REACHED = 0
STATE_MOVING = 1
STATE_STALLED = 2
STATE_DROPPED = 3
STATE_NAMES = {
    STATE_REACHED: 'reached',
    STATE_MOVING: 'moving',
    STATE_STALLED: 'stalled',
    STATE_DROPPED: 'object dropped',
}

# Linux SocketCAN constants.  Python normally exposes these through socket,
# but keeping fallbacks makes the module testable on older builds.
_SOL_CAN_RAW = getattr(socket, 'SOL_CAN_RAW', 101)
_CAN_RAW = getattr(socket, 'CAN_RAW', 1)
_CAN_RAW_FD_FRAMES = getattr(socket, 'CAN_RAW_FD_FRAMES', 5)
_CAN_RAW_LOOPBACK = getattr(socket, 'CAN_RAW_LOOPBACK', 3)
_CANFD_BRS = 0x01
_CAN_EFF_FLAG = 0x80000000
_CANFD_MTU = 72
_CAN_MTU = 16


class CanTransportError(RuntimeError):
    """Raised when a CAN transport cannot send or decode a frame."""


class CanTransport(Protocol):
    def open(self) -> None: ...
    def send(self, frame: CanFrame) -> None: ...
    def receive(self, timeout: float) -> list[CanFrame]: ...
    def close(self) -> None: ...


@dataclass(frozen=True)
class OmniPickerStatus:
    fault_code: int = 0
    state_code: int = STATE_REACHED
    position_byte: int | None = None
    velocity_byte: int = 0
    force_byte: int = 0
    position_raw: int | None = None

    @property
    def fault_name(self) -> str:
        return FAULT_NAMES.get(self.fault_code, f'unknown ({self.fault_code})')

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state_code, f'unknown ({self.state_code})')


@dataclass(frozen=True)
class OmniPickerTactileSample:
    """One raw dual-face tactile frame.

    The OP3 register reply starts with ``total_frames, frame_index`` and then
    carries 24 bytes per face.  The deployed six-axis firmware encodes each
    face as six little-endian float values.  Raw bytes are retained so a U16
    tactile firmware can be consumed without losing the sample.
    """

    total_frames: int
    frame_index: int
    face_a: tuple[float, ...]
    face_b: tuple[float, ...]
    raw_face_a: bytes
    raw_face_b: bytes


def _percent_byte(percent: int) -> int:
    if not 0 <= percent <= 100:
        raise ValueError('percent must be 0..100')
    return int(round(percent * CAN_POSITION_MAX / 100.0))


def position_to_can(
        position: int,
        position_min: int = POSITION_MIN,
        position_max: int = POSITION_MAX) -> int:
    """Map ROS raw position (0=open) to OP3 frame position (255=open)."""
    if position_max <= position_min:
        raise ValueError('position_max must be greater than position_min')
    ratio = (float(position) - position_min) / (position_max - position_min)
    ratio = min(1.0, max(0.0, ratio))
    return int(CAN_POSITION_OPEN * (1.0 - ratio))


def position_from_can(
        position_byte: int,
        position_min: int = POSITION_MIN,
        position_max: int = POSITION_MAX) -> int:
    """Map an OP3 status position byte to the ROS raw position contract."""
    if not 0 <= position_byte <= CAN_POSITION_MAX:
        raise ValueError('OP3 position must be 0..255')
    if position_max <= position_min:
        raise ValueError('position_max must be greater than position_min')
    ratio = 1.0 - position_byte / CAN_POSITION_MAX
    return int(round(position_min + ratio * (position_max - position_min)))


def register_can_id(
        device_id: int,
        reg: int,
        sub: int,
        write: bool = False) -> int:
    """Build the OP3 29-bit CAN register identifier."""
    if not 1 <= device_id <= 0x7F:
        raise ValueError('device_id must be 1..0x7F')
    if not 0 <= reg <= 0xFF:
        raise ValueError('register must be 0..0xFF')
    if not 0 <= sub <= 0x1F:
        raise ValueError('sub register must be 0..0x1F')
    std_id = ((sub & 0x1F) << 6) | ((reg >> 2) & 0x3F)
    ext_id = (((reg & 0x03) << 16) | (PRODUCT_ID << 8)
              | ((1 if write else 0) << 7) | device_id)
    return (std_id << 18) | ext_id


def control_frame(
        position: int,
        speed_percent: int = 50,
        force_percent: int = 100,
        acceleration_percent: int = 100,
        deceleration_percent: int = 100,
        device_id: int = 1,
        channel: int = 0,
        fd: bool = True,
        brs: bool = True,
        position_min: int = POSITION_MIN,
        position_max: int = POSITION_MAX) -> CanFrame:
    """Build the legacy simplified OP3 downstream frame."""
    if not 1 <= device_id <= 0x7FF:
        raise ValueError('device_id must be 1..0x7FF')
    if brs and not fd:
        raise ValueError('BRS requires a CAN-FD frame')
    data = bytes((
        0,
        position_to_can(position, position_min, position_max),
        _percent_byte(speed_percent),
        _percent_byte(force_percent),
        _percent_byte(acceleration_percent),
        _percent_byte(deceleration_percent),
        0,
        0,
    ))
    return CanFrame(
        channel=channel,
        can_id=device_id,
        data=data,
        extended=False,
        fd=fd,
        brs=brs,
    )


def position_command_frame(
        position: int,
        device_id: int = 1,
        channel: int = 0,
        fd: bool = True,
        brs: bool = True,
        position_min: int = POSITION_MIN,
        position_max: int = POSITION_MAX) -> CanFrame:
    """Build the official OP3 0x13/0x01 position-register write."""
    if not 1 <= device_id <= 0x7F:
        raise ValueError('device_id must be 1..0x7F')
    if brs and not fd:
        raise ValueError('BRS requires a CAN-FD frame')
    if position_max <= position_min:
        raise ValueError('position_max must be greater than position_min')
    ratio = (float(position) - position_min) / (position_max - position_min)
    ratio = min(1.0, max(0.0, ratio))
    wire_position = int(round((1.0 - ratio) * 4095.0))
    return CanFrame(
        channel=channel,
        can_id=register_can_id(
            device_id, REG_POSITION, SUB_POSITION, write=True),
        data=struct.pack('<h', wire_position),
        extended=True,
        fd=fd,
        brs=brs,
    )


def stroke_command_frame(
        stroke_mm: float,
        speed_rpm: int = 3000,
        current_ma: int = 3000,
        device_id: int = 1,
        channel: int = 0,
        fd: bool = True,
        brs: bool = True) -> CanFrame:
    """Build the OP3 0x14 stroke command with speed and current limits."""
    if not 1 <= device_id <= 0x7F:
        raise ValueError('device_id must be 1..0x7F')
    if brs and not fd:
        raise ValueError('BRS requires a CAN-FD frame')
    stroke_units = int(round(float(stroke_mm) * 100.0))
    if not -500 <= stroke_units <= 11200:
        raise ValueError('stroke_mm must be -5.00..112.00')
    if not 0 <= int(speed_rpm) <= 5000:
        raise ValueError('speed_rpm must be 0..5000')
    if not 0 <= int(current_ma) <= 3500:
        raise ValueError('current_ma must be 0..3500')
    mode_head = MIX_MODE_STROKE << 5
    data = bytes((mode_head,)) + struct.pack(
        '<hhh', stroke_units, int(speed_rpm), int(current_ma))
    return CanFrame(
        channel=channel,
        can_id=register_can_id(device_id, REG_MIX, SUB_MIX, write=True),
        data=data,
        extended=True,
        fd=fd,
        brs=brs,
    )


def position_query_frame(
        device_id: int = 1,
        channel: int = 0,
        brs: bool = True) -> CanFrame:
    """Build the read-only 0x13/0x01 position-register request."""
    if not 1 <= device_id <= 0x7FF:
        raise ValueError('device_id must be 1..0x7FF')
    return CanFrame(
        channel=channel,
        can_id=POSITION_QUERY_BASE_ID | device_id,
        # CFEF-RAP read requests use a two-byte register payload.  The older
        # 64-byte request is not answered by the current OP3 firmware.
        data=bytes(2),
        extended=True,
        fd=True,
        brs=brs,
    )


def tactile_query_frame(
        device_id: int = 1,
        query: int = TACTILE_QUERY_DATA,
        sub: int = TACTILE_SUB_ALL,
        channel: int = 0,
        fd: bool = True,
        brs: bool = True) -> CanFrame:
    """Build a read-only OP3 tactile-register request."""
    if not 0 <= query <= 0xFF:
        raise ValueError('tactile query must be a byte')
    if brs and not fd:
        raise ValueError('BRS requires a CAN-FD frame')
    return CanFrame(
        channel=channel,
        can_id=register_can_id(device_id, REG_TACTILE, sub),
        data=bytes((query,)),
        extended=True,
        fd=fd,
        brs=brs,
    )


def _tactile_sub(frame: CanFrame, device_id: int) -> int | None:
    """Return the tactile sub-register for a matching reply frame."""
    if not frame.extended:
        return None
    for sub in (TACTILE_SUB_ALL, TACTILE_SUB_FACE_A, TACTILE_SUB_FACE_B):
        if frame.can_id == register_can_id(device_id, REG_TACTILE, sub):
            return sub
    return None


def decode_tactile_count(
        frame: CanFrame,
        device_id: int = 1) -> int | None:
    """Decode the sensor-count reply to query ``0x01``."""
    if _tactile_sub(frame, device_id) is None or len(frame.data) < 1:
        return None
    return int(frame.data[0])


def decode_tactile_sample(
        frame: CanFrame,
        device_id: int = 1) -> OmniPickerTactileSample | None:
    """Decode a query-``0x00`` dual-face tactile reply.

    Both the combined ``sub=0`` reply and individual face replies are accepted.
    Individual face replies contain one 24-byte face; the other face is left
    empty so callers can merge consecutive samples if needed.
    """
    sub = _tactile_sub(frame, device_id)
    if sub is None or len(frame.data) < 2 + TACTILE_FACE_DATA_LEN:
        return None
    total_frames = int(frame.data[0])
    frame_index = int(frame.data[1])
    payload = bytes(frame.data[2:])
    if sub == TACTILE_SUB_FACE_A:
        raw_a = payload[:TACTILE_FACE_DATA_LEN]
        raw_b = b''
    elif sub == TACTILE_SUB_FACE_B:
        raw_a = b''
        raw_b = payload[:TACTILE_FACE_DATA_LEN]
    else:
        if len(payload) < TACTILE_ALL_DATA_LEN:
            return None
        raw_a = payload[:TACTILE_FACE_DATA_LEN]
        raw_b = payload[
            TACTILE_FACE_DATA_LEN:TACTILE_ALL_DATA_LEN]

    def decode_face(raw: bytes) -> tuple[float, ...]:
        if len(raw) != TACTILE_FACE_DATA_LEN:
            return ()
        return struct.unpack('<6f', raw)

    return OmniPickerTactileSample(
        total_frames=total_frames,
        frame_index=frame_index,
        face_a=decode_face(raw_a),
        face_b=decode_face(raw_b),
        raw_face_a=raw_a,
        raw_face_b=raw_b,
    )


def tactile_raw_u16(raw: bytes) -> tuple[int, ...]:
    """Interpret one tactile face payload as little-endian U16 samples."""
    if len(raw) % 2:
        raw = raw[:-1]
    return struct.unpack(f'<{len(raw) // 2}H', raw) if raw else ()


def decode_position_query(
        frame: CanFrame,
        device_id: int = 1) -> int | None:
    """Decode the read-only OP3 position response (int16 little endian)."""
    if (not frame.extended
            or frame.can_id != (POSITION_QUERY_BASE_ID | device_id)
            or len(frame.data) < 2):
        return None
    position = int.from_bytes(frame.data[:2], 'little', signed=False)
    if position > 4095:
        return None
    return position


def decode_status(
        frame: CanFrame,
        device_id: int = 1) -> OmniPickerStatus | None:
    """Decode an OP3 upstream status frame, ignoring unrelated traffic."""
    if frame.extended or frame.can_id != device_id or len(frame.data) != 8:
        return None
    fault, state, position, velocity, force = frame.data[:5]
    if fault > FAULT_LIMIT or state > STATE_DROPPED:
        # A ZQWL channel can echo the downstream frame.  Its second byte is
        # normally a target position that is outside the status enum.
        return None
    return OmniPickerStatus(fault, state, position, velocity, force)


class ZqwlCanTransport:
    """Adapter around the project's ZQWL UCANFD CDC transport."""

    def __init__(
            self,
            port: str,
            serial_baudrate: int,
            channel: int = 0,
            bitrate: int = DEFAULT_BITRATE,
            data_bitrate: int = DEFAULT_DATA_BITRATE,
            fd: bool = True,
            save: bool = False,
            timeout: float = 1.0) -> None:
        self.port = port
        self.serial_baudrate = serial_baudrate
        self.channel = channel
        self.bitrate = bitrate
        self.data_bitrate = data_bitrate
        self.fd = fd
        self.save = save
        self.timeout = timeout
        self._client: ZqwlCanFd | None = None

    def open(self) -> None:
        client = ZqwlCanFd(
            port=self.port,
            serial_baudrate=self.serial_baudrate,
            timeout=self.timeout,
        )
        client.open()
        try:
            client.configure_can(
                channel=self.channel,
                bitrate=self.bitrate,
                data_bitrate=self.data_bitrate if self.fd else None,
                fd=self.fd,
                save=self.save,
            )
        except Exception:
            client.close()
            raise
        self._client = client

    def send(self, frame: CanFrame) -> None:
        if self._client is None:
            raise CanTransportError('ZQWL transport is not open')
        try:
            self._client.send(frame)
        except (OSError, ZqwlError) as exc:
            raise CanTransportError(str(exc)) from exc

    def receive(self, timeout: float) -> list[CanFrame]:
        if self._client is None:
            raise CanTransportError('ZQWL transport is not open')
        try:
            return list(self._client.receive(max(0.0, timeout)))
        except (OSError, ZqwlError) as exc:
            raise CanTransportError(str(exc)) from exc

    def disable(self) -> None:
        if self._client is not None:
            try:
                self._client.disable_can(self.channel)
            except (OSError, ZqwlError):
                pass

    def close(self) -> None:
        client = self._client
        self._client = None
        if client is not None:
            client.close()


class SocketCanTransport:
    """Linux SocketCAN transport with optional CAN-FD frames."""

    def __init__(
            self,
            interface: str,
            fd: bool = True,
            brs: bool = True,
            loopback: bool = False) -> None:
        if not interface:
            raise ValueError('SocketCAN interface must not be empty')
        if brs and not fd:
            raise ValueError('BRS requires a CAN-FD frame')
        self.interface = interface
        self.fd = fd
        self.brs = brs
        self.loopback = loopback
        self._socket: socket.socket | None = None

    def open(self) -> None:
        if not hasattr(socket, 'AF_CAN'):
            raise CanTransportError('SocketCAN is not available on this system')
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, _CAN_RAW)
        try:
            if self.fd:
                sock.setsockopt(_SOL_CAN_RAW, _CAN_RAW_FD_FRAMES, 1)
            sock.setsockopt(
                _SOL_CAN_RAW, _CAN_RAW_LOOPBACK, int(self.loopback))
            sock.bind((self.interface,))
        except Exception:
            sock.close()
            raise
        self._socket = sock

    def send(self, frame: CanFrame) -> None:
        sock = self._socket
        if sock is None:
            raise CanTransportError('SocketCAN transport is not open')
        if frame.can_id > 0x1FFFFFFF:
            raise CanTransportError('CAN ID exceeds 29 bits')
        socket_id = frame.can_id | (_CAN_EFF_FLAG if frame.extended else 0)
        if frame.fd:
            data = frame.data.ljust(64, b'\0')[:64]
            flags = _CANFD_BRS if frame.brs else 0
            packet = struct.pack('<IBBBB64s', socket_id, len(frame.data),
                                 flags, 0, 0, data)
        else:
            data = frame.data.ljust(8, b'\0')[:8]
            packet = struct.pack('<IB3x8s', socket_id, len(frame.data), data)
        try:
            sock.send(packet)
        except OSError as exc:
            raise CanTransportError(str(exc)) from exc

    def receive(self, timeout: float) -> list[CanFrame]:
        sock = self._socket
        if sock is None:
            raise CanTransportError('SocketCAN transport is not open')
        if not select.select([sock], [], [], max(0.0, timeout))[0]:
            return []
        packets: list[CanFrame] = []
        try:
            while True:
                ready, _, _ = select.select([sock], [], [], 0.0)
                if not ready:
                    break
                packet = sock.recv(_CANFD_MTU)
                if len(packet) == _CANFD_MTU:
                    can_id, length, flags, _, _, data = struct.unpack(
                        '<IBBBB64s', packet)
                    packets.append(CanFrame(
                        channel=0,
                        can_id=can_id & 0x1FFFFFFF,
                        data=data[:length],
                        extended=bool(can_id & _CAN_EFF_FLAG),
                        fd=True,
                        brs=bool(flags & _CANFD_BRS),
                    ))
                elif len(packet) == _CAN_MTU:
                    can_id, length, data = struct.unpack(
                        '<IB3x8s', packet)
                    packets.append(CanFrame(
                        channel=0,
                        can_id=can_id & 0x1FFFFFFF,
                        data=data[:length],
                        extended=bool(can_id & _CAN_EFF_FLAG),
                        fd=False,
                        brs=False,
                    ))
        except OSError as exc:
            raise CanTransportError(str(exc)) from exc
        return packets

    def close(self) -> None:
        sock = self._socket
        self._socket = None
        if sock is not None:
            sock.close()


class Rs485OmniPickerTransport:
    """Official AGILINK SDK transport for an OP3 connected over RS485.

    The SDK speaks integer motor positions ``0..4095`` (0 closed, 4095 open).
    The ROS node keeps its existing ``0`` open / ``position_max`` closed
    contract, so this adapter translates in both directions.
    """

    def __init__(
        self,
        port: str,
        serial_baudrate: int = 460_800,
        device_id: int = 1,
        position_min: int = POSITION_MIN,
        position_max: int = POSITION_MAX,
    ) -> None:
        self.port = port
        self.serial_baudrate = int(serial_baudrate)
        self.device_id = int(device_id)
        self.position_min = int(position_min)
        self.position_max = int(position_max)
        self._picker = None

    def open(self) -> None:
        if self.serial_baudrate != 460_800:
            raise CanTransportError(
                'OmniPicker3 RS485 requires serial_baudrate=460800')
        try:
            from omnihand import HandType, OmniPicker3
        except ImportError as exc:
            raise CanTransportError(
                'omnihand SDK is unavailable; install the AGILINK CPython 3.10 '
                'wheel for /usr/bin/python3') from exc
        try:
            picker = OmniPicker3.create_hand_by_rs485(
                hand_type=HandType.UNKNOWN,
                hand_device_id=self.device_id,
                serial_port=self.port,
                baud_rate=self.serial_baudrate,
            )
            picker.set_request_interval(5)
            picker.set_frame_recv_timeout(200)
            if not picker.init():
                raise CanTransportError(
                    f'OmniPicker3 RS485 init failed on {self.port}')
        except CanTransportError:
            raise
        except Exception as exc:  # SDK raises runtime_error/ValueError variants
            raise CanTransportError(str(exc)) from exc
        self._picker = picker

    def _require_picker(self):
        if self._picker is None:
            raise CanTransportError('OmniPicker3 RS485 transport is not open')
        return self._picker

    def send(self, frame: CanFrame) -> None:
        picker = self._require_picker()
        # Position-query requests are handled by receive(); the SDK performs
        # one request/response transaction in get_joint_position().
        if frame.extended or len(frame.data) != 8:
            return
        if frame.can_id != self.device_id:
            return
        position = position_from_can(
            int(frame.data[1]), self.position_min, self.position_max)
        span = self.position_max - self.position_min
        normalized = (position - self.position_min) / span
        wire_position = int(round((1.0 - normalized) * 4095.0))
        try:
            picker.set_joint_position(1, wire_position)
        except Exception as exc:  # noqa: BLE001 - normalize SDK exception
            raise CanTransportError(f'RS485 position command failed: {exc}') from exc

    def receive(self, timeout: float) -> list[CanFrame]:
        del timeout  # SDK timeout is configured in open().
        picker = self._require_picker()
        try:
            position = picker.get_joint_position(1)
        except Exception as exc:  # noqa: BLE001 - normalize SDK exception
            raise CanTransportError(f'RS485 position query failed: {exc}') from exc
        if position is None:
            return []
        position = max(0, min(4095, int(position)))
        return [CanFrame(
            channel=0,
            can_id=POSITION_QUERY_BASE_ID | self.device_id,
            data=struct.pack('<H', position),
            extended=True,
            fd=True,
            brs=True,
        )]

    def close(self) -> None:
        # The official SDK exposes no close() method. Dropping the object
        # releases its serial handle when the process exits.
        self._picker = None


def make_transport(
        transport: str,
        *,
        port: str = '',
    device_id: int = 1,
        serial_baudrate: int = 921_600,
        channel: int = 0,
        bitrate: int = DEFAULT_BITRATE,
        data_bitrate: int = DEFAULT_DATA_BITRATE,
        can_interface: str = 'can0',
        can_fd: bool = True,
        brs: bool = True,
        save_params: bool = False,
        timeout: float = 1.0) -> CanTransport:
    """Construct one of the CAN transports accepted by the ROS node."""
    normalized = transport.strip().lower()
    if normalized == 'zqwl':
        return ZqwlCanTransport(
            port=port,
            serial_baudrate=serial_baudrate,
            channel=channel,
            bitrate=bitrate,
            data_bitrate=data_bitrate,
            fd=can_fd,
            save=save_params,
            timeout=timeout,
        )
    if normalized == 'socketcan':
        return SocketCanTransport(can_interface, fd=can_fd, brs=brs)
    if normalized == 'rs485':
        return Rs485OmniPickerTransport(
            port=port,
            serial_baudrate=serial_baudrate,
            device_id=device_id,
        )
    raise ValueError(f'unsupported CAN transport {transport!r}')
