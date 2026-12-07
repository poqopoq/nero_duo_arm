from __future__ import annotations

import threading
import time
import unittest
from unittest.mock import patch

from dual_nero_control.omnipicker_gripper import CanTransportError
from dual_nero_control.omnipicker_node import OmniPickerNode
from dual_nero_control.zqwl_canfd import CanFrame


class _Logger:
    def __init__(self) -> None:
        self.messages = []

    def info(self, message: str, **_kwargs) -> None:
        self.messages.append(('info', message))

    def warn(self, message: str, **_kwargs) -> None:
        self.messages.append(('warn', message))

    def error(self, message: str, **_kwargs) -> None:
        self.messages.append(('error', message))


class _FakeTransport:
    def __init__(self) -> None:
        self.opened = False
        self.closed = False

    def open(self) -> None:
        self.opened = True

    def close(self) -> None:
        self.closed = True

    def send(self, _frame) -> None:
        pass

    def receive(self, _timeout: float):
        return []


class _FailingTransport(_FakeTransport):
    def send(self, _frame) -> None:
        raise CanTransportError('Input/output error')


class _FeedbackTransport(_FakeTransport):
    def __init__(self) -> None:
        super().__init__()
        self.query = CanFrame(
            channel=0,
            can_id=0x01130101,
            data=(4095).to_bytes(2, 'little'),
            extended=True,
            fd=True,
            brs=True,
        )

    def receive(self, _timeout: float):
        return [self.query]


class _ReconnectHarness(OmniPickerNode):
    """Exercise transport recovery without creating a ROS node."""

    def __init__(self) -> None:
        self._logger = _Logger()
        self._state_lock = threading.RLock()
        self._io_lock = threading.Lock()
        self._transport_kind = 'zqwl'
        self._port = '/dev/serial/by-id/fake'
        self._serial_baudrate = 921_600
        self._can_interface = 'can0'
        self._device_id = 1
        self._channel = 0
        self._bitrate = 1_000_000
        self._data_bitrate = 5_000_000
        self._can_fd = True
        self._brs = True
        self._save_params = False
        self._transport = None
        self._transport_connected = False
        self._transport_fault_active = False
        self._adapter_error = None
        self._reconnect_attempts = 0
        self._next_reconnect_monotonic = 0.0
        self._auto_reconnect = True
        self._reconnect_interval = 2.0
        self._reconnect_failure_threshold = 2
        self._io_error_count = 0
        self._last_io_error_log = 0.0
        self._fault_reason = None
        self._last_error = None
        self._estop_latched = False
        self._allow_motion = True
        self._state = 'ready'
        self._target_position = None
        self._motion_active = False
        self._feedback_rate = 100.0
        self._tactile_rate = 100.0
        self._publish_tactile = False
        self._receive_timeout = 0.005
        self._feedback_timeout = 1.0
        self._latch_motion_timeout = True
        self._stop_event = threading.Event()
        self._enabled = False
        self.received_positions = []

    def get_logger(self):
        return self._logger

    def _handle_position_query(self, position_raw: int) -> None:
        self.received_positions.append(position_raw)
        self._mark_transport_recovered()


class OmniPickerReconnectTest(unittest.TestCase):
    def test_io_error_threshold_discards_dead_transport(self) -> None:
        node = _ReconnectHarness()
        transport = _FakeTransport()
        node._transport = transport
        node._transport_connected = True

        node._record_transport_error(
            CanTransportError('Input/output error'), 'CAN-FD send failed')
        self.assertIs(node._transport, transport)
        self.assertTrue(node._is_transport_connected())
        self.assertIsNone(node._fault_reason)

        node._record_transport_error(
            CanTransportError('Input/output error'), 'CAN-FD send failed')
        self.assertIsNone(node._transport)
        self.assertFalse(node._is_transport_connected())
        self.assertTrue(transport.closed)
        self.assertTrue(node._transport_fault_active)
        self.assertIn('Input/output error', node._fault_reason)
        self.assertEqual(node._state, 'fault')

    def test_reconnect_waits_for_fresh_feedback_before_clearing_fault(self) -> None:
        node = _ReconnectHarness()
        old_transport = _FakeTransport()
        node._transport = old_transport
        node._transport_connected = True
        for _ in range(node._reconnect_failure_threshold):
            node._record_transport_error(
                CanTransportError('Input/output error'),
                'CAN-FD send failed')

        new_transport = _FakeTransport()
        with patch(
                'dual_nero_control.omnipicker_node.make_transport',
                return_value=new_transport):
            self.assertTrue(node._attempt_transport_reconnect(time.monotonic()))

        self.assertIs(node._transport, new_transport)
        self.assertTrue(node._is_transport_connected())
        self.assertTrue(node._transport_fault_active)
        self.assertIsNotNone(node._fault_reason)

        node._mark_transport_recovered()

        self.assertFalse(node._transport_fault_active)
        self.assertIsNone(node._fault_reason)
        self.assertIsNone(node._last_error)
        self.assertIsNone(node._adapter_error)
        self.assertEqual(node._state, 'ready')

    def test_reconnect_respects_retry_interval(self) -> None:
        node = _ReconnectHarness()
        now = time.monotonic()
        node._next_reconnect_monotonic = now + 2.0

        with patch(
                'dual_nero_control.omnipicker_node.make_transport') as factory:
            self.assertFalse(node._attempt_transport_reconnect(now))

        factory.assert_not_called()

    def test_io_loop_reconnects_and_restores_feedback(self) -> None:
        node = _ReconnectHarness()
        node._reconnect_failure_threshold = 1
        node._reconnect_interval = 0.01
        failing = _FailingTransport()
        node._transport = failing
        node._transport_connected = True

        recovering = _FeedbackTransport()
        with patch(
                'dual_nero_control.omnipicker_node.make_transport',
                return_value=recovering):
            thread = threading.Thread(target=node._io_loop, daemon=True)
            thread.start()
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                if node.received_positions:
                    break
                time.sleep(0.01)
            node._stop_event.set()
            thread.join(timeout=1.0)

        self.assertFalse(thread.is_alive())
        self.assertTrue(failing.closed)
        self.assertIs(node._transport, recovering)
        self.assertTrue(node._is_transport_connected())
        self.assertEqual(node.received_positions, [4095])
        self.assertIsNone(node._fault_reason)
        self.assertFalse(node._transport_fault_active)


if __name__ == '__main__':
    unittest.main()
