from __future__ import annotations

import unittest

from dual_nero_control.omnipicker_gripper import (
    CanTransportError,
    Rs485OmniPickerTransport,
    control_frame,
    decode_position_query,
)


class _FakePicker:
    def __init__(self) -> None:
        self.positions: list[int] = []

    def set_joint_position(self, joint: int, position: int) -> None:
        assert joint == 1
        self.positions.append(position)

    def get_joint_position(self, joint: int) -> int:
        assert joint == 1
        return 71


class Rs485TransportTest(unittest.TestCase):
    def test_ros_open_close_maps_to_sdk_wire_positions(self) -> None:
        transport = Rs485OmniPickerTransport('/dev/fake', 460800, 1)
        picker = _FakePicker()
        transport._picker = picker

        transport.send(control_frame(position=0, fd=False, brs=False))
        transport.send(control_frame(position=1000, fd=False, brs=False))

        self.assertEqual(picker.positions, [4095, 0])

    def test_position_query_response_is_decoded(self) -> None:
        transport = Rs485OmniPickerTransport('/dev/fake', 460800, 1)
        transport._picker = _FakePicker()

        frames = transport.receive(0.1)
        self.assertEqual(len(frames), 1)
        self.assertEqual(decode_position_query(frames[0], 1), 71)

    def test_rejects_non_rs485_baud(self) -> None:
        transport = Rs485OmniPickerTransport('/dev/fake', 921600, 1)
        with self.assertRaises(CanTransportError):
            transport.open()


if __name__ == '__main__':
    unittest.main()
