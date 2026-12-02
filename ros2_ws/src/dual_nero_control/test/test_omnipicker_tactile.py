from __future__ import annotations

import struct
import unittest

from dual_nero_control.omnipicker_gripper import (
    TACTILE_QUERY_DATA,
    TACTILE_SUB_ALL,
    TACTILE_SUB_FACE_A,
    TACTILE_SUB_FACE_B,
    CanFrame,
    decode_tactile_count,
    decode_tactile_sample,
    position_command_frame,
    position_query_frame,
    register_can_id,
    stroke_command_frame,
    tactile_query_frame,
    tactile_raw_u16,
)
from dual_nero_control.zqwl_canfd import FrameParser


class OmniPickerTactileProtocolTest(unittest.TestCase):
    def test_register_ids_match_vendor_protocol(self) -> None:
        self.assertEqual(register_can_id(1, 0x06, TACTILE_SUB_ALL),
                         0x00060101)
        self.assertEqual(register_can_id(1, 0x06, TACTILE_SUB_FACE_A),
                         0x01060101)
        self.assertEqual(register_can_id(1, 0x06, TACTILE_SUB_FACE_B),
                         0x02060101)
        self.assertEqual(register_can_id(1, 0x13, 0x01), 0x01130101)

    def test_query_frame_is_extended_can_fd(self) -> None:
        frame = tactile_query_frame(
            device_id=1, query=TACTILE_QUERY_DATA, sub=TACTILE_SUB_ALL)
        self.assertEqual(frame.can_id, 0x00060101)
        self.assertEqual(frame.data, b'\x00')
        self.assertTrue(frame.extended)
        self.assertTrue(frame.fd)
        self.assertTrue(frame.brs)

    def test_position_query_uses_two_byte_register_payload(self) -> None:
        frame = position_query_frame(device_id=1)
        self.assertEqual(frame.can_id, 0x01130101)
        self.assertEqual(frame.data, b'\x00\x00')
        self.assertTrue(frame.extended)
        self.assertTrue(frame.fd)

    def test_position_command_uses_official_register_write(self) -> None:
        frame = position_command_frame(900)
        self.assertEqual(frame.can_id, 0x01130181)
        self.assertEqual(frame.data, struct.pack('<h', 409))
        self.assertTrue(frame.extended)
        self.assertTrue(frame.fd)

    def test_stroke_command_includes_speed_and_current(self) -> None:
        frame = stroke_command_frame(
            stroke_mm=6.0, speed_rpm=100, current_ma=500)
        self.assertEqual(frame.can_id, 0x00140181)
        self.assertEqual(frame.data.hex(), 'a058026400f401')
        self.assertTrue(frame.extended)
        self.assertTrue(frame.fd)

    def test_decode_dual_face_six_axis_reply(self) -> None:
        face_a = (1.5, 2.5, 3.5, 4.5, 5.5, 6.5)
        face_b = (7.5, 8.5, 9.5, 10.5, 11.5, 12.5)
        data = b'\x01\x00' + struct.pack('<12f', *(face_a + face_b))
        frame = CanFrame(
            channel=0,
            can_id=0x00060101,
            data=data,
            extended=True,
            fd=True,
            brs=True,
        )

        sample = decode_tactile_sample(frame, 1)

        self.assertIsNotNone(sample)
        assert sample is not None
        self.assertEqual(sample.total_frames, 1)
        self.assertEqual(sample.frame_index, 0)
        self.assertEqual(sample.face_a, face_a)
        self.assertEqual(sample.face_b, face_b)
        self.assertEqual(len(sample.raw_face_a), 24)
        self.assertEqual(len(sample.raw_face_b), 24)

    def test_decode_single_face_and_count(self) -> None:
        values = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
        frame = CanFrame(
            channel=0,
            can_id=0x01060101,
            data=b'\x01\x00' + struct.pack('<6f', *values),
            extended=True,
            fd=True,
            brs=True,
        )
        sample = decode_tactile_sample(frame, 1)
        self.assertIsNotNone(sample)
        assert sample is not None
        self.assertEqual(sample.face_a, values)
        self.assertEqual(sample.face_b, ())

        count_frame = CanFrame(
            channel=0,
            can_id=0x00060101,
            data=b'\x02',
            extended=True,
            fd=True,
            brs=True,
        )
        self.assertEqual(decode_tactile_count(count_frame, 1), 2)

    def test_raw_u16_interpretation(self) -> None:
        self.assertEqual(tactile_raw_u16(b'\x01\x00\x02\x00'), (1, 2))

    def test_real_zqwl_tactile_response_end_to_end(self) -> None:
        payload = bytes.fromhex(
            '01 00 da 03 55 41 10 ed 73 40 1e 27 2a c2 '
            '0a 6b 8d 3e fc 38 89 be f1 e2 f8 3f 00 00 00 00 00 00')
        encoded = (
            bytes.fromhex('5a 20 05 81 06 01 01')
            + payload
            + bytes.fromhex('a5')
        )
        frames = FrameParser().feed(encoded)
        self.assertEqual(len(frames), 1)
        sample = decode_tactile_sample(frames[0], device_id=1)
        self.assertIsNotNone(sample)
        assert sample is not None
        expected = (13.3134, 3.8113, -42.5382, 0.2762, -0.2680, 1.9444)
        for actual, target in zip(sample.face_a, expected):
            self.assertAlmostEqual(actual, target, places=3)
        self.assertEqual(sample.face_b, ())


if __name__ == '__main__':
    unittest.main()
