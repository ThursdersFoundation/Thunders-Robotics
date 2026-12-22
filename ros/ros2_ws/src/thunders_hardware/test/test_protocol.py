#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Host-runnable tests for the pure wire-protocol module. The CRC vector and
# the frame layout are checked against the firmware implementation
# (Middlewares/Communication): CRC-16/CCITT-FALSE, little-endian payloads.

"""Tests for thunders_hardware.protocol: CRC, framing and codecs."""

import struct
import unittest

from thunders_hardware.protocol import (
    ANGLE_SCALE,
    HEADER_SIZE,
    MAX_FRAME,
    MAX_PAYLOAD,
    MsgType,
    FrameParser,
    body_to_wheels,
    build_frame,
    crc16_ccitt,
    decode_can_frame,
    decode_encoders,
    decode_imu,
    decode_odom,
    decode_power,
    decode_scan,
    decode_status,
    encode_can_frame,
    encode_enable,
    encode_set_pid,
    encode_velocity,
    wheels_to_body,
)


class TestCrc(unittest.TestCase):
    def test_reference_vector(self):
        """CRC-16/CCITT-FALSE check value for '123456789' is 0x29B1."""
        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)

    def test_empty(self):
        self.assertEqual(crc16_ccitt(b""), 0xFFFF)  # init value


class TestFrame(unittest.TestCase):
    def test_frame_layout(self):
        frame = build_frame(MsgType.CMD_ENABLE, b"\x01")
        self.assertEqual(len(frame), HEADER_SIZE + 1 + 2)
        self.assertEqual(frame[0], 0xA5)
        self.assertEqual(frame[1], 0x5A)
        self.assertEqual(frame[2], MsgType.CMD_ENABLE)
        self.assertEqual(frame[3], 1)
        self.assertEqual(frame[4], 0x01)
        crc = crc16_ccitt(frame[:-2])
        self.assertEqual(frame[-2], crc & 0xFF)
        self.assertEqual(frame[-1], (crc >> 8) & 0xFF)

    def test_payload_limit(self):
        with self.assertRaises(ValueError):
            build_frame(MsgType.EVT_TEXT, b"x" * (MAX_PAYLOAD + 1))

    def test_parser_roundtrip(self):
        parser = FrameParser()
        frame = build_frame(MsgType.CMD_VELOCITY, encode_velocity(0.25, -0.1, 0.5))
        result = None
        for byte in frame:
            result = parser.feed(byte)
        self.assertIsNotNone(result)
        msg_type, payload = result
        self.assertEqual(msg_type, MsgType.CMD_VELOCITY)
        vx, vy, wz = struct.unpack("<hhh", payload)
        self.assertAlmostEqual(vx / 1000.0, 0.25, places=3)
        self.assertAlmostEqual(vy / 1000.0, -0.1, places=3)
        self.assertAlmostEqual(wz / 1000.0, 0.5, places=3)

    def test_parser_resync_on_garbage(self):
        parser = FrameParser()
        frame = build_frame(MsgType.EVT_HEARTBEAT, b"\x00\x01")
        garbage = b"\x12\x34\xA5\x00\x00" + frame
        results = []
        for byte in garbage:
            result = parser.feed(byte)
            if result is not None:
                results.append(result)
        self.assertEqual(len(results), 1)
        self.assertEqual(results[0][0], MsgType.EVT_HEARTBEAT)

    def test_parser_rejects_bad_crc(self):
        parser = FrameParser()
        frame = bytearray(build_frame(MsgType.PING, b""))
        frame[-1] ^= 0xFF  # corrupt CRC high byte
        result = None
        for byte in frame:
            result = parser.feed(byte)
        self.assertIsNone(result)
        self.assertEqual(parser.crc_error_count, 1)

    def test_two_frames_back_to_back(self):
        parser = FrameParser()
        stream = build_frame(MsgType.PING) + build_frame(
            MsgType.CMD_ENABLE, b"\x00")
        got = []
        for byte in stream:
            result = parser.feed(byte)
            if result is not None:
                got.append(result[0])
        self.assertEqual(got, [MsgType.PING, MsgType.CMD_ENABLE])

    def test_max_frame_size(self):
        frame = build_frame(MsgType.EVT_TEXT, b"x" * MAX_PAYLOAD)
        self.assertEqual(len(frame), MAX_FRAME)


class TestPayloads(unittest.TestCase):
    def test_decode_odom_scaling(self):
        payload = struct.pack("<iihhhH", 1234, -5678, 9000, -250, 157, 4242)
        odom = decode_odom(payload)
        self.assertAlmostEqual(odom["x_m"], 1.234)
        self.assertAlmostEqual(odom["y_m"], -5.678)
        self.assertAlmostEqual(odom["theta_deg"], 90.0)
        self.assertAlmostEqual(odom["v_mps"], -0.25)
        self.assertAlmostEqual(odom["w_rps"], 0.157)
        self.assertEqual(odom["seq"], 4242)

    def test_decode_status(self):
        payload = struct.pack("<hhBIH", 11100, 800, 1, 0x40, 7)
        status = decode_status(payload)
        self.assertAlmostEqual(status["battery_v"], 11.1)
        self.assertAlmostEqual(status["current_a"], 0.8)
        self.assertEqual(status["state"], 1)
        self.assertEqual(status["faults"], 0x40)  # IMU_TIMEOUT
        self.assertEqual(status["seq"], 7)

    def test_decode_scan_invalid_sectors(self):
        payload = struct.pack("<16B", *([30] * 15 + [255]))
        sectors = decode_scan(payload)
        self.assertEqual(sectors[0], 0.3)
        self.assertIsNone(sectors[-1])

    def test_decode_imu(self):
        payload = struct.pack("<hhhhhh", 5, -5, 17999, 0, 0, -164)
        imu = decode_imu(payload)
        self.assertAlmostEqual(imu["yaw_deg"], 179.99)
        self.assertAlmostEqual(imu["gz_dps"], -1.64)

    def test_decode_encoders(self):
        payload = struct.pack("<ii", 132000, -132000)
        self.assertEqual(decode_encoders(payload), [132000, -132000])

    def test_decode_power(self):
        payload = struct.pack("<hhh", 11050, 1500, 425)
        power = decode_power(payload)
        self.assertAlmostEqual(power["battery_v"], 11.05)
        self.assertAlmostEqual(power["temperature_c"], 42.5)

    def test_encode_set_pid_layout(self):
        payload = encode_set_pid(2, 1.5, 0.05, 0.01)
        self.assertEqual(len(payload), 13)
        index, kp, ki, kd = struct.unpack("<Biii", payload)
        self.assertEqual(index, 2)
        self.assertEqual(kp, 15000)   # 1.5 * 1e4
        self.assertEqual(ki, 500)
        self.assertEqual(kd, 100)

    def test_encode_enable(self):
        self.assertEqual(encode_enable(True), b"\x01")
        self.assertEqual(encode_enable(False), b"\x00")

    def test_can_frame_codec(self):
        payload = encode_can_frame(0x100, b"\x01\x02")
        can_id, data = decode_can_frame(payload)
        self.assertEqual(can_id, 0x100)
        self.assertEqual(data, b"\x01\x02")

    def test_encode_velocity_clamps(self):
        payload = encode_velocity(100.0, 0.0, 0.0)  # way above int16 range
        vx = struct.unpack("<hhh", payload)[0]
        self.assertEqual(vx, 32767)


class TestKinematicsMirror(unittest.TestCase):
    def test_omni_x_inverse_matches_firmware(self):
        """vx=0.2, vy=0, wz=0 -> FL=RL=FR=RR = 0.2/sqrt(2)."""
        fl, fr, rl, rr = body_to_wheels(0.2, 0.0, 0.0)
        expected = 0.2 / (2.0 ** 0.5)
        for value in (fl, fr, rl, rr):
            self.assertAlmostEqual(value, expected, places=6)

    def test_omni_x_spin_only(self):
        """Pure yaw: FL/RL positive, FR/RR negative (X geometry)."""
        fl, fr, rl, rr = body_to_wheels(0.0, 0.0, 1.0)
        self.assertGreater(fl, 0.0)
        self.assertGreater(rl, 0.0)
        self.assertLess(fr, 0.0)
        self.assertLess(rr, 0.0)

    def test_forward_roundtrip(self):
        wheels = body_to_wheels(0.3, -0.1, 0.4)
        vx, vy, wz = wheels_to_body(wheels)
        self.assertAlmostEqual(vx, 0.3, places=6)
        self.assertAlmostEqual(vy, -0.1, places=6)
        self.assertAlmostEqual(wz, 0.4, places=6)


if __name__ == "__main__":
    unittest.main()
