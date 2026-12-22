# Copyright 2024 Thunders Robotic Team
#
# Pure-Python mirror of firmware/stm32/Middlewares/Communication/protocol.h.
# No ROS dependencies: this module is unit-testable on any host and is the
# single source of truth for the SBC <-> STM32 UART4 link.

"""Thunders wire protocol (frame format, CRC and payload codecs).

Frame layout (little-endian, mirror of the firmware):

    [0]  0xA5 preamble
    [1]  0x5A preamble
    [2]  type      message type (MsgType)
    [3]  len       payload length in bytes (0..MAX_PAYLOAD)
    [4..]          payload
    [-2] crc_lo    CRC-16/CCITT-FALSE over bytes [0..len+3]
    [-1] crc_hi
"""

from __future__ import annotations

import struct

# ---------------------------------------------------------------------- #
# Frame constants (protocol.h)
# ---------------------------------------------------------------------- #
PREAMBLE0 = 0xA5
PREAMBLE1 = 0x5A
HEADER_SIZE = 4
CRC_SIZE = 2
MAX_PAYLOAD = 64
MAX_FRAME = HEADER_SIZE + MAX_PAYLOAD + CRC_SIZE

# Fixed-point scale factors (protocol.h)
VEL_SCALE = 1000.0       # m/s  <-> int16
W_SCALE = 1000.0         # rad/s <-> int16
ANGLE_SCALE = 100.0      # deg  <-> int16
PID_SCALE = 10000.0      # gain <-> int32
TEMP_SCALE = 10.0        # degC <-> int16


class MsgType:
    """Message types shared across the whole robot (protocol.h MsgType)."""

    # Control / session
    PING = 0x01
    ACK = 0x02
    NACK = 0x03
    RESET = 0x04

    # Commands (SBC -> STM32, STM32 -> nodes)
    CMD_VELOCITY = 0x10   # 6 B: vx, vy, wz int16 x1e-3
    CMD_ENABLE = 0x11     # 1 B: 0 = disable, 1 = enable
    CMD_SET_PID = 0x12    # 13 B: index u8, kp/ki/kd int32 x1e-4
    CMD_GET_ODOM = 0x13   # 0 B
    CMD_GET_STATUS = 0x14  # 0 B
    CMD_SERVO = 0x15      # 3 B: servo u8, angle int16 x0.1 deg
    CMD_STEPPER = 0x16    # 7 B: axis u8, pos i32, vel i16

    # Telemetry
    TLM_ODOM = 0x20       # 16 B: x,y i32 mm; theta i16 x0.01 deg; v i16 mm/s;
                          #        w i16 x0.01 rad/s; seq u16
    TLM_STATUS = 0x21     # 11 B: battery mV i16, current mA i16, state u8,
                          #        faults u32, seq u16
    TLM_SCAN = 0x22       # 16 B: 16 sector min distances u8 cm (255 invalid)
    TLM_IMU = 0x24        # 12 B: roll,pitch,yaw i16 x0.01 deg; gx,gy,gz i16 x0.01 dps
    TLM_ENCODERS = 0x25   # 8 B: 2x int32 cumulative ticks
    TLM_POWER = 0x26      # 6 B: battery mV i16, current mA i16, temp i16 x0.1 C

    # Events
    EVT_FAULT = 0x30      # 4 B: fault code u16, argument u16
    EVT_TEXT = 0x31       # <= 48 B debug text
    EVT_HEARTBEAT = 0x32  # 2 B: sender node id

    # CAN bridge (Arduino communication gateway <-> SBC)
    CAN_BRIDGE_TX = 0x40  # 11 B: can id u16, dlc u8, 8 B data
    CAN_BRIDGE_RX = 0x41  # 11 B: same layout, received frame


# Expected payload sizes per message type (Protocol_PayloadSizeValid)
PAYLOAD_SIZES = {
    MsgType.CMD_VELOCITY: 6,
    MsgType.CMD_ENABLE: 1,
    MsgType.CMD_SET_PID: 13,
    MsgType.CMD_GET_ODOM: 0,
    MsgType.CMD_GET_STATUS: 0,
    MsgType.CMD_SERVO: 3,
    MsgType.CMD_STEPPER: 7,
    MsgType.TLM_ODOM: 16,
    MsgType.TLM_STATUS: 11,
    MsgType.TLM_SCAN: 16,
    MsgType.TLM_IMU: 12,
    MsgType.TLM_ENCODERS: 8,
    MsgType.TLM_POWER: 6,
    MsgType.EVT_FAULT: 4,
    MsgType.EVT_HEARTBEAT: 2,
    MsgType.CAN_BRIDGE_TX: 11,
    MsgType.CAN_BRIDGE_RX: 11,
}

MESSAGE_NAMES = {
    MsgType.PING: "PING", MsgType.ACK: "ACK", MsgType.NACK: "NACK",
    MsgType.RESET: "RESET", MsgType.CMD_VELOCITY: "CMD_VELOCITY",
    MsgType.CMD_ENABLE: "CMD_ENABLE", MsgType.CMD_SET_PID: "CMD_SET_PID",
    MsgType.CMD_GET_ODOM: "CMD_GET_ODOM", MsgType.CMD_GET_STATUS: "CMD_GET_STATUS",
    MsgType.CMD_SERVO: "CMD_SERVO", MsgType.CMD_STEPPER: "CMD_STEPPER",
    MsgType.TLM_ODOM: "TLM_ODOM", MsgType.TLM_STATUS: "TLM_STATUS",
    MsgType.TLM_SCAN: "TLM_SCAN", MsgType.TLM_IMU: "TLM_IMU",
    MsgType.TLM_ENCODERS: "TLM_ENCODERS", MsgType.TLM_POWER: "TLM_POWER",
    MsgType.EVT_FAULT: "EVT_FAULT", MsgType.EVT_TEXT: "EVT_TEXT",
    MsgType.EVT_HEARTBEAT: "EVT_HEARTBEAT",
    MsgType.CAN_BRIDGE_TX: "CAN_BRIDGE_TX", MsgType.CAN_BRIDGE_RX: "CAN_BRIDGE_RX",
}

# Firmware CAN identifiers (can_protocol.h) reused by can_bridge.py.
CAN_NODE_MASTER = 0x00
CAN_NODE_MOTOR = 0x01
CAN_NODE_SENSOR = 0x02
CAN_NODE_ACTUATOR = 0x03
CAN_NODE_COMM = 0x04
CAN_NODE_DIAGNOSTICS = 0x05

CAN_ID_HEARTBEAT_BASE = 0x0A0
CAN_ID_MOTOR_VELOCITY = 0x100   # 8 B: 4x int16 wheel speed x1e-3 m/s
CAN_ID_MOTOR_ENABLE = 0x101     # 1 B: enable flag
CAN_ID_ACT_SERVO = 0x110        # 3 B: servo u8, angle int16 x0.1 deg
CAN_ID_ACT_STEPPER = 0x111      # 7 B: axis u8, pos i32, vel i16
CAN_ID_SENSOR_CONFIG = 0x120    # 4 B: imu rate Hz u16, us rate Hz u16
CAN_ID_MASTER_TIME = 0x130      # 4 B: master uptime ms u32

CAN_ID_MOTOR_ENCODERS0 = 0x200  # 8 B: enc0, enc1 int32 ticks
CAN_ID_MOTOR_ENCODERS1 = 0x201  # 8 B: enc2, enc3 int32 ticks
CAN_ID_MOTOR_PWM = 0x210        # 8 B: 4x int16 duty x1e-3 [-1..1]
CAN_ID_MOTOR_CURRENT = 0x211    # 8 B: 4x int16 mA
CAN_ID_SENSOR_DISTANCES = 0x220  # 8 B: 4x uint16 mm
CAN_ID_SENSOR_IMU = 0x221       # 8 B: yaw i16 x0.01deg, gx/gy/gz i16 x0.01dps
CAN_ID_SENSOR_POWER = 0x230     # 6 B: mV u16, mA u16, tempC i16 x0.1
CAN_ID_ACT_STATUS = 0x2E0       # 8 B: servo angles 6x u8 (deg), stepper flags u16
CAN_ID_FAULT_BASE = 0x300

CAN_VEL_SCALE = 1000.0  # m/s <-> int16
CAN_PWM_SCALE = 1000.0  # -1..1 <-> int16
CAN_YAW_SCALE = 100.0   # deg <-> int16
CAN_DPS_SCALE = 100.0   # deg/s <-> int16


# ---------------------------------------------------------------------- #
# CRC + frame handling
# ---------------------------------------------------------------------- #
def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection).

    Reference vector: crc16_ccitt(b'123456789') == 0x29B1.
    """
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(msg_type: int, payload: bytes = b"") -> bytes:
    """Build one wire frame with preamble, type, length and CRC."""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload too large: {len(payload)} > {MAX_PAYLOAD}")
    body = bytearray([PREAMBLE0, PREAMBLE1, msg_type & 0xFF, len(payload)])
    body += payload
    crc = crc16_ccitt(bytes(body))
    body.append(crc & 0xFF)
    body.append((crc >> 8) & 0xFF)
    return bytes(body)


class FrameParser:
    """Byte-oriented frame parser: feed(byte) returns decoded frames."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._buffer = bytearray()
        self._crc_error_count = 0
        self._frame_count = 0

    @property
    def crc_error_count(self) -> int:
        return self._crc_error_count

    @property
    def frame_count(self) -> int:
        return self._frame_count

    def feed(self, byte: int):
        """Feed one received byte; return (msg_type, payload) on a full frame."""
        self._buffer.append(byte & 0xFF)

        if len(self._buffer) < HEADER_SIZE:
            return None

        # Resynchronize on the preamble.
        if (self._buffer[0], self._buffer[1]) != (PREAMBLE0, PREAMBLE1):
            # Drop the first byte and keep scanning.
            self._buffer.pop(0)
            return None

        length = self._buffer[3]
        if length > MAX_PAYLOAD:
            # Illegal length: drop the corrupted preamble pair.
            self._buffer.pop(0)
            return None

        frame_size = HEADER_SIZE + length + CRC_SIZE
        if len(self._buffer) < frame_size:
            return None

        frame = bytes(self._buffer[:frame_size])
        del self._buffer[:frame_size]

        received_crc = frame[-2] | (frame[-1] << 8)
        computed_crc = crc16_ccitt(frame[:-CRC_SIZE])
        if received_crc != computed_crc:
            self._crc_error_count += 1
            return None

        self._frame_count += 1
        return frame[2], frame[HEADER_SIZE:HEADER_SIZE + length]


# ---------------------------------------------------------------------- #
# Command payload encoders (SBC -> STM32)
# ---------------------------------------------------------------------- #
def encode_velocity(vx: float, vy: float, wz: float) -> bytes:
    """ProtoVelocity: 3x int16, m/s and rad/s scaled by 1e-3."""
    raw = [int(round(v * VEL_SCALE)) for v in (vx, vy, wz)]
    return struct.pack("<hhh", *_clamp_i16(raw))


def encode_enable(enabled: bool) -> bytes:
    """ProtoEnable: 1 B, 0 = disable, 1 = enable."""
    return bytes([1 if enabled else 0])


def encode_set_pid(index: int, kp: float, ki: float, kd: float) -> bytes:
    """ProtoSetPid: index u8 + 3x int32 gains scaled by 1e-4."""
    return struct.pack("<Biii", index & 0xFF,
                       int(round(kp * PID_SCALE)),
                       int(round(ki * PID_SCALE)),
                       int(round(kd * PID_SCALE)))


def encode_servo(index: int, angle_deg: float) -> bytes:
    """ProtoServo: servo u8, angle int16 x0.1 deg."""
    return struct.pack("<Bh", index & 0xFF,
                       _clamp_i16([int(round(angle_deg * ANGLE_SCALE))])[0])


def encode_stepper(axis: int, position: int, velocity: int) -> bytes:
    """ProtoStepper: axis u8, pos int32, vel int16."""
    return struct.pack("<Bih", axis & 0xFF, int(position),
                       _clamp_i16([int(velocity)])[0])


def encode_can_frame(can_id: int, data: bytes) -> bytes:
    """ProtoCanFrame for CAN_BRIDGE_TX: id u16, dlc u8, 8 data bytes."""
    if len(data) > 8:
        raise ValueError("CAN payload limited to 8 bytes")
    padded = bytes(data) + b"\x00" * (8 - len(data))
    return struct.pack("<HB", can_id & 0xFFFF, len(data)) + padded


# ---------------------------------------------------------------------- #
# Telemetry payload decoders (STM32 -> SBC)
# ---------------------------------------------------------------------- #
def decode_odom(payload: bytes) -> dict:
    """ProtoOdom -> {x_m, y_m, theta_deg, v_mps, w_rps, seq}."""
    x, y, theta, v, w, seq = struct.unpack("<iihhhH", payload)
    return {
        "x_m": x / 1000.0,
        "y_m": y / 1000.0,
        "theta_deg": theta / ANGLE_SCALE,
        "v_mps": v / 1000.0,
        "w_rps": w / W_SCALE,
        "seq": seq,
    }


def decode_status(payload: bytes) -> dict:
    """ProtoStatus -> {battery_v, current_a, state, faults, seq}."""
    battery_mv, battery_ma, state, faults, seq = struct.unpack("<hhBIH", payload)
    return {
        "battery_v": battery_mv / 1000.0,
        "current_a": battery_ma / 1000.0,
        "state": state,
        "faults": faults,
        "seq": seq,
    }


def decode_scan(payload: bytes) -> list:
    """TLM_SCAN -> 16 sector min distances in meters (None when invalid)."""
    sectors = struct.unpack("<16B", payload)
    return [None if cm >= 255 else cm / 100.0 for cm in sectors]


def decode_imu(payload: bytes) -> dict:
    """ProtoImu -> {roll_deg, pitch_deg, yaw_deg, gx_dps, gy_dps, gz_dps}."""
    roll, pitch, yaw, gx, gy, gz = struct.unpack("<hhhhhh", payload)
    return {
        "roll_deg": roll / ANGLE_SCALE,
        "pitch_deg": pitch / ANGLE_SCALE,
        "yaw_deg": yaw / ANGLE_SCALE,
        "gx_dps": gx / ANGLE_SCALE,
        "gy_dps": gy / ANGLE_SCALE,
        "gz_dps": gz / ANGLE_SCALE,
    }


def decode_encoders(payload: bytes) -> list:
    """TLM_ENCODERS -> [enc0, enc1] cumulative ticks."""
    return list(struct.unpack("<ii", payload))


def decode_power(payload: bytes) -> dict:
    """TLM_POWER -> {battery_v, current_a, temperature_c}."""
    battery_mv, battery_ma, temp = struct.unpack("<hhh", payload)
    return {
        "battery_v": battery_mv / 1000.0,
        "current_a": battery_ma / 1000.0,
        "temperature_c": temp / TEMP_SCALE,
    }


def decode_fault(payload: bytes) -> tuple:
    """EVT_FAULT -> (fault_code, argument)."""
    code, arg = struct.unpack("<HH", payload)
    return code, arg


def decode_can_frame(payload: bytes) -> tuple:
    """ProtoCanFrame -> (can_id, data bytes trimmed to dlc)."""
    can_id, dlc = struct.unpack("<HB", payload[:3])
    data = payload[3:3 + 8]
    return can_id, data[:dlc]


def decode_heartbeat(payload: bytes) -> int:
    """EVT_HEARTBEAT -> sender node id."""
    return struct.unpack("<H", payload)[0]


def _clamp_i16(values: list) -> list:
    """Clamp encoder inputs into the int16 range before packing."""
    return [max(-32768, min(32767, v)) for v in values]


# ---------------------------------------------------------------------- #
# Shared robot conventions (mirror of firmware Core/Inc/motor_control.h)
# ---------------------------------------------------------------------- #
WHEEL_RADIUS = 0.04        # m, 80 mm omni wheels
WHEELBASE_LENGTH = 0.3     # m, L = Lx + Ly
OMNI_S = 0.7071067811865476  # 1/sqrt(2), 45 deg roller factor


def body_to_wheels(vx: float, vy: float, wz: float) -> tuple:
    """Omni-X inverse kinematics (wheel order FL, FR, RL, RR).

    Mirror of the firmware: FL=(vx+vy+wz*L)*s, FR=(vx-vy-wz*L)*s,
    RL=(vx-vy+wz*L)*s, RR=(vx+vy-wz*L)*s with s = 1/sqrt(2), L = Lx+Ly.
    Returns wheel linear speeds in m/s (divide by WHEEL_RADIUS for rad/s)."""
    s = OMNI_S
    length = WHEELBASE_LENGTH
    return (
        (vx + vy + wz * length) * s,
        (vx - vy - wz * length) * s,
        (vx - vy + wz * length) * s,
        (vx + vy - wz * length) * s,
    )


def wheels_to_body(wheels) -> tuple:
    """Omni-X forward kinematics: wheel linear speeds m/s -> (vx, vy, wz)."""
    fl, fr, rl, rr = wheels
    vx = (fl + fr + rl + rr) * OMNI_S / 2.0
    vy = (fl - fr - rl + rr) * OMNI_S / 2.0
    wz = (fl - fr + rl - rr) * OMNI_S / (2.0 * WHEELBASE_LENGTH)
    return vx, vy, wz
