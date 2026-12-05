
import sys
import struct
import zlib
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]

if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import pytest

from protocol.packet import (
    Packet,
    CMD_PACKET,
    TEL_PACKET,
    PACKET_SIZE,
    ProtocolError,
    encode_packet,
    decode_packet,
)


# Original tests

def test_packet_size():
    packet = Packet(robot_id=1, packet_type=CMD_PACKET)
    encoded = encode_packet(packet)

    assert len(encoded) == PACKET_SIZE
    assert PACKET_SIZE == 28


def test_command_packet_encoding():
    packet = Packet(
        robot_id=1,
        packet_type=CMD_PACKET,
        session_id=1234,
        sequence=10,
        velocity_mm_s=500,
        angular_velocity_mrad_s=200,
        lease_ms=150,
        command=1,
        rover_state=1,
    )

    encoded = encode_packet(packet)

    assert encoded[0] == 0xAA
    assert encoded[1] == 1
    assert encoded[2] == CMD_PACKET


def test_telemetry_packet_encoding():
    packet = Packet(
        robot_id=2,
        packet_type=TEL_PACKET,
        session_id=1234,
        sequence=20,
        battery_mv=7400,
        command=0,
        rover_state=1,
    )

    encoded = encode_packet(packet)

    assert encoded[0] == 0x55
    assert encoded[2] == TEL_PACKET


def test_packet_encode_decode():
    original = Packet(
        robot_id=1,
        packet_type=CMD_PACKET,
        session_id=1234,
        sequence=100,
        velocity_mm_s=500,
        angular_velocity_mrad_s=-200,
        lease_ms=150,
        command=1,
        rover_state=1,
    )

    encoded = encode_packet(original)
    decoded = decode_packet(encoded)

    assert decoded.robot_id == original.robot_id
    assert decoded.session_id == original.session_id
    assert decoded.sequence == original.sequence
    assert decoded.velocity_mm_s == original.velocity_mm_s
    assert decoded.angular_velocity_mrad_s == original.angular_velocity_mrad_s


def test_corrupted_packet_rejected():
    packet = Packet(robot_id=1, packet_type=CMD_PACKET)
    encoded = bytearray(encode_packet(packet))
    encoded[10] ^= 0xFF

    with pytest.raises(ProtocolError):
        decode_packet(bytes(encoded))


def test_invalid_packet_length():
    with pytest.raises(ProtocolError):
        decode_packet(b"\x00" * 10)


def test_invalid_robot_id():
    packet = Packet(robot_id=256, packet_type=CMD_PACKET)

    with pytest.raises(ProtocolError):
        encode_packet(packet)


def test_invalid_command():
    packet = Packet(
        robot_id=1,
        packet_type=CMD_PACKET,
        command=99,
    )

    with pytest.raises(ProtocolError):
        encode_packet(packet)


def test_reserved_fault_bits_rejected():
    packet = Packet(
        robot_id=1,
        packet_type=CMD_PACKET,
        fault_flags=0xF800,
    )

    with pytest.raises(ProtocolError):
        encode_packet(packet)


# Additional decoder robustness tests

def update_crc(encoded):
    """Recalculate CRC after deliberately modifying packet fields."""
    crc = zlib.crc32(encoded[:24]) & 0xFFFFFFFF
    encoded[24:28] = struct.pack("<I", crc)


def test_invalid_command_magic_rejected():
    encoded = bytearray(encode_packet(
        Packet(robot_id=1, packet_type=CMD_PACKET)
    ))

    encoded[0] = 0x00
    update_crc(encoded)

    with pytest.raises(ProtocolError):
        decode_packet(bytes(encoded))


def test_invalid_telemetry_magic_rejected():
    encoded = bytearray(encode_packet(
        Packet(robot_id=1, packet_type=TEL_PACKET)
    ))

    encoded[0] = 0x00
    update_crc(encoded)

    with pytest.raises(ProtocolError):
        decode_packet(bytes(encoded))


def test_unsupported_version_rejected():
    encoded = bytearray(encode_packet(
        Packet(robot_id=1, packet_type=CMD_PACKET)
    ))

    encoded[1] = 99
    update_crc(encoded)

    with pytest.raises(ProtocolError):
        decode_packet(bytes(encoded))


def test_invalid_packet_type_rejected():
    encoded = bytearray(encode_packet(
        Packet(robot_id=1, packet_type=CMD_PACKET)
    ))

    encoded[2] = 99
    update_crc(encoded)

    with pytest.raises(ProtocolError):
        decode_packet(bytes(encoded))


def test_invalid_rover_state_rejected():
    encoded = bytearray(encode_packet(
        Packet(robot_id=1, packet_type=CMD_PACKET)
    ))

    encoded[23] = 99
    update_crc(encoded)

    with pytest.raises(ProtocolError):
        decode_packet(bytes(encoded))


def test_crc_field_corruption_rejected():
    encoded = bytearray(encode_packet(
        Packet(robot_id=1, packet_type=CMD_PACKET)
    ))

    encoded[24] ^= 0xFF

    with pytest.raises(ProtocolError):
        decode_packet(bytes(encoded))
