
"""
ANTS Communication Protocol
Candidate Version 1.0

28-byte little-endian binary packet.
CRC32 covers bytes 0 through 23.
"""

import struct
import zlib
from dataclasses import dataclass


# Protocol constants
PROTOCOL_VERSION = 1

CMD_MAGIC = 0xAA
TEL_MAGIC = 0x55

CMD_PACKET = 1
TEL_PACKET = 2

PACKET_SIZE = 28

# Binary packet structure
PACKET_FORMAT = "<BBBBIIhhHHHBBI"
PACKET_STRUCT = struct.Struct(PACKET_FORMAT)

# First 24 bytes, excluding CRC32
PAYLOAD_FORMAT = "<BBBBIIhhHHHBB"
PAYLOAD_STRUCT = struct.Struct(PAYLOAD_FORMAT)


# Command definitions
COMMANDS = {
    0: "STOP",
    1: "VEL",
    2: "HEARTBEAT",
    3: "ARM",
    4: "DISARM",
    5: "ESTOP",
    6: "ESTOP_RESET",
}
STOP = 0
VEL = 1
HEARTBEAT = 2
ARM = 3
DISARM = 4
ESTOP = 5
ESTOP_RESET = 6

# Rover state definitions
ROVER_STATES = {
    0: "UNARMED",
    1: "IDLE",
    2: "MOVING",
    3: "WATCHDOG",
    4: "OBSTACLE",
    5: "STALL",
    6: "ESTOP",
}

# Fault bits 11-15 are reserved.
RESERVED_FAULT_MASK = 0xF800


class ProtocolError(ValueError):
    """Raised when a protocol packet is invalid."""


@dataclass
class Packet:
    robot_id: int
    packet_type: int

    session_id: int = 0
    sequence: int = 0

    velocity_mm_s: int = 0
    angular_velocity_mrad_s: int = 0

    battery_mv: int = 0
    lease_ms: int = 0
    fault_flags: int = 0

    command: int = 0
    rover_state: int = 0


def validate_packet(packet):
    """Validate protocol fields before encoding."""

    if packet.packet_type not in (CMD_PACKET, TEL_PACKET):
        raise ProtocolError("Invalid packet type")

    if not 0 <= packet.robot_id <= 255:
        raise ProtocolError("Robot ID must fit in one byte")

    if not 0 <= packet.session_id <= 0xFFFFFFFF:
        raise ProtocolError("Invalid session ID")

    if not 0 <= packet.sequence <= 0xFFFFFFFF:
        raise ProtocolError("Invalid sequence number")

    if not -32768 <= packet.velocity_mm_s <= 32767:
        raise ProtocolError("Invalid linear velocity")

    if not -32768 <= packet.angular_velocity_mrad_s <= 32767:
        raise ProtocolError("Invalid angular velocity")

    if not 0 <= packet.battery_mv <= 65535:
        raise ProtocolError("Invalid battery voltage")

    if not 0 <= packet.lease_ms <= 65535:
        raise ProtocolError("Invalid command lease")

    if not 0 <= packet.fault_flags <= 65535:
        raise ProtocolError("Invalid fault flags")

    if packet.fault_flags & RESERVED_FAULT_MASK:
        raise ProtocolError("Reserved fault bits must be zero")

    if packet.command not in COMMANDS:
        raise ProtocolError("Invalid command")

    if packet.rover_state not in ROVER_STATES:
        raise ProtocolError("Invalid rover state")


def encode_packet(packet):
    """Convert a Packet object into exactly 28 bytes."""

    validate_packet(packet)

    magic = CMD_MAGIC if packet.packet_type == CMD_PACKET else TEL_MAGIC

    payload = PAYLOAD_STRUCT.pack(
        magic,
        PROTOCOL_VERSION,
        packet.packet_type,
        packet.robot_id,
        packet.session_id,
        packet.sequence,
        packet.velocity_mm_s,
        packet.angular_velocity_mrad_s,
        packet.battery_mv,
        packet.lease_ms,
        packet.fault_flags,
        packet.command,
        packet.rover_state,
    )

    crc = zlib.crc32(payload) & 0xFFFFFFFF

    encoded = payload + struct.pack("<I", crc)

    if len(encoded) != PACKET_SIZE:
        raise ProtocolError("Encoded packet has incorrect length")

    return encoded


def decode_packet(data):
    """Validate and decode a 28-byte packet."""

    if len(data) != PACKET_SIZE:
        raise ProtocolError("Packet must be exactly 28 bytes")

    fields = PACKET_STRUCT.unpack(data)

    (
        magic,
        version,
        packet_type,
        robot_id,
        session_id,
        sequence,
        velocity,
        angular_velocity,
        battery,
        lease,
        faults,
        command,
        rover_state,
        received_crc,
    ) = fields

    expected_magic = (
        CMD_MAGIC if packet_type == CMD_PACKET
        else TEL_MAGIC if packet_type == TEL_PACKET
        else None
    )

    if expected_magic is None or magic != expected_magic:
        raise ProtocolError("Invalid magic or packet type")

    if version != PROTOCOL_VERSION:
        raise ProtocolError("Unsupported protocol version")

    calculated_crc = zlib.crc32(data[:24]) & 0xFFFFFFFF

    if calculated_crc != received_crc:
        raise ProtocolError("CRC32 validation failed")

    packet = Packet(
        robot_id=robot_id,
        packet_type=packet_type,
        session_id=session_id,
        sequence=sequence,
        velocity_mm_s=velocity,
        angular_velocity_mrad_s=angular_velocity,
        battery_mv=battery,
        lease_ms=lease,
        fault_flags=faults,
        command=command,
        rover_state=rover_state,
    )

    validate_packet(packet)

    return packet
