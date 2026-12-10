
import socket
import time

from backend.app.udp_server import UDPServer
from backend.app.rover_manager import RoverManager
from protocol.packet import Packet, CMD_PACKET, TEL_PACKET, encode_packet


def test_udp_server_receives_telemetry():
    server = UDPServer(
        host="127.0.0.1",
        port=5005,
    )

    server.start()

    try:
        client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        packet = Packet(
            robot_id=1,
            packet_type=TEL_PACKET,
            session_id=1234,
            sequence=1,
            battery_mv=7400,
            rover_state=1,
        )

        client.sendto(
            encode_packet(packet),
            ("127.0.0.1", 5005),
        )

        deadline = time.monotonic() + 2.0

        while (
            server.received_packets == 0
            and time.monotonic() < deadline
        ):
            time.sleep(0.01)

        assert server.received_packets == 1
        assert server.invalid_packets == 0

    finally:
        client.close()
        server.stop()


def _send_and_wait(server, client, packet):
    client.sendto(encode_packet(packet), server.socket.getsockname())
    deadline = time.monotonic() + 2.0
    while (server.received_packets + server.invalid_packets == 0
           and time.monotonic() < deadline):
        time.sleep(0.01)


def _send_bytes_and_wait(server, client, data):
    client.sendto(data, server.socket.getsockname())
    deadline = time.monotonic() + 2.0
    while (server.received_packets + server.invalid_packets == 0
           and time.monotonic() < deadline):
        time.sleep(0.01)


def test_udp_server_applies_registered_rover_telemetry():
    manager = RoverManager()
    manager.register_rover(4)
    server = UDPServer(host="127.0.0.1", port=0, rover_manager=manager)
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.start()

    try:
        _send_and_wait(server, client, Packet(
            robot_id=4,
            packet_type=TEL_PACKET,
            velocity_mm_s=850,
            angular_velocity_mrad_s=120,
            fault_flags=5,
            rover_state=2,
        ))

        status = manager.get_rover_status(4)
        assert status["state"] == "MOVING"
        assert status["velocity"] == {"linear": 0.85, "angular": 0.12}
        assert status["fault_flags"] == 5
        assert status["battery"] == 100.0
        assert status["position"] == {"x": 0.0, "y": 0.0, "theta": 0.0}
        assert server.received_packets == 1
        assert server.invalid_packets == 0
    finally:
        client.close()
        server.stop()


def test_udp_server_rejects_unknown_rover_without_counting_received():
    manager = RoverManager()
    manager.register_rover(4)
    manager.register_rover(6)
    before = manager.get_all_rover_status()
    server = UDPServer(host="127.0.0.1", port=0, rover_manager=manager)
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.start()

    try:
        _send_and_wait(server, client, Packet(
            robot_id=5,
            packet_type=TEL_PACKET,
            velocity_mm_s=850,
            rover_state=2,
        ))

        assert server.received_packets == 0
        assert server.invalid_packets == 1
        assert manager.get_all_rover_status() == before
    finally:
        client.close()
        server.stop()


def test_udp_server_counts_command_packet_as_invalid():
    server = UDPServer(host="127.0.0.1", port=0, rover_manager=RoverManager())
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.start()

    try:
        _send_and_wait(server, client, Packet(robot_id=1, packet_type=CMD_PACKET))
        assert server.received_packets == 0
        assert server.invalid_packets == 1
    finally:
        client.close()
        server.stop()


def test_udp_server_counts_malformed_packet_as_invalid():
    server = UDPServer(host="127.0.0.1", port=0)
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.start()

    try:
        valid = bytearray(encode_packet(Packet(robot_id=1, packet_type=TEL_PACKET)))
        valid[-1] ^= 0xFF  # Invalidate CRC32.
        _send_bytes_and_wait(server, client, bytes(valid))
        assert server.received_packets == 0
        assert server.invalid_packets == 1
    finally:
        client.close()
        server.stop()
