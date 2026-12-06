
import socket
import time

from backend.app.udp_server import UDPServer
from protocol.packet import Packet, TEL_PACKET, encode_packet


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
