
"""
ANTS UDP Communication Server

Receives rover telemetry and sends command packets.
"""

import socket
import threading

from protocol.packet import (
    decode_packet,
    encode_packet,
    Packet,
    TEL_PACKET,
    CMD_PACKET,
    ProtocolError,
)


class UDPServer:

    def __init__(self, host="127.0.0.1", port=5005, rover_manager=None):
        self.host = host
        self.port = port
        self.rover_manager = rover_manager

        self.socket = None
        self.running = False
        self.thread = None

        self.received_packets = 0
        self.invalid_packets = 0
        self._counter_lock = threading.Lock()

    def start(self):
        """Start the UDP server in a background thread."""

        if self.running:
            return

        self.socket = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM,
        )

        self.socket.bind((self.host, self.port))
        self.socket.settimeout(0.5)

        self.running = True

        self.thread = threading.Thread(
            target=self._receive_loop,
            daemon=True,
        )

        self.thread.start()

    def _receive_loop(self):
        """Receive and decode incoming UDP packets."""

        while self.running:

            try:
                data, address = self.socket.recvfrom(1024)

            except socket.timeout:
                continue

            except OSError:
                break

            try:
                packet = decode_packet(data)

                if packet.packet_type != TEL_PACKET:
                    with self._counter_lock:
                        self.invalid_packets += 1
                    continue

                if self.rover_manager is not None:
                    try:
                        self.rover_manager.update_rover_telemetry(packet)
                    except KeyError:
                        with self._counter_lock:
                            self.invalid_packets += 1
                        continue

                with self._counter_lock:
                    self.received_packets += 1

                print(
                    f"Telemetry received from rover "
                    f"{packet.robot_id} at {address}"
                )

            except ProtocolError:
                with self._counter_lock:
                    self.invalid_packets += 1

    def send_command(self, packet, address):
        """Encode and send a command packet."""

        if not self.running or self.socket is None:
            raise RuntimeError("UDP server is not running")

        if packet.packet_type != CMD_PACKET:
            raise ProtocolError("Expected a command packet")

        encoded = encode_packet(packet)

        return self.socket.sendto(encoded, address)

    def stop(self):
        """Stop the UDP server safely."""

        self.running = False

        if self.socket is not None:
            self.socket.close()
            self.socket = None

        if self.thread is not None:
            self.thread.join(timeout=1.0)
            self.thread = None
