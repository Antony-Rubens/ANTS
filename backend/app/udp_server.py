
"""
ANTS UDP Communication Server

Receives rover telemetry and sends command packets.
"""

import socket
import threading
import time

from protocol.network import LAPTOP_PORT
from protocol.packet import (
    decode_packet,
    encode_packet,
    Packet,
    TEL_PACKET,
    CMD_PACKET,
    ProtocolError,
)


class UDPServer:

    def __init__(self, host="127.0.0.1", port=LAPTOP_PORT, rover_manager=None,
                 endpoint_ttl=3.0, clock=None, telemetry_hook=None):
        self.host = host
        self.port = port
        self.rover_manager = rover_manager
        self.telemetry_hook = telemetry_hook
        self.endpoint_ttl = endpoint_ttl
        self._clock = clock or time.monotonic
        self._endpoints = {}
        self._endpoint_lock = threading.Lock()

        self.socket = None
        self.running = False
        self.thread = None

        self.received_packets = 0
        self.invalid_packets = 0
        self.worker_error = None
        self._counter_lock = threading.Lock()

    def start(self):
        """Start the UDP server in a background thread."""

        if self.running:
            return

        sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM,
        )
        try:
            sock.bind((self.host, self.port))
            sock.settimeout(0.1)
        except OSError:
            sock.close()
            self.socket = None
            self.thread = None
            self.running = False
            raise
        self.socket = sock

        self.running = True

        self.worker_error = None
        self.thread = threading.Thread(
            target=self._receive_loop, args=(sock,),
            daemon=True,
        )
        try:
            self.thread.start()
        except Exception:
            self.running = False
            self.thread = None
            self.socket = None
            sock.close()
            raise

    @property
    def local_address(self):
        return self.socket.getsockname() if self.socket is not None else None

    def _receive_loop(self, sock):
        try:
            self._receive_loop_impl(sock)
        except Exception as exc:
            if self.running:
                self.worker_error = exc
                self.running = False

    def _receive_loop_impl(self, sock):
        """Receive and decode incoming UDP packets."""

        while self.running:

            try:
                data, address = sock.recvfrom(1024)

            except socket.timeout:
                continue

            except OSError:
                if self.running:
                    self.worker_error = OSError("UDP receive socket failed")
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

                with self._endpoint_lock:
                    self._endpoints[packet.robot_id] = (address, self._clock())

                if self.telemetry_hook is not None:
                    self.telemetry_hook(packet)

                with self._counter_lock:
                    self.received_packets += 1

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

    def get_endpoint(self, robot_id):
        """Return a recently observed telemetry endpoint, if still fresh."""
        with self._endpoint_lock:
            endpoint = self._endpoints.get(robot_id)
            if endpoint is None:
                return None
            address, seen = endpoint
            if self._clock() - seen >= self.endpoint_ttl:
                del self._endpoints[robot_id]
                return None
            return address

    def send_to_rover(self, packet):
        address = self.get_endpoint(packet.robot_id)
        if address is None:
            raise RuntimeError(f"No fresh endpoint for rover {packet.robot_id}")
        return self.send_command(packet, address)

    def stop(self):
        """Stop the UDP server safely."""

        self.running = False

        sock, self.socket = self.socket, None
        if sock is not None:
            sock.close()

        if self.thread is not None:
            thread, self.thread = self.thread, None
            thread.join()
        if self.worker_error is not None:
            error, self.worker_error = self.worker_error, None
            raise RuntimeError("UDP receive worker failed") from error
