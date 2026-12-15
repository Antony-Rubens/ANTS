"""Live UDP telemetry receiver for the Digital Twin dashboard.

The dashboard listens on the laptop port (5005) for the same 28-byte telemetry
packets used by the rover link. Valid packets update the operator world; bad
packets are counted and ignored. The receiver is read-only and never sends a
wheel command.
"""

import socket
import threading
import time

from protocol.network import LAPTOP_PORT
from protocol.packet import TEL_PACKET, ProtocolError, decode_packet


class LiveTelemetryFeed:
    """Receive ANTS telemetry packets and pass them to an operator world."""

    def __init__(self, world, host="127.0.0.1", port=LAPTOP_PORT, clock=None,
                 socket_factory=None):
        self.world = world
        self.host = host
        self.port = int(port)
        self.clock = clock or time.monotonic
        self._socket_factory = socket_factory or (
            lambda: socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        )
        self.socket = None
        self.running = False
        self.thread = None
        self.worker_error = None
        self.packets = 0
        self.invalid_packets = 0
        self._lock = threading.Lock()

    @property
    def local_address(self):
        return self.socket.getsockname() if self.socket is not None else None

    def start(self):
        if self.running:
            return
        sock = self._socket_factory()
        try:
            sock.bind((self.host, self.port))
            sock.settimeout(0.1)
        except OSError:
            sock.close()
            raise
        self.socket = sock
        self.worker_error = None
        self.running = True
        self.world.set_live_feed_status(
            True, self.host, sock.getsockname()[1],
        )
        self.thread = threading.Thread(
            target=self._run, args=(sock,), daemon=True,
        )
        try:
            self.thread.start()
        except Exception:
            self.running = False
            self.thread = None
            self.socket = None
            sock.close()
            self.world.set_live_feed_status(False, self.host, self.port)
            raise

    def _run(self, sock):
        try:
            while self.running:
                try:
                    data, _address = sock.recvfrom(1024)
                except socket.timeout:
                    continue
                except OSError as exc:
                    if self.running:
                        self.worker_error = exc
                        self.running = False
                    break
                try:
                    packet = decode_packet(data)
                except ProtocolError:
                    self._count_invalid()
                    continue
                if packet.packet_type != TEL_PACKET:
                    self._count_invalid()
                    continue
                try:
                    self.world.apply_telemetry(packet, now=time.time())
                except (KeyError, ValueError):
                    self._count_invalid()
                    continue
                with self._lock:
                    self.packets += 1
        except Exception as exc:
            if self.running:
                self.worker_error = exc
                self.running = False

    def _count_invalid(self):
        with self._lock:
            self.invalid_packets += 1
        self.world.note_invalid_live_packet()

    def stop(self):
        self.running = False
        sock, self.socket = self.socket, None
        if sock is not None:
            sock.close()
        thread, self.thread = self.thread, None
        if thread is not None and thread is not threading.current_thread():
            thread.join()
        if self.world is not None:
            self.world.set_live_feed_status(False, self.host, self.port)
        if self.worker_error is not None:
            error, self.worker_error = self.worker_error, None
            raise RuntimeError("live telemetry worker failed") from error

    def status(self):
        with self._lock:
            packets = self.packets
            invalid = self.invalid_packets
        return {
            "running": self.running,
            "host": self.host,
            "port": self.local_address[1] if self.local_address else self.port,
            "packets": packets,
            "invalid_packets": invalid,
            "worker_error": str(self.worker_error) if self.worker_error else "",
        }
