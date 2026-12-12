"""Interactive UDP/HIL demonstration runner; normal startup is unaffected."""

import math
import threading
import time

from protocol.packet import (
    ARM, CMD_PACKET, DISARM, ESTOP, ESTOP_RESET, Packet, STOP, VEL,
)
from backend.app.udp_server import UDPServer
from backend.app.rover_manager import RoverManager
from hil.udp_runner import HILRunner


class DemoRunner:
    REFRESH_INTERVAL = 0.2

    def __init__(self, host="127.0.0.1", port=5005, clock=None,
                 robot_ids=(1, 2, 3)):
        self.clock = clock or time.monotonic
        ids = tuple(robot_ids)
        if len(set(ids)) != len(ids):
            raise ValueError("robot_ids must be unique")
        self.robot_ids = ids
        self.manager = RoverManager()
        for robot_id in ids:
            self.manager.register_rover(robot_id)
        self.server = UDPServer(host=host, port=port,
                                rover_manager=self.manager, clock=self.clock)
        self.hil = None
        self.running = False
        self._lock = threading.RLock()
        self._shutdown_lock = threading.Lock()
        self._stop_lock = threading.Lock()
        self._shutdown_started = False
        self._sequences = {robot_id: 0 for robot_id in ids}
        self._refresh = {}
        self._refresh_workers = {robot_id: [] for robot_id in ids}
        self._worker_errors = []
        self._send_locks = {robot_id: threading.Lock() for robot_id in ids}
        # Serialize the complete command lifecycle, including refresh-worker
        # replacement, against other movement requests and safety commands.
        self._lifecycle_locks = {robot_id: threading.Lock() for robot_id in ids}

    def start(self):
        if self.running:
            return
        self.server.start()
        try:
            self.hil = HILRunner(
                robot_ids=self.robot_ids,
                backend_address=self.server.local_address,
            )
            self.hil.start()
        except Exception:
            self.server.stop()
            self.hil = None
            raise
        self.running = True

    def _packet(self, robot_id, command, linear=0.0, angular=0.0):
        linear_mm = round(linear * 1000)
        angular_mrad = round(angular * 1000)
        if not -32768 <= linear_mm <= 32767:
            raise ValueError("Linear velocity exceeds signed 16-bit mm/s range")
        if not -32768 <= angular_mrad <= 32767:
            raise ValueError("Angular velocity exceeds signed 16-bit mrad/s range")
        with self._lock:
            seq = self._sequences[robot_id]
            self._sequences[robot_id] = (seq + 1) & 0xFFFFFFFF
        return Packet(robot_id=robot_id, packet_type=CMD_PACKET,
                      sequence=seq, velocity_mm_s=linear_mm,
                      angular_velocity_mrad_s=angular_mrad,
                      lease_ms=1000, command=command)

    def _send(self, robot_id, command, linear=0.0, angular=0.0):
        packet = self._packet(robot_id, command, linear, angular)
        return self.server.send_to_rover(packet)

    def arm(self, robot_id):
        self._send(robot_id, ARM)

    def move(self, robot_id, linear, angular):
        if not all(math.isfinite(value) for value in (linear, angular)):
            raise ValueError("Velocity values must be finite")
        # Lock order: shutdown gate, then per-rover lifecycle, then send lock.
        # stop() releases the shutdown gate before taking lifecycle locks.
        with self._shutdown_lock:
            if self._shutdown_started:
                raise RuntimeError("DemoRunner is shutting down")
            with self._lifecycle_locks[robot_id]:
                self._cancel_refresh(robot_id)
                try:
                    with self._send_locks[robot_id]:
                        self._send(robot_id, VEL, linear, angular)
                except Exception:
                    self._cancel_refresh(robot_id)
                    raise
                with self._lock:
                    event = threading.Event()
                    thread = threading.Thread(target=self._refresh_loop,
                                              args=(robot_id, linear, angular, event),
                                              daemon=True)
                    self._refresh[robot_id] = (event, thread)
                    self._refresh_workers[robot_id].append((event, thread))
                try:
                    thread.start()
                except Exception:
                    event.set()
                    # A failed start normally has no ident. If the runtime did
                    # start it before reporting failure, retain and join it.
                    if thread.ident is not None:
                        thread.join()
                    with self._lock:
                        self._refresh_workers[robot_id] = [
                            item for item in self._refresh_workers[robot_id]
                            if item[1] is not thread
                        ]
                        if self._refresh.get(robot_id, (None, None))[1] is thread:
                            self._refresh.pop(robot_id, None)
                    raise

    def _refresh_loop(self, robot_id, linear, angular, event):
        while not event.wait(self.REFRESH_INTERVAL):
            try:
                with self._send_locks[robot_id]:
                    if event.is_set():
                        return
                    self._send(robot_id, VEL, linear, angular)
            except Exception as exc:
                event.set()
                self._record_refresh_error(robot_id, exc)
                return

    def _record_refresh_error(self, robot_id, error):
        """Retain worker failure until shutdown can report it after joining."""
        # The worker deliberately does not remove its own thread reference.
        with self._lock:
            self._worker_errors.append((robot_id, error))

    def _cancel_refresh(self, robot_id):
        with self._lock:
            workers = list(self._refresh_workers[robot_id])
        for event, _thread in workers:
            event.set()
        if workers:
            # UDPServer's socket timeout bounds the send operation. Wait for
            # any in-flight send before joining, without holding the registry.
            with self._send_locks[robot_id]:
                pass
        current = threading.current_thread()
        for _event, thread in workers:
            if thread is not current:
                thread.join()
        with self._lock:
            terminated = {thread for _event, thread in workers
                          if thread is not current and not thread.is_alive()}
            if terminated:
                self._refresh_workers[robot_id] = [
                    item for item in self._refresh_workers[robot_id]
                    if item[1] not in terminated
                ]
                active = self._refresh.get(robot_id)
                if active and active[1] in terminated:
                    self._refresh.pop(robot_id, None)

    def stop_rover(self, robot_id):
        with self._lifecycle_locks[robot_id]:
            self._cancel_refresh(robot_id)
            with self._send_locks[robot_id]:
                self._send(robot_id, STOP)

    def disarm(self, robot_id):
        with self._lifecycle_locks[robot_id]:
            self._cancel_refresh(robot_id)
            with self._send_locks[robot_id]:
                self._send(robot_id, DISARM)

    def estop(self, robot_id):
        with self._lifecycle_locks[robot_id]:
            self._cancel_refresh(robot_id)
            with self._send_locks[robot_id]:
                self._send(robot_id, ESTOP)

    def reset_estop(self, robot_id):
        with self._lifecycle_locks[robot_id]:
            self._cancel_refresh(robot_id)
            with self._send_locks[robot_id]:
                self._send(robot_id, ESTOP_RESET)

    def stop(self):
        with self._stop_lock:
            # Transition atomically against movement setup. A move already
            # holding this gate completes registration before cleanup begins.
            with self._shutdown_lock:
                self._shutdown_started = True
                self.running = False
            failure = None
            # Flags can be false after a worker failure while its socket still
            # needs closing. Always visit every owned component during shutdown.
            for robot_id in self._lifecycle_locks:
                with self._lifecycle_locks[robot_id]:
                    self._cancel_refresh(robot_id)
            if self.hil:
                try:
                    self.hil.stop()
                except Exception as exc:
                    failure = exc
                self.hil = None
            try:
                self.server.stop()
            except Exception as exc:
                if failure is None:
                    failure = exc
            with self._lock:
                refresh_errors = list(self._worker_errors)
            if failure is None and refresh_errors:
                robot_id, _error = refresh_errors[0]
                failure = RuntimeError(
                    f"VEL refresh worker failed for rover {robot_id}")
            if failure is not None:
                if refresh_errors and failure.__cause__ is None:
                    raise failure from refresh_errors[0][1]
                raise failure


def main():
    runner = DemoRunner()
    runner.start()
    print(f"ANTS UDP/HIL demo ready at {runner.server.local_address}. Type 'help' for commands.")
    try:
        while True:
            try:
                words = input("ants> ").strip().split()
            except KeyboardInterrupt:
                print("\nShutting down ANTS demo.")
                break
            if not words:
                continue
            action = words[0].lower()
            if action in {"quit", "exit"}:
                break
            if action == "help":
                print("arm <id> | vel <id> <linear_m_s> <angular_rad_s> | stop <id> | disarm <id> | estop <id> | reset <id> | quit")
                continue
            robot_id = int(words[1])
            try:
                if action == "arm": runner.arm(robot_id)
                elif action == "vel": runner.move(robot_id, float(words[2]), float(words[3]))
                elif action == "stop": runner.stop_rover(robot_id)
                elif action == "disarm": runner.disarm(robot_id)
                elif action == "estop": runner.estop(robot_id)
                elif action == "reset": runner.reset_estop(robot_id)
                else: print("Unknown command; type 'help'.")
            except (ValueError, RuntimeError, IndexError) as exc:
                print(f"Command failed: {exc}")
    finally:
        runner.stop()
        print("ANTS demo stopped.")


if __name__ == "__main__":
    main()
