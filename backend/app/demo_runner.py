"""Interactive UDP/HIL demonstration runner; normal startup is unaffected.

The demo drives the same execution manager and bridge as the supervised stack,
so a command follows the same rules: the manager decides, the bridge builds the
packet, and the mock rover checks boot identity, sequence and lease.

The demo gets its poses from the same camera or recorded-frame feeder as the
live stack. There is no fixed bench pose. If you cannot give the demo a camera
or a frame folder, it has no pose and refuses to move.

The one demo concession is that the bench arms the rovers at start, because an
operator jogs them without a planner.
"""

import argparse
import math
import threading
import time

from protocol.network import LAPTOP_PORT
from protocol.packet import CMD_PACKET, Packet
from backend.app.udp_server import UDPServer
from backend.app.rover_manager import RoverManager
from execution.bridge import RoverBridge, robot_key
from execution.manager import ExecutionManager
from hil.udp_runner import HILRunner
from perception.poses import VALID, PoseMessage


class DemoRunner:
    # Zeroth review: speed commands about 20 times a second.
    REFRESH_INTERVAL = 0.05

    def __init__(self, host="127.0.0.1", port=LAPTOP_PORT, clock=None,
                 robot_ids=(1, 2, 3), pose_feeder=None):
        self.clock = clock or time.monotonic
        ids = tuple(robot_ids)
        if len(set(ids)) != len(ids):
            raise ValueError("robot_ids must be unique")
        self.robot_ids = ids
        self.pose_feeder = pose_feeder
        keys = tuple(robot_key(robot_id) for robot_id in ids)
        self.execution = ExecutionManager(robot_ids=keys, clock=self.clock)
        # The bench arms the rovers at start, so the bridge sends VEL first.
        # It still re-arms after a disarm or an ESTOP reset.
        self.bridge = RoverBridge(self.execution, clock=self.clock,
                                  assume_armed=True)
        self.manager = RoverManager()
        for robot_id in ids:
            self.manager.register_rover(robot_id)
        self.server = UDPServer(host=host, port=port,
                                rover_manager=self.manager, clock=self.clock,
                                telemetry_hook=self.bridge.on_telemetry)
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
        if pose_feeder is not None:
            pose_feeder.bind(self.execution)

    # -- lifecycle --------------------------------------------------------
    def start(self):
        if self.running:
            return
        self.server.start()
        try:
            self.hil = HILRunner(
                robot_ids=self.robot_ids,
                backend_address=self.server.local_address,
                clock=self.clock,
                enforce_authority=True,
                max_speed_m_s=self.execution.max_speed_m_s,
                max_yaw_rad_s=self.execution.max_yaw_rad_s,
            )
            self.hil.start()
            for node in self.hil.nodes:
                node.pre_arm()
        except Exception:
            self.server.stop()
            self.hil = None
            raise
        self.running = True

    def set_pose(self, robot_id, x_m, y_m, theta_rad=0.0):
        """Publish one pose by hand, for a quick bench check."""

        pose = PoseMessage(
            robot_id=robot_key(robot_id), x_m=float(x_m), y_m=float(y_m),
            theta_rad=float(theta_rad), t_host_acq=self.clock(),
            frame_seq=1, validity=VALID,
        )
        self.execution.update_pose(pose, now=self.clock())
        return pose

    def _require_robot(self, robot_id):
        if robot_id not in self.robot_ids:
            raise KeyError(f"unknown robot {robot_id}")

    # -- packets ----------------------------------------------------------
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

    def _dispatch(self, robot_id):
        """Refresh the pose, then send this rover's packets from the manager."""

        if self.pose_feeder is not None:
            self.pose_feeder.update(self.clock())
        for packet in self.bridge.command_packets(only=(robot_id,)):
            self.server.send_to_rover(packet)

    # -- operator commands ------------------------------------------------
    def arm(self, robot_id):
        """The bench arms on start; a later move keeps the rover armed."""

        self._require_robot(robot_id)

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
                if self.pose_feeder is not None:
                    self.pose_feeder.update(self.clock())
                self.execution.jog(robot_key(robot_id), linear, angular,
                                   now=self.clock())
                try:
                    with self._send_locks[robot_id]:
                        self._dispatch(robot_id)
                except Exception:
                    self._cancel_refresh(robot_id)
                    self.execution.hold(robot_key(robot_id))
                    raise
                with self._lock:
                    event = threading.Event()
                    thread = threading.Thread(target=self._refresh_loop,
                                              args=(robot_id, event),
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

    def _refresh_loop(self, robot_id, event):
        while not event.wait(self.REFRESH_INTERVAL):
            try:
                with self._send_locks[robot_id]:
                    if event.is_set():
                        return
                    self._dispatch(robot_id)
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
            self.execution.hold(robot_key(robot_id))
            with self._send_locks[robot_id]:
                self._dispatch(robot_id)

    def disarm(self, robot_id):
        with self._lifecycle_locks[robot_id]:
            self._cancel_refresh(robot_id)
            self.execution.disarm(robot_key(robot_id))
            with self._send_locks[robot_id]:
                self._dispatch(robot_id)

    def estop(self, robot_id):
        with self._lifecycle_locks[robot_id]:
            self._cancel_refresh(robot_id)
            self.execution.estop(robot_key(robot_id))
            with self._send_locks[robot_id]:
                self._dispatch(robot_id)

    def reset_estop(self, robot_id):
        with self._lifecycle_locks[robot_id]:
            self._cancel_refresh(robot_id)
            self.execution.reset_estop(robot_key(robot_id))
            with self._send_locks[robot_id]:
                self._dispatch(robot_id)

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


def build_pose_feeder(manager, camera=None, frames=None, homography=None):
    """Camera or recorded frames, with the calibration record they need."""

    from perception.camera_source import CameraPoseSource, load_calibration
    from perception.pose_feeder import PoseFeeder

    if camera is None and frames is None:
        return None
    if homography is None:
        raise ValueError("--camera and --frames need --homography")
    source = CameraPoseSource.from_config(manager, load_calibration(homography))
    return PoseFeeder(manager=manager, pose_source=source, camera=camera,
                      frames=frames)


def main(argv=None):
    parser = argparse.ArgumentParser(description="ANTS interactive demo")
    parser.add_argument("--camera", type=int, default=None)
    parser.add_argument("--frames", default=None)
    parser.add_argument("--homography", default=None)
    parser.add_argument("--port", type=int, default=LAPTOP_PORT)
    args = parser.parse_args(argv)

    runner = DemoRunner(port=args.port)
    try:
        runner.pose_feeder = build_pose_feeder(
            runner.execution, args.camera, args.frames, args.homography)
        if runner.pose_feeder is None:
            print("Give the demo a pose source: --camera 0 --homography FILE "
                  "or --frames DIR --homography FILE.")
            return 2
        runner.pose_feeder.open()
    except (ValueError, RuntimeError) as exc:
        print(f"Pose source failed: {exc}")
        return 2
    runner.start()
    print(f"ANTS UDP/HIL demo ready at {runner.server.local_address}. Type 'help' for commands.")
    print("Rovers are armed at start. Poses come from the camera or frame folder.")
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
                print("vel <id> <linear_m_s> <angular_rad_s> | stop <id> | "
                      "disarm <id> | estop <id> | reset <id> | "
                      "pose <id> <x_m> <y_m> <theta_rad> | quit")
                continue
            robot_id = int(words[1])
            try:
                if action == "arm": runner.arm(robot_id)
                elif action == "vel": runner.move(robot_id, float(words[2]), float(words[3]))
                elif action == "stop": runner.stop_rover(robot_id)
                elif action == "disarm": runner.disarm(robot_id)
                elif action == "estop": runner.estop(robot_id)
                elif action == "reset": runner.reset_estop(robot_id)
                elif action == "pose":
                    runner.set_pose(robot_id, float(words[2]), float(words[3]),
                                    float(words[4]))
                else: print("Unknown command; type 'help'.")
            except (ValueError, RuntimeError, IndexError) as exc:
                print(f"Command failed: {exc}")
    finally:
        runner.stop()
        print("ANTS demo stopped.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
