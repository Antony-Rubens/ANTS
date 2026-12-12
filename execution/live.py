"""Live supervised path: execution manager and bridge over real UDP (4.4).

This is the path that runs the boot-identity and stop-on-hold rules for real.
It owns one UDP socket. Telemetry comes in from the mock rovers, the bridge
updates the manager, and the supervisor commands go back out as ARM, VEL, STOP,
DISARM or ESTOP packets. The mock rovers check each packet with
CommandAuthority on the receiving side.

The pose source is still a stub: the camera is not wired to this loop yet, so
poses arrive through `update_pose` (the API has a pose endpoint).
"""

import socket
import threading
import time

from execution.bridge import RoverBridge
from execution.manager import ExecutionManager
from hil.udp_runner import HILRunner
from protocol.packet import TEL_PACKET, ProtocolError, decode_packet, encode_packet

DEFAULT_TICK_S = 0.05


class LiveSession:
    """Manager, bridge and mock rovers on one clock and one packet path."""

    def __init__(self, robot_ids=(1, 2, 3), host="127.0.0.1", port=0,
                 manager=None, tick_s=DEFAULT_TICK_S, lease_ms=150,
                 start_hil=True, clock=None, camera=None, pose_source=None,
                 frames=None):
        self.clock = clock or time.monotonic
        self.robot_ids = tuple(robot_ids)
        if len(set(self.robot_ids)) != len(self.robot_ids):
            raise ValueError("robot_ids must be unique")
        keys = tuple(f"r{int(robot_id)}" for robot_id in self.robot_ids)
        self.manager = manager or ExecutionManager(robot_ids=keys)
        self.bridge = RoverBridge(self.manager, lease_ms=lease_ms,
                                  clock=self.clock)
        self.tick_s = tick_s
        self.host = host
        self.port = port
        self.start_hil = start_hil
        self.socket = None
        self.hil = None
        self.address = None
        self.rover_addresses = {}
        self.running = False
        self.thread = None
        self.invalid_telemetry = 0
        self.telemetry_packets = 0
        self.last_error = None
        # The camera path: frames in, poses out through CameraPoseSource.
        self.camera_index = camera
        self.frames_folder = frames
        self.pose_source = pose_source
        self.pose_updates = 0
        self.camera_errors = 0
        self._capture = None

    def start(self):
        if self.running:
            return
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind((self.host, self.port))
            sock.setblocking(False)
        except OSError:
            sock.close()
            raise
        self.socket = sock
        self.address = sock.getsockname()
        if self.camera_index is not None and self.frames_folder is not None:
            sock.close()
            self.socket = None
            self.address = None
            raise RuntimeError("choose a camera or a frame folder, not both")
        if self.camera_index is not None or self.frames_folder is not None:
            if self.pose_source is None:
                sock.close()
                self.socket = None
                self.address = None
                raise RuntimeError(
                    "a camera or a frame folder needs a pose source and a "
                    "calibration"
                )
            try:
                if self.frames_folder is not None:
                    from perception.frame_replay import FrameReplay

                    self._capture = FrameReplay(self.frames_folder)
                else:
                    from perception.camera_source import open_camera

                    self._capture = open_camera(self.camera_index)
            except Exception:
                sock.close()
                self.socket = None
                self.address = None
                raise
        if self.start_hil:
            self.hil = HILRunner(
                robot_ids=self.robot_ids,
                backend_address=self.address,
                clock=self.clock,
                enforce_authority=True,
                # The chassis must allow what the manager allows, or a legal
                # command is rejected as out of range.
                max_speed_m_s=self.manager.max_speed_m_s,
                max_yaw_rad_s=self.manager.max_yaw_rad_s,
            )
            try:
                self.hil.start()
            except Exception:
                self.socket = None
                self.address = None
                sock.close()
                raise
        self.running = True
        self.last_error = None

    def step(self, now=None):
        """Read pending telemetry, then send the commands for this tick."""

        if self.socket is None:
            raise RuntimeError("LiveSession is not started")
        now = self.clock() if now is None else now
        self._grab_poses(now)
        self._drain_telemetry()
        packets = self.bridge.command_packets(now)
        for packet in packets:
            address = self.rover_addresses.get(packet.robot_id)
            if address is None:
                continue
            try:
                self.socket.sendto(encode_packet(packet), address)
            except OSError as exc:
                self.last_error = exc
        return packets

    def _grab_poses(self, now):
        """Read one frame and publish its poses to the manager."""

        if self.pose_source is None or self._capture is None:
            return
        ok, frame = self._capture.read()
        if not ok or frame is None:
            self.camera_errors += 1
            return
        report = self.pose_source.publish(frame, now)
        self.pose_updates += len(self.pose_source.known_robots)
        return report

    def _drain_telemetry(self):
        while True:
            try:
                data, address = self.socket.recvfrom(1024)
            except BlockingIOError:
                return
            except OSError as exc:
                self.last_error = exc
                return
            try:
                packet = decode_packet(data)
            except ProtocolError:
                self.invalid_telemetry += 1
                continue
            if packet.packet_type != TEL_PACKET:
                self.invalid_telemetry += 1
                continue
            self.telemetry_packets += 1
            self.rover_addresses[packet.robot_id] = address
            if not self.bridge.on_telemetry(packet):
                self.invalid_telemetry += 1

    def update_pose(self, pose, now=None):
        self.manager.update_pose(pose, now=now)

    def run_for(self, seconds):
        """Drive the loop for a while. Returns the number of sent packets."""

        deadline = self.clock() + seconds
        sent = 0
        while self.clock() < deadline:
            sent += len(self.step())
            time.sleep(self.tick_s)
        return sent

    def run_forever(self):
        while self.running:
            self.step()
            time.sleep(self.tick_s)

    def start_thread(self):
        self.thread = threading.Thread(target=self.run_forever, daemon=True)
        self.thread.start()
        return self.thread

    def stop(self):
        self.running = False
        thread, self.thread = self.thread, None
        if thread is not None and thread is not threading.current_thread():
            thread.join()
        capture, self._capture = self._capture, None
        if capture is not None:
            capture.release()
        if self.hil is not None:
            hil, self.hil = self.hil, None
            hil.stop()
        sock, self.socket = self.socket, None
        if sock is not None:
            sock.close()

    def status(self):
        return {
            "address": list(self.address) if self.address else None,
            "telemetry_packets": self.telemetry_packets,
            "sent_packets": self.bridge.sent_packets,
            "invalid_telemetry": self.invalid_telemetry,
            "invalid_commands": self.hil.invalid_packets if self.hil else 0,
            "camera": self.camera_index,
            "frames": self.frames_folder,
            "pose_updates": self.pose_updates,
            "camera_errors": self.camera_errors,
            "rovers": [supervisor.status()
                       for _key, supervisor in sorted(self.manager.rovers.items())],
        }
