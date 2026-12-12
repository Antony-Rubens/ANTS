import socket
import threading

import pytest

from backend.app.demo_runner import DemoRunner
from perception.pose_feeder import StaticPoseFeeder


def make_demo(*args, **kwargs):
    """A demo with an explicit fixed pose, because tests have no camera."""

    return DemoRunner(*args, pose_feeder=StaticPoseFeeder(), **kwargs)
from backend.app.udp_server import UDPServer
from hil.mock_rover import MockRover
from hil.udp_runner import HILRunner, PeriodicSchedule
from protocol.packet import (ARM, CMD_PACKET, ESTOP, ESTOP_RESET, Packet,
                             STOP, TEL_PACKET, VEL, decode_packet,
                             encode_packet)


class FakeClock:
    def __init__(self, now=0.0):
        self.now = now

    def __call__(self):
        return self.now


class ObservedLock:
    """Lock wrapper that signals when a second lifecycle acquisition waits."""

    def __init__(self):
        self._lock = threading.Lock()
        self._count_lock = threading.Condition()
        self._acquisitions = 0
        self.contended = threading.Event()

    def __enter__(self):
        with self._count_lock:
            self._acquisitions += 1
            if self._acquisitions > 1:
                self.contended.set()
            self._count_lock.notify_all()
        self._lock.acquire()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self._lock.release()

    def wait_for_acquisitions(self, count, timeout=1):
        with self._count_lock:
            return self._count_lock.wait_for(
                lambda: self._acquisitions >= count, timeout=timeout)


def test_hil_timeout_boundary_before_at_after():
    clock = FakeClock()
    rover = MockRover(1, clock=clock)
    rover.arm()
    rover.set_velocity(0.5, 0)
    clock.now = 0.999
    rover.update(0)
    assert rover.state == "MOVING"
    clock.now = 1.0
    rover.update(0)
    assert rover.state == "WATCHDOG"
    clock.now = 1.001
    rover.update(0)
    assert rover.state == "WATCHDOG"
    assert (rover.linear_velocity, rover.angular_velocity) == (0.0, 0.0)


@pytest.mark.parametrize("elapsed, expired", [(2.999, False), (3.0, True), (3.001, True)])
def test_endpoint_expiry_boundary(elapsed, expired):
    clock = FakeClock(10.0)
    server = UDPServer(endpoint_ttl=3.0, clock=clock)
    server._endpoints[7] = (("127.0.0.1", 1234), 10.0)
    clock.now += elapsed
    assert (server.get_endpoint(7) is None) is expired


@pytest.mark.parametrize("linear, angular", [(-32.768, -32.768), (32.767, 32.767)])
def test_signed_velocity_conversion_boundaries(linear, angular):
    runner = make_demo()
    packet = runner._packet(1, VEL, linear, angular)
    assert packet.velocity_mm_s == round(linear * 1000)
    assert packet.angular_velocity_mrad_s == round(angular * 1000)


@pytest.mark.parametrize("linear, angular", [(32.768, 0), (-32.769, 0), (0, 32.768), (0, -32.769)])
def test_signed_velocity_overflow_rejected(linear, angular):
    runner = make_demo()
    with pytest.raises(ValueError):
        runner._packet(1, VEL, linear, angular)


def test_independent_100ms_telemetry_schedules():
    first = PeriodicSchedule(0.1, 0.0)
    second = PeriodicSchedule(0.1, 0.05)
    assert first.due(0.0)
    assert not first.due(0.099)
    assert first.due(0.1)
    assert second.due(0.05)
    assert not second.due(0.149)
    assert second.due(0.15)


def test_stop_cancels_refresh_and_prevents_stale_velocity():
    runner = make_demo()
    sent = []

    class FakeServer:
        running = True
        def send_to_rover(self, packet):
            sent.append(packet.command)
            return 28

    runner.server = FakeServer()
    runner.move(1, 0.2, 0)
    event, thread = runner._refresh[1]
    runner.stop_rover(1)
    assert event.is_set()
    assert not thread.is_alive()
    assert sent == [VEL, STOP]
    assert runner._refresh == {}


@pytest.mark.parametrize("action,command", [
    ("stop_rover", STOP), ("disarm", 4), ("estop", ESTOP),
])
def test_blocked_refresh_finishes_before_safety_command(action, command):
    runner = make_demo()
    send_lock = ObservedLock()
    runner._send_locks[1] = send_lock
    entered = threading.Event()
    release = threading.Event()
    sent = []
    calls = 0

    class DelayedServer:
        running = True
        def send_to_rover(self, packet):
            nonlocal calls
            calls += 1
            if packet.command == VEL and calls > 1:
                entered.set()
                assert release.wait(2)
            sent.append(packet.command)
            return 28

    runner.server = DelayedServer()
    runner.REFRESH_INTERVAL = 0.01
    runner.move(1, 0.2, 0)
    assert entered.wait(1)
    finished = threading.Event()
    command_thread = threading.Thread(
        target=lambda: (getattr(runner, action)(1), finished.set()))
    command_thread.start()
    assert send_lock.wait_for_acquisitions(3)
    release.set()
    command_thread.join(1)
    assert not command_thread.is_alive()
    assert finished.is_set()
    assert sent[-1] == command
    assert VEL not in sent[sent.index(command) + 1:]


def test_reset_estop_after_a_latch_sends_the_reset_packet():
    runner = make_demo()
    sent = []

    class FakeServer:
        running = True
        def send_to_rover(self, packet):
            sent.append(packet.command)
            return 28

    runner.server = FakeServer()
    runner.estop(1)
    runner.reset_estop(1)
    assert sent == [ESTOP, ESTOP_RESET]


@pytest.mark.parametrize("action,command", [
    ("stop_rover", STOP), ("disarm", 4), ("estop", ESTOP),
])
def test_safety_command_racing_initial_velocity_invalidates_lifecycle(
        action, command):
    runner = make_demo()
    runner.REFRESH_INTERVAL = 60
    lifecycle_lock = ObservedLock()
    runner._lifecycle_locks[1] = lifecycle_lock
    entered = threading.Event()
    release = threading.Event()
    safety_started = threading.Event()
    sent = []

    class InitialSendBarrier:
        running = True
        def send_to_rover(self, packet):
            if packet.command == VEL and not entered.is_set():
                entered.set()
                assert release.wait(2)
            sent.append(packet.command)
            return 28

    runner.server = InitialSendBarrier()
    moving = threading.Thread(target=runner.move, args=(1, 0.2, 0))
    moving.start()
    assert entered.wait(1)

    def issue_safety_command():
        safety_started.set()
        getattr(runner, action)(1)

    safety = threading.Thread(target=issue_safety_command)
    safety.start()
    assert safety_started.wait(1)
    assert lifecycle_lock.contended.wait(1)
    release.set()
    moving.join(1)
    safety.join(1)
    assert not moving.is_alive()
    assert not safety.is_alive()
    assert sent == [VEL, command]
    assert runner._refresh == {}


def test_concurrent_moves_leave_one_authoritative_refresh_worker():
    runner = make_demo()
    runner.REFRESH_INTERVAL = 60
    shutdown_lock = ObservedLock()
    runner._shutdown_lock = shutdown_lock
    entered = threading.Event()
    release = threading.Event()
    send_count = 0
    sent = []

    class FirstSendBarrier:
        running = True
        def send_to_rover(self, packet):
            nonlocal send_count
            send_count += 1
            if send_count == 1:
                entered.set()
                assert release.wait(2)
            sent.append(packet.command)
            return 28

    runner.server = FirstSendBarrier()
    refresh_workers = []
    original_refresh_loop = runner._refresh_loop
    def track_refresh_worker(*args):
        refresh_workers.append(threading.current_thread())
        original_refresh_loop(*args)
    runner._refresh_loop = track_refresh_worker
    first = threading.Thread(target=runner.move, args=(1, 0.2, 0))
    second_started = threading.Event()
    def second_move():
        second_started.set()
        runner.move(1, 0.4, 0)
    second = threading.Thread(target=second_move)
    first.start()
    assert entered.wait(1)
    # The first move cannot publish its worker until the initial send returns.
    second.start()
    assert second_started.wait(1)
    assert shutdown_lock.wait_for_acquisitions(2)
    release.set()
    first.join(1)
    second.join(1)
    assert not first.is_alive()
    assert not second.is_alive()
    assert sent == [VEL, VEL]
    assert len(runner._refresh) == 1
    assert len(refresh_workers) == 2
    event, active_thread = runner._refresh[1]
    assert not event.is_set()
    assert active_thread.is_alive()
    # There is only one tracked lifecycle; replacing it stopped the first.
    assert sum(thread.is_alive() for thread in refresh_workers) == 1
    runner.stop_rover(1)
    assert not active_thread.is_alive()


def test_repeated_move_replaces_previous_refresh_lifecycle():
    runner = make_demo()
    runner.REFRESH_INTERVAL = 60
    sent = []
    class FakeServer:
        running = True
        def send_to_rover(self, packet):
            sent.append((packet.command, packet.velocity_mm_s))
            return 28
    runner.server = FakeServer()
    runner.move(1, 0.2, 0)
    old_event, old_thread = runner._refresh[1]
    runner.move(1, 0.4, 0)
    new_event, new_thread = runner._refresh[1]
    assert old_event.is_set()
    assert not old_thread.is_alive()
    assert new_event is not old_event
    assert new_thread.is_alive()
    # The manager clamps the requested 0.4 m/s to its 0.25 m/s limit.
    assert sent == [(VEL, 200), (VEL, 250)]
    runner.stop_rover(1)


def _runner_with_failing_refresh(interval=0.01):
    runner = make_demo()
    runner.REFRESH_INTERVAL = interval
    refresh_entered = threading.Event()
    release_refresh = threading.Event()
    send_count = 0

    class FailingServer:
        running = False
        stop_calls = 0
        def send_to_rover(self, packet):
            nonlocal send_count
            if packet.command == VEL:
                send_count += 1
                if send_count > 1:
                    refresh_entered.set()
                    if interval is None:
                        assert release_refresh.wait(2)
                    raise OSError("simulated refresh send failure")
            return 28
        def stop(self):
            self.stop_calls += 1

    runner.server = FailingServer()
    return runner, refresh_entered, release_refresh


def _pause_after_refresh_error(runner):
    recorded = threading.Event()
    release_exit = threading.Event()
    original = runner._record_refresh_error

    def record_then_pause(robot_id, error):
        original(robot_id, error)
        recorded.set()
        assert release_exit.wait(2)

    runner._record_refresh_error = record_then_pause
    return recorded, release_exit


def _observe_thread_join(thread):
    joining = threading.Event()
    original = thread.join

    def observed_join(*args, **kwargs):
        joining.set()
        return original(*args, **kwargs)

    thread.join = observed_join
    return joining


def test_refresh_send_failure_is_recorded_and_joined_by_stop():
    runner, refresh_entered, _release = _runner_with_failing_refresh()
    runner.move(1, 0.2, 0)
    assert refresh_entered.wait(1)
    worker = runner._refresh_workers[1][0][1]
    worker.join(1)
    assert not worker.is_alive()
    assert len(runner._worker_errors) == 1
    with pytest.raises(RuntimeError, match="VEL refresh worker failed") as error:
        runner.stop()
    assert isinstance(error.value.__cause__, OSError)
    assert runner._refresh_workers[1] == []
    assert not worker.is_alive()
    with pytest.raises(RuntimeError, match="VEL refresh worker failed"):
        runner.stop()
    assert runner._worker_errors[0][1] is error.value.__cause__


def test_stop_joins_worker_paused_after_recording_failure():
    runner, refresh_entered, _release = _runner_with_failing_refresh()
    recorded, release_exit = _pause_after_refresh_error(runner)
    runner.move(1, 0.2, 0)
    assert refresh_entered.wait(1)
    assert recorded.wait(1)
    worker = runner._refresh_workers[1][0][1]
    assert worker.is_alive()
    joining = _observe_thread_join(worker)
    stop_errors = []
    stopper = threading.Thread(target=lambda: _capture_stop(runner, stop_errors))
    stopper.start()
    assert joining.wait(1)
    assert worker.is_alive()
    release_exit.set()
    stopper.join(1)
    assert not stopper.is_alive()
    assert not worker.is_alive()
    assert runner._refresh_workers[1] == []
    assert len(stop_errors) == 1
    assert isinstance(stop_errors[0].__cause__, OSError)


def test_stop_started_before_refresh_failure_records_and_joins_worker():
    # None selects a sender that blocks the refresh send until stop is waiting
    # on the per-rover send lock, proving shutdown has started.
    runner, refresh_entered, release_refresh = _runner_with_failing_refresh(
        interval=None)
    send_lock = ObservedLock()
    runner._send_locks[1] = send_lock
    recorded, release_exit = _pause_after_refresh_error(runner)
    runner.REFRESH_INTERVAL = 0.01
    runner.move(1, 0.2, 0)
    assert refresh_entered.wait(1)
    worker = runner._refresh_workers[1][0][1]
    joining = _observe_thread_join(worker)
    stop_errors = []
    stopper = threading.Thread(target=lambda: _capture_stop(runner, stop_errors))
    stopper.start()
    assert send_lock.wait_for_acquisitions(3)
    release_refresh.set()
    assert recorded.wait(1)
    assert joining.wait(1)
    assert worker.is_alive()
    release_exit.set()
    stopper.join(1)
    assert not stopper.is_alive()
    assert not worker.is_alive()
    assert runner._refresh_workers[1] == []
    assert len(stop_errors) == 1
    assert isinstance(stop_errors[0].__cause__, OSError)
    assert runner._worker_errors[0][1] is stop_errors[0].__cause__
    with pytest.raises(RuntimeError, match="VEL refresh worker failed"):
        runner.stop()


def test_stop_racing_move_before_setup_rejects_move():
    runner = make_demo()
    shutdown_lock = ObservedLock()
    runner._shutdown_lock = shutdown_lock
    cleanup_entered = threading.Event()
    cleanup_release = threading.Event()
    sent = []

    class BlockingServer:
        running = False
        def send_to_rover(self, packet):
            sent.append(packet.command)
        def stop(self):
            cleanup_entered.set()
            assert cleanup_release.wait(2)

    runner.server = BlockingServer()
    stopped = []
    stop_thread = threading.Thread(target=lambda: _capture_stop(runner, stopped))
    stop_thread.start()
    assert cleanup_entered.wait(1)
    move_errors = []
    mover = threading.Thread(
        target=lambda: _capture_move(runner, move_errors))
    mover.start()
    assert shutdown_lock.wait_for_acquisitions(2)
    mover.join(1)
    assert not mover.is_alive()
    assert len(move_errors) == 1
    assert isinstance(move_errors[0], RuntimeError)
    cleanup_release.set()
    stop_thread.join(1)
    assert not stop_thread.is_alive()
    assert stopped == []
    assert sent == []


def test_stop_racing_initial_vel_waits_then_joins_worker():
    runner = make_demo()
    runner.REFRESH_INTERVAL = 60
    shutdown_lock = ObservedLock()
    runner._shutdown_lock = shutdown_lock
    refresh_threads = _track_refresh_threads(runner)
    initial_entered = threading.Event()
    initial_release = threading.Event()
    sent = []

    class InitialBarrierServer:
        running = False
        def send_to_rover(self, packet):
            if packet.command == VEL:
                initial_entered.set()
                assert initial_release.wait(2)
            sent.append(packet.command)
            return 28
        def stop(self):
            pass

    runner.server = InitialBarrierServer()
    mover = threading.Thread(target=runner.move, args=(1, 0.2, 0))
    mover.start()
    assert initial_entered.wait(1)
    stopped = []
    stop_thread = threading.Thread(target=lambda: _capture_stop(runner, stopped))
    stop_thread.start()
    assert shutdown_lock.wait_for_acquisitions(2)
    initial_release.set()
    mover.join(1)
    stop_thread.join(1)
    assert not mover.is_alive()
    assert not stop_thread.is_alive()
    assert stopped == []
    assert sent == [VEL]
    assert runner._refresh == {}
    assert len(refresh_threads) == 1
    assert all(not thread.is_alive() for thread in refresh_threads)
    with pytest.raises(RuntimeError, match="shutting down"):
        runner.move(1, 0.5, 0)
    assert sent == [VEL]


def test_stop_racing_refresh_worker_registration_joins_worker(monkeypatch):
    runner = make_demo()
    runner.REFRESH_INTERVAL = 60
    shutdown_lock = ObservedLock()
    runner._shutdown_lock = shutdown_lock
    refresh_threads = _track_refresh_threads(runner)
    registration_entered = threading.Event()
    registration_release = threading.Event()
    sent = []

    class FakeServer:
        running = False
        def send_to_rover(self, packet):
            sent.append(packet.command)
            return 28
        def stop(self):
            pass

    runner.server = FakeServer()
    original_start = threading.Thread.start
    def blocked_start(thread):
        if thread._target is runner._refresh_loop:
            registration_entered.set()
            assert registration_release.wait(2)
        return original_start(thread)
    monkeypatch.setattr(threading.Thread, "start", blocked_start)

    mover = threading.Thread(target=runner.move, args=(1, 0.2, 0))
    mover.start()
    assert registration_entered.wait(1)
    stopped = []
    stop_thread = threading.Thread(target=lambda: _capture_stop(runner, stopped))
    stop_thread.start()
    assert shutdown_lock.wait_for_acquisitions(2)
    registration_release.set()
    mover.join(1)
    stop_thread.join(1)
    assert not mover.is_alive()
    assert not stop_thread.is_alive()
    assert stopped == []
    assert sent == [VEL]
    assert runner._refresh == {}
    assert len(refresh_threads) == 1
    assert all(not thread.is_alive() for thread in refresh_threads)


def test_concurrent_moves_on_multiple_rovers_are_all_cleaned_up():
    runner = make_demo()
    runner.REFRESH_INTERVAL = 60
    refresh_threads = _track_refresh_threads(runner)
    sent = []
    sent_lock = threading.Lock()

    class FakeServer:
        running = False
        def send_to_rover(self, packet):
            with sent_lock:
                sent.append((packet.robot_id, packet.command))
            return 28
        def stop(self):
            pass

    runner.server = FakeServer()
    movers = [threading.Thread(target=runner.move, args=(robot_id, 0.2, 0))
              for robot_id in (1, 2)]
    for mover in movers:
        mover.start()
    for mover in movers:
        mover.join(1)
        assert not mover.is_alive()
    workers = [runner._refresh[robot_id][1] for robot_id in (1, 2)]
    assert len(workers) == 2
    runner.stop()
    count_after_stop = len(sent)
    assert len(refresh_threads) == 2
    assert all(not worker.is_alive() for worker in refresh_threads)
    with pytest.raises(RuntimeError, match="shutting down"):
        runner.move(1, 0.3, 0)
    with pytest.raises(RuntimeError, match="shutting down"):
        runner.move(2, 0.3, 0)
    runner.stop()
    assert len(sent) == count_after_stop == 2


def _capture_move(runner, errors):
    try:
        runner.move(1, 0.2, 0)
    except Exception as exc:
        errors.append(exc)


def _capture_stop(runner, errors):
    try:
        runner.stop()
    except Exception as exc:
        errors.append(exc)


def _track_refresh_threads(runner):
    threads = []
    original = runner._refresh_loop
    def tracked(*args):
        threads.append(threading.current_thread())
        original(*args)
    runner._refresh_loop = tracked
    return threads


def test_shared_hil_socket_endpoint_and_isolated_udp_commands():
    backend = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    backend.bind(("127.0.0.1", 0))
    backend.settimeout(1)
    runner = HILRunner(backend_address=backend.getsockname())
    runner.start()
    try:
        telemetry = {}
        while len(telemetry) < 2:
            data, source = backend.recvfrom(1024)
            packet = decode_packet(data)
            if packet.packet_type == TEL_PACKET:
                telemetry[packet.robot_id] = source
        assert telemetry[1] == telemetry[2] == runner.local_address

        command = Packet(robot_id=1, packet_type=CMD_PACKET, command=ARM)
        backend.sendto(encode_packet(command), runner.local_address)
        command = Packet(robot_id=1, packet_type=CMD_PACKET, command=VEL,
                         velocity_mm_s=250)
        backend.sendto(encode_packet(command), runner.local_address)
        deadline = __import__("time").monotonic() + 1
        while runner.nodes[0].rover.state != "MOVING":
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.005)
        assert runner.nodes[0].rover.linear_velocity == 0.25
        assert runner.nodes[1].rover.state == "UNARMED"
    finally:
        runner.stop()
        backend.close()


def test_udp_watchdog_and_estop_latch_reset_path():
    backend = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    backend.bind(("127.0.0.1", 0))
    runner = HILRunner(robot_ids=(1,), backend_address=backend.getsockname())
    runner.start()
    try:
        target = runner.local_address
        def send(command, velocity=0):
            backend.sendto(encode_packet(Packet(
                robot_id=1, packet_type=CMD_PACKET, command=command,
                velocity_mm_s=velocity, lease_ms=150)), target)
        send(ARM)
        send(VEL, 250)
        deadline = __import__("time").monotonic() + 0.5
        while runner.nodes[0].rover.state != "MOVING":
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.005)
        deadline = __import__("time").monotonic() + 1.5
        while runner.nodes[0].rover.state != "WATCHDOG":
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.01)
        assert runner.nodes[0].rover.linear_velocity == 0

        send(ARM)
        send(VEL, 250)
        deadline = __import__("time").monotonic() + 0.5
        while runner.nodes[0].rover.state != "MOVING":
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.005)
        send(ESTOP)
        deadline = __import__("time").monotonic() + 0.5
        while runner.nodes[0].rover.state != "ESTOP":
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.005)
        send(ARM)
        send(VEL, 250)
        threading.Event().wait(0.05)
        assert runner.nodes[0].rover.state == "ESTOP"
        assert runner.nodes[0].rover.linear_velocity == 0
        send(ESTOP_RESET)
        deadline = __import__("time").monotonic() + 0.5
        while runner.nodes[0].rover.state != "UNARMED":
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.005)
        threading.Event().wait(0.05)
        assert runner.nodes[0].rover.linear_velocity == 0
    finally:
        runner.stop()
        backend.close()


def test_live_endpoint_routes_expire_independently():
    clock = FakeClock(10)
    server = UDPServer(host="127.0.0.1", port=0, clock=clock)
    clients = [socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2)]
    server.start()
    try:
        for robot_id, client in enumerate(clients, 1):
            client.sendto(encode_packet(Packet(robot_id=robot_id,
                packet_type=TEL_PACKET)), server.local_address)
        deadline = __import__("time").monotonic() + 1
        while any(server.get_endpoint(i) is None for i in (1, 2)):
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.005)
        endpoints = {i: server.get_endpoint(i) for i in (1, 2)}
        assert endpoints[1][1] == clients[0].getsockname()[1]
        assert endpoints[2][1] == clients[1].getsockname()[1]
        clock.now += 2.0
        clients[1].sendto(encode_packet(Packet(robot_id=2,
            packet_type=TEL_PACKET)), server.local_address)
        deadline = __import__("time").monotonic() + 1
        while server.received_packets < 3:
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.005)
        clock.now += 1.0
        assert server.get_endpoint(1) is None
        assert server.get_endpoint(2) == endpoints[2]
    finally:
        server.stop()
        for client in clients:
            client.close()


def test_repeated_stop_and_shutdown_are_safe():
    runner = make_demo(port=0)
    runner.stop()
    runner.stop()


def test_shutdown_closes_shared_hil_and_backend_workers():
    runner = make_demo(host="127.0.0.1", port=0)
    runner.start()
    hil_thread = runner.hil.thread
    backend_thread = runner.server.thread
    runner.stop()
    assert runner.hil is None
    assert runner.server.socket is None
    assert runner.server.thread is None
    assert runner_thread_stopped(hil_thread)
    assert runner_thread_stopped(backend_thread)
    runner.stop()


def runner_thread_stopped(thread):
    return thread is not None and not thread.is_alive()


def test_hil_start_failure_closes_backend_socket(monkeypatch):
    class FailedHIL:
        def __init__(self, **kwargs):
            pass
        def start(self):
            raise OSError("simulated HIL bind failure")

    monkeypatch.setattr("backend.app.demo_runner.HILRunner", FailedHIL)
    runner = make_demo(host="127.0.0.1", port=0)
    with pytest.raises(OSError, match="simulated HIL"):
        runner.start()
    assert runner.server.socket is None
    assert runner.server.thread is None
    assert not runner.server.running


def test_hil_worker_failure_is_recorded_and_surfaced():
    backend = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    backend.bind(("127.0.0.1", 0))
    runner = HILRunner(robot_ids=(1,), backend_address=backend.getsockname())
    runner._send_telemetry = lambda *_: (_ for _ in ()).throw(OSError("send failed"))
    runner.start()
    try:
        deadline = __import__("time").monotonic() + 1
        while runner.running:
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.005)
        with pytest.raises(RuntimeError, match="HIL worker failed"):
            runner.stop()
        assert runner.socket is None
        assert runner.thread is None
    finally:
        runner.stop()
        backend.close()


def test_backend_worker_failure_cleanup_propagates_and_is_idempotent(
        monkeypatch):
    runner = make_demo(host="127.0.0.1", port=0)
    failed = threading.Event()

    def fail_receive(_sock):
        failed.set()
        raise RuntimeError("simulated backend receive failure")

    monkeypatch.setattr(runner.server, "_receive_loop_impl", fail_receive)
    runner.start()
    backend_socket = runner.server.socket
    backend_thread = runner.server.thread
    try:
        assert failed.wait(1)
        backend_thread.join(1)
        assert not backend_thread.is_alive()
        assert runner.server.running is False
        # Simulate the runner flag already having been cleared by its caller;
        # resource state still requires cleanup and error propagation.
        runner.running = False
        with pytest.raises(RuntimeError, match="UDP receive worker failed"):
            runner.stop()
        assert backend_socket.fileno() == -1
        assert runner.server.socket is None
        assert runner.server.thread is None
        assert runner.hil is None
        runner.stop()
        assert backend_socket.fileno() == -1
    finally:
        runner.stop()


def test_bind_failure_leaves_server_stopped():
    occupied = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    occupied.bind(("127.0.0.1", 0))
    host, port = occupied.getsockname()
    server = UDPServer(host, port)
    try:
        with pytest.raises(OSError):
            server.start()
        assert server.running is False
        assert server.socket is None
        assert server.thread is None
    finally:
        occupied.close()
        server.stop()


def test_demo_bind_failure_leaves_runner_stopped():
    occupied = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    occupied.bind(("127.0.0.1", 0))
    host, port = occupied.getsockname()
    runner = make_demo(host, port)
    try:
        with pytest.raises(OSError):
            runner.start()
        assert runner.running is False
        assert runner.server.running is False
        assert runner.server.socket is None
    finally:
        occupied.close()
        runner.stop()


def test_two_rover_demo_command_isolation():
    runner = make_demo(host="127.0.0.1", port=0)
    runner.start()
    try:
        deadline = __import__("time").monotonic() + 2
        while (runner.server.get_endpoint(1) is None
               or runner.server.get_endpoint(2) is None):
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.005)
        runner.arm(1)
        runner.move(1, 0.25, 0.1)
        deadline = __import__("time").monotonic() + 1
        while runner.hil.nodes[0].rover.state != "MOVING":
            assert __import__("time").monotonic() < deadline
            threading.Event().wait(0.005)
        assert runner.hil.nodes[0].rover.linear_velocity == 0.25
        # The bench arms all rovers at start, so rover 2 stays IDLE but still.
        assert runner.hil.nodes[1].rover.state == "IDLE"
        assert runner.hil.nodes[1].rover.linear_velocity == 0.0
        runner.stop_rover(1)
        assert runner.hil.nodes[1].rover.linear_velocity == 0.0
    finally:
        runner.stop()
