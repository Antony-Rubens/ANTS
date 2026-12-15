"""Values that must follow the review documents (Zeroth review)."""

import inspect

from backend.app import demo_runner, udp_server
from execution import authority, live, supervisor
from hil import udp_runner
from perception import frames
from planning import maps, settings
from protocol import network


def test_one_speed_limit_everywhere():
    assert authority.DEFAULT_MAX_SPEED_M_S == 0.25
    assert supervisor.DEFAULT_MAX_SPEED_M_S == 0.25
    assert frames.DEFAULT_MAX_SPEED_M_S == 0.25
    assert maps.ROVER_SPEED_M_S == 0.25


def test_udp_ports_follow_the_review_proposal():
    assert network.LAPTOP_PORT == 5005
    assert network.ROVER_PORT == 5006
    assert inspect.signature(udp_server.UDPServer.__init__).parameters["port"].default == 5005
    assert inspect.signature(demo_runner.DemoRunner.__init__).parameters["port"].default == 5005
    assert inspect.signature(udp_runner.HILRunner.__init__).parameters["rover_port"].default == 5006
    assert settings.load_settings()["dashboard"]["live_feed_port"] == network.LAPTOP_PORT


def test_command_and_telemetry_rates_match_the_review():
    assert demo_runner.DemoRunner.REFRESH_INTERVAL == 0.05
    assert live.DEFAULT_TICK_S == 0.05
    assert inspect.signature(udp_runner.HILRunner.__init__).parameters[
        "telemetry_interval"].default == 0.1


def test_arena_scale_matches_the_review_proposal():
    assert maps.CELL_PITCH_M == 0.15
    assert maps.TICKS_PER_M == 40
    assert maps.TICKS_PER_CELL == 6
    assert round(maps.GRID_COLS * maps.CELL_PITCH_M, 2) == 1.65
    assert round(maps.GRID_ROWS * maps.CELL_PITCH_M, 2) == 2.55
