"""Values that must follow the review documents (Zeroth review)."""

import inspect

from backend.app import demo_runner, udp_server
from execution import authority, supervisor
from perception import frames
from planning import settings
from protocol import network


def test_one_speed_limit_everywhere():
    assert authority.DEFAULT_MAX_SPEED_M_S == 0.25
    assert supervisor.DEFAULT_MAX_SPEED_M_S == 0.25
    assert frames.DEFAULT_MAX_SPEED_M_S == 0.25


def test_udp_ports_follow_the_review_proposal():
    assert network.LAPTOP_PORT == 5005
    assert network.ROVER_PORT == 5006
    assert inspect.signature(udp_server.UDPServer.__init__).parameters["port"].default == 5005
    assert inspect.signature(demo_runner.DemoRunner.__init__).parameters["port"].default == 5005
    assert settings.load_settings()["dashboard"]["live_feed_port"] == network.LAPTOP_PORT
