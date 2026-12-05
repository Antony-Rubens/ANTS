
import sys
from pathlib import Path

BACKEND_DIR = Path(__file__).resolve().parents[1]

if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

from app.main import initialize_system, get_system_status


def test_project_name():
    manager = initialize_system()
    status = get_system_status(manager)

    assert status["project"] == "ANTS"


def test_initial_status():
    manager = initialize_system()
    status = get_system_status(manager)

    assert status["status"] == "RUNNING"


def test_initial_rover_count():
    manager = initialize_system()
    status = get_system_status(manager)

    assert status["connected_rovers"] == 2


def test_initial_rover_ids():
    manager = initialize_system()
    status = get_system_status(manager)

    assert 1 in status["rovers"]
    assert 2 in status["rovers"]
