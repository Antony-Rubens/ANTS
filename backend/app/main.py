
"""
ANTS Backend
Main application entry point.
"""
from .rover_manager import RoverManager


PROJECT_NAME = "ANTS"
VERSION = "0.2.0"


def initialize_system():
    """Initialize the ANTS backend and register initial rovers."""

    manager = RoverManager()

    manager.register_rover(1)
    manager.register_rover(2)

    return manager


def get_system_status(manager):
    """Return the current backend system status."""

    return {
        "project": PROJECT_NAME,
        "version": VERSION,
        "status": "RUNNING",
        "connected_rovers": manager.get_rover_count(),
        "rovers": manager.get_all_rover_status(),
    }


def main():
    """Start the ANTS backend."""

    print("=" * 45)
    print(f"{PROJECT_NAME} BACKEND")
    print("=" * 45)

    manager = initialize_system()
    status = get_system_status(manager)

    print(f"Project: {status['project']}")
    print(f"Version: {status['version']}")
    print(f"Status: {status['status']}")
    print(f"Registered rovers: {status['connected_rovers']}")

    for robot_id, rover in status["rovers"].items():
        print(f"\nRover {robot_id}")
        print(f"  State: {rover['state']}")
        print(f"  Battery: {rover['battery']}%")
        print(f"  Position: {rover['position']}")

    print("\nANTS backend initialized.")
    print("=" * 45)


if __name__ == "__main__":
    main()
