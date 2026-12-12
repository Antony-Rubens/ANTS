"""Thin FastAPI status/control endpoints and a CLI (section 4.4).

The API is a supervision view. It never sends wheel-level commands, and rover
control never waits for a dashboard refresh.
"""

import argparse
import json
import sys

from fastapi import Body, FastAPI, HTTPException

from execution.manager import ExecutionManager, demo_manager
from execution.reservations import ReservationError
from execution.supervisor import PlanRejected


def create_app(manager):
    app = FastAPI(title="ANTS execution manager", version="1.0")
    app.state.manager = manager

    @app.get("/api/status")
    def status():
        return manager.status()

    @app.get("/api/rovers/{robot_id}")
    def rover_status(robot_id: str):
        try:
            return manager.rovers[robot_id].status()
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc

    @app.get("/api/zones")
    def zones():
        return {"zones": manager.reservations.status()}

    @app.get("/api/waits")
    def waits():
        return {
            "waits": manager.waits.status(),
            "findings": manager.waits.check(manager.clock()),
        }

    def _act(action):
        try:
            return {"ok": True, "result": action()}
        except (KeyError, RuntimeError, ValueError, PlanRejected,
                ReservationError) as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    @app.post("/api/rovers/{robot_id}/hold")
    def hold(robot_id: str, body: dict = Body(default={})):
        reason = body.get("reason", "operator hold")
        return _act(lambda: {"state": manager.hold(robot_id, reason)})

    @app.post("/api/rovers/{robot_id}/resume")
    def resume(robot_id: str):
        return _act(lambda: {"state": manager.resume(robot_id)})

    @app.post("/api/rovers/{robot_id}/clear-fault")
    def clear_fault(robot_id: str):
        return _act(lambda: {"state": manager.clear_fault(robot_id)})

    @app.post("/api/estop")
    def estop(body: dict = Body(default={})):
        robot_id = body.get("robot_id")
        return _act(lambda: {"stopped": manager.estop(robot_id)})

    @app.post("/api/estop/reset")
    def reset_estop(body: dict = Body(default={})):
        robot_id = body.get("robot_id")
        return _act(lambda: {"reset": manager.reset_estop(robot_id)})

    return app


def main(argv=None):
    parser = argparse.ArgumentParser(description="ANTS execution manager status")
    parser.add_argument("--status", action="store_true",
                        help="print one status snapshot as JSON")
    parser.add_argument("--serve", action="store_true",
                        help="start the FastAPI status/control app")
    parser.add_argument("--port", type=int, default=8010)
    args = parser.parse_args(argv)

    if args.serve:
        import uvicorn

        uvicorn.run(create_app(demo_manager()), host="127.0.0.1", port=args.port)
        return 0

    print(json.dumps(demo_manager().status(), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
