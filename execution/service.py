"""Thin FastAPI status/control endpoints and a CLI (section 4.4).

The API is a supervision view. It never sends wheel-level commands, and rover
control never waits for a dashboard refresh.
"""

import argparse
import json
import os
import sys

from fastapi import Body, Depends, FastAPI, HTTPException, Request

from execution.bridge import robot_key
from execution.live import LiveSession
from execution.manager import ExecutionManager, demo_manager
from execution.reservations import ReservationError
from execution.supervisor import PlanRejected
from perception.poses import PoseMessage


def create_app(manager, token=None):
    def check_token(request: Request):
        """Protect the API with a bearer token when one is set."""

        if token is None:
            return
        header = request.headers.get("authorization", "")
        if header != f"Bearer {token}":
            raise HTTPException(status_code=401, detail="missing or wrong token")

    app = FastAPI(title="ANTS execution manager", version="1.0",
                  dependencies=[Depends(check_token)])
    app.state.manager = manager
    app.state.token = token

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

    @app.post("/api/plans")
    def assign_plan(body: dict = Body(...)):
        return _act(lambda: {"plan_id": manager.assign_plan(body)})

    @app.post("/api/poses")
    def pose(body: dict = Body(...)):
        robot_id = body.get("robot_id")
        if not isinstance(robot_id, str):
            robot_id = robot_key(robot_id)
        message = PoseMessage(
            robot_id=robot_id,
            x_m=float(body["x_m"]),
            y_m=float(body["y_m"]),
            theta_rad=float(body.get("theta_rad", 0.0)),
            t_host_acq=float(body.get("t_host_acq", manager.clock())),
            frame_seq=int(body.get("frame_seq", 0)),
            validity=body.get("validity", "VALID"),
        )

        def apply():
            manager.update_pose(message)
            return {"state": manager.rovers[robot_id].state}

        return _act(apply)

    def _act(action):
        try:
            return {"ok": True, "result": action()}
        except (KeyError, RuntimeError, ValueError, PlanRejected,
                ReservationError) as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    @app.post("/api/rovers/{robot_id}/arm")
    def arm(robot_id: str):
        return _act(lambda: {"state": manager.arm(robot_id)})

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
    parser.add_argument("--hil", action="store_true",
                        help="drive three mock rovers over the real packet path")
    parser.add_argument("--seconds", type=float, default=0.0,
                        help="with --hil, run the loop for this long")
    parser.add_argument("--tick", type=float, default=0.05,
                        help="with --hil, seconds between ticks")
    parser.add_argument("--camera", type=int, default=None,
                        help="with --hil, camera index for the pose source")
    parser.add_argument("--frames", default=None,
                        help="with --hil, folder of recorded frames to replay")
    parser.add_argument("--homography", default=None,
                        help="calibration JSON: image_points, world_points, markers")
    parser.add_argument("--zones", default=None,
                        help="with --hil, zone file (config/arena_zones.json)")
    parser.add_argument("--token", default=None,
                        help="bearer token for the API (default ANTS_API_TOKEN)")
    args = parser.parse_args(argv)
    if args.token is None:
        args.token = os.environ.get("ANTS_API_TOKEN") or None

    if args.hil:
        return _run_hil(args)

    if args.serve:
        import uvicorn

        uvicorn.run(create_app(demo_manager(), token=args.token),
                    host="127.0.0.1", port=args.port)
        return 0

    print(json.dumps(demo_manager().status(), indent=2))
    return 0


def _run_hil(args):
    """Run the supervised stack: three mock rovers, the bridge and the API."""

    camera_source = None
    if args.camera is not None and args.frames is not None:
        print("choose --camera or --frames, not both", file=sys.stderr)
        return 2
    if args.camera is not None or args.frames is not None:
        if not args.homography:
            print("--camera and --frames need --homography with a calibration "
                  "record", file=sys.stderr)
            return 2
        from perception.camera_source import CameraPoseSource, load_calibration

        camera_source = (CameraPoseSource, load_calibration(args.homography))
    manager = None
    if args.zones:
        from execution.manager import ExecutionManager
        from execution.zone_config import ZoneConfigError, load_zones

        try:
            zones, _meta = load_zones(args.zones)
        except ZoneConfigError as exc:
            print(f"bad zone file: {exc}", file=sys.stderr)
            return 2
        manager = ExecutionManager(
            robot_ids=("r1", "r2", "r3"), zones=zones)
    live = LiveSession(tick_s=args.tick, camera=args.camera,
                       frames=args.frames, manager=manager)
    if camera_source is not None:
        factory, config = camera_source
        live.set_pose_source(factory.from_config(live.manager, config))
    live.start()
    try:
        if args.seconds:
            live.run_for(args.seconds)
            print(json.dumps(live.status(), indent=2))
            return 0
        if not args.serve:
            print(json.dumps(live.status(), indent=2))
            return 0
        import uvicorn

        live.start_thread()
        uvicorn.run(create_app(live.manager, token=args.token),
                    host="127.0.0.1", port=args.port)
        return 0
    finally:
        live.stop()


if __name__ == "__main__":
    sys.exit(main())
