"""
Digital Twin dashboard API.

Serves the operator dashboard and its data. The browser gets status and
telemetry over a WebSocket, and sends task and replan requests over ordinary
HTTP. It never sends wheel-level commands; rover control stays on the UDP path.
"""

import argparse
import asyncio
import json
import os
import time
from contextlib import asynccontextmanager

from fastapi import Body, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from planning.maps import TICK_MS, MapError
from planning.settings import load_settings
from protocol.network import LAPTOP_PORT
from hil.udp_runner import HILRunner

from .dashboard_live import LiveTelemetryFeed
from .dashboard_log import events_csv, snapshot_json, tasks_csv
from .operator_world import OperatorWorld

WORLD_STEP_S = 0.5


class TaskRequest(BaseModel):
    pickup_node: str = Field(min_length=1)
    dropoff_node: str = Field(min_length=1)
    priority: int = 0



def _dashboard_settings():
    """Read the dashboard block; fall back to safe defaults."""

    try:
        settings = load_settings()
    except Exception:
        return {
            "accepts_tasks": True,
            "controls_wheels": False,
            "token_env": "ANTS_DASHBOARD_TOKEN",
            "allowed_origins": ["*"],
            "live_feed_configured": False,
            "live_feed_host": "127.0.0.1",
            "live_feed_port": LAPTOP_PORT,
            "log_limit": 2000,
        }
    merged = {
        "accepts_tasks": True,
        "controls_wheels": False,
        "token_env": "ANTS_DASHBOARD_TOKEN",
        "allowed_origins": ["*"],
        "live_feed_configured": False,
        "live_feed_host": "127.0.0.1",
        "live_feed_port": LAPTOP_PORT,
        "log_limit": 2000,
    }
    merged.update(settings.get("dashboard", {}))
    return merged


def create_app(world=None, live_feed=None, live_host=None, live_port=None,
               hil=False, hil_robot_ids=(1, 2, 3)):
    world = world or OperatorWorld()
    settings = _dashboard_settings()
    if live_feed is None:
        live_feed = bool(settings.get("live_feed_configured", False))
    feed_host = live_host or settings.get("live_feed_host", "127.0.0.1")
    feed_port = int(
        live_port if live_port is not None
        else settings.get("live_feed_port", LAPTOP_PORT)
    )
    feed = LiveTelemetryFeed(world, host=feed_host, port=feed_port) if live_feed else None

    def token_env():
        return os.environ.get(settings.get("token_env", "ANTS_DASHBOARD_TOKEN"), "")

    def check_token(request):
        token = token_env()
        if token and request.headers.get("X-ANTS-Token") != token:
            raise HTTPException(
                status_code=401, detail="missing or wrong dashboard token"
            )

    def _act(action):
        """Run one operator action and return the fresh state."""

        try:
            with world.lock:
                action()
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        return {"state": world.snapshot()}

    @asynccontextmanager
    async def lifespan(app):
        active_feed = app.state.feed
        if active_feed is not None:
            try:
                active_feed.start()
            except OSError as exc:
                world.set_live_feed_status(
                    False, feed_host, feed_port, error=str(exc)
                )
                world._event("LIVE_FEED_ERROR", str(exc))
                app.state.feed = None
                active_feed = None
        hil_runner = None
        if hil and active_feed is not None and active_feed.local_address:
            address = active_feed.local_address
            try:
                hil_runner = HILRunner(
                    robot_ids=hil_robot_ids,
                    backend_address=(address[0], address[1]),
                    enforce_authority=False,
                )
                hil_runner.start()
            except OSError as exc:
                world._event("HIL_ERROR", str(exc))
                hil_runner = None
        app.state.hil = hil_runner
        task = asyncio.create_task(_tick_loop(app))
        app.state.tick_task = task
        try:
            yield
        finally:
            task.cancel()
            try:
                await task
            except (asyncio.CancelledError, Exception):
                pass
            if hil_runner is not None:
                try:
                    hil_runner.stop()
                except RuntimeError as exc:
                    world._event("HIL_ERROR", str(exc))
            if active_feed is not None:
                try:
                    active_feed.stop()
                except RuntimeError as exc:
                    world.set_live_feed_status(
                        False, feed_host, feed_port, error=str(exc)
                    )
                    world._event("LIVE_FEED_ERROR", str(exc))

    app = FastAPI(title="ANTS Digital Twin", version="0.1.0", lifespan=lifespan)
    app.state.world = world
    app.state.feed = feed
    app.state.hil = None
    app.add_middleware(
        CORSMiddleware,
        allow_origins=settings.get("allowed_origins") or ["*"],
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.get("/api/health")
    def health():
        return {"status": "ok", "map_version": world.arena.map_version}

    @app.get("/api/map")
    def get_map():
        return world.map_snapshot()

    @app.get("/api/state")
    def get_state():
        return world.snapshot()

    @app.get("/api/config")
    def get_config():
        with world.lock:
            live = dict(world.live_feed)
        return {
            "section": "5.5",
            "role": "operator viewer",
            "accepts_tasks": bool(settings.get("accepts_tasks", True)),
            "controls_wheels": bool(settings.get("controls_wheels", False)),
            "auth_required": bool(token_env()),
            "log_limit": int(settings.get("log_limit", 2000)),
            "live_feed_configured": live_feed,
            "live_feed_enabled": bool(live.get("enabled", False)),
            "live_feed_host": live.get("host") or feed_host,
            "live_feed_port": live.get("port") or feed_port,
            "live_feed_source": live.get("source", "SIMULATION"),
            "map_version": world.arena.map_version,
        }

    @app.post("/api/tasks")
    def create_task(request: TaskRequest, http_request: Request):
        check_token(http_request)
        try:
            with world.lock:
                task = world.submit_task(
                    request.pickup_node, request.dropoff_node, request.priority
                )
                world.replan()
        except (MapError, ValueError) as exc:
            raise HTTPException(status_code=400, detail=str(exc))
        return JSONResponse({"task": task, "state": world.snapshot()})

    @app.post("/api/replan")
    def replan(http_request: Request):
        check_token(http_request)
        status = world.replan()
        return {"planner": status, "state": world.snapshot()}

    @app.post("/api/rovers/{robot_id}/hold")
    def hold(robot_id: str, http_request: Request, body: dict = Body(default={})):
        check_token(http_request)
        reason = body.get("reason", "operator hold")
        return _act(lambda: world.hold(robot_id, reason))

    @app.post("/api/rovers/{robot_id}/resume")
    def resume(robot_id: str, http_request: Request):
        check_token(http_request)
        return _act(lambda: world.resume(robot_id))

    @app.post("/api/rovers/{robot_id}/clear-fault")
    def clear_fault(robot_id: str, http_request: Request):
        check_token(http_request)
        return _act(lambda: world.clear_fault(robot_id))

    @app.post("/api/estop")
    def estop(http_request: Request, body: dict = Body(default={})):
        check_token(http_request)
        return _act(lambda: world.estop(body.get("robot_id")))

    @app.post("/api/estop/reset")
    def reset_estop(http_request: Request, body: dict = Body(default={})):
        check_token(http_request)
        return _act(lambda: world.reset_estop(body.get("robot_id")))

    @app.get("/api/log.csv")
    def log_events():
        return Response(
            content=events_csv(world),
            media_type="text/csv",
            headers={
                "Content-Disposition": 'attachment; filename="ants-events.csv"'
            },
        )

    @app.get("/api/tasks.csv")
    def log_tasks():
        return Response(
            content=tasks_csv(world),
            media_type="text/csv",
            headers={
                "Content-Disposition": 'attachment; filename="ants-tasks.csv"'
            },
        )

    @app.get("/api/log.json")
    def log_snapshot():
        return Response(
            content=snapshot_json(world),
            media_type="application/json",
            headers={
                "Content-Disposition": 'attachment; filename="ants-state.json"'
            },
        )

    @app.get("/api/replay")
    def replay():
        """Session replay frames and rover tracks (section 5.5)."""

        with world.lock:
            frames = list(world.replay.frames)
            tracks = world.replay.tracks()
            return {
                "map_version": world.arena.map_version,
                "tick_ms": TICK_MS,
                "frame_limit": world.replay.limit,
                "frames": frames,
                "tracks": tracks,
            }

    @app.get("/api/plans/{robot_id}")
    def plans_for(robot_id):
        history = world.plans.get(robot_id)
        if history is None:
            raise HTTPException(status_code=404, detail="unknown robot")
        return {"robot_id": robot_id, "plans": history}

    @app.websocket("/ws")
    async def websocket_state(websocket: WebSocket):
        token = token_env()
        if token and websocket.query_params.get("token") != token:
            await websocket.close(code=1008)
            return
        await websocket.accept()
        try:
            while True:
                await websocket.send_text(json.dumps(world.snapshot()))
                await asyncio.sleep(WORLD_STEP_S)
        except WebSocketDisconnect:
            return
        except RuntimeError:
            return

    dist = os.path.join(os.path.dirname(__file__), "..", "..", "frontend", "dist")
    dist = os.path.abspath(dist)
    if os.path.isdir(dist):
        app.mount("/assets", StaticFiles(directory=os.path.join(dist, "assets")), name="assets")

        @app.get("/")
        def index():
            return FileResponse(os.path.join(dist, "index.html"))

    return app


async def _tick_loop(app):
    world = app.state.world
    while True:
        await asyncio.sleep(WORLD_STEP_S)
        try:
            hil_runner = getattr(app.state, "hil", None)
            if hil_runner is not None:
                now = time.time()
                for node in hil_runner.nodes:
                    mock = node.rover
                    world.apply_live_pose(
                        f"r{mock.robot_id}", mock.x, mock.y, mock.theta,
                        now=now, source="HIL_TRUTH",
                    )
            world.step()
        except Exception as exc:  # keep the viewer alive, report the fault
            world._event("SIMULATION_ERROR", str(exc))


app = create_app()


def main(argv=None):
    parser = argparse.ArgumentParser(description="ANTS Digital Twin dashboard")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--live", "--live-feed", dest="live_feed", action="store_true",
        default=None,
        help="listen for live UDP telemetry (default from settings)",
    )
    parser.add_argument(
        "--no-live-feed", dest="live_feed", action="store_false",
        help="run simulation only",
    )
    parser.add_argument("--live-host", default=None)
    parser.add_argument("--live-port", type=int, default=None)
    parser.add_argument(
        "--hil", action="store_true",
        help="start three HIL mock rovers that send UDP telemetry to the dashboard",
    )
    args = parser.parse_args(argv)
    if args.hil and args.live_feed is False:
        parser.error("--hil needs the live feed; remove --no-live-feed")
    dashboard = create_app(
        live_feed=args.live_feed,
        live_host=args.live_host,
        live_port=args.live_port,
        hil=args.hil,
    )
    import uvicorn

    uvicorn.run(dashboard, host=args.host, port=args.port)


if __name__ == "__main__":
    main()
