"""
Digital Twin dashboard API.

Serves the operator dashboard and its data. The browser gets status and
telemetry over a WebSocket, and sends task and replan requests over ordinary
HTTP. It never sends wheel-level commands; rover control stays on the UDP path.
"""

import asyncio
import json
import os
from contextlib import asynccontextmanager

from fastapi import Body, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from planning.maps import TICK_MS, MapError
from planning.settings import load_settings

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
            "log_limit": 2000,
        }
    merged = {
        "accepts_tasks": True,
        "controls_wheels": False,
        "token_env": "ANTS_DASHBOARD_TOKEN",
        "allowed_origins": ["*"],
        "live_feed_configured": False,
        "log_limit": 2000,
    }
    merged.update(settings.get("dashboard", {}))
    return merged


def create_app(world=None):
    world = world or OperatorWorld()
    settings = _dashboard_settings()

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
        task = asyncio.create_task(_tick_loop(app))
        app.state.tick_task = task
        try:
            yield
        finally:
            task.cancel()

    app = FastAPI(title="ANTS Digital Twin", version="0.1.0", lifespan=lifespan)
    app.state.world = world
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
        return {
            "section": "5.5",
            "role": "operator viewer",
            "accepts_tasks": bool(settings.get("accepts_tasks", True)),
            "controls_wheels": bool(settings.get("controls_wheels", False)),
            "auth_required": bool(token_env()),
            "log_limit": int(settings.get("log_limit", 2000)),
            "live_feed_configured": bool(settings.get("live_feed_configured", False)),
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
            world.step()
        except Exception as exc:  # keep the viewer alive, report the fault
            world._event("SIMULATION_ERROR", str(exc))


app = create_app()


if __name__ == "__main__":
    import uvicorn

    uvicorn.run(app, host="127.0.0.1", port=8000)
