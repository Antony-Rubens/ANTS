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

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from planning.maps import MapError

from .operator_world import OperatorWorld

WORLD_STEP_S = 0.5


class TaskRequest(BaseModel):
    pickup_node: str = Field(min_length=1)
    dropoff_node: str = Field(min_length=1)
    priority: int = 0


def create_app(world=None):
    world = world or OperatorWorld()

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
        allow_origins=["*"],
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

    @app.post("/api/tasks")
    def create_task(request: TaskRequest):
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
    def replan():
        status = world.replan()
        return {"planner": status, "state": world.snapshot()}

    @app.get("/api/plans/{robot_id}")
    def plans_for(robot_id):
        history = world.plans.get(robot_id)
        if history is None:
            raise HTTPException(status_code=404, detail="unknown robot")
        return {"robot_id": robot_id, "plans": history}

    @app.websocket("/ws")
    async def websocket_state(websocket: WebSocket):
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
