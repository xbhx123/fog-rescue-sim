"""Minimal FastAPI + WebSocket backend for track_v1 modeling and manual test-driving."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

from backend.core.engine import SimulationEngine
from backend.schema.models import ManualInput

ROOT_DIR = Path(__file__).resolve().parent.parent.parent
TRACK_PATH = ROOT_DIR / "scenes" / "track_v1.json"


class ResetBody(BaseModel):
    spawn_id: str | None = None


class SimServerState:
    def __init__(self) -> None:
        self.engine = SimulationEngine(TRACK_PATH, dt_s=0.02)
        self.clients: set[WebSocket] = set()
        self._task: asyncio.Task[None] | None = None

    async def broadcast(self) -> None:
        if not self.clients:
            return
        payload = self.engine.last_frame.model_dump()
        dead: list[WebSocket] = []
        for ws in list(self.clients):
            try:
                await ws.send_json(payload)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.clients.discard(ws)

    async def run_loop(self) -> None:
        while True:
            if self.engine.running:
                self.engine.step()
                if self.engine.step_count % 2 == 0:
                    await self.broadcast()
                await asyncio.sleep(self.engine.dt_s)
            else:
                await asyncio.sleep(0.03)


sim_state = SimServerState()


@asynccontextmanager
async def lifespan(app: FastAPI):
    sim_state._task = asyncio.create_task(sim_state.run_loop())
    try:
        yield
    finally:
        if sim_state._task is not None:
            sim_state._task.cancel()
            try:
                await sim_state._task
            except asyncio.CancelledError:
                pass


app = FastAPI(title="Fog Rescue Sim - Track Topology Base", version="0.2.0", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.get("/api/health")
async def health() -> dict[str, Any]:
    return {
        "status": "ok",
        "track_id": sim_state.engine.track["track_id"],
        "valid": sim_state.engine.validation["valid"],
        "running": sim_state.engine.running,
    }


@app.get("/api/track")
async def get_track() -> dict[str, Any]:
    sim_state.engine.reload_track()
    return {
        "track": sim_state.engine.track,
        "validation": sim_state.engine.validation,
    }


@app.post("/api/sim/reset")
async def reset_sim(body: ResetBody | None = None) -> dict[str, Any]:
    sim_state.engine.running = False
    spawn_id = body.spawn_id if body else None
    if spawn_id and spawn_id not in sim_state.engine.spawn_map:
        raise HTTPException(status_code=404, detail=f"Unknown spawn_id: {spawn_id}")
    frame = sim_state.engine.reset(spawn_id)
    await sim_state.broadcast()
    return frame.model_dump()


@app.websocket("/ws/sim")
async def ws_sim(websocket: WebSocket) -> None:
    await websocket.accept()
    sim_state.clients.add(websocket)
    try:
        await websocket.send_json(sim_state.engine.last_frame.model_dump())
        while True:
            msg = await websocket.receive_json()
            cmd = msg.get("cmd")
            if cmd == "play":
                sim_state.engine.running = True
                await sim_state.broadcast()
            elif cmd == "pause":
                sim_state.engine.running = False
                sim_state.engine.last_frame = sim_state.engine.last_frame.model_copy(
                    update={"running": False}
                )
                await sim_state.broadcast()
            elif cmd == "reset":
                sim_state.engine.running = False
                sim_state.engine.reset(msg.get("spawn_id"))
                await sim_state.broadcast()
            elif cmd == "teleport":
                sid = str(msg.get("spawn_id", ""))
                if sid in sim_state.engine.spawn_map:
                    sim_state.engine.teleport(sid)
                    await sim_state.broadcast()
            elif cmd == "manual_input":
                sim_state.engine.set_manual_input(
                    ManualInput(
                        throttle=float(msg.get("throttle", 0.0)),
                        steer=float(msg.get("steer", 0.0)),
                    )
                )
    except WebSocketDisconnect:
        pass
    finally:
        sim_state.clients.discard(websocket)
