"""FastAPI REST & WebSocket server driving SimulationEngine at 30 Hz broadcast."""

from __future__ import annotations

import asyncio
import json
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

from backend.agents import AGENT_REGISTRY
from backend.core.engine import SimulationEngine
from backend.schema.models import ManualInput, SimConfigUpdate

ROOT_DIR = Path(__file__).resolve().parent.parent.parent
SCENES_DIR = ROOT_DIR / "scenes"
DEFAULT_SCENE = SCENES_DIR / "22_fog_lab.json"


class AgentSelectBody(BaseModel):
    agent_id: str


class SimServerState:
    def __init__(self) -> None:
        self.engine = SimulationEngine(DEFAULT_SCENE, agent_id="fused_vision_tof_imu", dt_s=0.02)
        self.constraints: dict[str, Any] = json.loads(
            (SCENES_DIR / "constraints.json").read_text(encoding="utf-8")
        )
        self.clients: set[WebSocket] = set()
        self._task: asyncio.Task[None] | None = None

    async def broadcast_frame(self) -> None:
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
        # Step 50 Hz physics; broadcast ~25 Hz (every 2 steps) for smooth 30fps WebGL rendering
        while True:
            if self.engine.running:
                self.engine.step()
                if self.engine.step_count % 2 == 0 or not self.engine.running:
                    await self.broadcast_frame()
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


app = FastAPI(
    title="Fog Rescue Sim Backend",
    version="0.1.0",
    lifespan=lifespan,
)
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
        "scene_id": sim_state.engine.scene["scene_id"],
        "agent_id": sim_state.engine.agent_id,
        "running": sim_state.engine.running,
    }


@app.get("/api/scene")
async def get_scene() -> dict[str, Any]:
    return {
        "scene": sim_state.engine.scene,
        "centerline": sim_state.engine.centerline,
        "constraints": sim_state.constraints,
    }


@app.get("/api/agents")
async def get_agents() -> dict[str, Any]:
    return {
        "agents": [
            {
                "agent_id": meta.agent_id,
                "display_name": meta.display_name,
                "description": meta.description,
            }
            for meta in AGENT_REGISTRY.values()
        ],
        "active_agent_id": sim_state.engine.agent_id,
    }


@app.post("/api/sim/reset")
async def reset_sim() -> dict[str, Any]:
    sim_state.engine.running = False
    frame = sim_state.engine.reset()
    await sim_state.broadcast_frame()
    return frame.model_dump()


@app.post("/api/sim/agent")
async def select_agent(body: AgentSelectBody) -> dict[str, Any]:
    if body.agent_id not in AGENT_REGISTRY:
        raise HTTPException(status_code=404, detail=f"Unknown agent: {body.agent_id}")
    sim_state.engine.running = False
    frame = sim_state.engine.select_agent(body.agent_id)
    await sim_state.broadcast_frame()
    return frame.model_dump()


@app.post("/api/sim/config")
async def update_config(body: SimConfigUpdate) -> dict[str, Any]:
    cfg = sim_state.engine.update_config(body)
    await sim_state.broadcast_frame()
    return cfg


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
                await sim_state.broadcast_frame()
            elif cmd == "pause":
                sim_state.engine.running = False
                sim_state.engine.last_frame = sim_state.engine.last_frame.model_copy(
                    update={"running": False}
                )
                await sim_state.broadcast_frame()
            elif cmd == "step":
                sim_state.engine.running = False
                sim_state.engine.step()
                await sim_state.broadcast_frame()
            elif cmd == "reset":
                sim_state.engine.running = False
                sim_state.engine.reset()
                await sim_state.broadcast_frame()
            elif cmd == "select_agent":
                aid = str(msg.get("agent_id", ""))
                if aid in AGENT_REGISTRY:
                    sim_state.engine.running = False
                    sim_state.engine.select_agent(aid)
                    await sim_state.broadcast_frame()
            elif cmd == "set_config":
                cfg = SimConfigUpdate(**{k: v for k, v in msg.items() if k != "cmd"})
                sim_state.engine.update_config(cfg)
                sim_state.engine.last_frame = sim_state.engine.last_frame.model_copy(
                    update={
                        "config": sim_state.engine.display_pipeline.config_dict()
                        | {"fog_enabled": sim_state.engine.fog_enabled}
                    }
                )
                await sim_state.broadcast_frame()
            elif cmd == "manual_input":
                manual = ManualInput(
                    throttle=float(msg.get("throttle", 0.0)),
                    steer=float(msg.get("steer", 0.0)),
                )
                sim_state.engine.set_manual_input(manual)
    except WebSocketDisconnect:
        pass
    finally:
        sim_state.clients.discard(websocket)
