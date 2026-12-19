"""FastAPI + WebSocket + UDP HIL server for track_v1, demo autopilot, manual drive & dual-node SIL/HIL."""

from __future__ import annotations

import asyncio
import os
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, Response, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

from backend.agents import AGENT_REGISTRY
from backend.bridge.algo_launcher import ManagedDualNodeRunner
from backend.bridge.hil_bridge import FpvFrameBroker, HilUdpProtocol
from backend.core.engine import SimulationEngine
from backend.schema.models import ManualInput

ROOT_DIR = Path(__file__).resolve().parent.parent.parent
TRACK_PATH = ROOT_DIR / "scenes" / "track_v1.json"


class ResetBody(BaseModel):
    spawn_id: str | None = None


class HilConfigBody(BaseModel):
    fpv_delay_ms: float | None = None


class PhysicsConfigBody(BaseModel):
    length_m: float | None = None
    width_m: float | None = None
    wheelbase_m: float | None = None
    track_width_m: float | None = None
    mass_kg: float | None = None
    mu_track: float | None = None
    mu_offroad: float | None = None
    mu_bumpy: float | None = None
    mu_mound: float | None = None
    battery_v: float | None = None
    gear_ratio: float | None = None
    max_motor_current_a: float | None = None
    max_steer_deg: float | None = None
    diff_mode: str | None = None


class SimServerState:
    def __init__(self) -> None:
        self.engine = SimulationEngine(TRACK_PATH, dt_s=0.02, agent_id="demo_autopilot", target_bay="4")
        self.clients: set[WebSocket] = set()
        self.fpv_broker = FpvFrameBroker(delay_ms=0.0)
        self.hil_proto: HilUdpProtocol | None = None
        self.hil_transport: asyncio.DatagramTransport | None = None
        self.hil_udp_port = int(os.environ.get("HIL_UDP_PORT", "9001"))
        self.algo_runner: ManagedDualNodeRunner | None = None
        self._task: asyncio.Task[None] | None = None

    def sync_algo_runner(self) -> None:
        if self.engine.agent_id == "algo_v1_vision":
            if self.algo_runner is None:
                self.algo_runner = ManagedDualNodeRunner(
                    self.engine, self.fpv_broker, self.hil_udp_port
                )
            if self.hil_proto is not None and not self.algo_runner.is_running:
                self.algo_runner.start()
        else:
            if self.algo_runner is not None:
                self.algo_runner.stop()
                self.algo_runner = None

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
                if self.hil_proto is not None:
                    self.hil_proto.broadcast_sensors()
                if self.engine.step_count % 2 == 0 or not self.engine.running:
                    await self.broadcast()
                await asyncio.sleep(self.engine.dt_s)
            else:
                if self.hil_proto is not None:
                    self.hil_proto.broadcast_sensors()
                if self.engine.agent_id == "algo_v1_vision" and self.engine.demo_stage != self.engine.algo_v1_status:
                    self.engine.demo_stage = self.engine.algo_v1_status
                    self.engine.last_frame = self.engine.last_frame.model_copy(
                        update={"demo_stage": self.engine.algo_v1_status}
                    )
                    await self.broadcast()
                await asyncio.sleep(0.03)


sim_state = SimServerState()


@asynccontextmanager
async def lifespan(app: FastAPI):
    loop = asyncio.get_running_loop()
    try:
        transport, protocol = await loop.create_datagram_endpoint(
            lambda: HilUdpProtocol(sim_state.engine),
            local_addr=("127.0.0.1", sim_state.hil_udp_port),
        )
        sim_state.hil_transport = transport  # type: ignore[assignment]
        sim_state.hil_proto = protocol  # type: ignore[assignment]
    except OSError:
        sim_state.hil_transport = None
        sim_state.hil_proto = None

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
        if sim_state.algo_runner is not None:
            sim_state.algo_runner.stop()
            sim_state.algo_runner = None
        if sim_state.hil_transport is not None:
            sim_state.hil_transport.close()
            sim_state.hil_transport = None
            sim_state.hil_proto = None


app = FastAPI(title="Fog Rescue Sim - Dual-Node SIL/HIL", version="0.4.0", lifespan=lifespan)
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
        "agent_id": sim_state.engine.agent_id,
        "target_bay": sim_state.engine.target_bay,
        "running": sim_state.engine.running,
        "hil_udp_port": sim_state.hil_udp_port if sim_state.hil_proto else None,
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
        "target_bay": sim_state.engine.target_bay,
    }


@app.get("/api/track")
async def get_track() -> dict[str, Any]:
    sim_state.engine.reload_track()
    return {
        "track": sim_state.engine.track,
        "validation": sim_state.engine.validation,
        "demo_route": sim_state.engine.demo_route,
    }


@app.get("/api/hil/status")
async def get_hil_status() -> dict[str, Any]:
    return {
        "agent_id": sim_state.engine.agent_id,
        "udp_port": sim_state.hil_udp_port if sim_state.hil_proto else None,
        "algo_v1_active": bool(sim_state.algo_runner and sim_state.algo_runner.is_running),
        "ctrl": sim_state.hil_proto.status() if sim_state.hil_proto else {"peer_connected": False},
        "fpv": sim_state.fpv_broker.status(),
    }


@app.post("/api/hil/config")
async def set_hil_config(body: HilConfigBody) -> dict[str, Any]:
    if body.fpv_delay_ms is not None:
        sim_state.fpv_broker.set_delay_ms(body.fpv_delay_ms)
    return await get_hil_status()


@app.get("/api/physics")
async def get_physics() -> dict[str, Any]:
    return sim_state.engine.get_physics_config()


@app.post("/api/physics")
async def set_physics(body: PhysicsConfigBody) -> dict[str, Any]:
    updates = body.model_dump(exclude_none=True)
    if "diff_mode" in updates and updates["diff_mode"] not in ("ackermann_ediff", "locked", "open"):
        raise HTTPException(status_code=400, detail=f"Invalid diff_mode: {updates['diff_mode']}")
    cfg = sim_state.engine.update_physics_params(updates)
    await sim_state.broadcast()
    return cfg


@app.get("/api/fpv/latest.jpg")
async def get_latest_fpv() -> Response:
    jpg = sim_state.fpv_broker.get_latest_delayed()
    if jpg is None:
        raise HTTPException(status_code=404, detail="No FPV frame buffered yet")
    return Response(content=jpg, media_type="image/jpeg")


@app.post("/api/sim/reset")
async def reset_sim(body: ResetBody | None = None) -> dict[str, Any]:
    sim_state.engine.running = False
    spawn_id = body.spawn_id if body else None
    if spawn_id and spawn_id not in sim_state.engine.spawn_map:
        raise HTTPException(status_code=404, detail=f"Unknown spawn_id: {spawn_id}")
    frame = sim_state.engine.reset(spawn_id)
    if sim_state.algo_runner is not None:
        sim_state.algo_runner.reset(sim_state.engine.target_bay)
    await sim_state.broadcast()
    return frame.model_dump()


@app.websocket("/ws/fpv_in")
async def ws_fpv_in(websocket: WebSocket) -> None:
    """Browser uploads composited 720x540 FPV+fog JPEG bytes when external_hil mode is active."""
    await websocket.accept()
    try:
        while True:
            data = await websocket.receive_bytes()
            if data:
                sim_state.fpv_broker.push_frame(data)
    except WebSocketDisconnect:
        pass


@app.websocket("/ws/fpv_out")
async def ws_fpv_out(websocket: WebSocket) -> None:
    """External Linux+DL algorithm node subscribes to delayed FPV JPEG stream."""
    await websocket.accept()
    q = sim_state.fpv_broker.subscribe()
    try:
        latest = sim_state.fpv_broker.get_latest_delayed()
        if latest is not None:
            await websocket.send_bytes(latest)
        while True:
            jpg = await q.get()
            await websocket.send_bytes(jpg)
    except WebSocketDisconnect:
        pass
    finally:
        sim_state.fpv_broker.unsubscribe(q)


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
                if sim_state.engine.dwell_status == "completed":
                    sim_state.engine.reset()
                    if sim_state.algo_runner is not None:
                        sim_state.algo_runner.reset(sim_state.engine.target_bay)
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
                if sim_state.algo_runner is not None:
                    sim_state.algo_runner.reset(sim_state.engine.target_bay)
                await sim_state.broadcast()
            elif cmd == "teleport":
                sid = str(msg.get("spawn_id", ""))
                if sid in sim_state.engine.spawn_map:
                    sim_state.engine.running = False
                    sim_state.engine.teleport(sid)
                    await sim_state.broadcast()
            elif cmd == "select_agent":
                aid = str(msg.get("agent_id", ""))
                if aid in AGENT_REGISTRY:
                    sim_state.engine.select_agent(aid)
                    sim_state.sync_algo_runner()
                    if sim_state.algo_runner is not None:
                        sim_state.algo_runner.reset(sim_state.engine.target_bay)
                        sim_state.engine.demo_stage = sim_state.engine.algo_v1_status
                        sim_state.engine.last_frame = sim_state.engine.last_frame.model_copy(
                            update={"demo_stage": sim_state.engine.algo_v1_status}
                        )
                    await sim_state.broadcast()
            elif cmd == "set_target_bay":
                bay = str(msg.get("target_bay", "4"))
                try:
                    sim_state.engine.set_target_bay(bay)
                    if sim_state.algo_runner is not None:
                        sim_state.algo_runner.reset(sim_state.engine.target_bay)
                    await sim_state.broadcast()
                except KeyError:
                    pass
            elif cmd == "set_fog_enabled":
                sim_state.engine.set_fog_enabled(bool(msg.get("fog_enabled", True)))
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
