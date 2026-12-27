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
from backend.bridge.a_input_log import AInputRecorder
from backend.bridge.algo_launcher import ManagedDualNodeRunner
from backend.bridge.camera_link import CameraTcpServer
from backend.bridge.fpv_replay import FpvReplaySource
from backend.bridge.hil_bridge import FpvFrameBroker, HilUdpProtocol
from backend.core.engine import SimulationEngine
from backend.orchestrator.api import router as orchestrator_router
from backend.orchestrator.service import ProjectService
from backend.schema.models import ManualInput
from backend.tasks import QrBoardManager, TaskService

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


class ScenarioConfigBody(BaseModel):
    fog_seed_lock: int | None = None
    bay_seed_lock: int | None = None
    fog_obs_static: bool | None = None
    time_scale: float | None = None
    apply_reset: bool = False


class RefereeConfigBody(BaseModel):
    profile: str | None = None
    auto_pause_on_violation: bool | None = None


class SimServerState:
    def __init__(self) -> None:
        self.engine = SimulationEngine(TRACK_PATH, dt_s=0.02, agent_id="demo_autopilot", target_bay="4")
        self.clients: set[WebSocket] = set()
        self.fpv_broker = FpvFrameBroker(delay_ms=0.0)
        self.hil_proto: HilUdpProtocol | None = None
        self.hil_transport: asyncio.DatagramTransport | None = None
        self.hil_udp_port = int(os.environ.get("HIL_UDP_PORT", "9001"))
        self.hil_auto_start = os.environ.get("SIM_AUTOSTART", "0") == "1"
        self.camera_port = int(os.environ.get("A_CAMERA_PORT", "9200"))
        self.camera_server: CameraTcpServer | None = None
        input_log_dir = os.environ.get("A_INPUT_LOG_DIR", "").strip()
        self.input_recorder: AInputRecorder | None = (
            AInputRecorder(
                input_log_dir,
                metadata={
                    "track_path": str(TRACK_PATH),
                    "agent_id": self.engine.agent_id,
                    "target_bay": self.engine.target_bay,
                },
            )
            if input_log_dir
            else None
        )
        replay_path = os.environ.get("FPV_REPLAY_PATH", "").strip()
        self.fpv_replay: FpvReplaySource | None = (
            FpvReplaySource(
                self.fpv_broker,
                replay_path,
                video_filter=os.environ.get(
                    "FPV_REPLAY_FILTER",
                    "crop=640:480:780:145,scale=720:540",
                ),
                loop=os.environ.get("FPV_REPLAY_LOOP", "1") != "0",
            )
            if replay_path
            else None
        )
        self.algo_runner: ManagedDualNodeRunner | None = None
        self._task: asyncio.Task[None] | None = None
        self.aux_hil: HilUdpProtocol | None = None
        data_dir = Path(
            os.environ.get(
                "FOG_DATA_DIR",
                str(Path.home() / ".local" / "share" / "fog-rescue-sim"),
            )
        )
        cache_dir = Path(
            os.environ.get(
                "FOG_CACHE_DIR",
                str(Path.home() / ".cache" / "fog-rescue-sim"),
            )
        )
        self.task_service = TaskService(
            self.engine.track,
            os.environ.get("FOG_TASK_PRESET", "wait_final_forward"),
            data_dir=data_dir,
        )
        self.qr_boards = QrBoardManager(self.task_service, data_dir=data_dir)
        self._last_qr_rev: int = -1
        self.engine.set_task_provider(self.task_service.current)
        self._sync_referee_qr_posts()
        self.time_scale: float = 1.0
        self.project_service = ProjectService(
            self.engine,
            self.fpv_broker,
            ROOT_DIR,
            data_dir,
            cache_dir,
            self.attach_sensor_protocol,
            self.on_project_run_begin,
            self.on_project_run_end,
        )

    def attach_sensor_protocol(self, proto: HilUdpProtocol | None) -> None:
        self.aux_hil = proto

    def on_project_run_begin(self) -> None:
        """A folder-based run replaces the bundled managed runner."""
        if self.algo_runner is not None:
            self.algo_runner.stop()
            self.algo_runner = None

    def on_project_run_end(self) -> None:
        self.aux_hil = None

    def _broadcast_sensors(self) -> None:
        if self.hil_proto is not None:
            self.hil_proto.broadcast_sensors()
        if self.aux_hil is not None:
            self.aux_hil.broadcast_sensors()

    def sync_algo_runner(self) -> None:
        if self.project_service.is_active():
            return
        if self.engine.agent_id in ("algo_v1_vision", "algo_v2_vision", "algo_v3_vision"):
            if self.algo_runner is not None and self.algo_runner.agent_id != self.engine.agent_id:
                self.algo_runner.stop()
                self.algo_runner = None
            if self.algo_runner is None:
                self.algo_runner = ManagedDualNodeRunner(
                    self.engine,
                    self.fpv_broker,
                    self.hil_udp_port,
                    camera_port=self.camera_server.port if self.camera_server else None,
                    agent_id=self.engine.agent_id,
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

    def _sync_referee_qr_posts(self) -> None:
        state = self.qr_boards.state()
        rev = int(state.get("revision", 0))
        if rev != self._last_qr_rev:
            self._last_qr_rev = rev
            self.engine.referee.set_qr_posts(state.get("boards", []))

    async def run_loop(self) -> None:
        while True:
            self.qr_boards.tick(self.engine.last_frame.time_s, self.engine.last_frame.step)
            self._sync_referee_qr_posts()
            self.task_service.tick(self.engine.last_frame)
            self.engine.sync_referee_task(self.task_service.current())
            if self.engine.running:
                self.engine.step()
                self.qr_boards.tick(self.engine.last_frame.time_s, self.engine.last_frame.step)
                self._sync_referee_qr_posts()
                self.task_service.tick(self.engine.last_frame)
                self.engine.sync_referee_task(self.task_service.current())
                self._broadcast_sensors()
                if self.engine.step_count % 2 == 0 or not self.engine.running:
                    await self.broadcast()
                await asyncio.sleep(self.engine.dt_s / max(0.25, min(4.0, self.time_scale)))
            else:
                self._broadcast_sensors()
                if self.engine.agent_id in ("algo_v1_vision", "algo_v2_vision", "algo_v3_vision") and self.engine.demo_stage != self.engine.algo_v1_status:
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
            lambda: HilUdpProtocol(
                sim_state.engine,
                auto_start=sim_state.hil_auto_start,
                recorder=sim_state.input_recorder,
            ),
            local_addr=("127.0.0.1", sim_state.hil_udp_port),
        )
        sim_state.hil_transport = transport  # type: ignore[assignment]
        sim_state.hil_proto = protocol  # type: ignore[assignment]
    except OSError:
        sim_state.hil_transport = None
        sim_state.hil_proto = None

    try:
        sim_state.camera_server = CameraTcpServer(
            sim_state.fpv_broker,
            port=sim_state.camera_port,
            recorder=sim_state.input_recorder,
        )
        await sim_state.camera_server.start()
    except OSError:
        sim_state.camera_server = None

    if sim_state.fpv_replay is not None:
        try:
            await sim_state.fpv_replay.start()
        except (FileNotFoundError, OSError) as exc:
            sim_state.fpv_replay.error = str(exc)

    sim_state._task = asyncio.create_task(sim_state.run_loop())
    try:
        yield
    finally:
        await sim_state.project_service.shutdown()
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
        if sim_state.camera_server is not None:
            await sim_state.camera_server.close()
            sim_state.camera_server = None
        if sim_state.fpv_replay is not None:
            await sim_state.fpv_replay.stop()
        if sim_state.input_recorder is not None:
            sim_state.input_recorder.close()


app = FastAPI(title="Fog Rescue Sim - Dual-Node SIL/HIL", version="0.4.0", lifespan=lifespan)
app.state.project_service = sim_state.project_service
app.state.task_service = sim_state.task_service
app.state.qr_boards = sim_state.qr_boards
app.include_router(orchestrator_router)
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
        "sim_autostart": sim_state.hil_auto_start,
        "a_camera_port": sim_state.camera_server.port if sim_state.camera_server else None,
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
        "a_camera": sim_state.camera_server.status()
        if sim_state.camera_server
        else {"enabled": False},
        "fpv_replay": sim_state.fpv_replay.status()
        if sim_state.fpv_replay
        else {"enabled": False},
        "a_input_log": sim_state.input_recorder.status()
        if sim_state.input_recorder
        else {"enabled": False},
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


@app.post("/api/physics/reset")
async def reset_physics() -> dict[str, Any]:
    cfg = sim_state.engine.reset_physics_params()
    await sim_state.broadcast()
    return cfg


@app.get("/api/scenario")
async def get_scenario() -> dict[str, Any]:
    cfg = sim_state.engine.get_scenario_config()
    cfg["time_scale"] = sim_state.time_scale
    return cfg


@app.post("/api/scenario")
async def set_scenario(body: ScenarioConfigBody) -> dict[str, Any]:
    fields = body.model_fields_set
    sim_state.engine.update_scenario_config(
        fog_seed_lock=body.fog_seed_lock,
        update_fog_seed_lock="fog_seed_lock" in fields,
        bay_seed_lock=body.bay_seed_lock,
        update_bay_seed_lock="bay_seed_lock" in fields,
        fog_obs_static=body.fog_obs_static if "fog_obs_static" in fields else None,
    )
    if body.time_scale is not None:
        sim_state.time_scale = max(0.25, min(4.0, float(body.time_scale)))
    if body.apply_reset:
        sim_state.engine.running = False
        sim_state.engine.reset()
        if sim_state.algo_runner is not None:
            sim_state.algo_runner.reset(sim_state.engine.target_bay)
        await sim_state.broadcast()
    cfg = sim_state.engine.get_scenario_config()
    cfg["time_scale"] = sim_state.time_scale
    return cfg


def _referee_report_payload() -> dict[str, Any]:
    rep = sim_state.engine.referee.report()
    rep["auto_pause_on_violation"] = sim_state.engine.auto_pause_on_violation
    rep["last_auto_pause_reason"] = sim_state.engine.last_auto_pause_reason
    return rep


@app.get("/api/referee/report")
async def get_referee_report() -> dict[str, Any]:
    return _referee_report_payload()


@app.post("/api/referee/config")
async def set_referee_config(body: RefereeConfigBody) -> dict[str, Any]:
    if body.profile is not None:
        if body.profile not in ("standard", "strict"):
            raise HTTPException(status_code=400, detail=f"Invalid referee profile: {body.profile}")
        sim_state.engine.referee.set_profile(body.profile)  # type: ignore[arg-type]
    if body.auto_pause_on_violation is not None:
        sim_state.engine.auto_pause_on_violation = bool(body.auto_pause_on_violation)
        if not sim_state.engine.auto_pause_on_violation:
            sim_state.engine.last_auto_pause_reason = None
    sim_state.engine.last_frame = sim_state.engine.last_frame.model_copy(
        update={
            "referee_verdict": sim_state.engine.referee.verdict,
            "referee_violations": sim_state.engine.referee.violation_count,
            "referee_warnings": sim_state.engine.referee.warning_count,
        }
    )
    await sim_state.broadcast()
    return _referee_report_payload()


@app.post("/api/referee/export")
async def export_referee_report() -> dict[str, Any]:
    path = sim_state.engine.referee.export_json(ROOT_DIR / "recordings" / "referee")
    return {"path": str(path), "report": sim_state.engine.referee.report()}


@app.get("/api/vision/debug")
async def get_vision_debug() -> dict[str, Any]:
    if sim_state.algo_runner is not None and sim_state.algo_runner.is_running:
        return sim_state.algo_runner.debug_snapshot()
    return {"active": False, "agent_id": sim_state.engine.agent_id}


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
                    if sim_state.project_service.is_active():
                        await sim_state.project_service.stop_run()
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
            elif cmd == "step_once":
                count = max(1, min(25, int(msg.get("count", 1))))
                sim_state.engine.running = False
                for _ in range(count):
                    sim_state.engine.step()
                    sim_state.task_service.tick(sim_state.engine.last_frame)
                    sim_state.engine.sync_referee_task(sim_state.task_service.current())
                    sim_state._broadcast_sensors()
                await sim_state.broadcast()
            elif cmd == "set_time_scale":
                sim_state.time_scale = max(0.25, min(4.0, float(msg.get("time_scale", 1.0))))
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
