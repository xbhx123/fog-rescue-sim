"""Project registry, builds and single-active simulation session orchestration."""

from __future__ import annotations

import asyncio
import json
import socket
import sys
import uuid
from pathlib import Path
from typing import Callable

from backend.bridge.hil_bridge import FpvFrameBroker, HilUdpProtocol
from backend.core.engine import SimulationEngine
from backend.orchestrator import recipes
from backend.orchestrator.builder import BuildJob, BuildManager
from backend.orchestrator.models import (
    CatalogResponse,
    NodeInput,
    NodeRegistration,
    NodeSummary,
    RunLogResponse,
    RunRequest,
    RunStatus,
)
from backend.orchestrator.runner import PreparedCommand, SessionRun, new_run_id, prepare_command


def free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


class ProjectService:
    """Owns user registrations, build jobs and the active dual-node run.

    External processes are always real child processes; their stdout/stderr is
    captured into bounded logs. Folder selections never write into the source tree.
    """

    def __init__(
        self,
        engine: SimulationEngine,
        fpv_broker: FpvFrameBroker,
        root_dir: Path,
        data_dir: Path,
        cache_dir: Path,
        attach_sensor_protocol: Callable[[HilUdpProtocol | None], None],
        on_run_begin: Callable[[], None],
        on_run_end: Callable[[], None],
    ) -> None:
        self.engine = engine
        self.fpv_broker = fpv_broker
        self.root_dir = root_dir
        self.data_dir = data_dir
        self.builds = BuildManager(cache_dir / "builds")
        self._attach = attach_sensor_protocol
        self._on_run_begin = on_run_begin
        self._on_run_end = on_run_end
        self._registry_path = self.data_dir / "nodes.json"
        self._nodes: dict[str, NodeRegistration] = {}
        self._last_build: dict[str, str] = {}
        self._run: SessionRun | None = None
        self._lock = asyncio.Lock()
        self._load()

    # ------------------------------------------------------------------ store
    def _load(self) -> None:
        if not self._registry_path.is_file():
            return
        try:
            raw = json.loads(self._registry_path.read_text(encoding="utf-8"))
            for item in raw.get("nodes", []):
                node = NodeRegistration.model_validate(item)
                self._nodes[node.id] = node
        except (OSError, ValueError):
            self._nodes = {}

    def _save(self) -> None:
        self.data_dir.mkdir(parents=True, exist_ok=True)
        payload = {"version": 1, "nodes": [n.model_dump() for n in self._nodes.values()]}
        tmp = self._registry_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(self._registry_path)

    def _builtin(self, node_id: str) -> NodeSummary | None:
        if node_id == recipes.BUILTIN_CONTROL_ID:
            return recipes.builtin_control(self.root_dir)
        if node_id == recipes.BUILTIN_ALGORITHM_ID:
            return recipes.builtin_algorithm(self.root_dir)
        if node_id == recipes.BUILTIN_ALGORITHM_V2_ID:
            return recipes.builtin_algorithm_v2(self.root_dir)
        if node_id == recipes.BUILTIN_ALGORITHM_V3_ID:
            return recipes.builtin_algorithm_v3(self.root_dir)
        return None

    def _summary(self, node: NodeRegistration) -> NodeSummary:
        summary = recipes.node_to_summary(node)
        summary.has_artifact = self._artifact_for(summary) is not None
        return summary

    def _all_nodes(self) -> list[NodeSummary]:
        items = [
            recipes.builtin_control(self.root_dir),
            recipes.builtin_algorithm(self.root_dir),
            recipes.builtin_algorithm_v2(self.root_dir),
            recipes.builtin_algorithm_v3(self.root_dir),
            *(self._summary(n) for n in self._nodes.values()),
        ]
        for item in items:
            if item.builtin and item.role == "control":
                item.has_artifact = self._builtin_ctrl_artifact() is not None
        return items

    def resolve(self, node_id: str) -> NodeSummary:
        builtin = self._builtin(node_id)
        if builtin is not None:
            return builtin
        node = self._nodes.get(node_id)
        if node is None:
            raise KeyError(f"未知节点: {node_id}")
        return self._summary(node)

    def catalog(self) -> CatalogResponse:
        nodes = self._all_nodes()
        return CatalogResponse(
            control=[n for n in nodes if n.role == "control"],
            algorithm=[n for n in nodes if n.role == "algorithm"],
        )

    def register(self, payload: NodeInput) -> NodeSummary:
        folder = Path(payload.folder).expanduser()
        if not folder.is_dir():
            raise ValueError(f"文件夹不存在: {folder}")
        data = payload.model_dump()
        data["folder"] = str(folder.resolve())
        node = NodeRegistration(id=f"node-{uuid.uuid4().hex[:8]}", **data)
        self._nodes[node.id] = node
        self._save()
        return self._summary(node)

    def update(self, node_id: str, payload: NodeInput) -> NodeSummary:
        if self._builtin(node_id) is not None:
            raise ValueError("内置节点不可编辑")
        if node_id not in self._nodes:
            raise KeyError(f"未知节点: {node_id}")
        if self._run is not None and self._run.status in ("starting", "running") and node_id in (
            self._run.control.id,
            self._run.algorithm.id,
        ):
            raise ValueError("该节点正在运行，无法编辑")
        folder = Path(payload.folder).expanduser()
        if not folder.is_dir():
            raise ValueError(f"文件夹不存在: {folder}")
        data = payload.model_dump()
        data["folder"] = str(folder.resolve())
        updated = NodeRegistration(id=node_id, **data)
        self._nodes[node_id] = updated
        # Invalidate cached build artifact when folder or build spec changes.
        self._last_build.pop(node_id, None)
        self._save()
        return self._summary(updated)

    def delete(self, node_id: str) -> None:
        if node_id not in self._nodes:
            raise KeyError(f"未知节点: {node_id}")
        if self._run is not None and self._run.status == "running" and node_id in (
            self._run.control.id,
            self._run.algorithm.id,
        ):
            raise ValueError("该节点正在运行，无法删除")
        self._nodes.pop(node_id)
        self._save()

    # ----------------------------------------------------------------- builds
    def start_build(self, node_id: str) -> BuildJob:
        node = self.resolve(node_id)
        folder = Path(node.folder)
        job = self.builds.start(node.id, node.name, folder, node.build)
        self._last_build[node.id] = job.id
        return job

    def _artifact_for(self, node: NodeSummary) -> str | None:
        job_id = self._last_build.get(node.id)
        if job_id is not None:
            job = self.builds.get(job_id)
            if job is not None and job.status == "succeeded" and job.artifact:
                return job.artifact
        return None

    def _builtin_ctrl_artifact(self) -> str | None:
        job_id = self._last_build.get(recipes.BUILTIN_CONTROL_ID)
        if job_id is not None:
            job = self.builds.get(job_id)
            if job is not None and job.status == "succeeded" and job.artifact:
                return job.artifact
        build_dir = self.root_dir / "embedded" / "ctrl_rtos" / "build"
        for cand in (
            build_dir / "ctrl_rtos_sim.exe",
            build_dir / "Release" / "ctrl_rtos_sim.exe",
            build_dir / "ctrl_rtos_sim",
        ):
            if cand.is_file():
                return str(cand)
        return None

    # -------------------------------------------------------------------- run
    def is_active(self) -> bool:
        return self._run is not None and self._run.status in ("starting", "running")

    def run_status(self) -> RunStatus:
        return RunStatus(status="idle") if self._run is None else self._run.view()

    def run_logs(self, since: int = 0) -> RunLogResponse:
        if self._run is None:
            return RunLogResponse(since=0, next=0, lines=[], status=RunStatus(status="idle"))
        since, nxt, lines = self._run.logs.slice(since)
        return RunLogResponse(since=since, next=nxt, lines=lines, status=self._run.view())

    def _prepare(self, node: NodeSummary, ports: dict[str, int]) -> PreparedCommand:
        artifact = self._artifact_for(node)
        builtin_ctrl_bin = None
        if node.id == recipes.BUILTIN_CONTROL_ID:
            builtin_ctrl_bin = self._builtin_ctrl_artifact()
            if builtin_ctrl_bin is None:
                raise RuntimeError(
                    "缺少内置 ctrl_rtos_sim，请先构建控制端或在 embedded/ctrl_rtos 下运行 CMake"
                )
            artifact = builtin_ctrl_bin
        command_uses_artifact = node.run.program == "{artifact}" or any(
            "{artifact}" in arg for arg in node.run.args
        )
        if command_uses_artifact and not artifact:
            raise RuntimeError(f"节点「{node.name}」尚未成功构建，请先点击构建")
        return prepare_command(
            node,
            ports,
            python=sys.executable,
            artifact=artifact,
            builtin_ctrl_bin=builtin_ctrl_bin,
        )

    async def start_run(self, request: RunRequest) -> RunStatus:
        async with self._lock:
            control = self.resolve(request.control)
            algorithm = self.resolve(request.algorithm)
            if control.role != "control" or algorithm.role != "algorithm":
                raise ValueError("控制端槽位必须选控制节点，算法端槽位必须选算法节点")
            await self._stop_locked()
            ports = {
                "sim_udp": free_udp_port(),
                "link": free_tcp_port(),
                "camera": free_tcp_port(),
            }
            control_cmd = self._prepare(control, ports)
            algorithm_cmd = self._prepare(algorithm, ports)
            run = SessionRun(
                run_id=new_run_id(),
                control=control,
                algorithm=algorithm,
                engine=self.engine,
                fpv_broker=self.fpv_broker,
                control_cmd=control_cmd,
                algorithm_cmd=algorithm_cmd,
                ports=ports,
            )
            self._run = run
            self.engine.running = False
            self.engine.agent_id = (
                "algo_v3_vision"
                if algorithm.id == recipes.BUILTIN_ALGORITHM_V3_ID
                else (
                    "algo_v2_vision"
                    if algorithm.id == recipes.BUILTIN_ALGORITHM_V2_ID
                    else "algo_v1_vision"
                )
            )
            self.engine.reset()
            self.engine.algo_v1_status = "外部节点 · 启动中"
            self._on_run_begin()
            await run.start()
            if run.status == "running":
                self._attach(run.hil_proto)
            else:
                self._attach(None)
                self._on_run_end()
                self.engine.select_agent("demo_autopilot")
            return run.view()

    async def _stop_locked(self) -> None:
        if self._run is None:
            return
        if self._run.status in ("starting", "running", "failed"):
            await self._run.stop()
            self._attach(None)
            self._on_run_end()
            # Leave the engine on a self-contained, runnable agent instead of a
            # dangling external agent whose processes have already been torn down.
            self.engine.select_agent("demo_autopilot")

    async def stop_run(self) -> RunStatus:
        async with self._lock:
            await self._stop_locked()
            return self.run_status()

    async def shutdown(self) -> None:
        async with self._lock:
            await self._stop_locked()
        await self.builds.shutdown()
