"""Managed process helpers and dual-node simulation session runs."""

from __future__ import annotations

import asyncio
import os
import socket
import subprocess
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal

from backend.bridge.camera_link import CameraTcpServer
from backend.bridge.hil_bridge import FpvFrameBroker, HilUdpProtocol
from backend.core.engine import SimulationEngine
from backend.orchestrator.builder import LogBuffer, kill_process_group, terminate_process_group
from backend.orchestrator.models import NodeSummary, RunStatus
from backend.orchestrator.recipes import executable_exists, placeholder_values, resolve_command


@dataclass
class ManagedProcess:
    name: str
    argv: list[str]
    cwd: Path
    env: dict[str, str]
    logs: LogBuffer
    proc: asyncio.subprocess.Process | None = None
    reader: asyncio.Task[None] | None = None
    exit_code: int | None = None

    async def start(self) -> None:
        full_env = os.environ.copy()
        full_env.update(self.env)
        kwargs: dict[str, object] = {
            "cwd": str(self.cwd),
            "env": full_env,
            "stdout": asyncio.subprocess.PIPE,
            "stderr": asyncio.subprocess.STDOUT,
        }
        if os.name == "nt":
            kwargs["creationflags"] = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0x00000200)
        else:
            kwargs["start_new_session"] = True
        self.proc = await asyncio.create_subprocess_exec(*self.argv, **kwargs)  # type: ignore[arg-type]
        self.logs.add(f"[{self.name}] $ {' '.join(self.argv)}")
        self.reader = asyncio.create_task(self._pump())

    async def _pump(self) -> None:
        assert self.proc is not None and self.proc.stdout is not None
        while True:
            raw = await self.proc.stdout.readline()
            if not raw:
                break
            self.logs.add(f"[{self.name}] {raw.decode('utf-8', errors='replace').rstrip()}")
        self.exit_code = await self.proc.wait()

    async def stop(self, timeout_s: float = 2.0) -> None:
        if self.proc is None or self.proc.returncode is not None:
            return
        terminate_process_group(self.proc)
        try:
            await asyncio.wait_for(self.proc.wait(), timeout=timeout_s)
        except asyncio.TimeoutError:
            kill_process_group(self.proc)
            try:
                await asyncio.wait_for(self.proc.wait(), timeout=1.0)
            except asyncio.TimeoutError:
                pass
        if self.reader is not None:
            try:
                await asyncio.wait_for(self.reader, timeout=1.0)
            except (asyncio.TimeoutError, asyncio.CancelledError):
                self.reader.cancel()

    @property
    def alive(self) -> bool:
        return self.proc is not None and self.proc.returncode is None

    @property
    def returncode(self) -> int | None:
        if self.exit_code is not None:
            return self.exit_code
        return None if self.proc is None else self.proc.returncode


@dataclass
class PreparedCommand:
    argv: list[str]
    cwd: Path
    env: dict[str, str]


def prepare_command(
    node: NodeSummary,
    ports: dict[str, int],
    python: str,
    artifact: str | None = None,
    builtin_ctrl_bin: str | None = None,
) -> PreparedCommand:
    folder = Path(node.folder)
    values = placeholder_values(folder, ports, artifact=artifact, python=python)
    argv, cwd, env = resolve_command(node, folder, values, builtin_ctrl_bin, python=python)
    if not executable_exists(argv[0]):
        raise RuntimeError(f"找不到可执行文件: {argv[0]} (节点: {node.name})")
    return PreparedCommand(argv=argv, cwd=cwd, env=env)


async def wait_tcp_listening(port: int, proc: ManagedProcess, timeout_s: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if not proc.alive:
            return False
        try:
            _, writer = await asyncio.wait_for(
                asyncio.open_connection("127.0.0.1", port), timeout=0.25
            )
            writer.close()
            try:
                await writer.wait_closed()
            except OSError:
                pass
            return True
        except (OSError, asyncio.TimeoutError):
            await asyncio.sleep(0.08)
    return False


def new_run_id() -> str:
    return f"run-{uuid.uuid4().hex[:8]}"


@dataclass
class SessionRun:
    """One active dual-node run with dedicated ports, processes and logs."""

    run_id: str
    control: NodeSummary
    algorithm: NodeSummary
    engine: SimulationEngine
    fpv_broker: FpvFrameBroker
    control_cmd: PreparedCommand
    algorithm_cmd: PreparedCommand
    ports: dict[str, int]
    logs: LogBuffer = field(default_factory=LogBuffer)
    status: Literal["starting", "running", "failed", "stopped"] = "starting"
    error: str | None = None
    processes: list[ManagedProcess] = field(default_factory=list)
    hil_proto: HilUdpProtocol | None = None
    _transport: asyncio.DatagramTransport | None = None
    _camera: CameraTcpServer | None = None
    _watchdog: asyncio.Task[None] | None = None

    def view(self) -> RunStatus:
        return RunStatus(
            status=self.status,
            run_id=self.run_id,
            control=self.control.id,
            algorithm=self.algorithm.id,
            error=self.error,
            ports=dict(self.ports),
            log_count=self.logs.count,
        )

    async def start(self) -> None:
        loop = asyncio.get_running_loop()
        try:
            udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            udp_sock.bind(("127.0.0.1", self.ports["sim_udp"]))
            udp_sock.setblocking(False)
            transport, proto = await loop.create_datagram_endpoint(
                lambda: HilUdpProtocol(self.engine), sock=udp_sock
            )
            self._transport = transport  # type: ignore[assignment]
            self.hil_proto = proto  # type: ignore[assignment]

            self._camera = CameraTcpServer(self.fpv_broker, port=self.ports["camera"])
            await self._camera.start()
            link_port = self.ports["link"]

            control = ManagedProcess(
                name=f"control:{self.control.id}",
                argv=self.control_cmd.argv,
                cwd=self.control_cmd.cwd,
                env=self.control_cmd.env,
                logs=self.logs,
            )
            self.processes.append(control)
            await control.start()
            if not await wait_tcp_listening(link_port, control, timeout_s=5.0):
                raise RuntimeError(
                    "控制节点未在 5 秒内监听链路端口"
                    if control.alive
                    else f"控制节点提前退出 (exit {control.returncode})"
                )

            algorithm = ManagedProcess(
                name=f"algorithm:{self.algorithm.id}",
                argv=self.algorithm_cmd.argv,
                cwd=self.algorithm_cmd.cwd,
                env=self.algorithm_cmd.env,
                logs=self.logs,
            )
            self.processes.append(algorithm)
            await algorithm.start()

            self.status = "running"
            self.engine.algo_v1_status = (
                f"外部节点 · 运行中 · {self.control.name} + {self.algorithm.name}"
            )
            self._watchdog = asyncio.create_task(self._watch())
        except Exception as exc:
            self.status = "failed"
            self.error = str(exc)
            self.logs.add(f"[session] 启动失败: {exc}")
            self.engine.running = False
            self.engine.algo_v1_status = f"外部节点 · 启动失败 · {exc}"
            await self._teardown()

    async def _watch(self) -> None:
        while self.status == "running":
            await asyncio.sleep(0.25)
            dead = next((p for p in self.processes if not p.alive), None)
            if dead is None:
                continue
            self.status = "failed"
            self.error = f"{dead.name} 已退出 (exit {dead.returncode})"
            self.logs.add(f"[session] {self.error}")
            self.engine.running = False
            self.engine.algo_v1_status = f"外部节点 · 已停止 · {self.error}"
            await self._teardown()
            return

    async def stop(self) -> None:
        if self._watchdog is not None:
            self._watchdog.cancel()
            try:
                await self._watchdog
            except asyncio.CancelledError:
                pass
            self._watchdog = None
        if self.status != "failed":
            self.status = "stopped"
            self.engine.running = False
            self.engine.algo_v1_status = "外部节点 · 已停止"
            self.logs.add("[session] 停止会话")
        await self._teardown()

    async def _teardown(self) -> None:
        for proc in reversed(self.processes):
            await proc.stop()
        if self._camera is not None:
            await self._camera.close()
            self._camera = None
        if self._transport is not None:
            self._transport.close()
            self._transport = None
