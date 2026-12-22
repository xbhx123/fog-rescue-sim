"""Bounded log buffers and asynchronous CMake build jobs."""

from __future__ import annotations

import asyncio
import os
import signal
import subprocess
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal

from backend.orchestrator.models import BuildJobView, BuildSpec

MAX_LOG_LINES = 4000


class LogBuffer:
    """Thread-safe-ish append-only line buffer with monotonic cursors."""

    def __init__(self, limit: int = MAX_LOG_LINES) -> None:
        self._lines: deque[str] = deque(maxlen=limit)
        self._total = 0

    def add(self, line: str) -> None:
        self._lines.append(line.rstrip("\r\n"))
        self._total += 1

    def add_many(self, lines: list[str]) -> None:
        for line in lines:
            self.add(line)

    def slice(self, since: int = 0) -> tuple[int, int, list[str]]:
        start = max(0, self._total - len(self._lines))
        since = max(0, min(since, self._total))
        offset = max(0, since - start)
        lines = list(self._lines)[offset:]
        return since, self._total, lines

    @property
    def count(self) -> int:
        return self._total


def terminate_process_group(proc: asyncio.subprocess.Process) -> None:
    if proc.returncode is not None:
        return
    if os.name == "nt":
        try:
            proc.terminate()
        except ProcessLookupError:
            pass
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
    except (ProcessLookupError, PermissionError):
        proc.terminate()


def kill_process_group(proc: asyncio.subprocess.Process) -> None:
    if proc.returncode is not None:
        return
    if os.name == "nt":
        try:
            proc.kill()
        except ProcessLookupError:
            pass
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
    except (ProcessLookupError, PermissionError):
        proc.kill()


async def _stream_lines(stream: asyncio.StreamReader | None, logs: LogBuffer, prefix: str = "") -> None:
    if stream is None:
        return
    while True:
        raw = await stream.readline()
        if not raw:
            return
        logs.add(prefix + raw.decode("utf-8", errors="replace").rstrip())


@dataclass
class BuildJob:
    id: str
    node_id: str
    node_name: str
    spec: BuildSpec
    source_dir: Path
    build_dir: Path
    logs: LogBuffer = field(default_factory=LogBuffer)
    status: Literal["running", "succeeded", "failed", "cancelled"] = "running"
    command: list[str] = field(default_factory=list)
    exit_code: int | None = None
    error: str | None = None
    artifact: str | None = None
    _task: asyncio.Task[None] | None = None
    _proc: asyncio.subprocess.Process | None = None

    def view(self) -> BuildJobView:
        return BuildJobView(
            id=self.id,
            node_id=self.node_id,
            node_name=self.node_name,
            status=self.status,
            command=self.command,
            exit_code=self.exit_code,
            error=self.error,
            log_count=self.logs.count,
            artifact=self.artifact,
        )


class BuildManager:
    """Runs allowlisted build recipes without a shell and captures full logs."""

    def __init__(self, cache_root: Path, max_jobs: int = 20) -> None:
        self.cache_root = cache_root
        self._jobs: dict[str, BuildJob] = {}
        self._order: deque[str] = deque()
        self._max_jobs = max_jobs
        self._seq = 0

    def get(self, job_id: str) -> BuildJob | None:
        return self._jobs.get(job_id)

    def start(self, node_id: str, node_name: str, folder: Path, spec: BuildSpec) -> BuildJob:
        self._seq += 1
        safe_id = "".join(c if c.isalnum() or c in "-_" else "_" for c in node_id)
        job = BuildJob(
            id=f"build-{self._seq}",
            node_id=node_id,
            node_name=node_name,
            spec=spec,
            source_dir=(folder / spec.source_dir).resolve(),
            build_dir=(self.cache_root / safe_id).resolve(),
        )
        self._register(job)
        job._task = asyncio.create_task(self._run(job))
        return job

    def _register(self, job: BuildJob) -> None:
        self._jobs[job.id] = job
        self._order.append(job.id)
        while len(self._order) > self._max_jobs:
            old = self._order.popleft()
            old_job = self._jobs.pop(old, None)
            if old_job is not None and old_job._task is not None and not old_job._task.done():
                old_job._task.cancel()

    async def cancel(self, job_id: str) -> BuildJob | None:
        job = self._jobs.get(job_id)
        if job is None:
            return None
        if job.status == "running":
            if job._proc is not None:
                terminate_process_group(job._proc)
            if job._task is not None:
                job._task.cancel()
                try:
                    await job._task
                except asyncio.CancelledError:
                    pass
            self._finish(job, "cancelled", None, "构建已取消")
        return job

    async def shutdown(self) -> None:
        for job in list(self._jobs.values()):
            if job.status == "running":
                await self.cancel(job.id)

    async def _run(self, job: BuildJob) -> None:
        spec = job.spec
        try:
            if spec.kind == "none":
                self._finish(job, "succeeded", 0, None)
                return
            if not job.source_dir.is_dir():
                self._finish(job, "failed", None, f"源码目录不存在: {job.source_dir}")
                return
            if not (job.source_dir / "CMakeLists.txt").is_file():
                self._finish(job, "failed", None, f"未找到 CMakeLists.txt: {job.source_dir}")
                return

            configure = [
                "cmake",
                "-S",
                str(job.source_dir),
                "-B",
                str(job.build_dir),
                f"-DCMAKE_BUILD_TYPE={spec.build_type}",
                *spec.args,
            ]
            rc = await self._run_step(job, configure)
            if rc != 0:
                return

            build = ["cmake", "--build", str(job.build_dir)]
            if os.name == "nt":
                build += ["--config", spec.build_type]
            if spec.target:
                build += ["--target", spec.target]
            build += ["-j"]
            rc = await self._run_step(job, build)
            if rc != 0:
                return

            if spec.artifact:
                candidates = [job.build_dir / spec.artifact]
                if not spec.artifact.lower().endswith(".exe"):
                    candidates.append(job.build_dir / f"{spec.artifact}.exe")
                    candidates.append(job.build_dir / spec.build_type / f"{spec.artifact}.exe")
                artifact = next((c.resolve() for c in candidates if c.exists()), None)
                if artifact is None:
                    self._finish(job, "failed", rc, f"构建完成但未找到产物: {(job.build_dir / spec.artifact).resolve()}")
                    return
                job.artifact = str(artifact)
            job.logs.add("[build] 构建成功")
            self._finish(job, "succeeded", 0, None)
        except asyncio.CancelledError:
            self._finish(job, "cancelled", None, "构建已取消")
            raise
        except FileNotFoundError as exc:
            self._finish(job, "failed", None, f"缺少构建工具: {exc}")
        except Exception as exc:  # keep job state observable instead of losing the task
            self._finish(job, "failed", None, f"构建异常: {exc}")

    async def _run_step(self, job: BuildJob, argv: list[str]) -> int:
        job.command = argv
        job.logs.add("$ " + " ".join(argv))
        job.build_dir.mkdir(parents=True, exist_ok=True)
        kwargs: dict[str, object] = {
            "cwd": str(job.source_dir),
            "stdout": asyncio.subprocess.PIPE,
            "stderr": asyncio.subprocess.STDOUT,
        }
        if os.name == "nt":
            kwargs["creationflags"] = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0x00000200)
        else:
            kwargs["start_new_session"] = True
        proc = await asyncio.create_subprocess_exec(*argv, **kwargs)  # type: ignore[arg-type]
        job._proc = proc
        reader = asyncio.create_task(_stream_lines(proc.stdout, job.logs))
        code = await proc.wait()
        await reader
        job._proc = None
        job.exit_code = code
        if code != 0:
            self._finish(job, "failed", code, f"构建命令失败 (exit {code})")
        return code

    @staticmethod
    def _finish(
        job: BuildJob,
        status: Literal["succeeded", "failed", "cancelled"],
        exit_code: int | None,
        error: str | None,
    ) -> None:
        job.status = status
        if exit_code is not None:
            job.exit_code = exit_code
        if error:
            job.error = error
            job.logs.add(f"[build] {error}")
