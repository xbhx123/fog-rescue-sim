"""Folder-node registration, build jobs and dual-node session orchestration."""

from __future__ import annotations

import asyncio
from pathlib import Path

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from backend.bridge.hil_bridge import FpvFrameBroker
from backend.core.engine import SimulationEngine
from backend.orchestrator import recipes
from backend.orchestrator.api import router
from backend.orchestrator.models import BuildSpec, NodeInput, RunRequest, RunSpec
from backend.orchestrator.recipes import expand_template, placeholder_values, resolve_command
from backend.orchestrator.service import ProjectService

ROOT = Path(__file__).resolve().parent.parent
TRACK = ROOT / "scenes" / "track_v1.json"
CTRL_BIN = ROOT / "embedded" / "ctrl_rtos" / "build" / "ctrl_rtos_sim"


def _service(tmp_path: Path, engine: SimulationEngine | None = None) -> tuple[ProjectService, dict]:
    eng = engine or SimulationEngine(TRACK, dt_s=0.02, agent_id="demo_autopilot")
    hooks: dict = {"proto": None, "began": 0, "ended": 0}

    def attach(proto) -> None:
        hooks["proto"] = proto

    def begin() -> None:
        hooks["began"] += 1

    def end() -> None:
        hooks["ended"] += 1

    service = ProjectService(
        eng,
        FpvFrameBroker(),
        ROOT,
        tmp_path / "data",
        tmp_path / "cache",
        attach,
        begin,
        end,
    )
    return service, hooks


def test_placeholders_and_command_resolution_never_use_shell(tmp_path: Path) -> None:
    folder = tmp_path / "algo"
    folder.mkdir()
    values = placeholder_values(folder, {"sim_udp": 9001, "link": 9100, "camera": 9200})
    assert expand_template("{link_url}", values) == "tcp://127.0.0.1:9100"
    assert expand_template("{camera_url}", values) == "a-tcp://127.0.0.1:9200"
    assert expand_template("{unknown}", values) == "{unknown}"

    node = recipes.builtin_algorithm(ROOT)
    argv, cwd, env = resolve_command(node, ROOT, values, python="/usr/bin/python3")
    assert argv[:3] == ["/usr/bin/python3", "-m", "embedded.algo_linux.runner"]
    assert "tcp://127.0.0.1:9100" in argv
    assert "a-tcp://127.0.0.1:9200" in argv
    assert cwd == ROOT
    assert env["PYTHONPATH"] == str(ROOT)

    alpha = NodeInput(
        name="my algo",
        role="algorithm",
        folder=str(folder),
        build=BuildSpec(kind="none"),
        run=RunSpec(program="{python}", args=["-m", "pkg", "--link", "{link_url}", "--camera", "{camera_url}"]),
    )
    service, _ = _service(tmp_path)
    summary = service.register(alpha)
    assert summary.folder == str(folder.resolve())
    assert service.catalog().algorithm[-1].id == summary.id
    assert (tmp_path / "data" / "nodes.json").is_file()

    reloaded, _ = _service(tmp_path)
    assert reloaded.resolve(summary.id).name == "my algo"
    reloaded.delete(summary.id)
    with pytest.raises(KeyError):
        reloaded.resolve(summary.id)


def test_build_job_runs_cmake_and_captures_logs(tmp_path: Path) -> None:
    project = tmp_path / "ctrl"
    project.mkdir()
    (project / "main.c").write_text('#include <stdio.h>\nint main(void){puts("hello");return 0;}\n')
    (project / "CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.16)\nproject(demo C)\nadd_executable(hello main.c)\n"
    )
    service, _ = _service(tmp_path)
    node = service.register(
        NodeInput(
            name="demo ctrl",
            role="control",
            folder=str(project),
            build=BuildSpec(kind="cmake", target="hello", artifact="hello"),
            run=RunSpec(program="{artifact}"),
        )
    )

    async def scenario() -> None:
        job = service.start_build(node.id)
        assert job.status == "running"
        assert job.command == []
        for _ in range(200):
            if job.status != "running":
                break
            await asyncio.sleep(0.05)
        assert job.status == "succeeded", job.error
        assert job.artifact is not None and Path(job.artifact).is_file()
        _, nxt, lines = job.logs.slice(0)
        assert any("cmake" in line for line in lines)
        assert any("构建成功" in line for line in lines)
        assert nxt > 0
        assert service.resolve(node.id).has_artifact is True

    asyncio.run(scenario())


def test_orchestrator_api_registration_and_token(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    service, _ = _service(tmp_path)
    app = FastAPI()
    app.state.project_service = service
    app.include_router(router)
    monkeypatch.setenv("FOG_API_TOKEN", "secret-token")

    with TestClient(app) as client:
        assert client.get("/api/projects/catalog").status_code == 401
        headers = {"X-Fog-Token": "secret-token"}
        cat = client.get("/api/projects/catalog", headers=headers)
        assert cat.status_code == 200
        body = cat.json()
        assert {n["id"] for n in body["control"]} >= {recipes.BUILTIN_CONTROL_ID}
        assert {n["id"] for n in body["algorithm"]} >= {recipes.BUILTIN_ALGORITHM_ID}

        bad = client.post(
            "/api/projects",
            headers=headers,
            json={
                "name": "missing",
                "role": "algorithm",
                "folder": str(tmp_path / "does-not-exist"),
                "build": {"kind": "none"},
                "run": {"program": "python3"},
            },
        )
        assert bad.status_code == 400

        folder = tmp_path / "algo"
        folder.mkdir()
        ok = client.post(
            "/api/projects",
            headers=headers,
            json={
                "name": "algo",
                "role": "algorithm",
                "folder": str(folder),
                "build": {"kind": "none"},
                "run": {"program": "python3", "args": ["--link", "{link_url}"]},
            },
        )
        assert ok.status_code == 200
        node_id = ok.json()["id"]
        assert client.delete(f"/api/projects/{node_id}", headers=headers).status_code == 200


def test_update_project_and_builtin_v2_and_task_custom_api(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    from backend.tasks import TaskService

    service, _ = _service(tmp_path)
    task_service = TaskService({"parking_bays": [], "side_bays": []}, data_dir=tmp_path / "tasks")
    app = FastAPI()
    app.state.project_service = service
    app.state.task_service = task_service
    app.include_router(router)
    monkeypatch.setenv("FOG_API_TOKEN", "tok")
    headers = {"X-Fog-Token": "tok"}

    with TestClient(app) as client:
        cat = client.get("/api/projects/catalog", headers=headers).json()
        algo_ids = [n["id"] for n in cat["algorithm"]]
        assert recipes.BUILTIN_ALGORITHM_ID in algo_ids
        assert recipes.BUILTIN_ALGORITHM_V2_ID in algo_ids

        # Cannot edit builtin node
        r_builtin = client.put(
            f"/api/projects/{recipes.BUILTIN_ALGORITHM_ID}",
            headers=headers,
            json={
                "name": "hacked",
                "role": "algorithm",
                "folder": str(tmp_path),
                "build": {"kind": "none"},
                "run": {"program": "python3"},
            },
        )
        assert r_builtin.status_code == 409

        folder1 = tmp_path / "a1"
        folder2 = tmp_path / "a2"
        folder1.mkdir()
        folder2.mkdir()
        created = client.post(
            "/api/projects",
            headers=headers,
            json={
                "name": "algo1",
                "role": "algorithm",
                "folder": str(folder1),
                "build": {"kind": "none"},
                "run": {"program": "python3", "args": ["-m", "old"]},
            },
        ).json()
        updated = client.put(
            f"/api/projects/{created['id']}",
            headers=headers,
            json={
                "name": "algo2",
                "role": "algorithm",
                "folder": str(folder2),
                "build": {"kind": "none"},
                "run": {"program": "python3", "args": ["-m", "new"], "env": {"FOO": "BAR"}},
            },
        )
        assert updated.status_code == 200
        body = updated.json()
        assert body["name"] == "algo2"
        assert body["folder"] == str(folder2.resolve())
        assert body["run"]["env"] == {"FOO": "BAR"}

        # Custom task API
        presets = client.get("/api/task/presets", headers=headers).json()["presets"]
        assert all("label" in p and "builtin" in p for p in presets)
        bad_task = client.post(
            "/api/task/custom",
            headers=headers,
            json={"board_id": 10, "park_mode": "forward", "steps": []},
        )
        assert bad_task.status_code == 400
        ok_task = client.post(
            "/api/task/custom",
            headers=headers,
            json={
                "board_id": 0x66,
                "park_mode": "reverse",
                "steps": [
                    {"action": "wait", "duration_s": 2.0},
                    {"action": "final_bay", "target": "2"},
                ],
                "save_name": "test_custom",
            },
        )
        assert ok_task.status_code == 200
        assert ok_task.json()["preset"] == "test_custom"
        assert ok_task.json()["plan"]["board_id"] == 0x66
        del_builtin = client.delete("/api/task/presets/wait_final_forward", headers=headers)
        assert del_builtin.status_code == 409
        del_custom = client.delete("/api/task/presets/test_custom", headers=headers)
        assert del_custom.status_code == 200
        assert del_custom.json()["preset"] == "wait_final_forward"


@pytest.mark.skipif(not CTRL_BIN.is_file(), reason="ctrl_rtos_sim binary not built")
def test_builtin_dual_node_session_lifecycle(tmp_path: Path) -> None:
    engine = SimulationEngine(TRACK, dt_s=0.02, agent_id="demo_autopilot")
    service, hooks = _service(tmp_path, engine)

    async def scenario() -> None:
        status = await service.start_run(
            RunRequest(control=recipes.BUILTIN_CONTROL_ID, algorithm=recipes.BUILTIN_ALGORITHM_ID)
        )
        assert status.status == "running", status.error
        assert set(status.ports) == {"sim_udp", "link", "camera"}
        assert hooks["proto"] is not None
        assert hooks["began"] == 1
        assert engine.agent_id == "algo_v1_vision"

        for _ in range(40):
            lines = service.run_logs(0).lines
            text = "\n".join(lines)
            if "[ctrl_rtos] Ready" in text and "Connected to" in text:
                break
            await asyncio.sleep(0.1)

        logs = service.run_logs(0)
        text = "\n".join(logs.lines)
        assert "Ready" in text
        assert "Connected to" in text
        assert service.is_active() is True

        # A run error must be reflected instead of silently pretending to run.
        try:
            await service.start_run(RunRequest(control=recipes.BUILTIN_ALGORITHM_ID, algorithm=recipes.BUILTIN_ALGORITHM_ID))
            raise AssertionError("role mismatch should fail")
        except ValueError:
            pass

        stopped = await service.stop_run()
        assert stopped.status == "stopped"
        assert hooks["proto"] is None
        assert service.is_active() is False
        assert engine.agent_id == "demo_autopilot"
        assert all(not p.alive for p in service._run.processes if service._run is not None)

    asyncio.run(scenario())



def test_run_unbuilt_cmake_node_reports_clear_error(tmp_path: Path) -> None:
    project = tmp_path / "ctrl"
    project.mkdir()
    (project / "CMakeLists.txt").write_text("cmake_minimum_required(VERSION 3.16)\nproject(x C)\n")
    service, _ = _service(tmp_path)
    node = service.register(
        NodeInput(
            name="unbuilt ctrl",
            role="control",
            folder=str(project),
            build=BuildSpec(kind="cmake", target="x", artifact="x"),
            run=RunSpec(program="{artifact}"),
        )
    )

    async def scenario() -> None:
        with pytest.raises(RuntimeError, match="尚未成功构建"):
            await service.start_run(
                RunRequest(control=node.id, algorithm=recipes.BUILTIN_ALGORITHM_ID)
            )

    asyncio.run(scenario())
