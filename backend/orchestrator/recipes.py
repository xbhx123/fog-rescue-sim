"""Built-in node recipes, path resolution and placeholder expansion."""

from __future__ import annotations

import shutil
import sys
from pathlib import Path

from backend.orchestrator.models import BuildSpec, NodeRegistration, NodeSummary, RunSpec

BUILTIN_CONTROL_ID = "builtin:control"
BUILTIN_ALGORITHM_ID = "builtin:algorithm"
BUILTIN_ALGORITHM_V2_ID = "builtin:algorithm_v2"
BUILTIN_ALGORITHM_V3_ID = "builtin:algorithm_v3"


def builtin_control(root_dir: Path) -> NodeSummary:
    return NodeSummary(
        id=BUILTIN_CONTROL_ID,
        name="内置 ctrl_rtos",
        role="control",
        folder=str(root_dir),
        builtin=True,
        build=BuildSpec(
            kind="cmake",
            source_dir="embedded/ctrl_rtos",
            target="ctrl_rtos_sim",
            artifact="ctrl_rtos_sim",
        ),
        run=RunSpec(
            program="{builtin_ctrl_bin}",
            args=[
                "--sim-host",
                "{sim_host}",
                "--sim-port",
                "{sim_udp_port}",
                "--link",
                "{link_listen_url}",
            ],
        ),
    )


def builtin_algorithm(root_dir: Path) -> NodeSummary:
    return NodeSummary(
        id=BUILTIN_ALGORITHM_ID,
        name="内置视觉 v1",
        role="algorithm",
        folder=str(root_dir),
        builtin=True,
        build=BuildSpec(kind="none"),
        run=RunSpec(
            program="{python}",
            args=[
                "-m",
                "embedded.algo_linux.runner",
                "--link",
                "{link_url}",
                "--camera",
                "{camera_url}",
            ],
            env={"PYTHONPATH": "{folder}"},
        ),
    )


def builtin_algorithm_v2(root_dir: Path) -> NodeSummary:
    return NodeSummary(
        id=BUILTIN_ALGORITHM_V2_ID,
        name="内置视觉 v2",
        role="algorithm",
        folder=str(root_dir),
        builtin=True,
        build=BuildSpec(kind="none"),
        run=RunSpec(
            program="{python}",
            args=[
                "-m",
                "embedded.algo_linux.runner",
                "--vision-v2",
                "--link",
                "{link_url}",
                "--camera",
                "{camera_url}",
            ],
            env={"PYTHONPATH": "{folder}"},
        ),
    )


def builtin_algorithm_v3(root_dir: Path) -> NodeSummary:
    return NodeSummary(
        id=BUILTIN_ALGORITHM_V3_ID,
        name="内置视觉 v3 (C1)",
        role="algorithm",
        folder=str(root_dir),
        builtin=True,
        build=BuildSpec(kind="none"),
        run=RunSpec(
            program="{python}",
            args=[
                "-m",
                "embedded.algo_linux.runner",
                "--vision-v3",
                "--link",
                "{link_url}",
                "--camera",
                "{camera_url}",
            ],
            env={"PYTHONPATH": "{folder}"},
        ),
    )


def node_to_summary(node: NodeRegistration) -> NodeSummary:
    return NodeSummary(
        id=node.id,
        name=node.name,
        role=node.role,
        folder=node.folder,
        builtin=False,
        build=node.build,
        run=node.run,
    )


def resolve_folder(folder: str, cwd: Path) -> Path:
    path = Path(folder).expanduser()
    if not path.is_absolute():
        path = cwd / path
    return path.resolve()


def placeholder_values(
    folder: Path,
    ports: dict[str, int],
    artifact: str | None = None,
    python: str | None = None,
) -> dict[str, str]:
    link_port = ports.get("link", 0)
    sim_port = ports.get("sim_udp", 0)
    camera_port = ports.get("camera", 0)
    values = {
        "folder": str(folder),
        "python": python or shutil.which("python3") or sys.executable,
        "sim_host": "127.0.0.1",
        "sim_udp_port": str(sim_port),
        "link_port": str(link_port),
        "link_url": f"tcp://127.0.0.1:{link_port}",
        "link_listen_url": f"tcp://127.0.0.1:{link_port}",
        "camera_port": str(camera_port),
        "camera_url": f"a-tcp://127.0.0.1:{camera_port}",
        "artifact": artifact or "",
    }
    return values


def expand_template(text: str, values: dict[str, str]) -> str:
    """Expand only known {tokens}; other braces stay intact."""
    out = text
    for key, value in values.items():
        out = out.replace("{" + key + "}", value)
    return out


def resolve_command(
    node: NodeSummary,
    folder: Path,
    values: dict[str, str],
    builtin_ctrl_bin: str | None = None,
    python: str | None = None,
) -> tuple[list[str], Path, dict[str, str]]:
    """Build an argv array (never a shell string), cwd and explicit env overrides."""
    merged = dict(values)
    merged["folder"] = str(folder)
    if python:
        merged["python"] = python
    merged["artifact"] = values.get("artifact") or (builtin_ctrl_bin or "")

    program = expand_template(node.run.program, merged)
    if program == "{builtin_ctrl_bin}" or "{builtin_ctrl_bin}" in program:
        program = program.replace("{builtin_ctrl_bin}", builtin_ctrl_bin or "")
    if program == "{artifact}":
        program = merged["artifact"]
    program = str(Path(program).expanduser()) if ("/" in program or "\\" in program) else program

    args = [expand_template(arg, merged).replace("{builtin_ctrl_bin}", builtin_ctrl_bin or "") for arg in node.run.args]
    cwd = Path(expand_template(node.run.cwd, merged)).expanduser()
    if not cwd.is_absolute():
        cwd = (folder / cwd).resolve()
    else:
        cwd = cwd.resolve()
    env = {key: expand_template(value, merged) for key, value in node.run.env.items()}
    return [program, *args], cwd, env


def executable_exists(program: str) -> bool:
    if not program:
        return False
    if "/" in program:
        return Path(program).is_file()
    return shutil.which(program) is not None
