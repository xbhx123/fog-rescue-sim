"""Versioned contracts for folder-based control/algorithm nodes."""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, Field

NodeRole = Literal["control", "algorithm"]
BuildKind = Literal["cmake", "none"]


class BuildSpec(BaseModel):
    kind: BuildKind = "none"
    source_dir: str = "."
    target: str | None = None
    build_type: str = "Release"
    args: list[str] = Field(default_factory=list)
    artifact: str | None = None


class RunSpec(BaseModel):
    program: str
    args: list[str] = Field(default_factory=list)
    cwd: str = "."
    env: dict[str, str] = Field(default_factory=dict)


class NodeInput(BaseModel):
    name: str = Field(min_length=1, max_length=80)
    role: NodeRole
    folder: str = Field(min_length=1)
    build: BuildSpec = Field(default_factory=BuildSpec)
    run: RunSpec


class NodeRegistration(NodeInput):
    id: str


class NodeSummary(BaseModel):
    id: str
    name: str
    role: NodeRole
    folder: str
    builtin: bool
    build: BuildSpec
    run: RunSpec
    has_artifact: bool = False


class CatalogResponse(BaseModel):
    control: list[NodeSummary]
    algorithm: list[NodeSummary]


class BuildJobView(BaseModel):
    id: str
    node_id: str
    node_name: str
    status: Literal["running", "succeeded", "failed", "cancelled"]
    command: list[str]
    exit_code: int | None = None
    error: str | None = None
    log_count: int = 0
    artifact: str | None = None


class BuildLogResponse(BaseModel):
    since: int
    next: int
    lines: list[str]
    job: BuildJobView


class RunRequest(BaseModel):
    control: str
    algorithm: str


class RunStatus(BaseModel):
    status: Literal["idle", "starting", "running", "failed", "stopped"]
    run_id: str | None = None
    control: str | None = None
    algorithm: str | None = None
    error: str | None = None
    ports: dict[str, int] = Field(default_factory=dict)
    log_count: int = 0


class RunLogResponse(BaseModel):
    since: int
    next: int
    lines: list[str]
    status: RunStatus
