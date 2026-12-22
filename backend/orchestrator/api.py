"""HTTP surface for project registration, builds and dual-node session runs."""

from __future__ import annotations

import os
from typing import Annotated, Any

from fastapi import APIRouter, Depends, Header, HTTPException, Query, Request
from pydantic import BaseModel

from backend.orchestrator.models import (
    BuildJobView,
    BuildLogResponse,
    CatalogResponse,
    NodeInput,
    NodeSummary,
    RunLogResponse,
    RunRequest,
    RunStatus,
)
from backend.orchestrator.service import ProjectService
from backend.tasks import (
    PRESET_LABELS,
    PRESETS,
    QrBoardManager,
    TaskService,
    describe_plan,
    validate_task_plan,
)


def _service(request: Request) -> ProjectService:
    return request.app.state.project_service


def require_token(x_fog_token: Annotated[str | None, Header()] = None) -> None:
    expected = os.environ.get("FOG_API_TOKEN", "")
    if expected and x_fog_token != expected:
        raise HTTPException(status_code=401, detail="invalid or missing X-Fog-Token")


router = APIRouter(prefix="/api", tags=["orchestrator"], dependencies=[Depends(require_token)])
Service = Annotated[ProjectService, Depends(_service)]


@router.get("/projects/catalog", response_model=CatalogResponse)
async def catalog(service: Service) -> CatalogResponse:
    return service.catalog()


@router.post("/projects", response_model=NodeSummary)
async def register_project(payload: NodeInput, service: Service) -> NodeSummary:
    try:
        return service.register(payload)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@router.put("/projects/{node_id}", response_model=NodeSummary)
async def update_project(node_id: str, payload: NodeInput, service: Service) -> NodeSummary:
    try:
        return service.update(node_id, payload)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        msg = str(exc)
        status_code = 409 if ("正在运行" in msg or "内置节点" in msg) else 400
        raise HTTPException(status_code=status_code, detail=msg) from exc


@router.delete("/projects/{node_id}")
async def delete_project(node_id: str, service: Service) -> dict[str, bool]:
    try:
        service.delete(node_id)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    return {"ok": True}


@router.post("/projects/{node_id}/build", response_model=BuildJobView)
async def build_project(node_id: str, service: Service) -> BuildJobView:
    try:
        job = service.start_build(node_id)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    return job.view()


@router.get("/builds/{job_id}", response_model=BuildLogResponse)
async def build_logs(job_id: str, service: Service, since: int = Query(0, ge=0)) -> BuildLogResponse:
    job = service.builds.get(job_id)
    if job is None:
        raise HTTPException(status_code=404, detail=f"未知构建任务: {job_id}")
    since, nxt, lines = job.logs.slice(since)
    return BuildLogResponse(since=since, next=nxt, lines=lines, job=job.view())


@router.post("/builds/{job_id}/cancel", response_model=BuildJobView)
async def cancel_build(job_id: str, service: Service) -> BuildJobView:
    if service.builds.get(job_id) is None:
        raise HTTPException(status_code=404, detail=f"未知构建任务: {job_id}")
    job = await service.builds.cancel(job_id)
    assert job is not None
    return job.view()


@router.post("/session/run", response_model=RunStatus)
async def start_run(payload: RunRequest, service: Service) -> RunStatus:
    try:
        return await service.start_run(payload)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except (ValueError, RuntimeError) as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@router.post("/session/stop", response_model=RunStatus)
async def stop_run(service: Service) -> RunStatus:
    return await service.stop_run()


@router.get("/session/run", response_model=RunLogResponse)
async def run_logs(service: Service, since: int = Query(0, ge=0)) -> RunLogResponse:
    return service.run_logs(since)


class TaskPresetBody(BaseModel):
    preset: str


class TaskCustomBody(BaseModel):
    board_id: int
    park_mode: str = "forward"
    steps: list[dict[str, Any]]
    save_name: str | None = None


@router.get("/task/current")
async def task_current(request: Request) -> dict:
    service: TaskService = request.app.state.task_service
    return service.current()


@router.post("/task/preset")
async def task_preset(body: TaskPresetBody, request: Request) -> dict:
    service: TaskService = request.app.state.task_service
    try:
        service.set_preset(body.preset)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    qr_boards: QrBoardManager | None = getattr(request.app.state, "qr_boards", None)
    if qr_boards is not None:
        qr_boards.sync_from_task_service()
    return service.current()


@router.post("/task/custom")
async def task_custom(body: TaskCustomBody, request: Request) -> dict:
    service: TaskService = request.app.state.task_service
    try:
        plan = validate_task_plan(body.board_id, body.park_mode, body.steps)
        service.set_custom_plan(plan, save_name=body.save_name)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    qr_boards: QrBoardManager | None = getattr(request.app.state, "qr_boards", None)
    if qr_boards is not None:
        qr_boards.sync_from_task_service()
    return service.current()


@router.delete("/task/presets/{name}")
async def task_delete_preset(name: str, request: Request) -> dict:
    service: TaskService = request.app.state.task_service
    try:
        service.delete_custom_preset(name)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    qr_boards: QrBoardManager | None = getattr(request.app.state, "qr_boards", None)
    if qr_boards is not None:
        qr_boards.sync_from_task_service()
    return service.current()


class QrBoardsUpdateBody(BaseModel):
    boards: list[dict[str, Any]]


class QrActivateBody(BaseModel):
    entry_index: int


def _qr_manager(request: Request) -> QrBoardManager:
    mgr: QrBoardManager | None = getattr(request.app.state, "qr_boards", None)
    if mgr is None:
        raise HTTPException(status_code=503, detail="QR board manager unavailable")
    return mgr


@router.get("/qr/boards")
async def get_qr_boards(request: Request) -> dict:
    return _qr_manager(request).state()


@router.put("/qr/boards")
async def put_qr_boards(body: QrBoardsUpdateBody, request: Request) -> dict:
    mgr = _qr_manager(request)
    try:
        return mgr.replace_boards(body.boards)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@router.post("/qr/boards/{board_id}/activate")
async def activate_qr_board_entry(board_id: str, body: QrActivateBody, request: Request) -> dict:
    mgr = _qr_manager(request)
    try:
        return mgr.activate_entry(board_id, body.entry_index)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@router.post("/qr/boards/reset")
async def reset_qr_boards(request: Request) -> dict:
    return _qr_manager(request).reset_defaults()


@router.get("/task/presets")
async def task_presets(request: Request) -> dict:
    service: TaskService | None = getattr(request.app.state, "task_service", None)
    if service is not None:
        return {"presets": service.list_presets()}
    return {
        "presets": [
            {
                "name": name,
                "label": PRESET_LABELS.get(name, describe_plan(plan)),
                "builtin": True,
                "plan": plan.to_dict(),
            }
            for name, plan in PRESETS.items()
        ]
    }
