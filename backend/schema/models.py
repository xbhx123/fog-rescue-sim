"""Pydantic models for track topology, demo autopilot, fog visibility, and parking dwell."""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, Field


class ManualInput(BaseModel):
    throttle: float = Field(default=0.0, ge=-1.0, le=1.0)
    steer: float = Field(default=0.0, ge=-1.0, le=1.0)


class ControlCommand(BaseModel):
    target_v_mps: float = Field(ge=-1.0, le=2.0)
    target_steer_rad: float


class CameraViewConfig(BaseModel):
    cam_height_m: float = Field(default=0.105, ge=0.05, le=0.25)
    fov_deg: float = Field(default=68.0, ge=45.0, le=110.0)
    pitch_deg: float = Field(default=-1.0, ge=-20.0, le=15.0)


class VehicleStateFrame(BaseModel):
    step: int
    running: bool
    time_s: float
    agent_id: str
    target_bay: str
    spawn_id: str
    x_m: float
    y_m: float
    yaw_rad: float
    x_3d: float
    y_3d: float
    z_3d: float
    v_mps: float
    steer_deg: float
    obb_2d: list[tuple[float, float]]
    in_bounds: bool
    current_zone: str
    active_road_id: str
    demo_stage: str
    demo_progress_pct: float
    dwell_status: Literal["none", "counting", "completed"]
    dwell_remaining_s: float
    fog_alpha: float
    fog_enabled: bool
    obstacle_hit: bool = False
    min_obstacle_clearance_m: float = 9.99
    on_bumpy_road: bool = False
    bump_pitch_deg: float = 0.0
    bump_roll_deg: float = 0.0
    bump_heave_m: float = 0.0
