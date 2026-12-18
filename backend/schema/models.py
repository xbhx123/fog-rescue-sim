"""Minimal Pydantic models for track topology modeling and manual test-driving."""

from __future__ import annotations

from pydantic import BaseModel, Field


class ManualInput(BaseModel):
    throttle: float = Field(default=0.0, ge=-1.0, le=1.0)
    steer: float = Field(default=0.0, ge=-1.0, le=1.0)


class ControlCommand(BaseModel):
    target_v_mps: float = Field(ge=-1.0, le=2.0)
    target_steer_rad: float


class CameraViewConfig(BaseModel):
    cam_height_m: float = Field(default=0.11, ge=0.05, le=0.25)
    fov_deg: float = Field(default=78.0, ge=45.0, le=110.0)
    pitch_deg: float = Field(default=-3.0, ge=-20.0, le=15.0)


class VehicleStateFrame(BaseModel):
    step: int
    running: bool
    time_s: float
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
