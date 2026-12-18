"""Pydantic contracts separating referee truth, delayed onboard display,
anti-leakage agent observations, and factual events.
"""

from __future__ import annotations

from typing import Any, Literal

from pydantic import BaseModel, Field


class ToFReading(BaseModel):
    angle_local_rad: float
    distance_m: float
    hit: bool
    hit_point_2d: tuple[float, float]


class ImuOdometryPacket(BaseModel):
    speed_mps: float
    yaw_rate_rad_s: float
    odom_x_m: float
    odom_y_m: float
    odom_yaw_rad: float
    imu_vibration_g: float = 0.0


class ObservationPacket(BaseModel):
    """Sole legal input to onboard control agents.

    Strictly forbids ground-truth referee clock, physical obstacle coordinates,
    or unoccluded visual targets inside fog whiteout.
    """

    display_time_s: float
    visual_confidence: float = Field(ge=0.0, le=1.0)
    fog_alpha: float = Field(ge=0.0, le=1.0)
    # Only valid when visual_confidence >= 0.25; None inside heavy whiteout
    visual_cross_track_error_m: float | None = None
    visual_heading_error_rad: float | None = None
    visual_lookahead_heading_err_rad: float | None = None
    visual_road_curvature_inv_m: float | None = None
    tof_readings: list[ToFReading]
    imu_odom: ImuOdometryPacket


class ControlCommand(BaseModel):
    target_v_mps: float = Field(ge=-1.0, le=2.0)
    target_steer_rad: float
    ctrl_state: str = "IDLE"


class FactualEvent(BaseModel):
    event_type: str
    referee_time_s: float
    display_time_s: float
    detail: dict[str, Any] = Field(default_factory=dict)


class DynamicObjectSnapshot(BaseModel):
    id: int
    name: str
    kind: str
    x_m: float
    y_m: float
    height_m: float = 0.0
    x_3d: float
    y_3d: float
    z_3d: float
    yaw_rad: float = 0.0
    radius_m: float = 0.07
    active: bool = True


class SimConfigUpdate(BaseModel):
    display_delay_ms: int | None = Field(default=None, ge=0, le=500)
    fog_enabled: bool | None = None
    screen_degradation: bool | None = None
    layout_mode: Literal["portrait", "landscape"] | None = None


class ManualInput(BaseModel):
    throttle: float = Field(default=0.0, ge=-1.0, le=1.0)
    steer: float = Field(default=0.0, ge=-1.0, le=1.0)


class FrameState(BaseModel):
    """Full frame pushed over WebSocket to the 3D dual-viewport frontend."""

    step: int
    running: bool
    agent_id: str
    referee_time_s: float
    display_time_s: float
    # Referee ground-truth vehicle state
    x_m: float
    y_m: float
    yaw_rad: float
    x_3d: float
    y_3d: float
    z_3d: float
    v_mps: float
    steer_deg: float
    obb_2d: list[tuple[float, float]]
    # Delayed onboard display state (for phone dual 720x540 viewports)
    display_x_m: float
    display_y_m: float
    display_yaw_rad: float
    display_x_3d: float
    display_y_3d: float
    display_z_3d: float
    display_fog_alpha: float
    display_visual_confidence: float
    # Physics / sensors / metrics
    fog_alpha: float
    visual_confidence: float
    min_front_tof_m: float
    min_cylinder_clearance_m: float
    in_bounds: bool
    imu_vibration_g: float
    ctrl_state: str
    sensor_origin_2d: tuple[float, float]
    tof_readings: list[ToFReading]
    dynamic_objects: list[DynamicObjectSnapshot]
    official_score: float | None = None
    config: dict[str, Any]
    metrics: dict[str, Any]
    events: list[FactualEvent]
