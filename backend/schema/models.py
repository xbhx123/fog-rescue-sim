"""Pydantic models for track topology, demo autopilot, fog visibility, and parking dwell."""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, Field


class ManualInput(BaseModel):
    throttle: float = Field(default=0.0, ge=-1.0, le=1.0)
    steer: float = Field(default=0.0, ge=-1.0, le=1.0)


class ControlCommand(BaseModel):
    target_v_mps: float = Field(ge=-1.5, le=3.0)
    target_steer_rad: float


class CameraViewConfig(BaseModel):
    cam_height_m: float = Field(default=0.105, ge=0.05, le=0.25)
    fov_deg: float = Field(default=68.0, ge=45.0, le=110.0)
    pitch_deg: float = Field(default=-1.0, ge=-20.0, le=15.0)


class FogObstacleState(BaseModel):
    id: str
    label: str = ""
    x_m: float
    y_m: float
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    radius_m: float
    height_m: float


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
    fog_seed: int = 0
    fog_obstacles: list[FogObstacleState] = Field(default_factory=list)
    bay_seed: int = 0
    bay_numbers: list[str] = Field(default_factory=list)
    obstacle_hit: bool = False
    min_obstacle_clearance_m: float = 9.99
    on_bumpy_road: bool = False
    bump_pitch_deg: float = 0.0
    bump_roll_deg: float = 0.0
    bump_heave_m: float = 0.0
    pedestrian_x_m: float = 0.39
    pedestrian_y_m: float = 1.28
    pedestrian_state: Literal["waiting", "crossing", "crossed"] = "waiting"
    pedestrian_hit: bool = False
    pedestrian_yielded: bool = False
    on_low_mound: bool = False
    tof_min_range_m: float = 1.20
    tof_ranges_m: list[float] = Field(default_factory=list)
    yaw_rate_rad_s: float = 0.0
    # 4-wheel Ackermann + dual rear BLDC physical telemetry
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    slip_angle_deg: float = 0.0
    ax_mps2: float = 0.0
    ay_mps2: float = 0.0
    steer_fl_deg: float = 0.0
    steer_fr_deg: float = 0.0
    servo_horn_deg: float = 0.0
    wheel_angle_fl_rad: float = 0.0
    wheel_angle_fr_rad: float = 0.0
    wheel_angle_rl_rad: float = 0.0
    wheel_angle_rr_rad: float = 0.0
    motor_rpm_l: float = 0.0
    motor_rpm_r: float = 0.0
    motor_current_l_a: float = 0.0
    motor_current_r_a: float = 0.0
    motor_torque_l_nm: float = 0.0
    motor_torque_r_nm: float = 0.0
    wheel_slip_l: float = 0.0
    wheel_slip_r: float = 0.0
    surface_mu: float = 0.85
    friction_usage_pct: float = 0.0
    traction_limited: bool = False
    # Authoritative referee telemetry
    post_hit: bool = False
    min_post_clearance_m: float = 9.99
    wheels_off_road: int = 0
    off_road_excursion_m: float = 0.0
    park_obb_inside_pct: float = 0.0
    park_heading_err_deg: float = 0.0
    referee_verdict: str = "running"
    referee_violations: int = 0
    referee_warnings: int = 0
