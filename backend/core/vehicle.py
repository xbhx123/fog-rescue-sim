"""Ackermann bicycle vehicle model, OBB geometry, and boundary checks."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from backend.schema.coords import wrap_angle


@dataclass
class VehicleParams:
    length_m: float = 0.28
    width_m: float = 0.22
    wheelbase_m: float = 0.18
    front_overhang_m: float = 0.05
    rear_overhang_m: float = 0.05
    max_steer_deg: float = 32.0
    max_steer_rate_deg_s: float = 180.0
    max_speed_mps: float = 1.20
    max_reverse_mps: float = 0.50
    max_accel_mps2: float = 2.40


@dataclass
class AckermannVehicle:
    """Ackermann model referenced at rear axle midpoint (x, y, yaw)."""

    x: float
    y: float
    yaw: float
    v: float = 0.0
    steer: float = 0.0
    params: VehicleParams = field(default_factory=VehicleParams)

    def step(self, target_v: float, target_steer: float, dt: float) -> float:
        """Advance vehicle by dt seconds and return actual yaw_rate (rad/s)."""
        max_steer = math.radians(self.params.max_steer_deg)
        clamped_steer = max(-max_steer, min(max_steer, target_steer))
        max_dsteer = math.radians(self.params.max_steer_rate_deg_s) * dt
        dsteer = max(-max_dsteer, min(max_dsteer, clamped_steer - self.steer))
        self.steer += dsteer

        clamped_v = max(-self.params.max_reverse_mps, min(self.params.max_speed_mps, target_v))
        max_dv = self.params.max_accel_mps2 * dt
        dv = max(-max_dv, min(max_dv, clamped_v - self.v))
        self.v += dv

        yaw_rate = (self.v / self.params.wheelbase_m) * math.tan(self.steer)
        yaw_mid = self.yaw + 0.5 * yaw_rate * dt
        self.x += self.v * math.cos(yaw_mid) * dt
        self.y += self.v * math.sin(yaw_mid) * dt
        self.yaw = wrap_angle(self.yaw + yaw_rate * dt)
        return yaw_rate

    def obb_corners(self) -> list[tuple[float, float]]:
        x_f = self.params.wheelbase_m + self.params.front_overhang_m
        x_r = -self.params.rear_overhang_m
        hw = 0.5 * self.params.width_m
        local_pts = [(x_f, hw), (x_r, hw), (x_r, -hw), (x_f, -hw)]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.x + lx * c - ly * s, self.y + lx * s + ly * c) for lx, ly in local_pts]

    def clearance_to_circle(self, cx: float, cy: float, radius: float) -> float:
        dx = cx - self.x
        dy = cy - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        lx = dx * c + dy * s
        ly = -dx * s + dy * c

        x_min = -self.params.rear_overhang_m
        x_max = self.params.wheelbase_m + self.params.front_overhang_m
        hw = 0.5 * self.params.width_m
        clamped_x = max(x_min, min(x_max, lx))
        clamped_y = max(-hw, min(hw, ly))
        return math.hypot(lx - clamped_x, ly - clamped_y) - radius

    def within_bounds(self, width_m: float, height_m: float) -> bool:
        for px, py in self.obb_corners():
            if px < 0.0 or px > width_m or py < 0.0 or py > height_m:
                return False
        return True
