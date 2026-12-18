"""Physical ToF range array (immune to fog) and IMU/odometry estimator."""

from __future__ import annotations

import math
import random
from typing import Any

from backend.core.vehicle import AckermannVehicle
from backend.schema.coords import wrap_angle
from backend.schema.models import ImuOdometryPacket, ToFReading


class RangeSensorArray:
    """Front-mounted ToF ray fan intersecting only physical collidable cylinders."""

    def __init__(
        self,
        mount_offset_x_m: float = 0.22,
        mount_offset_y_m: float = 0.0,
        fov_deg: float = 56.0,
        num_beams: int = 15,
        min_range_m: float = 0.03,
        max_range_m: float = 1.60,
        noise_std_m: float = 0.004,
        seed: int = 2027,
    ) -> None:
        self.mount_offset_x_m = mount_offset_x_m
        self.mount_offset_y_m = mount_offset_y_m
        self.fov_rad = math.radians(fov_deg)
        self.num_beams = num_beams
        self.min_range_m = min_range_m
        self.max_range_m = max_range_m
        self.noise_std_m = noise_std_m
        self._seed = seed
        self._rng = random.Random(seed)

    def reset(self) -> None:
        self._rng = random.Random(self._seed)

    def scan(
        self,
        vehicle: AckermannVehicle,
        obstacles: list[dict[str, Any]],
    ) -> tuple[tuple[float, float], list[ToFReading], list[str]]:
        c, s = math.cos(vehicle.yaw), math.sin(vehicle.yaw)
        ox = vehicle.x + self.mount_offset_x_m * c - self.mount_offset_y_m * s
        oy = vehicle.y + self.mount_offset_x_m * s + self.mount_offset_y_m * c

        if self.num_beams == 1:
            local_angles = [0.0]
        else:
            half = 0.5 * self.fov_rad
            step = self.fov_rad / (self.num_beams - 1)
            local_angles = [-half + i * step for i in range(self.num_beams)]

        readings: list[ToFReading] = []
        hit_ids: set[str] = set()
        for ang in local_angles:
            world_ang = vehicle.yaw + ang
            dx = math.cos(world_ang)
            dy = math.sin(world_ang)
            best_t = self.max_range_m
            best_id: str | None = None

            for obs in obstacles:
                if not obs.get("range_detectable", True) or obs.get("kind") != "cylinder":
                    continue
                cx = float(obs["x_m"])
                cy = float(obs["y_m"])
                r = float(obs["radius_m"])
                fx = ox - cx
                fy = oy - cy
                b = 2.0 * (fx * dx + fy * dy)
                c_term = fx * fx + fy * fy - r * r
                disc = b * b - 4.0 * c_term
                if disc < 0.0:
                    continue
                sqrt_d = math.sqrt(disc)
                for t in (0.5 * (-b - sqrt_d), 0.5 * (-b + sqrt_d)):
                    if self.min_range_m <= t < best_t:
                        best_t = t
                        best_id = str(obs["id"])

            hit = best_id is not None
            if hit and best_id is not None:
                hit_ids.add(best_id)
            measured = best_t
            if hit and self.noise_std_m > 0.0:
                measured = max(
                    self.min_range_m,
                    min(self.max_range_m, best_t + self._rng.gauss(0.0, self.noise_std_m)),
                )
            hx = ox + best_t * dx
            hy = oy + best_t * dy
            readings.append(
                ToFReading(
                    angle_local_rad=round(ang, 5),
                    distance_m=round(measured, 4),
                    hit=hit,
                    hit_point_2d=(round(hx, 4), round(hy, 4)),
                )
            )
        return (round(ox, 4), round(oy, 4)), readings, sorted(hit_ids)


class ImuOdometry:
    """Dead-reckoning IMU/encoder odometry without leaking referee ground truth."""

    def __init__(self, x0: float, y0: float, yaw0: float, seed: int = 101) -> None:
        self._x0 = x0
        self._y0 = y0
        self._yaw0 = yaw0
        self._seed = seed
        self.reset(x0, y0, yaw0)

    def reset(self, x0: float, y0: float, yaw0: float) -> None:
        self.odom_x = x0
        self.odom_y = y0
        self.odom_yaw = yaw0
        self._rng = random.Random(self._seed)

    def step(
        self,
        true_v: float,
        true_yaw_rate: float,
        dt: float,
        vibration_g: float = 0.0,
    ) -> ImuOdometryPacket:
        v_meas = true_v + (self._rng.gauss(0.0, 0.004) if abs(true_v) > 1e-3 else 0.0)
        yr_meas = true_yaw_rate + (self._rng.gauss(0.0, 0.003) if abs(true_v) > 1e-3 else 0.0)
        yaw_mid = self.odom_yaw + 0.5 * yr_meas * dt
        self.odom_x += v_meas * math.cos(yaw_mid) * dt
        self.odom_y += v_meas * math.sin(yaw_mid) * dt
        self.odom_yaw = wrap_angle(self.odom_yaw + yr_meas * dt)
        return ImuOdometryPacket(
            speed_mps=round(v_meas, 4),
            yaw_rate_rad_s=round(yr_meas, 4),
            odom_x_m=round(self.odom_x, 4),
            odom_y_m=round(self.odom_y, 4),
            odom_yaw_rad=round(self.odom_yaw, 4),
            imu_vibration_g=round(vibration_g, 3),
        )
