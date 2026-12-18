"""World elements: progressive FogField, traversable terrain, and X-Verse dynamic objects."""

from __future__ import annotations

import math
from typing import Any

from backend.schema.coords import arena2d_to_yup3d
from backend.schema.models import DynamicObjectSnapshot


class FogField:
    """Progressive fog affecting onboard vision only (referee view remains clear)."""

    def __init__(self, fog_zones: list[dict[str, Any]]) -> None:
        self.fog_zones = fog_zones

    @staticmethod
    def _smoothstep(t: float) -> float:
        t = max(0.0, min(1.0, t))
        return t * t * (3.0 - 2.0 * t)

    def evaluate(self, x: float, y: float, enabled: bool = True) -> tuple[float, float, str | None]:
        if not enabled:
            return 0.0, 1.0, None
        best_alpha = 0.0
        best_id: str | None = None
        for z in self.fog_zones:
            ox0, oy0, ox1, oy1 = z["outer_rect_m"]
            cx0, cy0, cx1, cy1 = z["core_rect_m"]
            max_a = float(z.get("max_fog_alpha", 0.98))
            if not (ox0 <= x <= ox1 and oy0 <= y <= oy1):
                continue

            if x < cx0:
                tx = (x - ox0) / max(1e-6, cx0 - ox0)
            elif x > cx1:
                tx = (ox1 - x) / max(1e-6, ox1 - cx1)
            else:
                tx = 1.0

            if y < cy0:
                ty = (y - oy0) / max(1e-6, cy0 - oy0)
            elif y > cy1:
                ty = (oy1 - y) / max(1e-6, oy1 - cy1)
            else:
                ty = 1.0

            alpha = max_a * self._smoothstep(min(tx, ty))
            if alpha > best_alpha:
                best_alpha = alpha
                best_id = str(z["id"])

        return best_alpha, max(0.0, 1.0 - best_alpha), best_id


class TraversableTerrain:
    """Low mounds and mesh patches that vehicles can drive over without collision."""

    def __init__(self, items: list[dict[str, Any]]) -> None:
        self.items = items

    def check(self, x: float, y: float) -> tuple[list[dict[str, Any]], float]:
        active: list[dict[str, Any]] = []
        vib = 0.0
        for item in self.items:
            hit = False
            if item["kind"] == "low_mound":
                hit = math.hypot(x - item["x_m"], y - item["y_m"]) <= item["radius_m"]
            elif item["kind"] == "mesh_patch":
                x0, y0, x1, y1 = item["rect_m"]
                hit = x0 <= x <= x1 and y0 <= y <= y1
            if hit:
                active.append(item)
                vib = max(vib, float(item.get("imu_vibration_g", 0.15)))
        return active, vib


class DynamicObjectsEngine:
    """Evaluates X-Verse style static and PingPong moving objects by referee_time_s."""

    def __init__(self, xverse_cfg: dict[str, Any], arena_height_m: float = 2.40) -> None:
        self.objects = xverse_cfg.get("objects", [])
        self.arena_height_m = arena_height_m

    def evaluate(self, referee_time_s: float) -> list[DynamicObjectSnapshot]:
        snapshots: list[DynamicObjectSnapshot] = []
        for obj in self.objects:
            if not obj.get("isActive", True):
                continue
            move_type = obj.get("moveType", "None")
            if move_type == "PingPong" and len(obj.get("movePoints_2d", [])) >= 2:
                p0, p1 = obj["movePoints_2d"][0], obj["movePoints_2d"][1]
                dist = max(1e-6, math.hypot(p1[0] - p0[0], p1[1] - p0[1]))
                speed = float(obj.get("speed", 0.35))
                period = 2.0 * dist / max(1e-3, speed)
                phase = (referee_time_s % period) / period
                u = 2.0 * phase if phase <= 0.5 else 2.0 * (1.0 - phase)
                xm = p0[0] + u * (p1[0] - p0[0])
                ym = p0[1] + u * (p1[1] - p0[1])
                yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
                if phase > 0.5:
                    yaw = (yaw + math.pi) if yaw <= 0 else (yaw - math.pi)
            else:
                w2d = obj.get("world_2d", {})
                xm = float(w2d.get("x_m", obj["position"]["x"]))
                ym = float(w2d.get("y_m", self.arena_height_m - obj["position"]["z"]))
                yaw = float(obj.get("yaw_rad", 0.0))

            hm = float(obj["position"].get("y", 0.0))
            x3d, y3d, z3d = arena2d_to_yup3d(xm, ym, hm, self.arena_height_m)
            snapshots.append(
                DynamicObjectSnapshot(
                    id=int(obj["ID"]),
                    name=str(obj["name"]),
                    kind=str(obj.get("kind", "object")),
                    x_m=round(xm, 4),
                    y_m=round(ym, 4),
                    height_m=round(hm, 4),
                    x_3d=round(x3d, 4),
                    y_3d=round(y3d, 4),
                    z_3d=round(z3d, 4),
                    yaw_rad=round(yaw, 4),
                    radius_m=float(obj.get("radius_m", 0.07)),
                    active=True,
                )
            )
        return snapshots
