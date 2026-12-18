"""Bidirectional coordinate transforms between 2D arena coordinates (bottom-left
origin, +x right, +y up) and Three.js / X-Verse Y-up 3D coordinates
(x_3d = x, y_3d = height, z_3d = arena_height - y).
"""

from __future__ import annotations

import math


def arena2d_to_yup3d(
    x_m: float,
    y_m: float,
    height_m: float = 0.0,
    arena_height_m: float = 2.40,
) -> tuple[float, float, float]:
    """Convert 2D arena (x, y, z_up) to Three.js / X-Verse Y-up (x, y, z)."""
    return (x_m, height_m, arena_height_m - y_m)


def yup3d_to_arena2d(
    x_3d: float,
    y_3d: float,
    z_3d: float,
    arena_height_m: float = 2.40,
) -> tuple[float, float, float]:
    """Convert Three.js / X-Verse Y-up (x, y, z) back to 2D arena (x, y, height)."""
    return (x_3d, arena_height_m - z_3d, y_3d)


def yaw2d_to_yup_rot_y(yaw_rad: float) -> float:
    """Convert 2D CCW yaw (+x=0, +y=pi/2) to Three.js Y-axis rotation when
    forward is +x and z = arena_height - y.
    """
    return yaw_rad


def wrap_angle(angle_rad: float) -> float:
    """Wrap angle to (-pi, pi]."""
    wrapped = (angle_rad + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped
