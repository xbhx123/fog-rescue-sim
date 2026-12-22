"""Authoritative competition referee engine and precision geometry helpers."""

from backend.referee.engine import RefereeEngine, RefereeEvent, RefereeProfile
from backend.referee.geometry import (
    TrackRoadSurface,
    bay_heading_metrics,
    collect_static_posts,
    obb_rect_containment,
)

__all__ = [
    "RefereeEngine",
    "RefereeEvent",
    "RefereeProfile",
    "TrackRoadSurface",
    "bay_heading_metrics",
    "collect_static_posts",
    "obb_rect_containment",
]
