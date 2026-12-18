"""Edge-triggered dual-clock factual event recorder for 22nd Fog Rescue."""

from __future__ import annotations

from typing import Any

from backend.schema.models import FactualEvent


class EventBus22:
    """Records referee_time_s and display_time_s for every factual event."""

    def __init__(self) -> None:
        self.events: list[FactualEvent] = []
        self._active_states: dict[str, bool] = {}

    def reset(self) -> None:
        self.events.clear()
        self._active_states.clear()

    def record(
        self,
        event_type: str,
        referee_time_s: float,
        display_time_s: float,
        detail: dict[str, Any] | None = None,
    ) -> None:
        self.events.append(
            FactualEvent(
                event_type=event_type,
                referee_time_s=round(referee_time_s, 4),
                display_time_s=round(display_time_s, 4),
                detail=detail or {},
            )
        )

    def update_edge_state(
        self,
        key: str,
        is_active: bool,
        enter_event: str,
        exit_event: str | None,
        referee_time_s: float,
        display_time_s: float,
        detail: dict[str, Any] | None = None,
    ) -> None:
        prev = self._active_states.get(key, False)
        if not prev and is_active:
            self.record(enter_event, referee_time_s, display_time_s, detail)
        elif prev and not is_active and exit_event:
            self.record(exit_event, referee_time_s, display_time_s, detail)
        self._active_states[key] = is_active
