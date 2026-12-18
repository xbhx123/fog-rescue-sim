"""Display delay buffer and logical dual 720x540 viewport configuration."""

from __future__ import annotations

from collections import deque
from typing import Any


class DisplayDelayPipeline:
    """Separates referee_time_s from delayed onboard phone display_time_s."""

    def __init__(
        self,
        delay_ms: int = 80,
        screen_degradation: bool = False,
        layout_mode: str = "portrait",
    ) -> None:
        self.delay_ms = delay_ms
        self.screen_degradation = screen_degradation
        self.layout_mode = layout_mode
        self._queue: deque[dict[str, Any]] = deque()

    def reset(self) -> None:
        self._queue.clear()

    def push_and_sample(self, referee_time_s: float, snapshot: dict[str, Any]) -> dict[str, Any]:
        self._queue.append({"referee_time_s": referee_time_s, "snapshot": snapshot})
        delay_s = max(0.0, self.delay_ms / 1000.0)
        target_t = referee_time_s - delay_s + 1e-9
        chosen = self._queue[0]
        while len(self._queue) > 1 and self._queue[1]["referee_time_s"] <= target_t:
            self._queue.popleft()
            chosen = self._queue[0]
        out = dict(chosen["snapshot"])
        out["display_time_s"] = round(chosen["referee_time_s"], 4)
        return out

    def config_dict(self) -> dict[str, Any]:
        return {
            "display_delay_ms": self.delay_ms,
            "screen_degradation": self.screen_degradation,
            "layout_mode": self.layout_mode,
            "logical_viewports": {
                "top_view": [720, 540],
                "first_person": [720, 540],
            },
        }
