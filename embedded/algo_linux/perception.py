"""Pluggable perception backends (zero ground truth; swap in PyTorch / ONNX / NCNN anytime)."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from embedded.algo_linux.proto import TelemMsg


@dataclass(slots=True)
class PerceptionResult:
    has_frame: bool
    frame_bytes: int
    tof_min_m: float
    tof_left_m: float
    tof_center_m: float
    tof_right_m: float
    detected_label: str | None = None
    lane_error: float = 0.0  # [-1, +1], + means road center is left


class PerceptionBackend(ABC):
    @abstractmethod
    def infer(self, jpeg_frame: bytes | None, telem: TelemMsg | None) -> PerceptionResult: ...


class BaselinePerception(PerceptionBackend):
    """Dependency-free baseline using ToF sector fusion + frame availability check."""

    def infer(self, jpeg_frame: bytes | None, telem: TelemMsg | None) -> PerceptionResult:
        if telem is not None and len(telem.tof_ranges_m) == 15:
            left = min(telem.tof_ranges_m[0:5])
            center = min(telem.tof_ranges_m[5:10])
            right = min(telem.tof_ranges_m[10:15])
            tof_min = min(left, center, right)
        else:
            left = center = right = tof_min = 1.20

        return PerceptionResult(
            has_frame=jpeg_frame is not None and len(jpeg_frame) > 0,
            frame_bytes=len(jpeg_frame) if jpeg_frame else 0,
            tof_min_m=tof_min,
            tof_left_m=left,
            tof_center_m=center,
            tof_right_m=right,
        )


class DeepLearningTemplate(PerceptionBackend):
    """Drop-in template for PyTorch / ONNX Runtime / NCNN model inference on Linux/Loongson."""

    def __init__(self, model_path: str) -> None:
        self.model_path = model_path
        self._fallback = BaselinePerception()
        # TODO: load ONNX/NCNN/PyTorch session here (e.g. onnxruntime.InferenceSession(model_path)).

    def infer(self, jpeg_frame: bytes | None, telem: TelemMsg | None) -> PerceptionResult:
        # TODO: decode jpeg_frame with cv2.imdecode, run detector for red/QR/1-4/pedestrian & lane mask.
        return self._fallback.infer(jpeg_frame, telem)
