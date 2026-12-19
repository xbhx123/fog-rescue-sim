"""Pluggable perception backends (zero ground truth; Vision + ToF + IMU / DL template)."""

from __future__ import annotations

import io
from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np
from PIL import Image

from embedded.algo_linux.proto import TelemMsg


@dataclass(slots=True)
class PerceptionResult:
    has_frame: bool
    frame_bytes: int
    tof_min_m: float
    tof_left_m: float
    tof_center_m: float
    tof_right_m: float
    # Vision outputs (strictly derived from 720x540 FPV pixels)
    in_fog: bool = False
    fog_score: float = 0.0
    ped_detected: bool = False
    ped_orange_ratio: float = 0.0
    ped_cx: float = 0.5
    crosswalk_detected: bool = False
    lane_valid: bool = False
    lane_error: float = 0.0  # [-0.5, +0.5], + means road center is left
    road_left_edge: float = 0.2
    road_right_edge: float = 0.8
    road_width_norm: float = 0.6
    right_open: bool = False
    left_open: bool = False
    red_sign_seen: bool = False
    bay_sign_right: bool = False
    bay_sign_rx: float = 1.0
    detected_label: str | None = None


class PerceptionBackend(ABC):
    @abstractmethod
    def infer(self, jpeg_frame: bytes | None, telem: TelemMsg | None) -> PerceptionResult: ...


def _tof_sectors(telem: TelemMsg | None) -> tuple[float, float, float, float]:
    if telem is not None and len(telem.tof_ranges_m) == 15:
        left = min(telem.tof_ranges_m[0:5])
        center = min(telem.tof_ranges_m[5:10])
        right = min(telem.tof_ranges_m[10:15])
        return min(left, center, right), left, center, right
    return 1.20, 1.20, 1.20, 1.20


def _close_1d_gaps(mask: np.ndarray, max_gap: int = 10) -> np.ndarray:
    """Fill short False runs (arrows/stripes) bounded by True road pixels."""
    out = mask.copy()
    n = len(out)
    i = 0
    while i < n:
        if not out[i]:
            j = i
            while j < n and not out[j]:
                j += 1
            if i > 0 and j < n and (j - i) <= max_gap:
                out[i:j] = True
            i = j
        else:
            i += 1
    return out


def _widest_true_run(mask: np.ndarray) -> tuple[int, int] | None:
    best: tuple[int, int] | None = None
    best_len = 0
    n = len(mask)
    i = 0
    while i < n:
        if mask[i]:
            j = i
            while j < n and mask[j]:
                j += 1
            if (j - i) > best_len:
                best_len = j - i
                best = (i, j)
            i = j
        else:
            i += 1
    return best


class BaselinePerception(PerceptionBackend):
    """Dependency-free ToF-only baseline."""

    def infer(self, jpeg_frame: bytes | None, telem: TelemMsg | None) -> PerceptionResult:
        tof_min, left, center, right = _tof_sectors(telem)
        return PerceptionResult(
            has_frame=jpeg_frame is not None and len(jpeg_frame) > 0,
            frame_bytes=len(jpeg_frame) if jpeg_frame else 0,
            tof_min_m=tof_min,
            tof_left_m=left,
            tof_center_m=center,
            tof_right_m=right,
        )


class VisionPerception(PerceptionBackend):
    """Fast zero-ground-truth FPV perception (JPEG -> 180x135 RGB NumPy masks)."""

    W = 180
    H = 135

    def infer(self, jpeg_frame: bytes | None, telem: TelemMsg | None) -> PerceptionResult:
        tof_min, tof_l, tof_c, tof_r = _tof_sectors(telem)
        if not jpeg_frame:
            return PerceptionResult(
                has_frame=False,
                frame_bytes=0,
                tof_min_m=tof_min,
                tof_left_m=tof_l,
                tof_center_m=tof_c,
                tof_right_m=tof_r,
            )

        try:
            img = Image.open(io.BytesIO(jpeg_frame)).convert("RGB")
            img = img.resize((self.W, self.H), Image.Resampling.BILINEAR)
            arr = np.asarray(img, dtype=np.int16)
        except Exception:
            return PerceptionResult(
                has_frame=False,
                frame_bytes=len(jpeg_frame),
                tof_min_m=tof_min,
                tof_left_m=tof_l,
                tof_center_m=tof_c,
                tof_right_m=tof_r,
            )

        r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]

        # Color segmentations calibrated only on synthetic scene appearance (no ground truth)
        white_road = (r > 155) & (g > 160) & (b > 165) & (np.abs(r - b) < 32)
        blue_floor = (b > 130) & ((b - r) > 35)
        orange_vest = (r > 140) & (g > 55) & (g < 165) & (b < 80)
        bright_red = (r > 150) & (g < 75) & (b < 95)

        # 1. Fog detection: milky desaturated brightness in upper-mid ROI + drop in dark sky/blue floor
        mid_up = arr[int(self.H * 0.16):int(self.H * 0.56), :, :]
        mr, mg, mb = mid_up[:, :, 0], mid_up[:, :, 1], mid_up[:, :, 2]
        milky = (mr > 170) & (mg > 175) & (mb > 180) & (np.abs(mr - mb) < 28)
        fog_score = float(milky.mean())
        blue_ratio = float(blue_floor[int(self.H * 0.52):, :].mean())
        in_fog = fog_score > 0.42 or (fog_score > 0.30 and blue_ratio < 0.04)

        # 2. Pedestrian orange vest detection (crosswalk ROI)
        ped_roi = orange_vest[int(self.H * 0.25):int(self.H * 0.72), :]
        ped_orange_ratio = float(ped_roi.mean())
        ped_detected = ped_orange_ratio > 0.008
        if ped_detected:
            _, xs = np.nonzero(ped_roi)
            ped_cx = float(xs.mean() / self.W)
        else:
            ped_cx = 0.5

        # 3. Crosswalk stripe detection (dark <-> white transitions)
        crosswalk_detected = False
        for frac in (0.72, 0.78, 0.84):
            row_w = white_road[int(self.H * frac), :]
            row_d = (r[int(self.H * frac), :] < 60) & (g[int(self.H * frac), :] < 65) & (b[int(self.H * frac), :] < 75)
            # Transitions between white and dark inside center band
            sub_w = row_w[int(self.W * 0.12):int(self.W * 0.88)]
            sub_d = row_d[int(self.W * 0.12):int(self.W * 0.88)]
            if sub_d.sum() > 8 and sub_w.sum() > 8:
                trans = int(np.sum(sub_w[:-1] != sub_w[1:]))
                if trans >= 6:
                    crosswalk_detected = True
                    break

        # 4. Lane scanlines (66%, 74%, 82%) with 1D gap closing over arrows/stripes
        centers: list[float] = []
        lefts: list[float] = []
        rights: list[float] = []
        for frac in (0.66, 0.74, 0.82):
            row = _close_1d_gaps(white_road[int(self.H * frac), :], max_gap=10)
            run = _widest_true_run(row)
            if run is not None and (run[1] - run[0]) >= 18:
                lx = run[0] / self.W
                rx = run[1] / self.W
                lefts.append(lx)
                rights.append(rx)
                centers.append(0.5 * (lx + rx))

        lane_valid = len(centers) > 0 and not in_fog
        if centers:
            road_left = float(np.mean(lefts))
            road_right = float(np.mean(rights))
            road_width = road_right - road_left
            lane_error = float(0.5 - np.mean(centers))
        else:
            road_left, road_right, road_width, lane_error = 0.2, 0.8, 0.6, 0.0

        # 5. Mid-ahead junction opening detection (y = 58%..64%)
        j_row = _close_1d_gaps(white_road[int(self.H * 0.61), :], max_gap=8)
        j_run = _widest_true_run(j_row)
        right_open = False
        left_open = False
        if j_run is not None and not in_fog:
            jl, jr = j_run[0] / self.W, j_run[1] / self.W
            if jr > 0.90 and (jr - jl) > 0.56:
                right_open = True
            if jl < 0.10 and (jr - jl) > 0.56:
                left_open = True

        # 6. Bright red sign detection (mid-upper ROI)
        red_roi = bright_red[int(self.H * 0.22):int(self.H * 0.58), :]
        red_sign_seen = float(red_roi.mean()) > 0.006

        # 7. Bay sign on upper-right (red stripe under white signboard)
        br_y0, br_y1 = int(self.H * 0.30), int(self.H * 0.60)
        br_x0, br_x1 = int(self.W * 0.52), self.W
        red_right = bright_red[br_y0:br_y1, br_x0:br_x1]
        bay_sign_right = False
        bay_sign_rx = 1.0
        if red_right.sum() >= 6:
            ys, xs = np.nonzero(red_right)
            cy = int(np.mean(ys)) + br_y0
            cx = int(np.mean(xs)) + br_x0
            # Verify bright white signboard area right above the red bar
            up_y0 = max(0, cy - 18)
            up_y1 = max(up_y0 + 1, cy - 2)
            up_x0 = max(0, cx - 12)
            up_x1 = min(self.W, cx + 12)
            if white_road[up_y0:up_y1, up_x0:up_x1].mean() > 0.35:
                bay_sign_right = True
                bay_sign_rx = cx / self.W

        label = None
        if in_fog:
            label = "fog"
        elif ped_detected:
            label = "pedestrian"
        elif red_sign_seen:
            label = "red_sign"
        elif bay_sign_right:
            label = "bay_sign"

        return PerceptionResult(
            has_frame=True,
            frame_bytes=len(jpeg_frame),
            tof_min_m=tof_min,
            tof_left_m=tof_l,
            tof_center_m=tof_c,
            tof_right_m=tof_r,
            in_fog=in_fog,
            fog_score=round(fog_score, 3),
            ped_detected=ped_detected,
            ped_orange_ratio=round(ped_orange_ratio, 4),
            ped_cx=round(ped_cx, 3),
            crosswalk_detected=crosswalk_detected,
            lane_valid=lane_valid,
            lane_error=round(lane_error, 4),
            road_left_edge=round(road_left, 3),
            road_right_edge=round(road_right, 3),
            road_width_norm=round(road_width, 3),
            right_open=right_open,
            left_open=left_open,
            red_sign_seen=red_sign_seen,
            bay_sign_right=bay_sign_right,
            bay_sign_rx=round(bay_sign_rx, 3),
            detected_label=label,
        )


class DeepLearningTemplate(PerceptionBackend):
    """Drop-in template for PyTorch / ONNX Runtime / NCNN model inference on Linux/Loongson."""

    def __init__(self, model_path: str) -> None:
        self.model_path = model_path
        self._fallback = VisionPerception()
        # TODO: load ONNX/NCNN/PyTorch session here.

    def infer(self, jpeg_frame: bytes | None, telem: TelemMsg | None) -> PerceptionResult:
        return self._fallback.infer(jpeg_frame, telem)
