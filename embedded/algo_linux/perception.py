"""Pluggable perception backends (zero ground truth; continuity-tracked Vision + ToF + IMU)."""

from __future__ import annotations

import io
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import numpy as np
from PIL import Image

from embedded.algo_linux.hint_board import decode_hint_board
from embedded.algo_linux.proto import TelemMsg



_DIGIT_TEMPLATES: dict[int, np.ndarray] = {}


def _digit_templates() -> dict[int, np.ndarray]:
    if _DIGIT_TEMPLATES:
        return _DIGIT_TEMPLATES
    from PIL import ImageDraw, ImageFont

    font = None
    for path in (
        "/usr/share/fonts/adobe-source-han-sans/SourceHanSansCN-Regular.otf",
        "/usr/share/fonts/opentype/source-han-sans/SourceHanSansCN-Regular.otf",
        "C:/Windows/Fonts/simhei.ttf",
        "C:/Windows/Fonts/msyh.ttc",
        "C:/Windows/Fonts/arial.ttf",
    ):
        try:
            font = ImageFont.truetype(path, 96)
            break
        except OSError:
            continue
    if font is None:
        return _DIGIT_TEMPLATES
    for digit in (1, 2, 3, 4):
        im = Image.new("L", (128, 128), 255)
        ImageDraw.Draw(im).text((64, 64), str(digit), fill=0, font=font, anchor="mm")
        a = np.asarray(im, dtype=np.float32)
        ys, xs = np.nonzero(a < 110)
        if len(xs) == 0:
            continue
        crop = a[ys.min() : ys.max() + 1, xs.min() : xs.max() + 1]
        tmpl = np.asarray(Image.fromarray(crop.astype(np.uint8)).resize((24, 24)), dtype=np.float32)
        _DIGIT_TEMPLATES[digit] = (tmpl - tmpl.mean()) / (tmpl.std() + 1e-5)
    return _DIGIT_TEMPLATES




def _recognize_digit_from_red(full_img: Image.Image, fx: float, fy: float) -> tuple[int, float, float]:
    """Recognize the clearest bay sign (red stripe + white board above it) near a cue.

    The board layout is known from the scene atlas (red stripe spans x=14..114,
    y=102..113 of the 128x128 face, digit centred near y=52).  We scan every red
    stripe in the corridor band, reconstruct the board width from the stripe width,
    crop only the face strictly above the stripe (never including red pixels in the
    dark-glyph mask) and keep the strongest template score.  Widths are returned as
    stripe width / frame width so the planner can gate on apparent sign distance.
    """
    arr = np.asarray(full_img, dtype=np.int16)
    h, w, _ = arr.shape
    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
    red = (r > 100) & (g < 105) & (b < 115) & ((r - g) > 40)
    ry0, ry1 = int(h * 0.22), int(h * 0.60)
    rx0, rx1 = int(w * 0.40), w
    roi = red[ry0:ry1, rx0:rx1]
    col_has = roi.any(axis=0)
    runs: list[tuple[int, int]] = []
    start = None
    gap = 0
    for i, has in enumerate(col_has.tolist()):
        if has:
            if start is None:
                start = i
            gap = 0
        elif start is not None:
            gap += 1
            if gap > 3:
                runs.append((start, i - gap))
                start = None
    if start is not None:
        runs.append((start, len(col_has) - 1))
    if not runs:
        return 0, 0.0, 0.0
    best_digit, best_score, best_width = 0, 0.0, 0.0
    best_px_width = 0.0
    # Among confidently readable signs prefer the nearest (largest) one so the corridor
    # recognition stream follows physical sign order east -> west monotonically.
    for a, c in runs:
        if c - a < 4:
            continue
        sub = red[ry0:ry1, rx0 + a : rx0 + c + 1]
        ys, xs = np.nonzero(sub)
        if len(xs) < 12:
            continue
        stripe_w = float(c - a + 1)
        if stripe_w < 5.0:
            continue
        y_top = ry0 + int(ys.min())
        y_bot = ry0 + int(ys.max())
        cx = rx0 + a + 0.5 * (c - a)
        board_w = stripe_w / 0.781
        digit_best, score_best = 0, 0.0
        for top_m in (0.50, 0.53, 0.56, 0.58, 0.60, 0.62, 0.64):
            for bot_m in (0.0, 0.02, 0.04):
                for half_m in (0.32, 0.36, 0.40, 0.44):
                    y0 = int(y_top - board_w * top_m)
                    y1 = int(y_top - board_w * bot_m)
                    x0 = int(cx - board_w * half_m)
                    x1 = int(cx + board_w * half_m)
                    if y0 < 0 or y1 > h or x0 < 0 or x1 > w or y1 - y0 < 8 or x1 - x0 < 6:
                        continue
                    # Reject crops whose upper area is not the bright sign face (sky/occlusion).
                    patch = arr[max(0, y0) : min(h, y1), max(0, x0) : min(w, x1)]
                    lum = patch.mean(axis=2)
                    if float(np.median(lum)) < 105.0:
                        continue
                    digit, score = _match_digit(full_img, (x0, y0, x1, y1))
                    if digit and score > score_best:
                        digit_best, score_best = digit, score
        if digit_best and score_best > 0.55:
            if stripe_w > best_px_width + 0.5 or (
                abs(stripe_w - best_px_width) <= 0.5 and score_best > best_score
            ):
                best_digit, best_score = digit_best, score_best
                best_width = stripe_w / float(w)
                best_px_width = stripe_w
    return best_digit, best_width, best_score


def _match_digit(full_img: Image.Image, box: tuple[int, int, int, int]) -> tuple[int, float]:
    x0, y0, x1, y1 = box
    if x1 - x0 < 6 or y1 - y0 < 8:
        return 0, 0.0
    a = np.asarray(full_img.crop(box).convert("L"), dtype=np.float32)
    lo, hi = float(a.min()), float(a.max())
    if hi - lo < 35:
        return 0, 0.0
    mask = a < (lo + 0.45 * (hi - lo))
    if mask.mean() < 0.008 or mask.mean() > 0.75:
        return 0, 0.0
    ys, xs = np.nonzero(mask)
    sub = np.where(mask[ys.min() : ys.max() + 1, xs.min() : xs.max() + 1], 0.0, 255.0).astype(np.uint8)
    if sub.shape[1] < 3 or sub.shape[0] < 5:
        return 0, 0.0
    aspect = sub.shape[1] / float(sub.shape[0])
    if aspect > 1.2 or aspect < 0.08:
        return 0, 0.0
    norm = np.asarray(Image.fromarray(sub).resize((24, 24)), dtype=np.float32)
    norm = (norm - norm.mean()) / (norm.std() + 1e-5)
    best_digit, best_score = 0, -1.0
    for digit, tmpl in _digit_templates().items():
        score = float(np.mean(norm * tmpl))
        if score > best_score:
            best_digit, best_score = digit, score
    return best_digit, best_score


def _recognize_digit(full_img: Image.Image, box: tuple[int, int, int, int]) -> int:
    digit, score = _match_digit(full_img, box)
    return digit if score > 0.35 else 0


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
    # Triple-scanline lookahead (far / mid / near)
    far_valid: bool = False
    far_lane_error: float = 0.0
    far_left_edge: float = 0.2
    far_right_edge: float = 0.8
    mid_valid: bool = False
    mid_lane_error: float = 0.0
    near_valid: bool = False
    near_lane_error: float = 0.0
    near_left_edge: float = 0.2
    near_right_edge: float = 0.8
    curvature_preview: float = 0.0  # far_lane_error - near_lane_error (+ left, - right)
    road_continuity_ok: bool = True
    right_open: bool = False
    near_right_open: bool = False
    left_open: bool = False
    red_sign_seen: bool = False
    hint_detected: bool = False
    hint_decoded: bool = False
    hint_board_id: int = 0
    hint_park_mode: str = "forward"
    hint_steps: list = field(default_factory=list)
    bay_digit: int = 0
    bay_digit_score: float = 0.0
    bay_sign_width: float = 0.0
    bay_sign_right: bool = False
    bay_sign_rx: float = 1.0
    center_blue_row: float = 0.0
    detected_label: str | None = None


class PerceptionBackend(ABC):
    @abstractmethod
    def infer(self, jpeg_frame: bytes | None, telem: TelemMsg | None) -> PerceptionResult: ...


def _tof_sectors(telem: TelemMsg | None) -> tuple[float, float, float, float]:
    if telem is not None and len(telem.tof_ranges_m) == 15:
        right = min(telem.tof_ranges_m[0:5])
        center = min(telem.tof_ranges_m[5:10])
        left = min(telem.tof_ranges_m[10:15])
        return min(left, center, right), left, center, right
    return 1.20, 1.20, 1.20, 1.20


def _close_1d_gaps(mask: np.ndarray, max_gap: int = 14) -> np.ndarray:
    """Fill short False runs (arrows/stripes/waffle ribs) bounded by True road pixels."""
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


def _all_true_runs(mask: np.ndarray, min_width_px: int) -> list[tuple[int, int]]:
    runs: list[tuple[int, int]] = []
    n = len(mask)
    i = 0
    while i < n:
        if mask[i]:
            j = i
            while j < n and mask[j]:
                j += 1
            if (j - i) >= min_width_px:
                runs.append((i, j))
            i = j
        else:
            i += 1
    return runs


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
    """Fast zero-ground-truth continuity-tracked triple-scanline FPV perception (180x135 RGB)."""

    W = 180
    H = 135

    def _scan_band_anchored(
        self,
        white_road: np.ndarray,
        fracs: tuple[float, ...],
        anchor_range: tuple[float, float] | None = None,
        min_width_px: int = 14,
    ) -> tuple[bool, float, float, float, bool]:
        """Scan row band; when anchored, prefer runs connected to nearer road and reject jumps."""
        centers: list[float] = []
        lefts: list[float] = []
        rights: list[float] = []
        saw_disconnected = False

        for frac in fracs:
            row = _close_1d_gaps(white_road[int(self.H * frac), :], max_gap=14)
            runs = _all_true_runs(row, min_width_px)
            if not runs:
                continue

            if anchor_range is None:
                chosen = max(runs, key=lambda r: r[1] - r[0])
            else:
                a_l, a_r = anchor_range
                a_c = 0.5 * (a_l + a_r)
                overlapping = [
                    r for r in runs if (r[1] / self.W) >= (a_l - 0.14) and (r[0] / self.W) <= (a_r + 0.14)
                ]
                if overlapping:
                    chosen = max(
                        overlapping,
                        key=lambda r: (r[1] - r[0]) - 1.8 * abs(0.5 * (r[0] + r[1]) / self.W - a_c) * self.W,
                    )
                else:
                    saw_disconnected = True
                    continue

            lx = chosen[0] / self.W
            rx = chosen[1] / self.W
            lefts.append(lx)
            rights.append(rx)
            centers.append(0.5 * (lx + rx))

        if not centers:
            return False, 0.0, 0.2, 0.8, (not saw_disconnected)
        ml = float(np.mean(lefts))
        mr = float(np.mean(rights))
        return True, float(0.5 - np.mean(centers)), ml, mr, True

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
            full_img = img.resize((720, 540), Image.Resampling.BILINEAR).copy()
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

        white_road = (r > 152) & (g > 158) & (b > 162) & (np.abs(r - b) < 34)
        blue_floor = (b > 130) & ((b - r) > 35)
        orange_vest = (
            (r > 102)
            & (g > 36)
            & (g < 165)
            & (b < 75)
            & ((r - b) > 58)
            & ((g - b) > 10)
            & (r * 10 > g * 16)
        )
        bright_red = (r > 110) & (g < 85) & (b < 95)

        # 1. Fog detection: milky desaturated brightness in upper-mid ROI + drop in blue floor
        mid_up = arr[int(self.H * 0.16):int(self.H * 0.56), :, :]
        mr, mg, mb = mid_up[:, :, 0], mid_up[:, :, 1], mid_up[:, :, 2]
        milky = (mr > 170) & (mg > 175) & (mb > 180) & (np.abs(mr - mb) < 28)
        fog_score = float(milky.mean())
        blue_ratio = float(blue_floor[int(self.H * 0.52):, :].mean())
        in_fog = fog_score > 0.42 or (fog_score > 0.30 and blue_ratio < 0.04)

        # 2. Pedestrian orange vest detection
        ped_roi = orange_vest[int(self.H * 0.25):int(self.H * 0.72), :]
        ped_orange_ratio = float(ped_roi.mean())
        ped_detected = ped_orange_ratio > 0.008
        if ped_detected:
            _, xs = np.nonzero(ped_roi)
            ped_cx = float(xs.mean() / self.W)
        else:
            ped_cx = 0.5

        # 3. Crosswalk stripe detection
        crosswalk_detected = False
        for frac in (0.72, 0.78, 0.84):
            row_w = white_road[int(self.H * frac), :]
            row_d = (r[int(self.H * frac), :] < 60) & (g[int(self.H * frac), :] < 65) & (b[int(self.H * frac), :] < 75)
            sub_w = row_w[int(self.W * 0.12):int(self.W * 0.88)]
            sub_d = row_d[int(self.W * 0.12):int(self.W * 0.88)]
            if sub_d.sum() > 8 and sub_w.sum() > 8:
                trans = int(np.sum(sub_w[:-1] != sub_w[1:]))
                if trans >= 6:
                    crosswalk_detected = True
                    break

        # 4. Continuity-tracked bottom-to-top triple-scanline lane tracking (near -> mid -> far)
        near_ok, near_err, near_l, near_r, _ = self._scan_band_anchored(
            white_road, (0.76, 0.83), anchor_range=None, min_width_px=18
        )
        mid_anchor = (near_l, near_r) if near_ok else None
        mid_ok, mid_err, mid_l, mid_r, mid_cont = self._scan_band_anchored(
            white_road, (0.66, 0.71), anchor_range=mid_anchor, min_width_px=14
        )
        far_anchor = (mid_l, mid_r) if mid_ok else mid_anchor
        far_ok, far_err, far_l, far_r, far_cont = self._scan_band_anchored(
            white_road, (0.56, 0.61), anchor_range=far_anchor, min_width_px=12
        )

        near_valid = near_ok and not in_fog
        mid_valid = mid_ok and not in_fog
        far_valid = far_ok and not in_fog
        road_continuity_ok = bool((mid_cont and far_cont) if not in_fog else True)
        lane_valid = near_valid or mid_valid or far_valid

        if far_valid and mid_valid and near_valid:
            lane_error = 0.40 * far_err + 0.35 * mid_err + 0.25 * near_err
            road_left = 0.20 * far_l + 0.30 * mid_l + 0.50 * near_l
            road_right = 0.20 * far_r + 0.30 * mid_r + 0.50 * near_r
        elif far_valid and near_valid:
            lane_error = 0.55 * far_err + 0.45 * near_err
            road_left = 0.35 * far_l + 0.65 * near_l
            road_right = 0.35 * far_r + 0.65 * near_r
        elif mid_valid and near_valid:
            lane_error = 0.55 * mid_err + 0.45 * near_err
            road_left = 0.40 * mid_l + 0.60 * near_l
            road_right = 0.40 * mid_r + 0.60 * near_r
        elif near_valid:
            lane_error, road_left, road_right = near_err, near_l, near_r
        elif mid_valid:
            lane_error, road_left, road_right = mid_err, mid_l, mid_r
        elif far_valid:
            lane_error, road_left, road_right = far_err, far_l, far_r
        else:
            lane_error, road_left, road_right = 0.0, 0.2, 0.8
        road_width = road_right - road_left

        # Curvature preview: + when far road bends left ahead, - when bending right ahead
        if far_valid and near_valid:
            curvature_preview = far_err - near_err
        elif mid_valid and near_valid:
            curvature_preview = (mid_err - near_err) * 1.4
        else:
            curvature_preview = 0.0

        # 5. Junction openings (far + near right/left mouths)
        right_open = bool(far_valid and far_r > 0.90 and (far_r - far_l) > 0.56)
        left_open = bool(far_valid and far_l < 0.10 and (far_r - far_l) > 0.56)
        near_right_open = bool(near_valid and near_r > 0.93 and (near_r - near_l) > 0.65)

        # 6. Bright red sign detection
        red_roi = bright_red[int(self.H * 0.22):int(self.H * 0.58), :]
        red_sign_seen = float(red_roi.mean()) > 0.006

        # 7. Bay sign on upper-right (red stripe under white signboard)
        bay_digit = 0
        bay_digit_score = 0.0
        bay_sign_width = 0.0
        br_y0, br_y1 = int(self.H * 0.30), int(self.H * 0.58)
        br_x0, br_x1 = int(self.W * 0.58), int(self.W * 0.99)
        red_right = bright_red[br_y0:br_y1, br_x0:br_x1]
        bay_sign_right = False
        bay_sign_rx = 1.0
        if red_right.sum() >= 6:
            ys, xs = np.nonzero(red_right)
            cy = int(np.mean(ys)) + br_y0
            cx = int(np.mean(xs)) + br_x0
            up_y0 = max(0, cy - 18)
            up_y1 = max(up_y0 + 1, cy - 2)
            up_x0 = max(0, cx - 12)
            up_x1 = min(self.W, cx + 12)
            if white_road[up_y0:up_y1, up_x0:up_x1].mean() > 0.35:
                bay_sign_right = True
                bay_sign_rx = cx / self.W
                bay_digit, bay_sign_width, bay_digit_score = _recognize_digit_from_red(
                    full_img, bay_sign_rx * 720.0, 0.0
                )

        # 8. Optical depth cue: lowest blue-floor row straddling image center (avoids narrow sign post)
        center_blue_row = 0.0
        if not in_fog:
            lx0, lx1 = int(self.W * 0.36), int(self.W * 0.45)
            rx0, rx1 = int(self.W * 0.55), int(self.W * 0.64)
            strips = np.concatenate([blue_floor[:, lx0:lx1], blue_floor[:, rx0:rx1]], axis=1)
            row_means = strips.mean(axis=1)
            consec = 0
            for row in range(int(self.H * 0.96), int(self.H * 0.50) - 1, -1):
                if float(row_means[row]) >= 0.45:
                    consec += 1
                    if consec >= 2:
                        center_blue_row = (row + 1) / float(self.H)
                        break
                else:
                    consec = 0

        label = None
        if in_fog:
            label = "fog"
        elif ped_detected:
            label = "pedestrian"
        elif red_sign_seen:
            label = "red_sign"
        elif bay_sign_right:
            label = "bay_sign"

        hint = decode_hint_board(jpeg_frame) if getattr(self, "scan_hint_board", False) else None
        if hint is not None and hint.decoded:
            hint_fields = {
                "hint_detected": hint.detected,
                "hint_decoded": hint.decoded,
                "hint_board_id": hint.board_id,
                "hint_park_mode": hint.park_mode,
                "hint_steps": hint.steps,
            }
        else:
            hint_fields = {"hint_detected": bool(hint and hint.detected)}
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
            far_valid=far_valid,
            far_lane_error=round(far_err, 4),
            far_left_edge=round(far_l, 3),
            far_right_edge=round(far_r, 3),
            mid_valid=mid_valid,
            mid_lane_error=round(mid_err, 4),
            near_valid=near_valid,
            near_lane_error=round(near_err, 4),
            near_left_edge=round(near_l, 3),
            near_right_edge=round(near_r, 3),
            curvature_preview=round(curvature_preview, 4),
            road_continuity_ok=road_continuity_ok,
            right_open=right_open,
            near_right_open=near_right_open,
            left_open=left_open,
            red_sign_seen=red_sign_seen,
            bay_sign_right=bay_sign_right,
            bay_sign_rx=round(bay_sign_rx, 3),
            bay_digit=bay_digit,
            bay_digit_score=round(bay_digit_score, 3),
            bay_sign_width=round(bay_sign_width, 3),
            center_blue_row=round(center_blue_row, 4),
            detected_label=label,
            **hint_fields,
        )


class DeepLearningTemplate(PerceptionBackend):
    """Drop-in template for PyTorch / ONNX Runtime / NCNN model inference on Linux/Loongson."""

    def __init__(self, model_path: str) -> None:
        self.model_path = model_path
        self._fallback = VisionPerception()

    def infer(self, jpeg_frame: bytes | None, telem: TelemMsg | None) -> PerceptionResult:
        return self._fallback.infer(jpeg_frame, telem)
