"""FRS-1 hint-board decoder: locate the white board, sample its 21x21 modules and verify CRC-8."""

from __future__ import annotations

import io
from dataclasses import dataclass, field

import numpy as np
from PIL import Image

from backend.tasks.models import WAIT_DURATIONS, SIDE_STOP_DURATION, step_from_byte

SW, SH = 180, 135  # detection resolution
N = 21
# Texture layout of the hint cell (256 px): 21 modules of 8 px, origin (44, 40), red bar bottom.
MATRIX_U0, MATRIX_V0 = 44.0 / 256.0, 40.0 / 256.0
MATRIX_SPAN = 168.0 / 256.0


@dataclass
class HintBoardResult:
    detected: bool = False
    decoded: bool = False
    board_id: int = 0
    park_mode: str = "forward"
    steps: list[dict] = field(default_factory=list)
    confidence: float = 0.0


def _crc8(data: list[int]) -> int:
    crc = 0
    for byte in data:
        crc ^= byte & 0xFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def _reserved_cells() -> set[tuple[int, int]]:
    reserved: set[tuple[int, int]] = set()
    for y0, x0 in ((0, 0), (0, N - 7), (N - 7, 0)):
        for y in range(y0, y0 + 7):
            for x in range(x0, x0 + 7):
                reserved.add((y, x))
    for y in range(0, 9):
        for x in list(range(0, 9)) + list(range(N - 8, N)):
            reserved.add((y, x))
    for y in range(N - 8, N):
        for x in range(0, 9):
            reserved.add((y, x))
    reserved |= {(6, x) for x in range(N)} | {(y, 6) for y in range(N)}
    return reserved


_RESERVED = _reserved_cells()


def _components(mask: np.ndarray, min_area: int = 24) -> list[tuple[int, int, int, int, int]]:
    """4-connected components as (x0, y0, x1, y1, area) bounding boxes."""
    h, w = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    out: list[tuple[int, int, int, int, int]] = []
    ys, xs = np.nonzero(mask)
    for sy, sx in zip(ys.tolist(), xs.tolist()):
        if seen[sy, sx]:
            continue
        stack = [(sy, sx)]
        seen[sy, sx] = True
        x0 = x1 = sx
        y0 = y1 = sy
        area = 0
        while stack:
            y, x = stack.pop()
            area += 1
            x0, x1, y0, y1 = min(x0, x), max(x1, x), min(y0, y), max(y1, y)
            for ny, nx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        if area >= min_area:
            out.append((x0, y0, x1 + 1, y1 + 1, area))
    return out


def _parse_payload(bits: list[int]) -> HintBoardResult | None:
    if len(bits) < 40:
        return None
    raw = [int("".join(str(b) for b in bits[i : i + 8]), 2) for i in range(0, len(bits) - len(bits) % 8, 8)]
    if len(raw) < 6 or raw[0] != 0x46 or raw[1] != 0x52 or raw[2] != 0x01:
        return None
    count = (raw[4] >> 3) & 0x07
    if count < 1 or len(raw) < 5 + count + 1:
        return None
    payload = raw[: 5 + count]
    if _crc8(payload) != raw[5 + count]:
        return None
    park_mode = "reverse" if (raw[4] >> 7) & 1 else "forward"
    steps = []
    for code in raw[5 : 5 + count]:
        step = step_from_byte(code)
        if step is not None:
            steps.append(step)
    if not steps:
        return None
    return HintBoardResult(
        detected=True,
        decoded=True,
        board_id=raw[3],
        park_mode=park_mode,
        steps=steps,
        confidence=1.0,
    )


def _sample_with_finders(gray: np.ndarray, bbox: tuple[int, int, int, int]) -> list[int] | None:
    """Locate the three 7x7 finder rings and affine-sample the 21x21 module grid."""
    x0, y0, x1, y1 = bbox
    bw, bh = x1 - x0, y1 - y0
    pad = int(max(bw, bh) * 0.12)
    rx0, ry0 = max(0, x0 - pad), max(0, y0 - pad)
    rx1, ry1 = min(gray.shape[1], x1 + pad), min(gray.shape[0], y1 + pad)
    roi = gray[ry0:ry1, rx0:rx1]
    dark = roi < 105.0
    h, w = dark.shape
    seen = np.zeros_like(dark, dtype=bool)
    rings: list[tuple[int, int, int, int, int]] = []
    ys, xs = np.nonzero(dark)
    for sy, sx in zip(ys.tolist(), xs.tolist()):
        if seen[sy, sx]:
            continue
        stack = [(sy, sx)]
        seen[sy, sx] = True
        cx0 = cx1 = sx
        cy0 = cy1 = sy
        area = 0
        while stack:
            y, x = stack.pop()
            area += 1
            cx0, cx1, cy0, cy1 = min(cx0, x), max(cx1, x), min(cy0, y), max(cy1, y)
            for ny, nx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= ny < h and 0 <= nx < w and dark[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        cw, ch = cx1 - cx0 + 1, cy1 - cy0 + 1
        if 0.14 * bw <= cw <= 0.42 * bw and 0.14 * bh <= ch <= 0.42 * bh and 0.65 <= cw / ch <= 1.5:
            fill = area / float(cw * ch)
            if 0.28 <= fill <= 0.72:
                rings.append((cx0 + rx0, cy0 + ry0, cw, ch, area))
    if len(rings) < 3:
        return None
    rings.sort(key=lambda r: r[4], reverse=True)
    three = rings[:3]
    areas = [r[4] for r in three]
    if max(areas) > 1.8 * min(areas):
        return None
    centers = [(r[0] + r[2] / 2.0, r[1] + r[3] / 2.0) for r in three]
    tl_i = min(range(3), key=lambda i: centers[i][0] + centers[i][1])
    tr_i = max(range(3), key=lambda i: centers[i][0])
    bl_i = max(range(3), key=lambda i: centers[i][1])
    if len({tl_i, tr_i, bl_i}) < 3:
        return None
    tl, tr, bl = centers[tl_i], centers[tr_i], centers[bl_i]
    ex = ((tr[0] - tl[0]) / 14.0, (tr[1] - tl[1]) / 14.0)
    ey = ((bl[0] - tl[0]) / 14.0, (bl[1] - tl[1]) / 14.0)
    matrix = [[0] * N for _ in range(N)]
    fh, fw = gray.shape
    for row in range(N):
        for col in range(N):
            px = int(round(tl[0] + (col - 3) * ex[0] + (row - 3) * ey[0]))
            py = int(round(tl[1] + (col - 3) * ex[1] + (row - 3) * ey[1]))
            if not (1 <= px < fw - 1 and 1 <= py < fh - 1):
                return None
            # Single centre sample avoids neighbour bleed when modules are only ~3 px wide.
            matrix[row][col] = 1 if float(gray[py, px]) < 125.0 else 0
    finder_ok = sum(matrix[0][:7]) >= 5 and sum(matrix[6][:7]) >= 5 and sum(matrix[0][14:]) >= 5
    if not finder_ok:
        return None
    return [matrix[r][c] for r in range(N) for c in range(N) if (r, c) not in _RESERVED]


def decode_hint_board(jpeg: bytes | None) -> HintBoardResult:
    if not jpeg:
        return HintBoardResult()
    try:
        img = Image.open(io.BytesIO(jpeg)).convert("RGB")
    except Exception:
        return HintBoardResult()
    full = np.asarray(img, dtype=np.float32)
    fh, fw, _ = full.shape
    small = np.asarray(img.resize((SW, SH), Image.Resampling.BILINEAR), dtype=np.int16)
    r, g, b = small[:, :, 0], small[:, :, 1], small[:, :, 2]
    # Our wgpu board renders as light grey (~168-172) under the scene lighting, so use a
    # looser white threshold than the road segmentation; shape/aspect/CRC reject road regions.
    white = (r > 145) & (g > 148) & (b > 152) & (np.abs(r - b) < 35) & (np.abs(r - g) < 30)
    red = (r > 150) & (g < 95) & (b < 105)
    gray_full = full.mean(axis=2)
    sx, sy = fw / SW, fh / SH
    found_detection = False
    for x0, y0, x1, y1, area in _components(white):
        bw, bh = x1 - x0, y1 - y0
        if bw < 6 or bh < 7 or area < 28:
            continue
        aspect = bw / bh
        if not (0.45 <= aspect <= 1.6) or area / (bw * bh) < 0.35 or y0 < int(SH * 0.12):
            continue
        # Extend the bottom of the white region over the red stripe to recover the full board.
        bottom = y1
        for yy in range(y1, min(SH, y1 + max(2, bh // 4))):
            if red[yy, max(0, x0) : min(SW, x1)].sum() >= max(2, int(bw * 0.35)):
                bottom = yy + 1
        # Candidate bbox in full-res pixels.
        fx0, fx1 = x0 * sx, x1 * sx
        fy0, fy1 = y0 * sy, bottom * sy
        # Preferred: locate the three finder rings and affine-sample modules (handles small
        # bbox errors / mild perspective). Fall back to normalized bbox sampling.
        bbox_full = (int(round(fx0)), int(round(fy0)), int(round(fx1)), int(round(fy1)))
        found_detection = True
        # Try finder-affine sampling first, then normalized bbox sampling; accept any CRC-valid one.
        candidates: list[list[int]] = []
        affine_bits = _sample_with_finders(gray_full, bbox_full)
        if affine_bits is not None:
            candidates.append(affine_bits)
        matrix = [[0] * N for _ in range(N)]
        for row in range(N):
            v = MATRIX_V0 + (row + 0.5) * MATRIX_SPAN / N
            py = int(round(fy0 + v * (fy1 - fy0)))
            for col in range(N):
                u = MATRIX_U0 + (col + 0.5) * MATRIX_SPAN / N
                px = int(round(fx0 + u * (fx1 - fx0)))
                patch = gray_full[max(0, py - 1) : min(fh, py + 2), max(0, px - 1) : min(fw, px + 2)]
                matrix[row][col] = 1 if float(patch.mean()) < 125.0 else 0
        candidates.append([matrix[row][col] for row in range(N) for col in range(N) if (row, col) not in _RESERVED])
        for bits in candidates:
            result = _parse_payload(bits)
            if result is not None:
                return result
        # Keep checking other white components instead of giving up on the first candidate.
        continue
    return HintBoardResult(detected=found_detection)
