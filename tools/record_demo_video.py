#!/usr/bin/env python3
"""Record an OpenCode-style dual-view H.264 MP4 demo video of Vision v2 passing the referee.

Zero ground-truth bypass: VisionPerception.infer() receives ONLY the unannotated raw FPV JPEG
bytes rendered by `render_fpv_pipe`. All Vision HUD overlays are drawn strictly onto the video
compositor copy.
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import time
from typing import Any

from PIL import Image, ImageDraw, ImageFont

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from backend.core.engine import SimulationEngine
from backend.tasks import TaskService
from backend.tasks.models import validate_task_plan
from embedded.algo_linux.perception import PerceptionResult, VisionPerception
from embedded.algo_linux.planner import AutonomousMissionPlanner
from embedded.algo_linux.proto import TelemMsg

TRACK_PATH = ROOT_DIR / "scenes" / "track_v1.json"
FIXTURE_PATH = ROOT_DIR / "desktop" / "tests" / "fixtures" / "track_v1_payload.json"
PIPE_BIN = ROOT_DIR / "desktop" / "target" / "debug" / "examples" / "render_fpv_pipe"

# Canvas dimensions & OpenCode dark engineering palette (matching desktop/src/ui/theme.rs)
VIDEO_W, VIDEO_H = 1600, 900
GLOBAL_W, GLOBAL_H = 976, 732  # exact 4:3 matching 3.2m x 2.4m arena
FPV_DISP_W, FPV_DISP_H = 580, 435  # exact 4:3 matching 720 x 540 FPV

BG_VOID = (9, 9, 11)
BG_BASE = (15, 16, 19)
BG_SURFACE = (21, 22, 27)
BG_ELEVATED = (29, 31, 38)
BORDER = (42, 45, 56)
BORDER_STRONG = (62, 66, 82)

TEXT_PRIMARY = (237, 237, 239)
TEXT_SECONDARY = (148, 150, 161)
TEXT_MUTED = (94, 96, 110)

ACCENT = (229, 169, 60)
OK = (52, 211, 153)
INFO = (96, 165, 250)
WARN = (251, 191, 36)
DANGER = (248, 113, 113)
ORANGE = (251, 146, 60)

STATE_CN: dict[str, str] = {
    "REACTIVE_TOF": "ToF 应急避障",
    "APPROACH_CROSSWALK": "驶向斑马线",
    "YIELD_PEDESTRIAN": "斑马线礼让行人",
    "OUTER_LOOP_PRE_FOG": "外环进入雾区前",
    "FOG_TOF_SLALOM": "雾区 ToF 绕障",
    "OUTER_LOOP_POST_FOG": "外环驶向提示板",
    "QR_WAIT": "提示区停车等候",
    "ENTER_INNER_BRANCH": "切入内下支路",
    "INNER_LOWER_AND_AB": "内支路 / 颠簸区",
    "SIDE_STOP": "侧停位停靠",
    "PARKING_CORRIDOR": "车位通道识别",
    "TURN_INTO_BAY": "转向入库",
    "PARKED_DWELL": "车位内驻车保持",
}

SHORT_SECTOR_LABELS: tuple[str, ...] = (
    "出发区",
    "斑马线",
    "雾区入",
    "雾区出",
    "右外道",
    "提示区",
    "内支路",
    "泊车道",
)

SHORT_CHECK_LABELS: dict[str, str] = {
    "vehicle_spec": "车身尺寸合规",
    "pedestrian_yield": "斑马线礼让行人",
    "fog_avoidance": "雾区动态零碰撞",
    "post_clearance": "立柱/标志零碰撞",
    "track_keeping": "赛道道内保持",
    "sector_order": "8 扇区顺序完整",
    "task_sequence": "FRS-1 时序任务",
    "parking_precision": "入库方向与精度",
}


def _load_font(bold: bool, size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        (
            "/usr/share/fonts/adobe-source-han-sans/SourceHanSansCN-Bold.otf",
            "/usr/share/fonts/adobe-source-han-sans/SourceHanSansCN-Medium.otf",
            "/usr/share/fonts/adobe-source-han-sans/SourceHanSansCN-Regular.otf",
        )
        if bold
        else (
            "/usr/share/fonts/adobe-source-han-sans/SourceHanSansCN-Regular.otf",
            "/usr/share/fonts/adobe-source-han-sans/SourceHanSansCN-Medium.otf",
            "/usr/share/fonts/adobe-source-han-sans/SourceHanSansCN-Bold.otf",
        )
    )
    for path in candidates:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(path, size)
            except OSError:
                continue
    return ImageFont.load_default()


class Fonts:
    def __init__(self) -> None:
        self.title = _load_font(True, 19)
        self.h2 = _load_font(True, 14)
        self.kpi_lg = _load_font(True, 22)
        self.kpi = _load_font(True, 16)
        self.body_b = _load_font(True, 12)
        self.body = _load_font(False, 12)
        self.small_b = _load_font(True, 11)
        self.small = _load_font(False, 11)
        self.tiny = _load_font(False, 10)


def _read_exact(stream: Any, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            raise EOFError(f"render_fpv_pipe closed early ({len(buf)}/{n} bytes)")
        buf.extend(chunk)
    return bytes(buf)


def _render_dual(
    proc: subprocess.Popen[bytes],
    frame_dict: dict[str, Any],
    hint_matrix: list[list[int]] | None,
    bay_numbers: list[str],
    *,
    global_size: list[int],
    capture_global: bool,
    overlays: dict[str, bool],
) -> tuple[bytes, bytes | None]:
    assert proc.stdin is not None and proc.stdout is not None
    req = {
        "frame": frame_dict,
        "hint_matrix": hint_matrix,
        "bay_numbers": bay_numbers,
        "global_size": global_size,
        "capture_global": capture_global,
        "overlays": overlays,
        "camera_mode": "orbit",
        "camera_pitch": 0.88,
        "camera_distance": 3.55,
    }
    proc.stdin.write((json.dumps(req) + "\n").encode("utf-8"))
    proc.stdin.flush()
    (fpv_len,) = struct.unpack("<I", _read_exact(proc.stdout, 4))
    fpv_jpeg = _read_exact(proc.stdout, fpv_len)
    global_jpeg: bytes | None = None
    if capture_global:
        (g_len,) = struct.unpack("<I", _read_exact(proc.stdout, 4))
        global_jpeg = _read_exact(proc.stdout, g_len)
    return fpv_jpeg, global_jpeg


def _approachf(cur: float, tgt: float, max_step: float) -> float:
    diff = tgt - cur
    if diff > max_step:
        return cur + max_step
    if diff < -max_step:
        return cur - max_step
    return tgt


def _parse_seed_spec(spec: str) -> tuple[int, int]:
    if ":" in spec:
        fs, bs = spec.split(":", 1)
        return int(fs.strip()), int(bs.strip())
    v = int(spec.strip())
    return v, v


def _parse_custom_plan(spec: str) -> tuple[int, str, list[dict[str, Any]]]:
    s = spec.strip()
    if s.startswith("{"):
        obj = json.loads(s)
        return int(obj.get("board_id", 0x45)), str(obj["park_mode"]), list(obj["steps"])
    mode, steps_raw = s.split(":", 1)
    steps: list[dict[str, Any]] = []
    for tok in steps_raw.split(","):
        t = tok.strip()
        if not t:
            continue
        if t.startswith("wait"):
            steps.append({"action": "wait", "duration_s": float(t[4:] or "1.0")})
        elif t.startswith("side_stop"):
            steps.append({"action": "side_stop", "target": t[9:].upper()})
        elif t.startswith("final_bay"):
            steps.append({"action": "final_bay", "target": t[9:]})
        else:
            raise ValueError(f"Unknown custom step token: {t}")
    return 0x45, mode.strip(), steps


def _clip_text(draw: ImageDraw.ImageDraw, text: str, font: Any, max_w: int) -> str:
    if draw.textlength(text, font=font) <= max_w:
        return text
    ell = "…"
    lo, hi = 0, len(text)
    best = ell
    while lo <= hi:
        mid = (lo + hi) // 2
        cand = text[:mid] + ell
        if draw.textlength(cand, font=font) <= max_w:
            best = cand
            lo = mid + 1
        else:
            hi = mid - 1
    return best


def _format_plan_summary(park_mode: str, steps: list[dict[str, Any]]) -> str:
    mode_cn = "倒车" if park_mode == "reverse" else "正向"
    parts: list[str] = []
    for s in steps:
        act = s.get("action")
        if act == "wait":
            parts.append(f"等候{float(s.get('duration_s', 0.0)):g}s")
        elif act == "side_stop":
            parts.append(f"侧停{str(s.get('target', '')).upper()}")
        elif act == "final_bay":
            parts.append(f"{mode_cn}入{s.get('target', '')}号位")
    return " → ".join(parts) if parts else f"{mode_cn}入库"


def _draw_pill(
    draw: ImageDraw.ImageDraw,
    x: int,
    y: int,
    text: str,
    font: Any,
    *,
    fill: tuple[int, ...],
    outline: tuple[int, ...] | None = None,
    text_color: tuple[int, int, int] = TEXT_PRIMARY,
    pad_x: int = 10,
    height: int = 24,
    radius: int = 5,
    dot_color: tuple[int, int, int] | None = None,
    align_right: bool = False,
) -> int:
    tw = draw.textlength(text, font=font)
    dot_w = 12 if dot_color is not None else 0
    w = int(round(tw + pad_x * 2 + dot_w))
    x0 = x - w if align_right else x
    draw.rounded_rectangle(
        [x0, y, x0 + w, y + height],
        radius=radius,
        fill=fill,
        outline=outline,
        width=1 if outline else 0,
    )
    tx = x0 + pad_x
    if dot_color is not None:
        cy = y + height // 2
        draw.ellipse([tx, cy - 3, tx + 6, cy + 3], fill=dot_color)
        tx += 12
    draw.text((tx, y + height / 2), text, font=font, fill=text_color, anchor="lm")
    return w


def _build_fpv_overlay(
    perc: PerceptionResult | None,
    planner: AutonomousMissionPlanner,
    fonts: Fonts,
) -> Image.Image:
    ov = Image.new("RGBA", (FPV_DISP_W, FPV_DISP_H), (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)

    # Top translucent HUD bar
    d.rectangle([0, 0, FPV_DISP_W, 28], fill=(9, 9, 11, 195))
    d.line([(0, 28), (FPV_DISP_W, 28)], fill=(62, 66, 82, 180), width=1)
    d.text((10, 14), "FPV 720×540 · 视觉感知 HUD", font=fonts.small_b, fill=TEXT_PRIMARY, anchor="lm")
    if perc is not None:
        tof_txt = f"ToF  L {perc.tof_left_m:.2f} · C {perc.tof_center_m:.2f} · R {perc.tof_right_m:.2f} m"
        d.text((FPV_DISP_W - 10, 14), tof_txt, font=fonts.tiny, fill=TEXT_SECONDARY, anchor="rm")
        line_color = (*WARN, 230) if perc.in_fog else (*OK, 230)
        soft_color = (*WARN, 130) if perc.in_fog else (*OK, 135)

        # Scanlines (far=0.52, mid=0.66, near=0.80)
        scan_pts: list[tuple[float, float]] = []
        y_far = int(FPV_DISP_H * 0.52)
        y_mid = int(FPV_DISP_H * 0.66)
        y_near = int(FPV_DISP_H * 0.80)

        for y_px, valid, err, le, re, label in (
            (y_far, perc.far_valid, perc.far_lane_error, perc.far_left_edge, perc.far_right_edge, "远"),
            (y_mid, perc.mid_valid, perc.mid_lane_error, None, None, "中"),
            (y_near, perc.near_valid, perc.near_lane_error, perc.near_left_edge, perc.near_right_edge, "近"),
        ):
            d.line([(16, y_px), (FPV_DISP_W - 16, y_px)], fill=(237, 237, 239, 36), width=1)
            d.text((18, y_px - 9), label, font=fonts.tiny, fill=(190, 194, 206, 175), anchor="lm")
            if valid:
                cx = max(0.0, min(1.0, 0.5 - err)) * FPV_DISP_W
                scan_pts.append((cx, float(y_px)))
                if le is not None and re is not None:
                    lx = max(0.0, min(1.0, le)) * FPV_DISP_W
                    rx = max(0.0, min(1.0, re)) * FPV_DISP_W
                    d.line([(lx, y_px), (rx, y_px)], fill=soft_color, width=2)
                    d.line([(lx, y_px - 6), (lx, y_px + 6)], fill=line_color, width=2)
                    d.line([(rx, y_px - 6), (rx, y_px + 6)], fill=line_color, width=2)
                d.ellipse([cx - 4, y_px - 4, cx + 4, y_px + 4], fill=line_color)

        if len(scan_pts) >= 2:
            d.line(scan_pts, fill=line_color, width=3)

        # Pedestrian vertical indicator
        if perc.ped_detected:
            px = int(max(0.05, min(0.95, perc.ped_cx)) * FPV_DISP_W)
            for yy in range(44, FPV_DISP_H - 34, 14):
                d.line([(px, yy), (px, min(yy + 8, FPV_DISP_H - 34))], fill=(*ORANGE, 220), width=2)
            d.ellipse([px - 6, int(FPV_DISP_H * 0.44) - 6, px + 6, int(FPV_DISP_H * 0.44) + 6], outline=(*ORANGE, 240), width=2)

        # Left-column status badges
        by = 36
        if perc.in_fog:
            _draw_pill(d, 10, by, f"IN FOG · {perc.fog_score:.2f}", fonts.small_b, fill=(38, 28, 12, 220), outline=(*WARN, 220), text_color=WARN, pad_x=8, height=22)
            by += 27
        if perc.crosswalk_detected:
            _draw_pill(d, 10, by, "CROSSWALK", fonts.small_b, fill=(14, 27, 46, 220), outline=(*INFO, 220), text_color=INFO, pad_x=8, height=22)
            by += 27
        if perc.ped_detected:
            _draw_pill(d, 10, by, "PEDESTRIAN", fonts.small_b, fill=(46, 22, 12, 225), outline=(*ORANGE, 230), text_color=ORANGE, pad_x=8, height=22)
            by += 27
        if perc.hint_decoded or planner.hint_applied:
            _draw_pill(d, 10, by, "QR DECODED", fonts.small_b, fill=(12, 38, 30, 220), outline=(*OK, 220), text_color=OK, pad_x=8, height=22)

        # Right-side bay digit badge
        if perc.bay_digit > 0:
            _draw_pill(
                d,
                FPV_DISP_W - 10,
                36,
                f"车位标牌 #{perc.bay_digit} ({perc.bay_digit_score:.2f})",
                fonts.small_b,
                fill=(38, 30, 14, 230),
                outline=(*ACCENT, 235),
                text_color=ACCENT,
                pad_x=9,
                height=22,
                align_right=True,
            )

        # Bottom lane-error bar
        bar_y0 = FPV_DISP_H - 26
        d.rectangle([0, bar_y0, FPV_DISP_W, FPV_DISP_H], fill=(9, 9, 11, 200))
        d.line([(0, bar_y0), (FPV_DISP_W, bar_y0)], fill=(62, 66, 82, 170), width=1)
        mid_x = FPV_DISP_W // 2
        track_half = 170
        cy = bar_y0 + 13
        d.rounded_rectangle([mid_x - track_half, cy - 3, mid_x + track_half, cy + 3], radius=2, fill=(42, 45, 56, 220))
        d.line([(mid_x, cy - 7), (mid_x, cy + 7)], fill=(148, 150, 161, 220), width=1)
        err = max(-0.5, min(0.5, perc.lane_error))
        tick_x = int(mid_x - err * track_half * 2.0)
        tick_col = (*OK, 255) if perc.lane_valid else (*TEXT_MUTED, 220)
        d.rounded_rectangle([tick_x - 4, cy - 6, tick_x + 4, cy + 6], radius=2, fill=tick_col)
        d.text((12, cy), "车道偏差", font=fonts.tiny, fill=TEXT_SECONDARY, anchor="lm")
        err_txt = f"{perc.lane_error:+.3f}" if perc.lane_valid else "盲区/保持"
        d.text((FPV_DISP_W - 12, cy), err_txt, font=fonts.tiny, fill=OK if perc.lane_valid else WARN, anchor="rm")
    return ov


def _composite_frame(
    global_jpeg: bytes,
    fpv_jpeg: bytes,
    perc: PerceptionResult | None,
    planner: AutonomousMissionPlanner,
    rep: dict[str, Any],
    *,
    sim_time_s: float,
    steer_deg: float,
    speed_mps: float,
    milestone: str,
    preset_label: str,
    seed_label: str,
    profile: str,
    fonts: Fonts,
    show_final_card: bool,
    fps: int,
) -> Image.Image:
    import io

    canvas = Image.new("RGB", (VIDEO_W, VIDEO_H), BG_BASE)
    d = ImageDraw.Draw(canvas)

    # ---- Header (0..56) ----
    d.rectangle([0, 0, VIDEO_W, 55], fill=BG_VOID)
    d.line([(0, 55), (VIDEO_W, 55)], fill=BORDER, width=1)
    d.ellipse([20, 22, 32, 34], fill=ACCENT)
    d.text((42, 28), "雾境驰援 · 视觉 v2 闭环实车控制演示", font=fonts.title, fill=TEXT_PRIMARY, anchor="lm")
    _draw_pill(
        d,
        448,
        16,
        "纯视觉无真值 · ctrl_slew 100Hz 真实动力学 · 严格裁判",
        fonts.body,
        fill=BG_ELEVATED,
        outline=BORDER,
        text_color=TEXT_SECONDARY,
        pad_x=12,
        height=24,
    )

    verdict = str(rep.get("verdict", "running"))
    viol = int(rep.get("violation_count", 0))
    warn_n = int(rep.get("warning_count", 0))
    if verdict == "passed":
        v_txt, v_col, v_bg = "严格裁判通过 · 0 违规", OK, (14, 38, 30)
    elif verdict == "passed_with_warnings":
        v_txt, v_col, v_bg = f"通过 · 0 违规 / {warn_n} 警告", OK, (14, 38, 30)
    elif verdict == "failed":
        v_txt, v_col, v_bg = f"未通过 · {viol} 违规", DANGER, (46, 18, 20)
    else:
        v_txt, v_col, v_bg = "闭环运行中", ACCENT, (36, 28, 14)

    vw = _draw_pill(
        d,
        VIDEO_W - 20,
        16,
        v_txt,
        fonts.body_b,
        fill=v_bg,
        outline=v_col,
        text_color=v_col,
        pad_x=12,
        height=24,
        dot_color=v_col,
        align_right=True,
    )
    d.text(
        (VIDEO_W - 20 - vw - 16, 28),
        f"T = {sim_time_s:5.2f} s",
        font=fonts.kpi,
        fill=TEXT_PRIMARY,
        anchor="rm",
    )

    # ---- Left 3D Global View (16..992, 64..796) ----
    g_img = Image.open(io.BytesIO(global_jpeg)).convert("RGB")
    if g_img.size != (GLOBAL_W, GLOBAL_H):
        g_img = g_img.resize((GLOBAL_W, GLOBAL_H), Image.Resampling.BILINEAR)
    canvas.paste(g_img, (16, 64))

    g_ov = Image.new("RGBA", (GLOBAL_W, GLOBAL_H), (0, 0, 0, 0))
    gd = ImageDraw.Draw(g_ov)
    _draw_pill(
        gd,
        12,
        12,
        "3D 全局俯视 · 轨迹 / ToF 扇区 / 车身 OBB",
        fonts.small_b,
        fill=(15, 16, 19, 205),
        outline=(*BORDER_STRONG, 220),
        text_color=TEXT_PRIMARY,
        pad_x=10,
        height=24,
    )
    if planner.hint_applied:
        plan_txt = f"FRS-1: {_format_plan_summary(planner.park_mode, list(getattr(planner, 'steps', [])))}"
        # Fallback if planner stores plan steps differently
        if plan_txt.endswith("入库") and getattr(planner, "hint_steps", None):
            plan_txt = f"FRS-1: {_format_plan_summary(planner.park_mode, list(planner.hint_steps))}"
        elif getattr(planner, "decoded_boards_log", None):
            last_dec = planner.decoded_boards_log[-1]
            if isinstance(last_dec, dict) and last_dec.get("steps"):
                plan_txt = f"FRS-1: {_format_plan_summary(str(last_dec.get('park_mode', planner.park_mode)), list(last_dec['steps']))}"
        _draw_pill(
            gd,
            GLOBAL_W - 12,
            12,
            _clip_text(gd, plan_txt, fonts.small_b, 420),
            fonts.small_b,
            fill=(14, 34, 28, 215),
            outline=(*OK, 210),
            text_color=OK,
            pad_x=10,
            height=24,
            dot_color=OK,
            align_right=True,
        )
    else:
        _draw_pill(
            gd,
            GLOBAL_W - 12,
            12,
            "等待扫码识别 FRS-1 提示板",
            fonts.small_b,
            fill=(15, 16, 19, 205),
            outline=(*ACCENT, 180),
            text_color=ACCENT,
            pad_x=10,
            height=24,
            dot_color=ACCENT,
            align_right=True,
        )

    # Final verdict floating card along bottom strip of 3D viewport
    if show_final_card:
        pk = rep["parking"]
        col = rep["collisions"]
        trk = rep["track"]
        accent_c = OK if verdict in ("passed", "passed_with_warnings") else DANGER
        card_x0, card_y0, card_x1, card_y1 = 20, GLOBAL_H - 150, GLOBAL_W - 20, GLOBAL_H - 14
        gd.rounded_rectangle(
            [card_x0, card_y0, card_x1, card_y1],
            radius=8,
            fill=(12, 13, 17, 232),
            outline=(*accent_c, 235),
            width=2,
        )
        title_txt = (
            f"严格裁判通过 · 0 违规（警告 {warn_n}）"
            if verdict == "passed_with_warnings"
            else ("严格裁判零警告通过 · 0 违规" if verdict == "passed" else f"裁判未通过 · {viol} 违规")
        )
        gd.ellipse([card_x0 + 18, card_y0 + 18, card_x0 + 30, card_y0 + 30], fill=accent_c)
        gd.text((card_x0 + 40, card_y0 + 24), title_txt, font=fonts.h2, fill=TEXT_PRIMARY, anchor="lm")
        mode_cn = "倒车入库" if pk.get("actual_park_mode") == "reverse" else "正向入库"
        gd.text(
            (card_x1 - 18, card_y0 + 24),
            f"目标 {pk.get('expected_bay')} 号位 · 实停 {pk.get('bay_label') or '-'} 号位 · {mode_cn}",
            font=fonts.body_b,
            fill=accent_c,
            anchor="rm",
        )

        # 4 KPI chips
        kpis = [
            ("OBB 覆盖率", f"{pk.get('obb_inside_pct', 0.0):.1f}%{'*' if pk.get('all_corners_in_bay') else ''}", OK if pk.get("all_corners_in_bay") else WARN),
            ("车头偏角", f"{pk.get('heading_error_deg', 0.0):.1f}°", OK if float(pk.get("heading_error_deg", 99.0)) < 3.0 else WARN),
            ("总仿真耗时", f"{rep.get('sim_time_s', 0.0):.1f} s", TEXT_PRIMARY),
            ("碰撞 / 越界", f"{int(col.get('fog_hits', 0)) + int(col.get('post_hits', 0))} / {int(trk.get('arena_oob_events', 0))}", OK if (int(col.get('fog_hits', 0)) + int(col.get('post_hits', 0)) + int(trk.get('arena_oob_events', 0))) == 0 else DANGER),
        ]
        chip_y0, chip_y1 = card_y0 + 44, card_y0 + 102
        gap = 12
        chip_w = (card_x1 - card_x0 - 36 - gap * 3) // 4
        for idx, (lbl, val, val_col) in enumerate(kpis):
            cx0 = card_x0 + 18 + idx * (chip_w + gap)
            gd.rounded_rectangle([cx0, chip_y0, cx0 + chip_w, chip_y1], radius=6, fill=(24, 26, 33, 240), outline=(*BORDER_STRONG, 220), width=1)
            gd.text((cx0 + 12, chip_y0 + 16), lbl, font=fonts.small, fill=TEXT_SECONDARY, anchor="lm")
            gd.text((cx0 + 12, chip_y0 + 40), val, font=fonts.kpi_lg, fill=val_col, anchor="lm")

        corner_txt = "四角全在库内" if pk.get("all_corners_in_bay") else "存在探出"
        foot_txt = (
            f"{corner_txt} · 探出 {pk.get('max_protrusion_mm', 0.0):.1f} mm · "
            f"中心偏差 ({pk.get('center_offset_x_mm', 0.0):+.1f}, {pk.get('center_offset_y_mm', 0.0):+.1f}) mm · "
            f"{rep.get('sectors_visited', 0)}/{rep.get('sectors_total', 8)} 扇区 · "
            f"行人 {rep.get('pedestrian', {}).get('status', '-')}"
        )
        gd.text((card_x0 + 18, card_y1 - 16), foot_txt, font=fonts.small, fill=TEXT_SECONDARY, anchor="lm")

    g_comp = Image.alpha_composite(g_img.convert("RGBA"), g_ov).convert("RGB")
    canvas.paste(g_comp, (16, 64))
    d.rectangle([15, 63, 16 + GLOBAL_W, 64 + GLOBAL_H], outline=BORDER, width=1)

    # ---- Top-Right FPV + Vision HUD (1004..1584, 64..499) ----
    f_img = Image.open(io.BytesIO(fpv_jpeg)).convert("RGB")
    if f_img.size != (FPV_DISP_W, FPV_DISP_H):
        f_img = f_img.resize((FPV_DISP_W, FPV_DISP_H), Image.Resampling.BILINEAR)
    f_ov = _build_fpv_overlay(perc, planner, fonts)
    f_comp = Image.alpha_composite(f_img.convert("RGBA"), f_ov).convert("RGB")
    canvas.paste(f_comp, (1004, 64))
    d.rectangle([1003, 63, 1004 + FPV_DISP_W, 64 + FPV_DISP_H], outline=BORDER, width=1)

    # ---- Bottom-Right Telemetry & Referee Card (1004..1584, 509..796) ----
    cx0, cy0, cx1, cy1 = 1004, 509, 1584, 796
    d.rounded_rectangle([cx0, cy0, cx1, cy1], radius=6, fill=BG_SURFACE, outline=BORDER, width=1)

    # Planner state header row
    st_cn = STATE_CN.get(planner.state, planner.state)
    d.text((cx0 + 14, cy0 + 19), "规划状态", font=fonts.small, fill=TEXT_SECONDARY, anchor="lm")
    _draw_pill(
        d,
        cx0 + 72,
        cy0 + 8,
        st_cn,
        fonts.small_b,
        fill=BG_ELEVATED,
        outline=ACCENT,
        text_color=ACCENT,
        pad_x=9,
        height=22,
    )
    d.text(
        (cx1 - 14, cy0 + 19),
        f"目标 {planner.target_bay} 号位 · {'倒车' if planner.park_mode == 'reverse' else '正向'}",
        font=fonts.small,
        fill=TEXT_SECONDARY,
        anchor="rm",
    )

    # 4 live telemetry KPI boxes
    col_r = rep["collisions"]
    fog_clr_mm = f"{col_r['min_fog_clearance_m']*1000:.0f}" if col_r["min_fog_clearance_m"] < 5.0 else "--"
    post_clr_mm = f"{col_r['min_post_clearance_m']*1000:.0f}" if col_r["min_post_clearance_m"] < 5.0 else "--"
    seen_list = list(getattr(planner, "_v2_seen_digits", []))
    seen_txt = "·".join(str(x) for x in seen_list) if seen_list else "扫描中"

    tiles = [
        ("车速", f"{speed_mps:+.2f} m/s", TEXT_PRIMARY),
        ("前轮转角", f"{steer_deg:+.1f}°", INFO),
        ("最小间隙 雾/柱", f"{fog_clr_mm} / {post_clr_mm}", OK),
        ("已识车位号", seen_txt, ACCENT if seen_list else TEXT_MUTED),
    ]
    tw = (cx1 - cx0 - 28 - 18) // 4
    ty0, ty1 = cy0 + 38, cy0 + 89
    for idx, (lbl, val, vcol) in enumerate(tiles):
        tx0 = cx0 + 14 + idx * (tw + 6)
        d.rounded_rectangle([tx0, ty0, tx0 + tw, ty1], radius=4, fill=BG_ELEVATED, outline=BORDER, width=1)
        d.text((tx0 + 9, ty0 + 14), lbl, font=fonts.tiny, fill=TEXT_SECONDARY, anchor="lm")
        d.text((tx0 + 9, ty0 + 36), _clip_text(d, val, fonts.kpi, tw - 16), font=fonts.kpi, fill=vcol, anchor="lm")

    d.line([(cx0 + 14, cy0 + 99), (cx1 - 14, cy0 + 99)], fill=BORDER, width=1)
    d.text((cx0 + 14, cy0 + 115), f"权威裁判 8 项实时核验 ({profile.upper()})", font=fonts.body_b, fill=TEXT_PRIMARY, anchor="lm")
    sum_col = DANGER if viol > 0 else (WARN if warn_n > 0 else OK)
    d.text((cx1 - 14, cy0 + 115), f"违规 {viol} · 警告 {warn_n}", font=fonts.small_b, fill=sum_col, anchor="rm")

    # 2x4 Checklist grid
    checklist = list(rep.get("checklist", []))
    cell_w = (cx1 - cx0 - 28 - 8) // 2
    cell_h = 33
    grid_y0 = cy0 + 131
    for i, item in enumerate(checklist[:8]):
        r_idx = i // 2
        c_idx = i % 2
        ix0 = cx0 + 14 + c_idx * (cell_w + 8)
        iy0 = grid_y0 + r_idx * (cell_h + 6)
        st = item.get("status", "pending")
        if st == "pass":
            dot_c, bg_c, bd_c, dt_c = OK, (16, 29, 25), (32, 74, 59), OK
        elif st == "warn":
            dot_c, bg_c, bd_c, dt_c = WARN, (34, 29, 16), (92, 74, 28), WARN
        elif st == "fail":
            dot_c, bg_c, bd_c, dt_c = DANGER, (38, 19, 21), (105, 42, 46), DANGER
        else:
            dot_c, bg_c, bd_c, dt_c = TEXT_MUTED, BG_ELEVATED, BORDER, TEXT_MUTED
        d.rounded_rectangle([ix0, iy0, ix0 + cell_w, iy0 + cell_h], radius=4, fill=bg_c, outline=bd_c, width=1)
        cy_mid = iy0 + cell_h // 2
        d.ellipse([ix0 + 9, cy_mid - 3, ix0 + 15, cy_mid + 3], fill=dot_c)
        lbl = SHORT_CHECK_LABELS.get(str(item.get("id", "")), str(item.get("label", "")))
        det = str(item.get("detail", ""))
        d.text((ix0 + 21, cy_mid), lbl, font=fonts.small_b, fill=TEXT_PRIMARY, anchor="lm")
        max_det_w = max(48, cell_w - int(d.textlength(lbl, font=fonts.small_b)) - 34)
        d.text((ix0 + cell_w - 8, cy_mid), _clip_text(d, det, fonts.tiny, max_det_w), font=fonts.tiny, fill=dt_c, anchor="rm")

    # ---- Footer: 8-sector strip + milestone ticker (16..1584, 806..888) ----
    fx0, fy0, fx1, fy1 = 16, 806, 1584, 888
    d.rounded_rectangle([fx0, fy0, fx1, fy1], radius=6, fill=BG_SURFACE, outline=BORDER, width=1)
    sectors = list(rep.get("sectors", []))
    last_visited = -1
    for i, s in enumerate(sectors):
        if s.get("visited"):
            last_visited = i
    gap_s = 6
    sw = (fx1 - fx0 - 24 - gap_s * 7) // 8
    sy0, sy1 = fy0 + 9, fy0 + 44
    for i in range(8):
        sx0 = fx0 + 12 + i * (sw + gap_s)
        s = sectors[i] if i < len(sectors) else {}
        visited = bool(s.get("visited"))
        skipped = bool(s.get("skipped"))
        if skipped:
            fill_s, bd_s, tc_s = (38, 19, 21), DANGER, DANGER
        elif i == last_visited and not show_final_card:
            fill_s, bd_s, tc_s = (36, 28, 14), ACCENT, ACCENT
        elif visited:
            fill_s, bd_s, tc_s = (16, 30, 26), (40, 108, 84), OK
        else:
            fill_s, bd_s, tc_s = BG_ELEVATED, BORDER, TEXT_MUTED
        d.rounded_rectangle([sx0, sy0, sx0 + sw, sy1], radius=4, fill=fill_s, outline=bd_s, width=1)
        s_lbl = f"S{i + 1} {SHORT_SECTOR_LABELS[i]}"
        d.text((sx0 + 10, sy0 + 17), s_lbl, font=fonts.small_b, fill=TEXT_PRIMARY if visited or i == last_visited else TEXT_MUTED, anchor="lm")
        ent = s.get("entered_at_s")
        t_txt = f"{float(ent):.1f}s" if ent is not None else "--"
        d.text((sx0 + sw - 10, sy0 + 17), t_txt, font=fonts.tiny, fill=tc_s, anchor="rm")

    d.ellipse([fx0 + 14, fy0 + 62, fx0 + 20, fy0 + 68], fill=OK if show_final_card else ACCENT)
    d.text((fx0 + 28, fy0 + 65), f"里程碑 · {_clip_text(d, milestone, fonts.body, 960)}", font=fonts.body, fill=TEXT_PRIMARY, anchor="lm")
    meta_txt = f"场景: {preset_label} · 种子: {seed_label} · 1.0× 实时 {fps}fps H.264"
    d.text((fx1 - 14, fy0 + 65), meta_txt, font=fonts.small, fill=TEXT_SECONDARY, anchor="rm")

    return canvas


def main() -> int:
    ap = argparse.ArgumentParser(description="Record dual-view OpenCode-style Vision v2 demo MP4.")
    ap.add_argument("--preset", default="wait_sideA_reverse")
    ap.add_argument("--seed", default="303", help="int or fog:bay pair")
    ap.add_argument("--profile", default="strict", choices=("standard", "strict"))
    ap.add_argument("--custom-plan", default="", help="shorthand reverse:side_stopA,final_bay4 or JSON")
    ap.add_argument("--output", default="recordings/fog_rescue_vision_v2_demo.mp4")
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--hold-end-s", type=float, default=3.5)
    ap.add_argument("--max-steps", type=int, default=3200)
    ap.add_argument("--build", action="store_true")
    args = ap.parse_args()

    if args.fps != 25:
        print(f"Warning: 50 Hz sim with video_every=2 yields exact 25 fps; encoding with -r {args.fps}.", file=sys.stderr)

    if args.build or not PIPE_BIN.is_file():
        subprocess.run(
            ["cargo", "build", "--manifest-path", str(ROOT_DIR / "desktop" / "Cargo.toml"), "--example", "render_fpv_pipe"],
            check=True,
        )

    fog_seed, bay_seed = _parse_seed_spec(args.seed)
    out_path = Path(args.output)
    if not out_path.is_absolute():
        out_path = ROOT_DIR / out_path
    out_path.parent.mkdir(parents=True, exist_ok=True)

    eng = SimulationEngine(TRACK_PATH, dt_s=0.02, agent_id="algo_v2_vision", target_bay="4")
    eng.referee.set_profile(args.profile)  # type: ignore[arg-type]
    eng.fog_seed_override = fog_seed
    eng.bay_seed_override = bay_seed
    task_service = TaskService(eng.track, args.preset)
    eng.set_task_provider(task_service.current)
    eng.reset()
    if args.custom_plan:
        bid, pmode, psteps = _parse_custom_plan(args.custom_plan)
        task_service.set_custom_plan(validate_task_plan(bid, pmode, psteps))
        preset_label = f"custom({args.custom_plan})"
    else:
        task_service.set_preset(args.preset)
        preset_label = args.preset
    eng.running = True

    perc_backend = VisionPerception()
    planner = AutonomousMissionPlanner(target_bay="4", vision_v2=True)
    cur_task = task_service.current()
    hint_matrix = cur_task.get("matrix")
    fonts = Fonts()

    render_every = 3
    cmd_delay_steps = 2
    video_every = 2
    ctrl_dt = eng.dt_s * render_every
    cmd_v = 0.0
    cmd_steer = 0.0
    cmd_queue: deque[tuple[float, float]] = deque([(0.0, 0.0)] * cmd_delay_steps)
    ctrl_v = 0.0
    ctrl_steer = 0.0
    max_steer_rad = math.radians(34.0)

    overlays = {
        "show_route": False,
        "show_trail": True,
        "show_tof": True,
        "show_zones": False,
        "show_obb": True,
    }
    seed_label = f"{fog_seed}:{bay_seed}" if fog_seed != bay_seed else str(fog_seed)

    pipe_proc = subprocess.Popen(
        [str(PIPE_BIN), str(FIXTURE_PATH)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
    )
    ffmpeg_cmd = [
        "ffmpeg",
        "-y",
        "-loglevel",
        "error",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{VIDEO_W}x{VIDEO_H}",
        "-r",
        str(args.fps),
        "-i",
        "-",
        "-c:v",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-crf",
        "18",
        "-preset",
        "fast",
        "-movflags",
        "+faststart",
        str(out_path),
    ]
    ff_proc = subprocess.Popen(ffmpeg_cmd, stdin=subprocess.PIPE)
    assert ff_proc.stdin is not None

    t0 = time.monotonic()
    last_perc: PerceptionResult | None = None
    last_fpv_jpeg: bytes | None = None
    last_global_jpeg: bytes | None = None
    milestone = "从出发区启动，进入纯视觉自主循迹"
    prev_state = planner.state
    prev_ped_status = ""
    prev_qr_applied = False
    prev_side_done = False
    prev_seen_len = 0
    prev_dwell = ""
    frames_written = 0

    try:
        for step_idx in range(args.max_steps):
            sensors = eng.build_hil_sensor_dict()
            telem = TelemMsg(
                tick_ms=int(sensors["sim_time_ms"]),
                wheel_v_mps=float(sensors["wheel_speed_mps"]),
                steer_rad=float(sensors["steer_angle_rad"]),
                yaw_rate_rad_s=float(sensors["imu_yaw_rate_rad_s"]),
                pitch_deg=float(sensors["imu_pitch_deg"]),
                roll_deg=float(sensors["imu_roll_deg"]),
                accel_z_g=float(sensors["imu_accel_z_g"]),
                tof_ranges_m=list(sensors["tof_ranges_m"]),
                ctrl_flags=0,
            )
            planner.on_telem(telem)

            need_perc = step_idx % render_every == 0
            need_video = step_idx % video_every == 0

            if need_perc or need_video:
                fpv_jpeg, g_jpeg = _render_dual(
                    pipe_proc,
                    eng.last_frame.model_dump(),
                    hint_matrix,
                    eng.bay_numbers,
                    global_size=[GLOBAL_W, GLOBAL_H],
                    capture_global=need_video,
                    overlays=overlays,
                )
                last_fpv_jpeg = fpv_jpeg
                if g_jpeg is not None:
                    last_global_jpeg = g_jpeg

                if need_perc:
                    st = planner.state
                    perc_backend.scan_hint_board = st == "OUTER_LOOP_POST_FOG" or (
                        st in ("APPROACH_CROSSWALK", "OUTER_LOOP_PRE_FOG", "INNER_LOWER_AND_AB")
                        and ((step_idx // render_every) % 3 == 0)
                    )
                    perc = perc_backend.infer(fpv_jpeg, telem)
                    last_perc = perc
                    cmd = planner.compute(perc, telem, dt_s=ctrl_dt, fps_x10=int(round(10.0 / ctrl_dt)))
                    cmd_v = cmd.target_v_mps
                    cmd_steer = cmd.target_steer_rad

            # Exact ctrl_slew delay queue + 2x100 Hz slew substeps
            cmd_queue.append((cmd_v, cmd_steer))
            d_v, d_steer = cmd_queue.popleft()
            d_v = max(-0.80, min(2.20, d_v))
            d_steer = max(-max_steer_rad, min(max_steer_rad, d_steer))
            tof_list = sensors["tof_ranges_m"]
            min_center = min((float(tof_list[b]) for b in (6, 7, 8) if float(tof_list[b]) > 0.001), default=99.0)
            for _ in range(2):
                desired_v = d_v
                if desired_v > 0.0 and min_center < 0.14:
                    desired_v = 0.0
                ctrl_v = _approachf(ctrl_v, desired_v, 0.05)
                ctrl_steer = _approachf(ctrl_steer, d_steer, 0.045)
                if abs(desired_v) < 1e-4 and abs(ctrl_v) < 0.03:
                    ctrl_v = 0.0
            eng.set_hil_command(ctrl_v, ctrl_steer)
            frame = eng.step()
            task_service.tick(frame)
            eng.sync_referee_task(task_service.current())

            # Update human-readable milestone ticker
            rep = eng.referee.report()
            ped_st = str(rep["pedestrian"]["status"])
            if ped_st != prev_ped_status:
                if ped_st == "crossing":
                    milestone = "检测到行人横穿斑马线，主动减速驻车礼让"
                elif ped_st == "yielded_clean":
                    milestone = "斑马线礼让完成，恢复巡航驶向雾区"
                prev_ped_status = ped_st
            if planner.state != prev_state:
                if planner.state == "FOG_TOF_SLALOM":
                    milestone = "进入雾区，启用 ToF + 光流盲区绕障 S 曲线"
                elif planner.state == "OUTER_LOOP_POST_FOG":
                    milestone = "零碰撞通过雾区，外环直道扫描 FRS-1 二维码"
                elif planner.state == "QR_WAIT":
                    milestone = "到达提示区停车框，执行任务等候计时"
                elif planner.state == "ENTER_INNER_BRANCH":
                    milestone = "提示区等候完成，切入内下支路与颠簸路段"
                elif planner.state == "SIDE_STOP":
                    milestone = "偏转进入侧停区 A，完成短暂停靠"
                elif planner.state == "PARKING_CORRIDOR":
                    milestone = "驶入车位通道，视觉实时识别随机车位号牌"
                elif planner.state == "TURN_INTO_BAY":
                    mode_cn = "倒车" if planner.park_mode == "reverse" else "正向"
                    milestone = f"锁定目标 {planner.target_bay} 号位，预转向{mode_cn}入库"
                elif planner.state == "PARKED_DWELL":
                    milestone = f"进入 {planner.target_bay} 号位，保持车身稳定完成驻车判定"
                prev_state = planner.state
            if planner.hint_applied and not prev_qr_applied:
                prev_qr_applied = True
                milestone = f"成功解码 FRS-1 提示板：目标 {planner.target_bay} 号位（{'倒车' if planner.park_mode == 'reverse' else '正向'}）"
            seen_now = list(getattr(planner, "_v2_seen_digits", []))
            if len(seen_now) > prev_seen_len:
                prev_seen_len = len(seen_now)
                milestone = f"视觉识别车位标牌序列：{seen_now}（目标 {planner.target_bay} 号位）"
            if planner.state == "SIDE_STOP" and getattr(planner, "_side_phase", "") == "exit" and not prev_side_done:
                prev_side_done = True
                milestone = "侧停 A 完成，平滑汇回主通道"
            if frame.dwell_status != prev_dwell:
                if frame.dwell_status == "counting":
                    milestone = f"车位 {planner.target_bay} 内驻车计时中…"
                prev_dwell = str(frame.dwell_status)

            if need_video and last_global_jpeg is not None and last_fpv_jpeg is not None:
                img = _composite_frame(
                    last_global_jpeg,
                    last_fpv_jpeg,
                    last_perc,
                    planner,
                    rep,
                    sim_time_s=eng.time_s,
                    steer_deg=math.degrees(eng.vehicle.steer),
                    speed_mps=eng.vehicle.v,
                    milestone=milestone,
                    preset_label=preset_label,
                    seed_label=seed_label,
                    profile=args.profile,
                    fonts=fonts,
                    show_final_card=False,
                    fps=args.fps,
                )
                ff_proc.stdin.write(img.tobytes())
                frames_written += 1
                if frames_written % 250 == 0:
                    print(
                        f"[{frames_written:>4d} frames | T={eng.time_s:5.1f}s | {planner.state:<20s} | wall={time.monotonic()-t0:4.1f}s]",
                        flush=True,
                    )

            if frame.dwell_status == "completed":
                break

        # Final post-completion frame + verdict hold
        final_rep = eng.referee.report()
        pk = final_rep["parking"]
        final_milestone = (
            f"入库完成 · 目标 {pk.get('expected_bay')} 号位 · OBB {pk.get('obb_inside_pct', 0.0):.1f}%"
            f"{'*' if pk.get('all_corners_in_bay') else ''} · 偏角 {pk.get('heading_error_deg', 0.0):.1f}° · "
            f"违规 {final_rep['violation_count']}"
        )
        final_fpv, final_global = _render_dual(
            pipe_proc,
            eng.last_frame.model_dump(),
            hint_matrix,
            eng.bay_numbers,
            global_size=[GLOBAL_W, GLOBAL_H],
            capture_global=True,
            overlays=overlays,
        )
        assert final_global is not None
        hold_img = _composite_frame(
            final_global,
            final_fpv,
            last_perc,
            planner,
            final_rep,
            sim_time_s=eng.time_s,
            steer_deg=math.degrees(eng.vehicle.steer),
            speed_mps=eng.vehicle.v,
            milestone=final_milestone,
            preset_label=preset_label,
            seed_label=seed_label,
            profile=args.profile,
            fonts=fonts,
            show_final_card=True,
            fps=args.fps,
        )
        hold_bytes = hold_img.tobytes()
        hold_frames = max(1, int(round(args.hold_end_s * args.fps)))
        for _ in range(hold_frames):
            ff_proc.stdin.write(hold_bytes)
            frames_written += 1

        ff_proc.stdin.close()
        ff_rc = ff_proc.wait()
        if ff_rc != 0:
            raise RuntimeError(f"ffmpeg exited with code {ff_rc}")
    finally:
        if pipe_proc.stdin is not None:
            try:
                pipe_proc.stdin.close()
            except OSError:
                pass
        pipe_proc.wait(timeout=10)
        if ff_proc.poll() is None:
            if ff_proc.stdin is not None and not ff_proc.stdin.closed:
                ff_proc.stdin.close()
            ff_proc.wait(timeout=10)

    wall_s = time.monotonic() - t0
    size_mb = out_path.stat().st_size / (1024 * 1024)
    pk = final_rep["parking"]
    task_ok = any(i["id"] == "task_sequence" and i["status"] == "pass" for i in final_rep["checklist"])
    print(
        f"DONE {preset_label} seed={seed_label} profile={args.profile} verdict={final_rep['verdict']} "
        f"T={final_rep['sim_time_s']:.1f}s sectors={final_rep['sectors_visited']}/8 "
        f"ped={final_rep['pedestrian']['status']} t={'Y' if task_ok else 'N'} "
        f"bay={pk['expected_bay']}/{pk['bay_label']}/{pk['actual_park_mode']} "
        f"OBB={pk['obb_inside_pct']:.1f}%{'*' if pk.get('all_corners_in_bay') else ''} "
        f"pr={pk.get('max_protrusion_mm', 0.0):.1f}mm "
        f"OFF=({pk.get('center_offset_x_mm', 0.0):+.1f},{pk.get('center_offset_y_mm', 0.0):+.1f})mm "
        f"HEAD={pk['heading_error_deg']:.1f}° "
        f"v{final_rep['violation_count']}/w{final_rep['warning_count']} "
        f"frames={frames_written} wall={wall_s:.1f}s size={size_mb:.2f}MB out={out_path}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
