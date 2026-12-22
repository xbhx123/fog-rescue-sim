"""FRS-1 white-board decoding from a synthetic FPV frame (no ground-truth shortcut)."""

from __future__ import annotations

import io

from PIL import Image, ImageDraw

from backend.tasks.models import PRESETS, plan_to_matrix
from embedded.algo_linux.hint_board import decode_hint_board


def _render_board_jpeg(preset: str, rect=(300, 180, 444, 348)) -> bytes:
    plan = PRESETS[preset]
    im = Image.new("RGB", (720, 540), (18, 26, 42))
    d = ImageDraw.Draw(im)
    d.rectangle([0, 380, 720, 540], fill=(40, 100, 230))
    x0, y0, x1, y1 = rect
    w, h = x1 - x0, y1 - y0
    d.rectangle([x0, y0, x1, y1], fill=(255, 255, 255))
    matrix = plan_to_matrix(plan)
    for r, row in enumerate(matrix):
        for c, bit in enumerate(row):
            if not bit:
                continue
            tx = (44 + c * 8) / 256.0
            ty = (40 + r * 8) / 256.0
            tw = 8 / 256.0
            d.rectangle(
                [x0 + tx * w, y0 + ty * h, x0 + (tx + tw) * w, y0 + (ty + tw) * h],
                fill=(15, 23, 42),
            )
    d.rounded_rectangle(
        [x0 + 28 / 256 * w, y0 + 232 / 256 * h, x0 + 228 / 256 * w, y0 + 244 / 256 * h],
        radius=2,
        fill=(220, 38, 38),
    )
    buf = io.BytesIO()
    im.save(buf, format="JPEG", quality=92)
    return buf.getvalue()


def test_decode_hint_board_all_presets_and_park_mode() -> None:
    for preset, plan in PRESETS.items():
        res = decode_hint_board(_render_board_jpeg(preset))
        assert res.detected and res.decoded, preset
        assert res.board_id == plan.board_id
        assert res.park_mode == plan.park_mode
        assert [s["action"] for s in res.steps] == [s.action for s in plan.steps]
        assert res.steps[-1]["target"] == plan.steps[-1].target


def test_decode_hint_board_rejects_blank_board() -> None:
    im = Image.new("RGB", (720, 540), (18, 26, 42))
    d = ImageDraw.Draw(im)
    d.rectangle([300, 180, 444, 348], fill=(255, 255, 255))
    buf = io.BytesIO()
    im.save(buf, format="JPEG")
    res = decode_hint_board(buf.getvalue())
    assert res.decoded is False


def test_vision_perception_decodes_hint_and_planner_applies_task() -> None:
    from embedded.algo_linux.perception import PerceptionResult, VisionPerception
    from embedded.algo_linux.planner import AutonomousMissionPlanner
    from embedded.algo_linux.proto import TelemMsg

    jpeg = _render_board_jpeg("wait_final_reverse")
    vp = VisionPerception()
    vp.scan_hint_board = True
    p = vp.infer(jpeg, None)
    assert p.hint_detected and p.hint_decoded
    assert p.hint_board_id == PRESETS["wait_final_reverse"].board_id
    assert p.hint_park_mode == "reverse"
    assert [s["action"] for s in p.hint_steps] == ["wait", "final_bay"]
    assert p.hint_steps[-1]["target"] == "4"

    # Planner consumes the decoded plan and overrides its final parking bay + direction.
    pl = AutonomousMissionPlanner(target_bay="1")
    pl.state = "OUTER_LOOP_POST_FOG"
    pl.yaw_deg = -270.0
    pl.dist_m = 0.0
    pl._post_fog_entry_dist = 0.0
    telem = TelemMsg(tick_ms=0, wheel_v_mps=0.3, steer_rad=0.0, yaw_rate_rad_s=0.0,
                     pitch_deg=0.0, roll_deg=0.0, accel_z_g=1.0, tof_ranges_m=[1.2] * 15, ctrl_flags=0)
    pl.compute(p, telem, dt_s=0.05)
    assert pl.target_bay == "4"
    assert pl.park_mode == "reverse"
    assert pl.hint_applied and pl.hint_plan is not None
    assert "QR#42 reverse" in pl._hint_note
