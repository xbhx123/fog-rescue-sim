"""FRS-1 hint-board plan encoding, parking-direction variable and ordered ledger."""

from __future__ import annotations

from backend.tasks.models import (
    PRESETS,
    STOP_BOX,
    TASK_MATRIX_SIZE,
    TaskLedger,
    TaskPlan,
    TaskService,
    TaskStep,
    payload_bits,
    plan_to_matrix,
)

BAYS = {
    "1": (0.66, 1.26, 0.91, 1.57),
    "4": (0.91, 1.26, 1.16, 1.57),
    "2": (1.16, 1.26, 1.41, 1.57),
    "3": (1.41, 1.26, 1.66, 1.57),
}
SIDE = {"A": (2.37, 0.96, 2.67, 1.20), "B": (2.37, 1.20, 2.67, 1.44)}


def _frame(step: int, t: float, x: float, y: float, v: float = 0.0, dwell: str = "none") -> dict:
    return {"step": step, "time_s": t, "x_m": x, "y_m": y, "v_mps": v, "dwell_status": dwell}


def test_frs1_payload_and_matrix_encode_parking_direction() -> None:
    forward = PRESETS["wait_final_forward"]
    reverse = PRESETS["wait_final_reverse"]
    assert forward.park_mode == "forward" and reverse.park_mode == "reverse"
    bf, br = payload_bits(forward), payload_bits(reverse)
    # magic FR + version 1 + board_id + step-count byte; park_mode is the top bit (bit 32)
    assert bf[:16] == br[:16] == [0, 1, 0, 0, 0, 1, 1, 0, 0, 1, 0, 1, 0, 0, 1, 0]
    assert bf[16:24] == [0, 0, 0, 0, 0, 0, 0, 1]
    assert bf[32] == 0 and br[32] == 1
    m = plan_to_matrix(forward)
    assert len(m) == TASK_MATRIX_SIZE and all(len(row) == TASK_MATRIX_SIZE for row in m)
    # top-left finder pattern ring + centre
    assert m[0][:7] == [1, 1, 1, 1, 1, 1, 1]
    assert m[1][:7] == [1, 0, 0, 0, 0, 0, 1]
    assert m[3][3] == 1
    # different board/mode plans produce different matrices
    assert plan_to_matrix(reverse) != m


def test_ledger_wait_then_final_bay_forward_and_reverse() -> None:
    for preset in ("wait_final_forward", "wait_final_reverse"):
        plan = PRESETS[preset]
        ledger = TaskLedger(BAYS, SIDE, plan=plan)
        cx = 0.5 * (STOP_BOX[0] + STOP_BOX[2])
        cy = 0.5 * (STOP_BOX[1] + STOP_BOX[3])
        t = 0.0
        step = 0
        for _ in range(60):  # 1.2 s in stop box covers WAIT 1.0 s
            ledger.tick(_frame(step, t, cx, cy))
            t += 0.02
            step += 1
        assert ledger.step_index == 1, ledger.status()
        assert ledger.completed[0]["action"] == "wait"
        # Wrong direction mode is still data, ledger verifies the same ordered actions.
        ledger.reset()
        for _ in range(60):
            ledger.tick(_frame(step, t, cx, cy))
            t += 0.02
            step += 1
        bay4 = BAYS["4"]
        bx, by = 0.5 * (bay4[0] + bay4[2]), 0.5 * (bay4[1] + bay4[3])
        for i in range(140):
            ledger.tick(_frame(step, t, bx, by, dwell="completed" if i > 5 else "none"))
            t += 0.02
            step += 1
        assert ledger.done, ledger.status()
        assert [c["action"] for c in ledger.completed] == ["wait", "final_bay"]
        assert ledger.violations == []


def test_ledger_side_stop_and_wrong_bay_violation() -> None:
    plan = TaskPlan(0x35, "forward", [
        TaskStep("wait", duration_s=0.5),
        TaskStep("side_stop", "B", 0.8),
        TaskStep("final_bay", "2"),
    ])
    ledger = TaskLedger(BAYS, SIDE, plan=plan)
    cx = 0.5 * (STOP_BOX[0] + STOP_BOX[2])
    cy = 0.5 * (STOP_BOX[1] + STOP_BOX[3])
    t, step = 0.0, 0
    seq = [(cx, cy, 0.7, "none")] * 40 + [((SIDE["B"][0] + SIDE["B"][2]) / 2, (SIDE["B"][1] + SIDE["B"][3]) / 2, 1.0, "none")] * 50
    for (x, y, dur, dwell) in seq:
        for _ in range(int(dur / 0.02) + 2):
            ledger.tick(_frame(step, t, x, y, dwell=dwell))
            t += 0.02
            step += 1
    assert ledger.step_index == 2
    assert [c["action"] for c in ledger.completed] == ["wait", "side_stop"]
    # Park in bay 4 although final bay 2 is required -> violation and not done.
    bay4 = BAYS["4"]
    for _ in range(140):
        ledger.tick(_frame(step, t, (bay4[0] + bay4[2]) / 2, (bay4[1] + bay4[3]) / 2, dwell="completed"))
        t += 0.02
        step += 1
    assert not ledger.done
    assert any("但任务要求 2 号位" in v for v in ledger.violations)
    # Reset clears transient state and can swap preset (including parking direction).
    service = TaskService({"parking_bays": [], "side_bays": []}, "wait_final_forward")
    service.set_preset("wait_sideA_reverse")
    assert service.ledger.plan is not None and service.ledger.plan.park_mode == "reverse"
    assert service.current()["plan"]["steps"][-1] == {"action": "final_bay", "target": "1", "duration_s": 0.0}
    ledger.reset()
    assert ledger.step_index == 0 and ledger.violations == []


def test_custom_task_validation_persistence_and_decode_roundtrip(tmp_path) -> None:
    import io

    import pytest
    from PIL import Image, ImageDraw

    from backend.tasks.models import describe_plan, validate_task_plan
    from embedded.algo_linux.hint_board import decode_hint_board

    plan = validate_task_plan(
        0x7A,
        "reverse",
        [
            {"action": "wait", "duration_s": 1.5},
            {"action": "side_stop", "target": "a"},
            {"action": "final_bay", "target": "3"},
        ],
    )
    assert plan.board_id == 0x7A
    assert plan.park_mode == "reverse"
    assert plan.steps[1].target == "A"
    assert "等待 1.5s" in describe_plan(plan)
    assert "A 侧停" in describe_plan(plan)
    assert "倒车入 3 号位" in describe_plan(plan)

    # Reject invalid inputs.
    for bad in [
        (300, "forward", [{"action": "wait", "duration_s": 1.0}]),
        (1, "sideways", [{"action": "wait", "duration_s": 1.0}]),
        (1, "forward", []),
        (1, "forward", [{"action": "wait", "duration_s": 1.0}] * 7),
        (1, "forward", [{"action": "wait", "duration_s": 0.7}]),
        (1, "forward", [{"action": "side_stop", "target": "C"}]),
        (1, "forward", [{"action": "final_bay", "target": "9"}]),
        (1, "forward", [{"action": "jump"}]),
    ]:
        with pytest.raises(ValueError):
            validate_task_plan(*bad)

    # Full FRS-1 image decode roundtrip for custom plan.
    im = Image.new("RGB", (720, 540), (18, 26, 42))
    d = ImageDraw.Draw(im)
    x0, y0, x1, y1 = 300, 180, 444, 348
    w, h = x1 - x0, y1 - y0
    d.rectangle([x0, y0, x1, y1], fill=(255, 255, 255))
    matrix = plan_to_matrix(plan)
    for r, row in enumerate(matrix):
        for c, bit in enumerate(row):
            if bit:
                tx, ty, tw = (44 + c * 8) / 256.0, (40 + r * 8) / 256.0, 8 / 256.0
                d.rectangle([x0 + tx * w, y0 + ty * h, x0 + (tx + tw) * w, y0 + (ty + tw) * h], fill=(15, 23, 42))
    d.rounded_rectangle(
        [x0 + 28 / 256 * w, y0 + 232 / 256 * h, x0 + 228 / 256 * w, y0 + 244 / 256 * h],
        radius=2,
        fill=(220, 38, 38),
    )
    buf = io.BytesIO()
    im.save(buf, format="JPEG", quality=92)
    decoded = decode_hint_board(buf.getvalue())
    assert decoded.detected and decoded.decoded
    assert decoded.board_id == 0x7A
    assert decoded.park_mode == "reverse"
    assert [(s["action"], s["target"], s["duration_s"]) for s in decoded.steps] == [
        ("wait", "", 1.5),
        ("side_stop", "A", 0.8),
        ("final_bay", "3", 0.0),
    ]

    # Persistence: save, reload, apply temporary custom, delete custom, protect builtins.
    track = {"parking_bays": [], "side_bays": []}
    svc = TaskService(track, data_dir=tmp_path)
    svc.set_custom_plan(plan, save_name="my_route")
    assert svc.current()["preset"] == "my_route"
    assert svc.current()["builtin"] is False
    assert (tmp_path / "custom_tasks.json").is_file()

    reloaded = TaskService(track, data_dir=tmp_path)
    names = {p["name"]: p["builtin"] for p in reloaded.list_presets()}
    assert names["my_route"] is False
    assert names["wait_final_forward"] is True
    reloaded.set_preset("my_route")
    assert reloaded.current()["plan"]["board_id"] == 0x7A

    reloaded.set_custom_plan(validate_task_plan(0x11, "forward", [{"action": "final_bay", "target": "2"}]))
    assert reloaded.current()["preset"] == "custom"
    assert reloaded.current()["builtin"] is False

    with pytest.raises(ValueError):
        reloaded.set_custom_plan(plan, save_name="wait_final_forward")
    with pytest.raises(ValueError):
        reloaded.delete_custom_preset("wait_final_forward")
    reloaded.set_preset("my_route")
    reloaded.delete_custom_preset("my_route")
    assert reloaded.current()["preset"] == "wait_final_forward"
    assert "my_route" not in reloaded.custom_presets
