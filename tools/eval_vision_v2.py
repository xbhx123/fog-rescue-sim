#!/usr/bin/env python3
"""Closed-loop Vision v1/v2 evaluator using real wgpu FPV pixels + authoritative RefereeEngine."""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import struct
import subprocess
import sys
from pathlib import Path
from typing import Any

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from backend.core.engine import SimulationEngine
from backend.tasks import TaskService
from backend.tasks.models import PRESETS, validate_task_plan
from embedded.algo_linux.perception import VisionPerception
from embedded.algo_linux.planner import AutonomousMissionPlanner
from embedded.algo_linux.planner_v3 import VisionV3MissionPlanner
from embedded.algo_linux.proto import TelemMsg

TRACK_PATH = ROOT_DIR / "scenes" / "track_v1.json"
PIPE_BIN = ROOT_DIR / "desktop" / "target" / "debug" / "examples" / "render_fpv_pipe"


def _read_exact(stream, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            raise EOFError(f"render_fpv_pipe closed early ({len(buf)}/{n} bytes)")
        buf.extend(chunk)
    return bytes(buf)


def _render_fpv(proc: subprocess.Popen[bytes], frame_dict: dict[str, Any], hint_matrix: list[list[int]] | None, bay_numbers: list[str]) -> bytes:
    assert proc.stdin is not None and proc.stdout is not None
    req = {
        "frame": frame_dict,
        "hint_matrix": hint_matrix,
        "bay_numbers": bay_numbers,
    }
    proc.stdin.write((json.dumps(req) + "\n").encode("utf-8"))
    proc.stdin.flush()
    (length,) = struct.unpack("<I", _read_exact(proc.stdout, 4))
    return _read_exact(proc.stdout, length)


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
    # Shorthand: "reverse:side_stopA,final_bay4" or "forward:wait1.0,side_stopB,final_bay2"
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


def run_single(
    proc: subprocess.Popen[bytes],
    agent_id: str,
    preset: str,
    fog_seed: int,
    bay_seed: int,
    profile: str,
    max_steps: int,
    render_every: int,
    pipeline: str = "ctrl_slew",
    cmd_delay_steps: int = 2,
    custom_plan_spec: str = "",
    trace_out: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    eng = SimulationEngine(TRACK_PATH, dt_s=0.02, agent_id=agent_id, target_bay="4")
    eng.referee.set_profile(profile)  # type: ignore[arg-type]
    eng.fog_seed_override = fog_seed
    eng.bay_seed_override = bay_seed
    task_service = TaskService(eng.track, preset)
    eng.set_task_provider(task_service.current)
    eng.reset()
    if custom_plan_spec:
        bid, pmode, psteps = _parse_custom_plan(custom_plan_spec)
        task_service.set_custom_plan(validate_task_plan(bid, pmode, psteps))
    else:
        task_service.set_preset(preset)
    eng.running = True

    vision_v3 = agent_id == "algo_v3_vision"
    vision_v2 = agent_id == "algo_v2_vision"
    perc_backend = VisionPerception()
    planner: AutonomousMissionPlanner | VisionV3MissionPlanner = (
        VisionV3MissionPlanner(target_bay="4")
        if vision_v3
        else AutonomousMissionPlanner(target_bay="4", vision_v2=vision_v2)
    )

    cur_task = task_service.current()
    hint_matrix = cur_task.get("matrix")
    sim_dt = eng.dt_s
    ctrl_dt = sim_dt * render_every
    cmd_v = 0.0
    cmd_steer = 0.0
    cmd_queue: deque[tuple[float, float]] = deque([(0.0, 0.0)] * max(0, cmd_delay_steps))
    ctrl_has_cmd = False
    ctrl_v = 0.0
    ctrl_steer = 0.0
    last_perc = None
    max_steer_rad = math.radians(eng.vehicle_params.max_steer_deg)

    for step_idx in range(max_steps):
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

        if step_idx % render_every == 0:
            f_dict = eng.last_frame.model_dump()
            jpeg = _render_fpv(proc, f_dict, hint_matrix, eng.bay_numbers)
            st = planner.state
            perc_backend.scan_hint_board = st == "OUTER_LOOP_POST_FOG" or (
                st in ("APPROACH_CROSSWALK", "OUTER_LOOP_PRE_FOG", "INNER_LOWER_AND_AB")
                and ((step_idx // render_every) % 3 == 0)
            )
            perc = perc_backend.infer(jpeg, telem)
            last_perc = perc
            cmd = planner.compute(perc, telem, dt_s=ctrl_dt, fps_x10=int(round(10.0 / ctrl_dt)))
            cmd_v = cmd.target_v_mps
            cmd_steer = cmd.target_steer_rad
            if trace_out is not None:
                trace_out.append(
                    {
                        "step": eng.step_count,
                        "t": round(eng.time_s, 3),
                        "x": round(eng.vehicle.x, 3),
                        "y": round(eng.vehicle.y, 3),
                        "yaw": round(math.degrees(eng.vehicle.yaw), 1),
                        "v": round(eng.vehicle.v, 3),
                        "state": planner.state,
                        "sub": (
                            getattr(planner, "_kturn_phase", "")
                            if planner.state == "ENTER_INNER_BRANCH"
                            else planner._inner_phase
                            if planner.state == "INNER_LOWER_AND_AB"
                            else planner._side_phase
                            if planner.state == "SIDE_STOP"
                            else planner._turn_bay_phase
                            if planner.state == "TURN_INTO_BAY"
                            else ""
                        ),
                        "pyaw": round(planner.yaw_deg, 1),
                        "pdist": round(planner.dist_m, 3),
                        "cblue": round(perc.center_blue_row, 4),
                        "fog_lat": round(planner._fog_lat_m, 3),
                        "fog_tgt": round(planner._fog_lat_target_m, 3),
                        "lane_v": int(perc.lane_valid),
                        "le": round(perc.lane_error, 3),
                        "nl": round(perc.near_left_edge, 2),
                        "nr": round(perc.near_right_edge, 2),
                        "fog": int(perc.in_fog),
                        "ped": int(perc.ped_detected),
                        "pcx": round(perc.ped_cx, 2),
                        "cw": int(perc.crosswalk_detected),
                        "qr": int(perc.hint_decoded),
                        "dig": perc.bay_digit,
                        "dsc": round(perc.bay_digit_score, 2),
                        "dwd": round(perc.bay_sign_width, 3),
                        "seen": list(planner._v2_seen_digits),
                        "ord": planner._v2_target_order,
                        "tdist": round(planner._v2_turn_dist, 3) if planner._v2_turn_dist is not None else None,
                        "cv": round(cmd_v, 3),
                        "cs": round(math.degrees(cmd_steer), 1),
                        "av": round(ctrl_v, 3) if pipeline == "ctrl_slew" else round(cmd_v, 3),
                        "as": round(math.degrees(ctrl_steer), 1) if pipeline == "ctrl_slew" else round(math.degrees(cmd_steer), 1),
                        "tof": round(perc.tof_min_m, 3),
                        "fclr": round(eng.last_frame.min_obstacle_clearance_m, 3),
                        "pclr": round(eng.last_frame.min_post_clearance_m, 3),
                        "woff": eng.last_frame.wheels_off_road,
                    }
                )

        if pipeline == "ctrl_slew":
            cmd_queue.append((cmd_v, cmd_steer))
            d_v, d_steer = cmd_queue.popleft()
            d_v = max(-0.80, min(2.20, d_v))
            d_steer = max(-max_steer_rad, min(max_steer_rad, d_steer))
            ctrl_has_cmd = True
            tof_list = sensors["tof_ranges_m"]
            min_center = min((float(tof_list[b]) for b in (6, 7, 8) if float(tof_list[b]) > 0.001), default=99.0)
            for _ in range(2):  # 100 Hz ctrl_core.c substeps per 50 Hz sim step
                desired_v = d_v if ctrl_has_cmd else 0.0
                if desired_v > 0.0 and min_center < 0.14:
                    desired_v = 0.0
                ctrl_v = _approachf(ctrl_v, desired_v, 0.05)
                ctrl_steer = _approachf(ctrl_steer, d_steer, 0.077)
                if abs(desired_v) < 1e-4 and abs(ctrl_v) < 0.03:
                    ctrl_v = 0.0
            eng.set_hil_command(ctrl_v, ctrl_steer)
        else:
            eng.set_hil_command(cmd_v, cmd_steer)
        frame = eng.step()
        task_service.tick(frame)
        eng.sync_referee_task(task_service.current())
        if frame.dwell_status == "completed":
            break

    rep = eng.referee.report()
    rep["_planner"] = {
        "state": planner.state,
        "target_bay": planner.target_bay,
        "park_mode": planner.park_mode,
        "hint_applied": planner.hint_applied,
        "seen_digits": list(planner._v2_seen_digits),
        "bay_numbers": list(eng.bay_numbers),
        "target_order": planner._v2_target_order,
        "decoded_boards_log": list(planner.decoded_boards_log),
        "preset": f"custom({custom_plan_spec})" if custom_plan_spec else preset,
        "fog_seed": fog_seed,
        "bay_seed": bay_seed,
        "seed": f"{fog_seed}:{bay_seed}" if fog_seed != bay_seed else str(fog_seed),
        "pipeline": pipeline,
        "task_ledger_done": task_service.ledger.done,
        "task_ledger_elapsed": round(task_service.ledger.step_elapsed_s, 3),
        "final_pose": [round(eng.vehicle.x, 3), round(eng.vehicle.y, 3), round(math.degrees(eng.vehicle.yaw), 1)],
    }
    if last_perc is not None:
        rep["_planner"]["last_lane_valid"] = last_perc.lane_valid
    return rep


def _fmt_row(r: dict[str, Any]) -> str:
    pl = r["_planner"]
    pk = r["parking"]
    col = r["collisions"]
    trk = r["track"]
    ped = r["pedestrian"]
    fog_mm = f"{col['min_fog_clearance_m']*1000:.0f}" if col["min_fog_clearance_m"] < 5 else "--"
    post_mm = f"{col['min_post_clearance_m']*1000:.0f}" if col["min_post_clearance_m"] < 5 else "--"
    bay_s = f"{pk['expected_bay']}/{pk['bay_label'] or '-'}/{pk['actual_park_mode'] or '-'}"
    task_ok = "Y" if any(i["id"] == "task_sequence" and i["status"] == "pass" for i in r["checklist"]) else "N"
    return (
        f"{pl['preset']:<19s} {str(pl['seed']):>10s} {r['verdict']:<20s} "
        f"{r['sim_time_s']:>5.1f}s {r['sectors_visited']}/8 "
        f"{ped['status']:<13s} "
        f"f{col['fog_hits']}/{col['fog_near_misses']}({fog_mm:>3s}) "
        f"p{col['post_hits']}({post_mm:>3s}) "
        f"off{trk['off_road_events']}/{trk['off_road_time_s']:.2f}s "
        f"t={task_ok} {bay_s:<14s} "
        f"{pk['obb_inside_pct']:>5.1f}%{'*' if pk.get('all_corners_in_bay') else ' '} "
        f"pr={pk.get('max_protrusion_mm', 0.0):>4.1f} "
        f"({pk.get('center_offset_x_mm', 0.0):>+5.1f},{pk.get('center_offset_y_mm', 0.0):>+5.1f}) "
        f"{pk['heading_error_deg']:>4.1f}° v{r['violation_count']}/w{r['warning_count']} "
        f"st={pl['state']} seen={pl['seen_digits']} bays={pl['bay_numbers']}"
    )


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--agent",
        default="algo_v2_vision",
        choices=("algo_v1_vision", "algo_v2_vision", "algo_v3_vision"),
    )
    ap.add_argument("--presets", default="all")
    ap.add_argument("--seeds", default="101,202,303", help="comma-separated ints or fog:bay pairs")
    ap.add_argument("--fog-seed", type=int, default=None, help="override fog seed for all runs")
    ap.add_argument("--bay-seed", type=int, default=None, help="override bay seed for all runs")
    ap.add_argument("--custom-plan", default="", help="shorthand reverse:side_stopA,final_bay4 or JSON")
    ap.add_argument("--profile", default="standard", choices=("standard", "strict"))
    ap.add_argument("--pipeline", default="ctrl_slew", choices=("direct", "ctrl_slew"))
    ap.add_argument("--cmd-delay-steps", type=int, default=None, help="50 Hz command transport delay steps")
    ap.add_argument("--max-steps", type=int, default=3200)
    ap.add_argument("--render-every", type=int, default=None, help="sim steps per FPV frame (default 3 for ctrl_slew, 2 for direct)")
    ap.add_argument("--build", action="store_true", help="cargo build render_fpv_pipe first")
    ap.add_argument("--require-clean", action="store_true", help="require verdict=='passed' (0 warnings)")
    ap.add_argument("--dump-trace", default="", help="write JSON trace of runs to path")
    ap.add_argument("--verbose-events", action="store_true")
    args = ap.parse_args()

    render_every = args.render_every if args.render_every is not None else (3 if args.pipeline == "ctrl_slew" else 2)
    cmd_delay_steps = args.cmd_delay_steps if args.cmd_delay_steps is not None else (2 if args.pipeline == "ctrl_slew" else 0)

    if args.build or not PIPE_BIN.is_file():
        subprocess.run(
            ["cargo", "build", "--manifest-path", str(ROOT_DIR / "desktop" / "Cargo.toml"), "--example", "render_fpv_pipe"],
            check=True,
        )

    presets = (
        ["wait_final_forward"]
        if args.custom_plan
        else (list(PRESETS.keys()) if args.presets == "all" else [p.strip() for p in args.presets.split(",") if p.strip()])
    )
    seed_pairs = [_parse_seed_spec(s) for s in args.seeds.split(",") if s.strip()]

    proc = subprocess.Popen(
        [str(PIPE_BIN)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=sys.stderr,
    )
    all_reports: list[dict[str, Any]] = []
    traces: dict[str, list[dict[str, Any]]] = {}
    ok = True
    try:
        print(
            f"# pipeline={args.pipeline} render_every={render_every} cmd_delay_steps={cmd_delay_steps} profile={args.profile}"
        )
        print(
            f"{'PRESET':<19s} {'SEED':>10s} {'VERDICT':<20s} {'TIME':>6s} SEC {'PEDESTRIAN':<13s} "
            f"{'FOG':<11s} {'POST':<8s} {'OFFROAD':<11s} TSK {'BAY(E/A/M)':<14s} {'OBB':>7s} {'PRTR':>7s} {'OFF(X,Y)':>13s} {'HEAD':>5s} V/W"
        )
        for preset in presets:
            for fs, bs in seed_pairs:
                fog_seed = args.fog_seed if args.fog_seed is not None else fs
                bay_seed = args.bay_seed if args.bay_seed is not None else bs
                tr: list[dict[str, Any]] | None = [] if args.dump_trace else None
                rep = run_single(
                    proc,
                    args.agent,
                    preset,
                    fog_seed,
                    bay_seed,
                    args.profile,
                    args.max_steps,
                    render_every,
                    pipeline=args.pipeline,
                    cmd_delay_steps=cmd_delay_steps,
                    custom_plan_spec=args.custom_plan,
                    trace_out=tr,
                )
                all_reports.append(rep)
                if tr is not None:
                    traces[f"{preset}_s{fog_seed}"] = tr
                print(_fmt_row(rep))
                if args.verbose_events or rep["verdict"] not in ("passed", "passed_with_warnings"):
                    for ev in rep["events"]:
                        if ev["severity"] != "info":
                            print(f"   [{ev['sim_time_s']:>5.2f}s {ev['severity']}] {ev['code']}: {ev['message']} pose={ev['pose']}")
                if args.require_clean:
                    if rep["verdict"] != "passed":
                        ok = False
                elif rep["verdict"] not in ("passed", "passed_with_warnings"):
                    ok = False
    finally:
        if proc.stdin:
            proc.stdin.close()
        proc.wait(timeout=5)

    if args.dump_trace:
        Path(args.dump_trace).write_text(json.dumps({"reports": all_reports, "traces": traces}, ensure_ascii=False))
        print(f"trace saved to {args.dump_trace}")

    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
