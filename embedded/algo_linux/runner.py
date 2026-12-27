"""CLI runner for the Linux + DL algorithm node (SIL or HIL)."""

from __future__ import annotations

import argparse
import time

from embedded.algo_linux.hal_cam import create_camera
from embedded.algo_linux.hal_link import create_link
from embedded.algo_linux.perception import BaselinePerception, VisionPerception
from embedded.algo_linux.planner import AutonomousMissionPlanner, MissionPlanner
from embedded.algo_linux.planner_v3 import VisionV3MissionPlanner
from embedded.algo_linux.proto import MSG_TELEM, ProtoParser, decode_telem, encode_cmd


def main() -> None:
    parser = argparse.ArgumentParser(description="Linux+DL algo node for fog-rescue-sim dual-node SIL/HIL")
    parser.add_argument("--link", default="tcp://127.0.0.1:9100", help="tcp://host:port or serial:///dev/tty...")
    parser.add_argument("--sim-http", default="http://127.0.0.1:8765", help="fog-rescue-sim HTTP base URL")
    parser.add_argument(
        "--camera",
        default="",
        help="camera source: a-tcp://host:port for A-board camera, or an HTTP simulator base URL",
    )
    parser.add_argument("--perception", choices=("vision", "baseline"), default="vision")
    parser.add_argument("--vision-v2", action="store_true", help="Enable vision v2 randomized bay reading")
    parser.add_argument("--vision-v3", action="store_true", help="Enable vision v3 BoshiweiLong C1 closed-loop planner")
    parser.add_argument("--target-bay", choices=("1", "4", "2", "3"), default="4")
    parser.add_argument("--rate-hz", type=float, default=30.0)
    parser.add_argument("--duration-s", type=float, default=0.0, help="0 = run until Ctrl+C")
    parser.add_argument("--no-cam", action="store_true", help="Skip HTTP FPV fetch")
    args = parser.parse_args()

    link = create_link(args.link)
    link.connect()
    cam = None if args.no_cam else create_camera(args.camera or args.sim_http)
    perc_backend = VisionPerception() if args.perception == "vision" else BaselinePerception()
    planner = (
        (
            VisionV3MissionPlanner(target_bay=args.target_bay)
            if args.vision_v3
            else AutonomousMissionPlanner(target_bay=args.target_bay, vision_v2=args.vision_v2)
        )
        if args.perception == "vision"
        else MissionPlanner()
    )
    proto_parser = ProtoParser()

    period_s = 1.0 / max(1.0, args.rate_hz)
    seq = 0
    latest_telem = None
    start_ts = time.monotonic()
    last_log_ts = start_ts

    print(
        f"[algo_linux] Connected to {args.link}, mode={args.perception}, target_bay={args.target_bay}, "
        f"cam={'off' if cam is None else (args.camera or args.sim_http)}, {args.rate_hz:.0f} Hz",
        flush=True,
    )
    try:
        while True:
            t0 = time.monotonic()
            if args.duration_s > 0 and (t0 - start_ts) >= args.duration_s:
                break

            raw = link.read_nonblock(1024)
            if raw:
                for mtype, mseq, payload in proto_parser.feed(raw):
                    if mtype == MSG_TELEM:
                        t_msg = decode_telem(payload, mseq)
                        if t_msg is not None:
                            latest_telem = t_msg
                            planner.on_telem(t_msg)

            jpeg = cam.read_jpeg() if cam is not None else None
            if hasattr(perc_backend, "scan_hint_board"):
                st = getattr(planner, "state", "")
                perc_backend.scan_hint_board = st == "OUTER_LOOP_POST_FOG" or (
                    st in ("APPROACH_CROSSWALK", "OUTER_LOOP_PRE_FOG", "INNER_LOWER_AND_AB") and (seq % 3 == 0)
                )
            perc = perc_backend.infer(jpeg, latest_telem)
            cmd = planner.compute(perc, latest_telem, dt_s=period_s, fps_x10=int(args.rate_hz * 10))
            link.write_all(encode_cmd(cmd, seq))
            seq = (seq + 1) & 0xFFFF

            if t0 - last_log_ts >= 0.8:
                last_log_ts = t0
                print(
                    f"[algo_linux] st={planner.state} yaw={planner.yaw_deg:6.1f} d={planner.dist_m:4.2f}m "
                    f"fog={int(perc.in_fog)}({perc.fog_score:.2f}) ped={int(perc.ped_detected)} "
                    f"le={perc.lane_error:+.2f} tof={perc.tof_min_m:.2f}m "
                    f"cmd=({cmd.target_v_mps:.2f},{cmd.target_steer_rad:+.2f}) rx={proto_parser.rx_ok}",
                    flush=True,
                )

            dt = time.monotonic() - t0
            if dt < period_s:
                time.sleep(period_s - dt)
    except KeyboardInterrupt:
        pass
    finally:
        if cam is not None:
            cam.close()
        link.close()
        print("[algo_linux] Shutdown cleanly.", flush=True)


if __name__ == "__main__":
    main()
