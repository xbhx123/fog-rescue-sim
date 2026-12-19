"""CLI runner for the Linux + DL algorithm node (SIL or HIL)."""

from __future__ import annotations

import argparse
import time

from embedded.algo_linux.hal_cam import SimCameraHAL
from embedded.algo_linux.hal_link import create_link
from embedded.algo_linux.perception import BaselinePerception
from embedded.algo_linux.planner import MissionPlanner
from embedded.algo_linux.proto import MSG_TELEM, ProtoParser, decode_telem, encode_cmd


def main() -> None:
    parser = argparse.ArgumentParser(description="Linux+DL algo node for fog-rescue-sim dual-node SIL/HIL")
    parser.add_argument("--link", default="tcp://127.0.0.1:9100", help="tcp://host:port or serial:///dev/tty...")
    parser.add_argument("--sim-http", default="http://127.0.0.1:8765", help="fog-rescue-sim HTTP base URL")
    parser.add_argument("--rate-hz", type=float, default=30.0)
    parser.add_argument("--duration-s", type=float, default=0.0, help="0 = run until Ctrl+C")
    parser.add_argument("--no-cam", action="store_true", help="Skip HTTP FPV fetch")
    args = parser.parse_args()

    link = create_link(args.link)
    link.connect()
    cam = None if args.no_cam else SimCameraHAL(args.sim_http)
    perc_backend = BaselinePerception()
    planner = MissionPlanner()
    proto_parser = ProtoParser()

    period_s = 1.0 / max(1.0, args.rate_hz)
    seq = 0
    latest_telem = None
    start_ts = time.monotonic()
    last_log_ts = start_ts

    print(f"[algo_linux] Connected to {args.link}, cam={'off' if cam is None else args.sim_http}, {args.rate_hz:.0f} Hz")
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

            jpeg = cam.read_jpeg() if cam is not None else None
            perc = perc_backend.infer(jpeg, latest_telem)
            cmd = planner.compute(perc, latest_telem, fps_x10=int(args.rate_hz * 10))
            link.write_all(encode_cmd(cmd, seq))
            seq = (seq + 1) & 0xFFFF

            if t0 - last_log_ts >= 1.0:
                last_log_ts = t0
                print(
                    f"[algo_linux] rx={proto_parser.rx_ok} bad_crc={proto_parser.rx_bad_crc} "
                    f"tof_min={perc.tof_min_m:.2f}m cam={perc.frame_bytes}B "
                    f"cmd=({cmd.target_v_mps:.2f} m/s, {cmd.target_steer_rad:.2f} rad)"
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
        print("[algo_linux] Shutdown cleanly.")


if __name__ == "__main__":
    main()
