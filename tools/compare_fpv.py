#!/usr/bin/env python3
"""Side-by-side FPV perception regression: legacy WebGL frontend vs Rust wgpu renderer.

Prerequisites (dev-only):
  1. backend on --backend (default http://127.0.0.1:8765)
  2. Vite dev server for legacy frontend on 5173
  3. Chromium with remote debugging on --cdp (default http://127.0.0.1:9222) opened at Vite URL

The script drives the legacy page via CDP, pauses the demo at selected steps, captures the
WebGL FPV canvas and the matching VehicleStateFrame, re-renders the same frames through
`desktop/examples/render_frames.rs`, composites the fog overlay the same way both upload
paths do, and diffs the vision-perception outputs.
"""

from __future__ import annotations

import argparse
import base64
import io
import json
import subprocess
import time
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image
from websockets.sync.client import connect

from embedded.algo_linux.perception import VisionPerception

ROOT = Path(__file__).resolve().parent.parent


def cdp_call(ws, request_id: int, method: str, params: dict | None = None) -> dict:
    ws.send(json.dumps({"id": request_id, "method": method, "params": params or {}}))
    while True:
        msg = json.loads(ws.recv(timeout=15))
        if msg.get("id") == request_id:
            return msg


def composite_fog(jpeg: bytes, opacity: float) -> bytes:
    if opacity <= 0.005:
        return jpeg
    img = Image.open(io.BytesIO(jpeg)).convert("RGBA")
    overlay = Image.new("RGBA", img.size, (241, 246, 250, int(opacity * 255)))
    out = Image.alpha_composite(img, overlay).convert("RGB")
    buf = io.BytesIO()
    out.save(buf, format="JPEG", quality=92)
    return buf.getvalue()


def decode_data_url(url: str) -> bytes:
    _, b64 = url.split(",", 1)
    return base64.b64decode(b64)


def capture_web_steps(backend: str, cdp: str, steps: list[int], out: Path, agent: str) -> list[dict]:
    pages = json.load(urllib.request.urlopen(f"{cdp}/json"))
    page = next(p for p in pages if p.get("type") == "page" and "5173" in p.get("url", ""))
    cdp_ws = connect(page["webSocketDebuggerUrl"], max_size=None)
    req = 0
    records: list[dict] = []
    with connect(backend.replace("http", "ws") + "/ws/sim") as ws:
        def recv_until(predicate, timeout=30.0):
            end = time.time() + timeout
            last = None
            while time.time() < end:
                try:
                    last = json.loads(ws.recv(timeout=0.5))
                except TimeoutError:
                    continue
                if predicate(last):
                    return last
            raise TimeoutError(f"condition not met, last={last}")

        ws.send(json.dumps({"cmd": "select_agent", "agent_id": agent}))
        recv_until(lambda f: f.get("agent_id") == agent)
        ws.send(json.dumps({"cmd": "set_target_bay", "target_bay": "4"}))
        recv_until(lambda f: f.get("target_bay") == "4")
        ws.send(json.dumps({"cmd": "reset"}))
        recv_until(lambda f: f.get("step", 1) == 0 and not f.get("running"))

        for target in steps:
            if target == 0:
                frame = recv_until(lambda f: f.get("step", 0) == 0, timeout=3)
            else:
                ws.send(json.dumps({"cmd": "play"}))
                recv_until(lambda f: f.get("running") and f.get("step", 0) >= target, timeout=max(35.0, target / 20))
                ws.send(json.dumps({"cmd": "pause"}))
                frame = recv_until(lambda f: not f.get("running") and f.get("step", 0) >= target, timeout=5)
            time.sleep(0.25)  # let the WebGL render loop draw this paused frame
            req += 1
            result = cdp_call(
                cdp_ws,
                req,
                "Runtime.evaluate",
                {
                    "expression": """(() => {
                        const c = document.getElementById('fpvCanvas');
                        const o = document.getElementById('fogOverlay');
                        return {img: c.toDataURL('image/jpeg', 0.92), op: parseFloat(getComputedStyle(o).opacity || '0')};
                    })()""",
                    "returnByValue": True,
                },
            )
            value = result["result"]["result"]["value"]
            step = frame["step"]
            raw = decode_data_url(value["img"])
            (out / f"web_raw_{step}.jpg").write_bytes(raw)
            (out / f"web_{step}.jpg").write_bytes(composite_fog(raw, float(value["op"])))
            records.append({"step": step, "frame": frame, "overlay_opacity": float(value["op"])})
            print(f"captured web step={step} op={value['op']:.3f} stage={frame.get('demo_stage')}")
            if frame.get("dwell_status") == "completed":
                break
        ws.send(json.dumps({"cmd": "reset"}))
        recv_until(lambda f: f.get("step", 1) == 0 and not f.get("running"), timeout=3)
    cdp_ws.close()
    return records


def rust_render(records: list[dict], out: Path) -> None:
    jsonl = out / "frames.jsonl"
    jsonl.write_text("\n".join(json.dumps({"step": r["step"], "frame": r["frame"]}) for r in records))
    subprocess.run(
        [
            "cargo", "run", "-q", "--manifest-path", str(ROOT / "desktop/Cargo.toml"),
            "--example", "render_frames", "--", str(jsonl), str(out),
        ],
        check=True,
        cwd=ROOT,
    )


def metrics(jpeg: bytes, vp: VisionPerception) -> dict:
    p = vp.infer(jpeg, None)
    return {
        "lane_valid": p.lane_valid,
        "lane_error": round(p.lane_error, 3),
        "width": round(p.road_width_norm, 3),
        "near/mid/far": f"{int(p.near_valid)}{int(p.mid_valid)}{int(p.far_valid)}",
        "curv": round(p.curvature_preview, 3),
        "in_fog": p.in_fog,
        "fog": round(p.fog_score, 3),
        "ped": p.ped_detected,
        "ped_cx": round(p.ped_cx, 3),
        "crosswalk": p.crosswalk_detected,
        "red": p.red_sign_seen,
        "bay_r": p.bay_sign_right,
        "right_open": p.right_open,
        "left_open": p.left_open,
        "label": p.detected_label,
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="http://127.0.0.1:8765")
    ap.add_argument("--cdp", default="http://127.0.0.1:9222")
    ap.add_argument("--out", default="/tmp/fpv_compare")
    ap.add_argument("--steps", default="0,80,160,240,320,420,520,650,800,950,1100,1250")
    ap.add_argument("--agent", default="demo_autopilot")
    ap.add_argument("--skip-capture", action="store_true", help="reuse frames.jsonl and web_*.jpg")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    steps = [int(s) for s in args.steps.split(",") if s.strip()]

    if args.skip_capture:
        records = [json.loads(line) for line in (out / "frames.jsonl").read_text().splitlines() if line.strip()]
    else:
        records = capture_web_steps(args.backend, args.cdp, steps, out, args.agent)
        (out / "frames.jsonl").write_text("\n".join(json.dumps({"step": r["step"], "frame": r["frame"]}) for r in records))

    rust_render(records, out)
    vp = VisionPerception()
    keys = ["lane_valid", "lane_error", "width", "near/mid/far", "curv", "in_fog", "fog", "ped", "ped_cx", "crosswalk", "red", "bay_r", "right_open", "left_open", "label"]
    summary = []
    for r in records:
        step = r["step"]
        web = (out / f"web_{step}.jpg").read_bytes()
        rust = (out / f"rust_{step}.jpg").read_bytes()
        # Rust raw texture has no overlay; composite the same DOM opacity the legacy path used.
        frame = r["frame"]
        opacity = r.get("overlay_opacity")
        if opacity is None:
            opacity = min(0.58, frame.get("fog_alpha", 0.0) * 0.60) if frame.get("fog_enabled") else 0.0
        (out / f"rust_{step}.jpg").write_bytes(composite_fog(rust, opacity))
        mw, mr = metrics(web, vp), metrics((out / f"rust_{step}.jpg").read_bytes(), vp)
        diffs = {k: (mw[k], mr[k]) for k in keys if mw[k] != mr[k]}
        summary.append({"step": step, "stage": r["frame"].get("demo_stage"), "web": mw, "rust": mr, "diffs": diffs})
        print(f"\n=== step {step} | {r['frame'].get('demo_stage')} ===")
        print("web :", mw)
        print("rust:", mr)
        print("diff:", diffs)
    (out / "perception_diff.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
