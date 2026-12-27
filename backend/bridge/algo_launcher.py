"""Managed in-backend dual-node launcher for 1-click UI execution of `algo_v1_vision` / `algo_v2_vision` / `algo_v3_vision`.

Spawns the real compiled C `ctrl_rtos_sim` subprocess talking UDP to fog-rescue-sim
and runs the exact `embedded/algo_linux` VisionPerception + AutonomousMissionPlanner
loop on a background thread (strictly ZERO ground-truth pose).
"""

from __future__ import annotations

from dataclasses import replace
import math
import os
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import TYPE_CHECKING, Any

from embedded.algo_linux.hal_link import TcpLinkHAL
from embedded.algo_linux.perception import PerceptionResult, VisionPerception, _tof_sectors
from embedded.algo_linux.planner import AutonomousMissionPlanner
from embedded.algo_linux.planner_v3 import VisionV3MissionPlanner
from embedded.algo_linux.proto import MSG_TELEM, CmdMsg, ProtoParser, decode_telem, encode_cmd

if TYPE_CHECKING:
    from backend.bridge.hil_bridge import FpvFrameBroker
    from backend.core.engine import SimulationEngine

ROOT_DIR = Path(__file__).resolve().parent.parent.parent
CTRL_BIN = ROOT_DIR / "embedded" / "ctrl_rtos" / "build" / "ctrl_rtos_sim"


def _find_ctrl_bin() -> Path | None:
    build_dir = ROOT_DIR / "embedded" / "ctrl_rtos" / "build"
    candidates = (
        build_dir / "ctrl_rtos_sim.exe",
        build_dir / "Release" / "ctrl_rtos_sim.exe",
        build_dir / "ctrl_rtos_sim",
    )
    for cand in candidates:
        if cand.is_file():
            return cand
    return None

STAGE_LABELS_CN: dict[str, str] = {
    "APPROACH_CROSSWALK": "接近斑马线",
    "YIELD_PEDESTRIAN": "礼让行人",
    "OUTER_LOOP_PRE_FOG": "外圈进雾前",
    "FOG_TOF_SLALOM": "雾区动态避障",
    "OUTER_LOOP_POST_FOG": "外圈底直道",
    "QR_WAIT": "提示板等待",
    "ENTER_INNER_BRANCH": "转入内环",
    "INNER_LOWER_AND_AB": "内环与侧停道",
    "SIDE_STOP": "侧停位停靠",
    "PARKING_CORRIDOR": "车位识别通道",
    "TURN_INTO_BAY": "入库机动",
    "PARKED_DWELL": "入库停靠",
}

STAGE_PROGRESS_PCT: dict[str, float] = {
    "APPROACH_CROSSWALK": 5.0,
    "YIELD_PEDESTRIAN": 10.0,
    "OUTER_LOOP_PRE_FOG": 18.0,
    "FOG_TOF_SLALOM": 32.0,
    "OUTER_LOOP_POST_FOG": 50.0,
    "QR_WAIT": 60.0,
    "ENTER_INNER_BRANCH": 68.0,
    "INNER_LOWER_AND_AB": 76.0,
    "SIDE_STOP": 80.0,
    "PARKING_CORRIDOR": 86.0,
    "TURN_INTO_BAY": 94.0,
    "PARKED_DWELL": 100.0,
}


def _format_stage_status(label: str, planner: AutonomousMissionPlanner) -> str:
    st = planner.state
    if st == "TURN_INTO_BAY":
        mode_cn = "倒车" if planner.park_mode == "reverse" else "正向"
        return f"{label} · {mode_cn}入 {planner.target_bay} 号位"
    if st == "PARKED_DWELL":
        return f"{label} · 已入 {planner.target_bay} 号位"
    if st == "SIDE_STOP" and planner._side_stop_target:
        return f"{label} · 侧停 {planner._side_stop_target}"
    stage_cn = STAGE_LABELS_CN.get(st, st)
    return f"{label} · {stage_cn}"


def _pick_free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


class ManagedDualNodeRunner:
    """Lifecycle wrapper around ctrl_rtos_sim subprocess + algo_linux worker thread."""

    def __init__(
        self,
        engine: SimulationEngine,
        fpv_broker: FpvFrameBroker,
        sim_udp_port: int,
        rate_hz: float = 50.0,
        camera_port: int | None = None,
        agent_id: str = "algo_v1_vision",
    ) -> None:
        self.agent_id = agent_id
        self.vision_v3 = agent_id == "algo_v3_vision"
        self.vision_v2 = agent_id == "algo_v2_vision"
        self.label = "视觉v3" if self.vision_v3 else ("视觉v2" if self.vision_v2 else "视觉v1")
        self.engine = engine
        self.fpv_broker = fpv_broker
        self.sim_udp_port = sim_udp_port
        self.rate_hz = rate_hz
        self.camera_port = camera_port

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._reset_evt = threading.Event()
        self._target_bay = str(engine.target_bay)
        self._thread: threading.Thread | None = None
        self._proc: subprocess.Popen[bytes] | None = None
        self._tcp_port: int | None = None
        self._debug_snapshot: dict[str, Any] = {
            "active": False,
            "agent_id": self.agent_id,
        }

    def debug_snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._debug_snapshot)

    @property
    def is_running(self) -> bool:
        return (
            self._thread is not None
            and self._thread.is_alive()
            and self._proc is not None
            and self._proc.poll() is None
        )

    def start(self) -> None:
        if self.is_running:
            return
        ctrl_bin = _find_ctrl_bin()
        if ctrl_bin is None:
            self.engine.algo_v1_status = f"{self.label} · 缺少 ctrl_rtos_sim 二进制"
            return

        self._stop_evt.clear()
        self._reset_evt.clear()
        with self._lock:
            self._target_bay = str(self.engine.target_bay)

        self._tcp_port = _pick_free_tcp_port()
        popen_kwargs: dict[str, Any] = {
            "stdout": subprocess.DEVNULL,
            "stderr": subprocess.DEVNULL,
        }
        if os.name == "nt":
            popen_kwargs["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0x08000000)
        self._proc = subprocess.Popen(
            [
                str(ctrl_bin),
                "--sim-host",
                "127.0.0.1",
                "--sim-port",
                str(self.sim_udp_port),
                "--link",
                f"tcp://127.0.0.1:{self._tcp_port}",
            ],
            **popen_kwargs,
        )
        self._thread = threading.Thread(target=self._worker_loop, name="algo_v1_worker", daemon=True)
        self._thread.start()
        self.engine.algo_v1_status = f"{self.label} · 已连接双端 · 待机"

    def reset(self, target_bay: str | None = None) -> None:
        with self._lock:
            if target_bay is not None:
                self._target_bay = str(target_bay)
            self._reset_evt.set()
        self.engine.algo_v1_status = f"{self.label} · 已复位 · 待机"

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=2.5)
            self._thread = None
        if self._proc is not None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                try:
                    self._proc.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    pass
            self._proc = None
        self._tcp_port = None
        with self._lock:
            self._debug_snapshot = {"active": False, "agent_id": self.agent_id}

    def _worker_loop(self) -> None:
        assert self._tcp_port is not None
        link = TcpLinkHAL("127.0.0.1", self._tcp_port)
        deadline = time.monotonic() + 3.0
        connected = False
        while not self._stop_evt.is_set() and time.monotonic() < deadline:
            try:
                link.connect()
                connected = True
                break
            except OSError:
                time.sleep(0.05)

        if not connected:
            self.engine.algo_v1_status = f"{self.label} · 连接控制节点超时"
            return

        perc_backend = VisionPerception()
        with self._lock:
            planner: AutonomousMissionPlanner | VisionV3MissionPlanner = (
                VisionV3MissionPlanner(target_bay=self._target_bay)
                if self.vision_v3
                else AutonomousMissionPlanner(target_bay=self._target_bay, vision_v2=self.vision_v2)
            )
        parser = ProtoParser()
        latest_telem = None
        last_jpeg: bytes | None = None
        last_perc: PerceptionResult | None = None
        last_scan_hint = False
        seq = 0
        period_s = 1.0 / max(1.0, self.rate_hz)
        try:
            while not self._stop_evt.is_set():
                t0 = time.monotonic()

                if self._reset_evt.is_set():
                    with self._lock:
                        self._reset_evt.clear()
                        planner = (
                            VisionV3MissionPlanner(target_bay=self._target_bay)
                            if self.vision_v3
                            else AutonomousMissionPlanner(target_bay=self._target_bay, vision_v2=self.vision_v2)
                        )
                    latest_telem = None
                    last_jpeg = None
                    last_perc = None
                    last_scan_hint = False

                for _ in range(8):
                    raw = link.read_nonblock(1024)
                    if not raw:
                        break
                    for mtype, mseq, payload in parser.feed(raw):
                        if mtype == MSG_TELEM:
                            tm = decode_telem(payload, mseq)
                            if tm is not None:
                                latest_telem = tm
                                if self.engine.running:
                                    planner.on_telem(tm)

                # Built-in vision reads the newest delivered frame directly from the broker:
                # going through the A-board TCP stream added queueing latency and made the
                # closed-loop planner see stale road images. External nodes still use the TCP camera.
                jpeg = self.fpv_broker.get_latest_delayed()
                st = planner.state
                scan_hint = st == "OUTER_LOOP_POST_FOG" or (
                    st in ("APPROACH_CROSSWALK", "OUTER_LOOP_PRE_FOG", "INNER_LOWER_AND_AB") and (seq % 3 == 0)
                )
                if jpeg is not last_jpeg or last_perc is None or (scan_hint and not last_scan_hint):
                    perc_backend.scan_hint_board = scan_hint
                    perc = perc_backend.infer(jpeg, latest_telem)
                    last_jpeg = jpeg
                    last_perc = perc
                    last_scan_hint = scan_hint
                else:
                    tof_min, tof_l, tof_c, tof_r = _tof_sectors(latest_telem)
                    perc = replace(
                        last_perc,
                        tof_min_m=tof_min,
                        tof_left_m=tof_l,
                        tof_center_m=tof_c,
                        tof_right_m=tof_r,
                    )

                if self.engine.running:
                    cmd = planner.compute(
                        perc, latest_telem, dt_s=period_s, fps_x10=int(self.rate_hz * 10)
                    )
                    self.engine.algo_v1_status = _format_stage_status(self.label, planner)
                    self.engine.demo_progress_pct = STAGE_PROGRESS_PCT.get(planner.state, self.engine.demo_progress_pct)
                else:
                    cmd = CmdMsg(target_v_mps=0.0, target_steer_rad=0.0, algo_fps_x10=int(self.rate_hz * 10))
                    cam_ok = "OK" if perc.has_frame else "等待"
                    self.engine.algo_v1_status = f"{self.label} · 待机 ({cam_ok})"

                snap: dict[str, Any] = {
                    "active": True,
                    "agent_id": self.agent_id,
                    "state": planner.state,
                    "stage_cn": STAGE_LABELS_CN.get(planner.state, planner.state),
                    "yaw_deg": round(planner.yaw_deg, 1),
                    "dist_m": round(planner.dist_m, 3),
                    "v_cmd": round(cmd.target_v_mps, 3),
                    "steer_cmd_deg": round(math.degrees(cmd.target_steer_rad), 1),
                    "target_bay": planner.target_bay,
                    "park_mode": planner.park_mode,
                    "hint_applied": bool(planner.hint_applied),
                    "seen_digits": list(getattr(planner, "_v2_seen_digits", [])),
                    "decoded_boards_log": list(planner.decoded_boards_log),
                    "fog_lat_m": round(getattr(planner, "_fog_lat_m", 0.0), 4),
                    "fog_lat_target_m": round(getattr(planner, "_fog_lat_target_m", 0.0), 4),
                    "has_frame": bool(perc.has_frame),
                    "lane_valid": bool(perc.lane_valid),
                    "lane_error": round(perc.lane_error, 4),
                    "near_valid": bool(perc.near_valid),
                    "near_left_edge": round(perc.near_left_edge, 3),
                    "near_right_edge": round(perc.near_right_edge, 3),
                    "mid_valid": bool(perc.mid_valid),
                    "mid_lane_error": round(perc.mid_lane_error, 4),
                    "far_valid": bool(perc.far_valid),
                    "far_left_edge": round(perc.far_left_edge, 3),
                    "far_right_edge": round(perc.far_right_edge, 3),
                    "curvature_preview": round(perc.curvature_preview, 4),
                    "in_fog": bool(perc.in_fog),
                    "fog_score": round(perc.fog_score, 3),
                    "ped_detected": bool(perc.ped_detected),
                    "ped_orange_ratio": round(perc.ped_orange_ratio, 4),
                    "ped_cx": round(perc.ped_cx, 3),
                    "crosswalk_detected": bool(perc.crosswalk_detected),
                    "red_sign_seen": bool(perc.red_sign_seen),
                    "bay_sign_right": bool(perc.bay_sign_right),
                    "bay_sign_rx": round(perc.bay_sign_rx, 3),
                    "bay_digit": int(perc.bay_digit),
                    "bay_digit_score": round(perc.bay_digit_score, 3),
                    "bay_sign_width": round(perc.bay_sign_width, 3),
                    "hint_detected": bool(perc.hint_detected),
                    "hint_decoded": bool(perc.hint_decoded),
                    "hint_board_id": int(perc.hint_board_id),
                    "hint_park_mode": str(perc.hint_park_mode),
                    "tof_min_m": round(perc.tof_min_m, 3),
                    "tof_left_m": round(perc.tof_left_m, 3),
                    "tof_center_m": round(perc.tof_center_m, 3),
                    "tof_right_m": round(perc.tof_right_m, 3),
                }
                with self._lock:
                    self._debug_snapshot = snap

                link.write_all(encode_cmd(cmd, seq))
                seq = (seq + 1) & 0xFFFF

                dt = time.monotonic() - t0
                if dt < period_s:
                    time.sleep(period_s - dt)
        except OSError:
            self.engine.algo_v1_status = f"{self.label} · 相机连接失败"
        finally:
            link.close()
