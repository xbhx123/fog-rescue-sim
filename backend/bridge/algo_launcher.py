"""Managed in-backend dual-node launcher for 1-click UI execution of `algo_v1_vision`.

Spawns the real compiled C `ctrl_rtos_sim` subprocess talking UDP to fog-rescue-sim
and runs the exact `embedded/algo_linux` VisionPerception + AutonomousMissionPlanner
loop on a background thread (strictly ZERO ground-truth pose).
"""

from __future__ import annotations

import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import TYPE_CHECKING

from embedded.algo_linux.hal_link import TcpLinkHAL
from embedded.algo_linux.perception import VisionPerception
from embedded.algo_linux.planner import AutonomousMissionPlanner
from embedded.algo_linux.proto import MSG_TELEM, CmdMsg, ProtoParser, decode_telem, encode_cmd

if TYPE_CHECKING:
    from backend.bridge.hil_bridge import FpvFrameBroker
    from backend.core.engine import SimulationEngine

ROOT_DIR = Path(__file__).resolve().parent.parent.parent
CTRL_BIN = ROOT_DIR / "embedded" / "ctrl_rtos" / "build" / "ctrl_rtos_sim"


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
        rate_hz: float = 30.0,
    ) -> None:
        self.engine = engine
        self.fpv_broker = fpv_broker
        self.sim_udp_port = sim_udp_port
        self.rate_hz = rate_hz

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._reset_evt = threading.Event()
        self._target_bay = str(engine.target_bay)
        self._thread: threading.Thread | None = None
        self._proc: subprocess.Popen[bytes] | None = None
        self._tcp_port: int | None = None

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
        if not CTRL_BIN.exists():
            self.engine.algo_v1_status = "视觉v1 · 缺少 ctrl_rtos_sim 二进制"
            return

        self._stop_evt.clear()
        self._reset_evt.clear()
        with self._lock:
            self._target_bay = str(self.engine.target_bay)

        self._tcp_port = _pick_free_tcp_port()
        self._proc = subprocess.Popen(
            [
                str(CTRL_BIN),
                "--sim-host",
                "127.0.0.1",
                "--sim-port",
                str(self.sim_udp_port),
                "--link",
                f"tcp://127.0.0.1:{self._tcp_port}",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        self._thread = threading.Thread(target=self._worker_loop, name="algo_v1_worker", daemon=True)
        self._thread.start()
        self.engine.algo_v1_status = "视觉v1 · 已连接双端 · 待机"

    def reset(self, target_bay: str | None = None) -> None:
        with self._lock:
            if target_bay is not None:
                self._target_bay = str(target_bay)
            self._reset_evt.set()
        self.engine.algo_v1_status = "视觉v1 · 已复位 · 待机"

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
            self.engine.algo_v1_status = "视觉v1 · 连接控制节点超时"
            return

        perc_backend = VisionPerception()
        with self._lock:
            planner = AutonomousMissionPlanner(target_bay=self._target_bay)
        parser = ProtoParser()
        latest_telem = None
        seq = 0
        period_s = 1.0 / max(1.0, self.rate_hz)

        try:
            while not self._stop_evt.is_set():
                t0 = time.monotonic()

                if self._reset_evt.is_set():
                    with self._lock:
                        self._reset_evt.clear()
                        planner = AutonomousMissionPlanner(target_bay=self._target_bay)
                    latest_telem = None

                raw = link.read_nonblock(1024)
                if raw:
                    for mtype, mseq, payload in parser.feed(raw):
                        if mtype == MSG_TELEM:
                            tm = decode_telem(payload, mseq)
                            if tm is not None:
                                latest_telem = tm
                                if self.engine.running:
                                    planner.on_telem(tm)

                jpeg = self.fpv_broker.get_latest_delayed()
                perc = perc_backend.infer(jpeg, latest_telem)

                if self.engine.running:
                    cmd = planner.compute(
                        perc, latest_telem, dt_s=period_s, fps_x10=int(self.rate_hz * 10)
                    )
                    self.engine.algo_v1_status = (
                        f"视觉v1 · {planner.state} "
                        f"(yaw {planner.yaw_deg:+.0f}° · le {perc.lane_error:+.2f})"
                    )
                else:
                    cmd = CmdMsg(target_v_mps=0.0, target_steer_rad=0.0, algo_fps_x10=int(self.rate_hz * 10))
                    self.engine.algo_v1_status = (
                        f"视觉v1 · 待机 ({planner.state} · cam {'OK' if perc.has_frame else '等待'})"
                    )

                link.write_all(encode_cmd(cmd, seq))
                seq = (seq + 1) & 0xFFFF

                dt = time.monotonic() - t0
                if dt < period_s:
                    time.sleep(period_s - dt)
        finally:
            link.close()
