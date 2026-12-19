"""Unit and 3-component SIL integration tests for the dual-node HIL bridge."""

from __future__ import annotations

import asyncio
import socket
import subprocess
import time
from pathlib import Path

from backend.bridge.hil_bridge import (
    ACTUATOR_STRUCT,
    SENSOR_STRUCT,
    FpvFrameBroker,
    HilUdpProtocol,
    pack_actuator_pkt,
    pack_sensor_pkt,
    unpack_actuator_pkt,
    unpack_sensor_pkt,
)
from backend.core.engine import SimulationEngine
from embedded.algo_linux.hal_link import TcpLinkHAL
from embedded.algo_linux.proto import (
    CTRL_FLAG_ALGO_LINK_OK,
    CTRL_FLAG_WATCHDOG_ESTOP,
    MSG_TELEM,
    CmdMsg,
    ProtoParser,
    decode_telem,
    encode_cmd,
)

ROOT_DIR = Path(__file__).resolve().parent.parent
TRACK_V1 = ROOT_DIR / "scenes" / "track_v1.json"
CTRL_BIN = ROOT_DIR / "embedded" / "ctrl_rtos" / "build" / "ctrl_rtos_sim"


def _free_port(sock_type: int) -> int:
    with socket.socket(socket.AF_INET, sock_type) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def test_hil_udp_packet_codecs_and_crc() -> None:
    assert SENSOR_STRUCT.size == 98
    assert ACTUATOR_STRUCT.size == 24

    s_raw = pack_sensor_pkt(
        seq=7,
        sensors={
            "flags": 3,
            "sim_time_ms": 1234,
            "wheel_speed_mps": 0.42,
            "steer_angle_rad": -0.15,
            "imu_yaw_rate_rad_s": 0.8,
            "imu_pitch_deg": 1.2,
            "imu_roll_deg": -0.5,
            "imu_accel_z_g": 1.03,
            "tof_ranges_m": [0.5 + 0.02 * i for i in range(15)],
        },
    )
    assert len(s_raw) == 98
    s_dec = unpack_sensor_pkt(s_raw)
    assert s_dec is not None
    assert s_dec["seq"] == 7
    assert s_dec["sim_time_ms"] == 1234
    assert abs(s_dec["wheel_speed_mps"] - 0.42) < 1e-5
    assert len(s_dec["tof_ranges_m"]) == 15

    # Corrupt 1 byte -> must be rejected
    bad = bytearray(s_raw)
    bad[10] ^= 0xFF
    assert unpack_sensor_pkt(bytes(bad)) is None

    a_raw = pack_actuator_pkt(seq=9, ctrl_time_ms=2000, target_v_mps=0.55, target_steer_rad=0.12, ctrl_flags=4)
    assert len(a_raw) == 24
    a_dec = unpack_actuator_pkt(a_raw)
    assert a_dec is not None
    assert a_dec["seq"] == 9
    assert abs(a_dec["target_v_mps"] - 0.55) < 1e-5
    assert a_dec["ctrl_flags"] == 4

    bad_a = bytearray(a_raw)
    bad_a[-1] ^= 0x01
    assert unpack_actuator_pkt(bytes(bad_a)) is None


def test_algo_proto_streaming_parser_resilience() -> None:
    parser = ProtoParser()
    valid = encode_cmd(CmdMsg(target_v_mps=0.4, target_steer_rad=-0.1, flags=1, algo_fps_x10=250), seq=42)
    bad = bytearray(valid)
    bad[8] ^= 0x55
    stream = b"\x00\x99\xAA\x00noise" + bytes(bad) + valid

    # Feed byte-by-byte to simulate partial UART/TCP reads
    frames = []
    for b in stream:
        frames.extend(parser.feed(bytes([b])))

    assert parser.rx_bad_crc == 1
    assert parser.rx_ok == 1
    assert len(frames) == 1
    mtype, seq, payload = frames[0]
    assert mtype == 0x10
    assert seq == 42
    assert len(payload) == 12


def test_fpv_broker_delay_ring() -> None:
    broker = FpvFrameBroker(delay_ms=0.0)
    broker.push_frame(b"frame_1")
    assert broker.get_latest_delayed() == b"frame_1"
    broker.set_delay_ms(50.0)
    broker.push_frame(b"frame_2")
    assert broker.get_latest_delayed() == b"frame_1"


def test_dual_node_sil_end_to_end_and_watchdog() -> None:
    assert CTRL_BIN.exists(), f"Missing compiled binary: {CTRL_BIN}"

    async def run_scenario() -> None:
        udp_port = _free_port(socket.SOCK_DGRAM)
        tcp_port = _free_port(socket.SOCK_STREAM)

        eng = SimulationEngine(TRACK_V1, dt_s=0.02, agent_id="external_hil", target_bay="4")
        eng.running = True
        start_x, start_y = eng.vehicle.x, eng.vehicle.y

        loop = asyncio.get_running_loop()
        transport, proto = await loop.create_datagram_endpoint(
            lambda: HilUdpProtocol(eng),
            local_addr=("127.0.0.1", udp_port),
        )
        proc = subprocess.Popen(
            [
                str(CTRL_BIN),
                "--sim-host",
                "127.0.0.1",
                "--sim-port",
                str(udp_port),
                "--link",
                f"tcp://127.0.0.1:{tcp_port}",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        link = TcpLinkHAL("127.0.0.1", tcp_port)
        parser = ProtoParser()
        telem_msgs = []
        stop_sim = False

        async def sim_ticker() -> None:
            while not stop_sim:
                eng.step()
                proto.broadcast_sensors()
                await asyncio.sleep(0.02)

        ticker_task = asyncio.create_task(sim_ticker())
        try:
            # Wait for ctrl_rtos_sim TCP server to come up
            deadline = time.monotonic() + 3.0
            while True:
                try:
                    link.connect()
                    break
                except OSError:
                    if time.monotonic() > deadline:
                        raise
                    await asyncio.sleep(0.05)

            # Phase 1: send active motion commands for ~0.9s
            seq = 0
            t_start = time.monotonic()
            while time.monotonic() - t_start < 0.9:
                raw = link.read_nonblock(1024)
                if raw:
                    for mtype, mseq, payload in parser.feed(raw):
                        if mtype == MSG_TELEM:
                            tm = decode_telem(payload, mseq)
                            if tm is not None:
                                telem_msgs.append(tm)
                link.write_all(encode_cmd(CmdMsg(target_v_mps=0.45, target_steer_rad=0.10), seq))
                seq += 1
                await asyncio.sleep(0.03)

            assert len(telem_msgs) >= 5, f"Expected live telemetry, got {len(telem_msgs)}"
            assert any((t.ctrl_flags & CTRL_FLAG_ALGO_LINK_OK) != 0 for t in telem_msgs)
            assert eng.vehicle.v > 0.25, f"Expected car acceleration, got v={eng.vehicle.v}"
            moved = ((eng.vehicle.x - start_x) ** 2 + (eng.vehicle.y - start_y) ** 2) ** 0.5
            assert moved > 0.10, f"Expected car displacement > 0.10m, got {moved:.3f}m"

            # Phase 2: silence algo commands for ~0.9s -> verify RTOS watchdog E-stop brakes vehicle
            watchdog_telem = []
            t_stop = time.monotonic()
            while time.monotonic() - t_stop < 0.95:
                raw = link.read_nonblock(1024)
                if raw:
                    for mtype, mseq, payload in parser.feed(raw):
                        if mtype == MSG_TELEM:
                            tm = decode_telem(payload, mseq)
                            if tm is not None:
                                watchdog_telem.append(tm)
                await asyncio.sleep(0.03)

            assert any((t.ctrl_flags & CTRL_FLAG_WATCHDOG_ESTOP) != 0 for t in watchdog_telem)
            assert abs(eng.vehicle.v) < 0.05, f"Expected watchdog stop, got v={eng.vehicle.v}"
        finally:
            stop_sim = True
            ticker_task.cancel()
            try:
                await ticker_task
            except asyncio.CancelledError:
                pass
            link.close()
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
            transport.close()

    asyncio.run(run_scenario())
