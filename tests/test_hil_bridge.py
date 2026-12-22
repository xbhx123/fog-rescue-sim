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
from embedded.algo_linux.perception import PerceptionResult, VisionPerception
from embedded.algo_linux.planner import AutonomousMissionPlanner
from embedded.algo_linux.proto import (
    CTRL_FLAG_ALGO_LINK_OK,
    CTRL_FLAG_WATCHDOG_ESTOP,
    MSG_TELEM,
    CmdMsg,
    ProtoParser,
    TelemMsg,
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


def _make_jpeg(rgb: "np.ndarray") -> bytes:
    import io

    from PIL import Image

    buf = io.BytesIO()
    Image.fromarray(rgb.astype("uint8"), mode="RGB").save(buf, format="JPEG", quality=85)
    return buf.getvalue()


def test_vision_perception_synthetic_scenes() -> None:
    import numpy as np

    vp = VisionPerception()
    telem = TelemMsg(
        tick_ms=100,
        wheel_v_mps=0.25,
        steer_rad=0.0,
        yaw_rate_rad_s=0.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        accel_z_g=1.0,
        tof_ranges_m=[1.2] * 15,
        ctrl_flags=0,
    )

    # 1. Clear straight lane shifted slightly left + orange pedestrian on right
    img = np.full((135, 180, 3), (23, 30, 38), dtype=np.uint8)
    img[70:, :] = (67, 155, 247)  # blue floor
    img[70:, 30:130] = (248, 250, 252)  # white road centered at x=80 (< 90)
    img[45:80, 120:140] = (249, 115, 22)  # orange pedestrian vest
    p1 = vp.infer(_make_jpeg(img), telem)
    assert p1.has_frame is True
    assert p1.in_fog is False
    assert p1.lane_valid is True
    assert p1.lane_error > 0.02  # road left -> positive steer
    assert p1.ped_detected is True
    assert p1.ped_cx > 0.6

    # 2. Dense milky fog whiteout
    fog_img = np.full((135, 180, 3), (236, 242, 246), dtype=np.uint8)
    p2 = vp.infer(_make_jpeg(fog_img), telem)
    assert p2.in_fog is True
    assert p2.fog_score > 0.90

    # 3. Red sign detection
    red_img = np.full((135, 180, 3), (23, 30, 38), dtype=np.uint8)
    red_img[40:65, 70:95] = (225, 29, 72)
    p3 = vp.infer(_make_jpeg(red_img), telem)
    assert p3.red_sign_seen is True


def test_autonomous_planner_state_transitions() -> None:
    pl = AutonomousMissionPlanner(target_bay="4")
    telem = TelemMsg(
        tick_ms=0,
        wheel_v_mps=0.25,
        steer_rad=0.0,
        yaw_rate_rad_s=0.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        accel_z_g=1.0,
        tof_ranges_m=[1.2] * 15,
        ctrl_flags=0,
    )
    # Sees pedestrian -> yields
    cmd = pl.compute(
        PerceptionResult(True, 1000, 0.42, 1.2, 0.42, 1.2, ped_detected=True, ped_cx=0.55),
        telem,
        dt_s=0.05,
    )
    assert pl.state == "YIELD_PEDESTRIAN"
    assert cmd.target_v_mps == 0.0

    # Pedestrian clears for > 0.25s -> resumes pre-fog
    for step in range(1, 8):
        telem.tick_ms = step * 60
        cmd = pl.compute(
            PerceptionResult(True, 1000, 1.2, 1.2, 1.2, 1.2, ped_detected=False, lane_valid=True),
            telem,
            dt_s=0.06,
        )
    assert pl.state == "OUTER_LOOP_PRE_FOG"
    assert cmd.target_v_mps > 0.2

    # After rounding NW corner (yaw < -76 deg), enters fog -> switches to FOG_TOF_SLALOM
    pl.yaw_deg = -78.0
    telem.tick_ms += 60
    pl.compute(
        PerceptionResult(True, 1000, 0.5, 0.5, 1.2, 1.2, in_fog=True, fog_score=0.85),
        telem,
        dt_s=0.06,
    )
    assert pl.state == "FOG_TOF_SLALOM"

    # Verify exact 50 Hz on_telem integration (no dropped yaw between ticks)
    pl2 = AutonomousMissionPlanner(target_bay="4")
    for k in range(51):
        pl2.on_telem(
            TelemMsg(
                tick_ms=k * 20,
                wheel_v_mps=0.5,
                steer_rad=0.0,
                yaw_rate_rad_s=-0.5,
                pitch_deg=0.0,
                roll_deg=0.0,
                accel_z_g=1.0,
                tof_ranges_m=[1.2] * 15,
                ctrl_flags=0,
            )
        )
    assert abs(pl2.dist_m - 0.5) < 0.01
    assert abs(pl2.yaw_deg - (-28.65)) < 0.5

    # Verify fog barrier heading envelope flattens as car approaches north border
    pl_fog = AutonomousMissionPlanner(target_bay="4")
    pl_fog._fog_yaw_ref = -90.0
    pl_fog._fog_lat_target_m = 0.068
    pl_fog._fog_lat_m = 0.00
    yaw_far = pl_fog._fog_barrier_desired_yaw()
    pl_fog._fog_lat_m = 0.066
    yaw_near_border = pl_fog._fog_barrier_desired_yaw()
    assert yaw_far > yaw_near_border > -90.0
    assert (yaw_near_border - (-90.0)) <= 4.0

    # Verify westbound corridor bay turn-in ordering: 3 -> 2 -> 4 -> 1
    d = AutonomousMissionPlanner.BAY_TURN_DIST_M
    assert d["3"] < d["2"] < d["4"] < d["1"]


def test_autonomous_planner_yield_clears_for_left_edge_pedestrian() -> None:
    """Regression: a pedestrian at the left crosswalk end (cx~0.19) must clear YIELD."""
    pl = AutonomousMissionPlanner(target_bay="4")
    pl.state = "YIELD_PEDESTRIAN"
    telem = TelemMsg(
        tick_ms=0,
        wheel_v_mps=0.0,
        steer_rad=0.0,
        yaw_rate_rad_s=0.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        accel_z_g=1.0,
        tof_ranges_m=[1.2] * 15,
        ctrl_flags=0,
    )
    # Pedestrian has crossed to the left edge: still orange-detected at cx=0.19, but not blocking.
    left_edge = PerceptionResult(True, 1000, 1.2, 1.2, 1.2, 1.2, ped_detected=True, ped_cx=0.19, lane_valid=True)
    for step in range(1, 9):
        cmd = pl.compute(left_edge, telem, dt_s=0.06)
    assert pl.state == "OUTER_LOOP_PRE_FOG"
    assert cmd.target_v_mps > 0.2
    # The same left-edge detection must not re-trigger YIELD on the next frame.
    pl.compute(left_edge, telem, dt_s=0.06)
    assert pl.state == "OUTER_LOOP_PRE_FOG"


def test_vision_perception_continuity_and_curvature() -> None:
    import numpy as np

    vp = VisionPerception()
    telem = TelemMsg(
        tick_ms=100,
        wheel_v_mps=0.25,
        steer_rad=0.0,
        yaw_rate_rad_s=0.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        accel_z_g=1.0,
        tof_ranges_m=[1.2] * 15,
        ctrl_flags=0,
    )

    # 1. Disconnected wide white strip in far band on opposite side across blue gap -> rejected
    img_disc = np.full((135, 180, 3), (67, 155, 247), dtype=np.uint8)
    img_disc[98:, 15:65] = (248, 250, 252)    # near band road on left (x=15..65)
    img_disc[72:86, 115:175] = (248, 250, 252)  # disconnected far strip on far right (x=115..175)
    pd = vp.infer(_make_jpeg(img_disc), telem)
    assert pd.near_valid is True
    assert pd.far_valid is False
    assert pd.road_continuity_ok is False

    # 2. Left-curving continuous road -> positive curvature_preview
    img_curve = np.full((135, 180, 3), (67, 155, 247), dtype=np.uint8)
    img_curve[98:, 70:120] = (248, 250, 252)    # near centered ~95
    img_curve[86:98, 52:102] = (248, 250, 252)  # mid shifted left ~77
    img_curve[72:86, 35:85] = (248, 250, 252)   # far shifted further left ~60
    pc = vp.infer(_make_jpeg(img_curve), telem)
    assert pc.near_valid is True and pc.mid_valid is True and pc.far_valid is True
    assert pc.road_continuity_ok is True
    assert pc.curvature_preview > 0.12


def test_managed_algo_v1_runner_lifecycle() -> None:
    from fastapi.testclient import TestClient

    from backend.bridge.algo_launcher import ManagedDualNodeRunner
    from backend.bridge.server import app

    with TestClient(app) as client:
        ra = client.get("/api/agents")
        assert ra.status_code == 200
        ids = {a["agent_id"] for a in ra.json()["agents"]}
        assert "algo_v1_vision" in ids

    async def run_managed() -> None:
        udp_port = _free_port(socket.SOCK_DGRAM)
        eng = SimulationEngine(TRACK_V1, dt_s=0.02, agent_id="algo_v1_vision", target_bay="4")
        broker = FpvFrameBroker()
        loop = asyncio.get_running_loop()
        transport, proto = await loop.create_datagram_endpoint(
            lambda: HilUdpProtocol(eng),
            local_addr=("127.0.0.1", udp_port),
        )
        runner = ManagedDualNodeRunner(eng, broker, udp_port, rate_hz=25.0)
        try:
            runner.start()
            assert runner.is_running is True
            for _ in range(12):
                eng.step()
                proto.broadcast_sensors()
                await asyncio.sleep(0.03)
            assert proto.rx_count >= 1
            assert "视觉v1" in eng.algo_v1_status
            runner.reset("2")
            assert "待机" in eng.algo_v1_status
        finally:
            runner.stop()
            assert runner.is_running is False
            transport.close()

    asyncio.run(run_managed())


def test_vision_perception_shaded_pedestrian_and_rejects_yellow_red() -> None:
    import numpy as np

    vp = VisionPerception()
    telem = TelemMsg(
        tick_ms=100,
        wheel_v_mps=0.2,
        steer_rad=0.0,
        yaw_rate_rad_s=0.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        accel_z_g=1.0,
        tof_ranges_m=[1.2] * 15,
        ctrl_flags=0,
    )
    # Real upgraded wgpu shaded vest RGB ~(126, 51, 24)
    img_ped = np.full((135, 180, 3), (23, 30, 38), dtype=np.uint8)
    img_ped[45:80, 100:122] = (126, 51, 24)
    p_ped = vp.infer(_make_jpeg(img_ped), telem)
    assert p_ped.ped_detected is True
    assert p_ped.ped_cx > 0.55

    # Yellow warning border/sign ~(234, 179, 8) must NOT trigger pedestrian
    img_yellow = np.full((135, 180, 3), (23, 30, 38), dtype=np.uint8)
    img_yellow[45:80, 70:110] = (234, 179, 8)
    p_y = vp.infer(_make_jpeg(img_yellow), telem)
    assert p_y.ped_detected is False

    # Bright red sign ~(225, 29, 72) must NOT trigger pedestrian
    img_red = np.full((135, 180, 3), (23, 30, 38), dtype=np.uint8)
    img_red[45:80, 70:110] = (225, 29, 72)
    p_r = vp.infer(_make_jpeg(img_red), telem)
    assert p_r.ped_detected is False


def test_vision_v2_reverse_parking_arc_to_straight_rev_and_runner_switch() -> None:
    from fastapi.testclient import TestClient

    from backend.bridge.server import app, sim_state

    # Verify reverse parking transitions arc -> straight_rev -> PARKED_DWELL
    pl = AutonomousMissionPlanner(target_bay="4", vision_v2=True)
    pl.park_mode = "reverse"
    pl.state = "TURN_INTO_BAY"
    pl._turn_bay_phase = "arc"
    pl.yaw_deg = -270.0
    pl.dist_m = 10.0
    perc = PerceptionResult(True, 1000, 1.2, 1.2, 1.2, 1.2)
    telem = TelemMsg(
        tick_ms=0,
        wheel_v_mps=-0.20,
        steer_rad=0.0,
        yaw_rate_rad_s=-1.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        accel_z_g=1.0,
        tof_ranges_m=[1.2] * 15,
        ctrl_flags=0,
    )
    cmd = pl.compute(perc, telem, dt_s=0.02)
    assert cmd.target_v_mps < 0.0 and cmd.target_steer_rad > 0.0
    pl.yaw_deg = -358.0
    pl.compute(perc, telem, dt_s=0.02)
    assert pl._turn_bay_phase == "straight_rev"
    cmd_sr = pl.compute(perc, telem, dt_s=0.02)
    assert cmd_sr.target_v_mps < 0.0
    # Verify reverse steering sign: yaw too positive (-355 vs -360 -> err=-5) -> positive steer
    pl.yaw_deg = -355.0
    cmd_corr = pl.compute(perc, telem, dt_s=0.02)
    assert cmd_corr.target_steer_rad > 0.0
    pl.dist_m += 0.15
    pl.compute(perc, telem, dt_s=0.02)
    assert pl.state == "PARKED_DWELL"

    # Verify /api/vision/debug endpoint + sync_algo_runner replaces runner when agent_id changes
    with TestClient(app) as client:
        rv = client.get("/api/vision/debug")
        assert rv.status_code == 200
        assert "active" in rv.json()

        prev_agent = sim_state.engine.agent_id
        try:
            sim_state.engine.select_agent("algo_v1_vision")
            sim_state.sync_algo_runner()
            r1 = sim_state.algo_runner
            assert r1 is not None and r1.agent_id == "algo_v1_vision"
            sim_state.engine.select_agent("algo_v2_vision")
            sim_state.sync_algo_runner()
            r2 = sim_state.algo_runner
            assert r2 is not None and r2.agent_id == "algo_v2_vision"
            assert r2 is not r1
        finally:
            sim_state.engine.select_agent(prev_agent)
            sim_state.sync_algo_runner()


def test_vision_v2_sim_dt_presteer_and_pinhole_sign_anchor() -> None:
    import math

    # 1. Sim-time dt gating: unchanged tick_ms must not advance dwell timers once sim clock is active
    pl = AutonomousMissionPlanner(target_bay="4", vision_v2=True)
    pl.state = "YIELD_PEDESTRIAN"
    perc_clear = PerceptionResult(True, 1000, 1.2, 1.2, 1.2, 1.2, ped_detected=False)
    t0 = TelemMsg(0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, [1.2] * 15, 0)
    t1 = TelemMsg(20, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, [1.2] * 15, 0)
    pl.compute(perc_clear, t0, dt_s=0.05)
    before = pl._yield_clear_s
    pl.compute(perc_clear, t1, dt_s=0.05)
    assert abs((pl._yield_clear_s - before) - 0.020) < 1e-6
    after_adv = pl._yield_clear_s
    for _ in range(5):
        pl.compute(perc_clear, t1, dt_s=0.05)
    assert abs(pl._yield_clear_s - after_adv) < 1e-9

    # 2. TURN_INTO_BAY align pre-steer + straight_rev stationary zero-steer settle
    pl2 = AutonomousMissionPlanner(target_bay="4", vision_v2=True)
    pl2.park_mode = "reverse"
    pl2.state = "TURN_INTO_BAY"
    pl2._turn_bay_phase = "align"
    pl2.yaw_deg = -270.0
    pl2.dist_m = 10.0
    max_steer = math.radians(34.0)
    t_unaligned = TelemMsg(100, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0, [1.2] * 15, 0)
    c_align = pl2.compute(perc_clear, t_unaligned, dt_s=0.02)
    assert c_align.target_v_mps == 0.0 and c_align.target_steer_rad > 0.5
    assert pl2._turn_bay_phase == "align"
    t_aligned = TelemMsg(120, 0.0, 0.95 * max_steer, 0.0, 0.0, 0.0, 1.0, [1.2] * 15, 0)
    pl2.compute(perc_clear, t_aligned, dt_s=0.02)
    assert pl2._turn_bay_phase == "arc"

    pl2._turn_bay_phase = "straight_rev"
    pl2._phase_timer_s = 0.0
    t_steered = TelemMsg(140, 0.0, 0.25, 0.0, 0.0, 0.0, 1.0, [1.2] * 15, 0)
    c_settle = pl2.compute(perc_clear, t_steered, dt_s=0.02)
    assert c_settle.target_v_mps == 0.0 and c_settle.target_steer_rad == 0.0
    t_straight = TelemMsg(160, 0.0, 0.02, 0.0, 0.0, 0.0, 1.0, [1.2] * 15, 0)
    c_rev = pl2.compute(perc_clear, t_straight, dt_s=0.02)
    assert c_rev.target_v_mps < 0.0

    # 3. Pinhole bay-sign peak-drop X-anchoring: smaller peak width -> further sign -> larger turn offset
    def _measure_turn_offset(peak_w: float) -> float:
        p = AutonomousMissionPlanner(target_bay="4", vision_v2=True)
        p.park_mode = "reverse"
        p.state = "PARKING_CORRIDOR"
        p._corridor_entry_dist = 10.0
        p._v2_target_number = "4"
        p.yaw_deg = -270.0
        p.dist_m = 10.20
        tm = TelemMsg(100, 0.15, 0.0, 0.0, 0.0, 0.0, 1.0, [1.2] * 15, 0)
        p.compute(
            PerceptionResult(True, 1000, 1.2, 1.2, 1.2, 1.2, bay_digit=4, bay_digit_score=0.95, bay_sign_width=peak_w),
            tm,
            dt_s=0.02,
        )
        p.dist_m = 10.23
        tm2 = TelemMsg(120, 0.15, 0.0, 0.0, 0.0, 0.0, 1.0, [1.2] * 15, 0)
        p.compute(
            PerceptionResult(True, 1000, 1.2, 1.2, 1.2, 1.2, bay_digit=4, bay_digit_score=0.90, bay_sign_width=peak_w - 0.02),
            tm2,
            dt_s=0.02,
        )
        assert p._v2_target_sign_anchored is True
        assert abs(p._v2_target_peak_yaw - (-270.0)) < 1e-6
        assert p._v2_turn_dist is not None
        return p._v2_turn_dist - 0.20

    off_near = _measure_turn_offset(0.26)
    off_far = _measure_turn_offset(0.20)
    assert off_far > off_near + 0.05
