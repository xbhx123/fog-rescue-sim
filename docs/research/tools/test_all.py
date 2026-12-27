#!/usr/bin/env python3
"""Comprehensive regression suite for data integrity, geometry, 22nd Fog Rescue
closed-loop simulation, dual clocks, and 21st Model group historical checkers.
"""

from __future__ import annotations

import csv
import json
import math
import re
import sys
import unittest
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
ROOT_DIR = TOOLS_DIR.parent
DATA_DIR = ROOT_DIR / "data"
NOTES_DIR = ROOT_DIR / "notes"
SAMPLES_DIR = DATA_DIR / "samples"
SCENES_DIR = DATA_DIR / "scenes"

if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from sim_core import EventLogger22, MatchStateMachine21June, Referee21Feb  # noqa: E402


class TestSourcesAndLinks(unittest.TestCase):
    def test_sources_tsv_integrity(self) -> None:
        tsv_path = DATA_DIR / "sources.tsv"
        lines = tsv_path.read_text(encoding="utf-8").splitlines()
        self.assertEqual(len(lines), 118)  # 1 header + 117 records
        ids: set[str] = set()
        for idx, line in enumerate(lines):
            cols = line.split("\t")
            self.assertEqual(len(cols), 7, f"Line {idx+1} has {len(cols)} cols")
            if idx > 0:
                self.assertNotIn(cols[0], ids, f"Duplicate source id {cols[0]}")
                ids.add(cols[0])
        self.assertEqual(len(ids), 117)

    def test_markdown_relative_links(self) -> None:
        md_files = [ROOT_DIR / "记录.md"] + sorted(NOTES_DIR.glob("*.md"))
        link_re = re.compile(r"\[[^\]]+\]\(([^)]+)\)")
        for md in md_files:
            text = md.read_text(encoding="utf-8")
            for target in link_re.findall(text):
                if target.startswith(("http://", "https://", "#")):
                    continue
                rel = target.split("#", 1)[0]
                resolved = (md.parent / rel).resolve()
                self.assertTrue(
                    resolved.exists(),
                    f"Broken link in {md.name}: {target} -> {resolved}",
                )


class TestConstraintsSnapshot(unittest.TestCase):
    def test_constraints_values(self) -> None:
        c = json.loads((DATA_DIR / "constraints.json").read_text(encoding="utf-8"))
        self.assertEqual(c["arena"]["inner_width_m"]["value"], 3.20)
        self.assertEqual(c["arena"]["inner_height_m"]["value"], 2.40)
        self.assertEqual(c["arena"]["yellow_border_width_m"]["value"], 0.05)
        self.assertEqual(c["vehicle"]["max_footprint_side_m"]["value"], 0.30)
        self.assertEqual(c["vehicle"]["max_total_height_m"]["value"], 0.15)
        self.assertEqual(c["vehicle"]["max_marker_board_height_m"]["value"], 0.15)
        self.assertEqual(c["display"]["logical_viewports"]["top_view"]["width_px"], 720)
        self.assertEqual(c["display"]["logical_viewports"]["top_view"]["height_px"], 540)
        self.assertEqual(c["display"]["logical_viewports"]["first_person"]["width_px"], 720)
        self.assertEqual(c["display"]["logical_viewports"]["first_person"]["height_px"], 540)
        self.assertIsNone(c["scoring"]["official_scoring_function"])
        self.assertGreaterEqual(len(c["open_questions"]), 6)
        for q in c["open_questions"]:
            self.assertTrue(q["topic"])
            self.assertTrue(q["conservative_design"])
            self.assertTrue(q["release_condition"])


class Test21OvalGeometry(unittest.TestCase):
    def test_21_oval_csv_and_margins(self) -> None:
        scene = json.loads((SCENES_DIR / "21_oval.json").read_text(encoding="utf-8"))
        with (SAMPLES_DIR / "21_oval.csv").open("r", encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))

        self.assertGreater(len(rows), 1000)
        pts = [(float(r["x_m"]), float(r["y_m"])) for r in rows]
        self.assertAlmostEqual(pts[0][0], pts[-1][0], places=6)
        self.assertAlmostEqual(pts[0][1], pts[-1][1], places=6)

        total_len = 0.0
        for i in range(len(pts) - 1):
            step_d = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            self.assertLessEqual(step_d, 0.01001, f"Step {i} exceeds 1 cm: {step_d}")
            total_len += step_d

        theory = 3.20 + 2.0 * math.pi * 1.30
        self.assertLess(abs(total_len - theory), 1e-3)
        self.assertLess(abs(float(rows[-1]["s_m"]) - theory), 1e-3)

        # Outer track profile margins to 5x4 m arena: 0.20 m left/right, 0.50 m bottom/top
        ox = [float(r["outer_x_m"]) for r in rows]
        oy = [float(r["outer_y_m"]) for r in rows]
        self.assertAlmostEqual(min(ox), 0.20, places=3)
        self.assertAlmostEqual(scene["arena"]["core_width_m"] - max(ox), 0.20, places=3)
        self.assertAlmostEqual(min(oy), 0.50, places=3)
        self.assertAlmostEqual(scene["arena"]["core_height_m"] - max(oy), 0.50, places=3)


class Test22FogLabGeometry(unittest.TestCase):
    def test_22_fog_lab_bounds_and_clearance(self) -> None:
        scene = json.loads((SCENES_DIR / "22_fog_lab.json").read_text(encoding="utf-8"))
        self.assertEqual(scene["arena"]["inner_width_m"], 3.20)
        self.assertEqual(scene["arena"]["inner_height_m"], 2.40)
        self.assertEqual(scene["arena"]["outer_width_m"], 3.30)
        self.assertEqual(scene["arena"]["outer_height_m"], 2.50)
        # Road width must exceed max allowed 0.30 m footprint side
        self.assertGreaterEqual(scene["virtual_road"]["road_width_m"], 0.50)
        self.assertGreater(scene["virtual_road"]["road_width_m"], 0.30)

        for obs in scene["physical_obstacles"]:
            self.assertTrue(obs["collidable"])
            self.assertTrue(obs["range_detectable"])
        for tr in scene["traversable_terrain"]:
            self.assertTrue(tr["traversable"])
            self.assertFalse(tr["collidable"])


class TestFogRescueSimulation(unittest.TestCase):
    def test_baseline_vs_fused_and_dual_clocks(self) -> None:
        base = json.loads((SAMPLES_DIR / "demo_fog_baseline.json").read_text(encoding="utf-8"))
        fused = json.loads((SAMPLES_DIR / "demo_fog_fused.json").read_text(encoding="utf-8"))

        # Official scoring remains None
        self.assertIsNone(EventLogger22.official_score())
        self.assertIsNone(base["metrics"]["official_score"])
        self.assertIsNone(fused["metrics"]["official_score"])

        # Baseline collides with cylinder inside whiteout
        self.assertGreaterEqual(base["metrics"]["cylinder_collision_count"], 1)
        base_cols = [e for e in base["events"] if e["event_type"] == "cylinder_collision"]
        self.assertEqual(base_cols[0]["detail"]["obstacle_id"], "cyl_fog_1")

        # Fused achieves 0 collisions, 0 boundary touches, traverses terrain, recovers vision
        self.assertEqual(fused["metrics"]["cylinder_collision_count"], 0)
        self.assertEqual(fused["metrics"]["boundary_touch_count"], 0)
        self.assertGreater(fused["metrics"]["min_cylinder_clearance_m"], 0.0)
        self.assertGreaterEqual(fused["metrics"]["terrain_traverse_count"], 1)

        fused_event_types = [e["event_type"] for e in fused["events"]]
        for req in (
            "enter_fog",
            "whiteout_start",
            "cylinder_detected",
            "whiteout_end",
            "visual_recovered",
            "terrain_enter",
        ):
            self.assertIn(req, fused_event_types)

        # Dual clocks lag & whiteout onboard confidence < 0.05
        whiteout_frames = [f for f in fused["frames"] if f["fog_alpha"] >= 0.95]
        self.assertGreater(len(whiteout_frames), 10)
        for wf in whiteout_frames:
            self.assertLess(wf["visual_confidence"], 0.05)
            self.assertGreater(wf["referee_time_s"], wf["display_time_s"])
            self.assertAlmostEqual(
                wf["referee_time_s"] - wf["display_time_s"],
                fused["display_delay_ms"] / 1000.0,
                places=3,
            )


class Test21HistoricalRefereeAndStateMachine(unittest.TestCase):
    def test_referee_21_feb_and_v3_coin_variant(self) -> None:
        # 10 overlapping collision frames count as 1 penalty (+20 s)
        ref = Referee21Feb(coin_bonus_s=-5.0)
        for _ in range(10):
            ref.update_collision("ped_1", True)
        ref.update_collision("ped_1", False)
        self.assertEqual(ref.collision_count, 1)

        # Coin cannot be re-collected by reversing
        self.assertTrue(ref.collect_coin("coin_1"))
        self.assertFalse(ref.collect_coin("coin_1"))
        self.assertEqual(ref.coin_count, 1)

        # 4 gates + arch -> no lap; 5 distinct gates + arch -> valid lap
        for gid in ("g1", "g2", "g3", "g4", "g4"):
            ref.pass_hidden_gate(gid)
        self.assertFalse(ref.pass_arch())
        self.assertEqual(ref.laps_completed, 0)
        ref.pass_hidden_gate("g5")
        self.assertTrue(ref.pass_arch())
        self.assertEqual(ref.laps_completed, 1)

        # Exact manual example: 112 s + 1*20 + 1*30 - 4*5 = 142 s
        ref_ex = Referee21Feb(coin_bonus_s=-5.0)
        ref_ex.step_time(112.0)
        ref_ex.update_collision("p1", True)
        ref_ex.record_wrong_branch()
        for cid in ("c1", "c2", "c3", "c4"):
            ref_ex.collect_coin(cid)
        for gid in ("g1", "g2", "g3", "g4", "g5"):
            ref_ex.pass_hidden_gate(gid)
        self.assertTrue(ref_ex.pass_arch())
        self.assertAlmostEqual(ref_ex.net_time_s(), 142.0, places=6)

        # V3.0 team-reported coin parameter (-3 s): 112 + 20 + 30 - 12 = 150 s
        ref_v3 = Referee21Feb(coin_bonus_s=-3.0)
        ref_v3.step_time(112.0)
        ref_v3.update_collision("p1", True)
        ref_v3.record_wrong_branch()
        for cid in ("c1", "c2", "c3", "c4"):
            ref_v3.collect_coin(cid)
        self.assertAlmostEqual(ref_v3.net_time_s(), 150.0, places=6)

        # Ranking: higher laps first, 0 laps unranked
        ranked = Referee21Feb.rank_entries(
            [
                {"team": "A", "laps_completed": 0, "net_time_s": 50.0},
                {"team": "B", "laps_completed": 2, "net_time_s": 90.0},
                {"team": "C", "laps_completed": 3, "net_time_s": 142.0},
            ]
        )
        self.assertEqual([r["team"] for r in ranked], ["C", "B"])

    def test_june_handbook_state_machine(self) -> None:
        sm = MatchStateMachine21June()
        sm.advance_prep(45.0)
        sm.enter_arena()
        self.assertEqual(sm.state, "READY")

        # Debug run consumes session clock but not official attempt slots
        sm.start_run(official=False)
        sm.tick_run(100.0)
        sm.finish_run(valid_finish=False, reason="debug_stop")
        sm.complete_reset()
        self.assertEqual(sm.official_attempts_used, 0)
        self.assertEqual(sm.session_clock_s, 100.0)

        # Incomplete official run does NOT consume one of the 3 official attempts
        sm.start_run(official=True)
        sm.tick_run(80.0)
        sm.finish_run(valid_finish=False, reason="human_intervention")
        sm.complete_reset()
        self.assertEqual(sm.official_attempts_used, 0)
        self.assertEqual(sm.invalid_reasons, ["human_intervention"])

        # Valid official finishes consume slots and track best score
        for s_val in (148.0, 142.0, 145.0):
            sm.start_run(official=True)
            sm.tick_run(120.0)
            sm.finish_run(valid_finish=True, score_s=s_val)
            sm.complete_reset()
        self.assertEqual(sm.official_attempts_used, 3)
        self.assertEqual(sm.best_score(), 142.0)

        with self.assertRaises(RuntimeError):
            sm.start_run(official=True)

        # Session clock hard-capped at 720 s
        sm.start_run(official=False)
        sm.tick_run(300.0)
        self.assertEqual(sm.session_clock_s, 720.0)
        self.assertEqual(sm.state, "FINISHED")


if __name__ == "__main__":
    unittest.main()
