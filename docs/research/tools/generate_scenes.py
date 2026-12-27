#!/usr/bin/env python3
"""Generate deterministic constraint snapshots, 21st oval baseline, and 22nd fog lab data.

All outputs are derived purely from the documented rules, evidence index, and explicit
engineering assumptions without fabricating unverified official constants.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any

ROOT_DIR = Path(__file__).resolve().parent.parent
DATA_DIR = ROOT_DIR / "data"
SCENES_DIR = DATA_DIR / "scenes"
SAMPLES_DIR = DATA_DIR / "samples"


def build_constraints() -> dict[str, Any]:
    """Build structured constraint snapshot for the 22nd Fog Rescue group."""
    return {
        "schema_version": "1.0.0",
        "snapshot_date": "2026-12-18",
        "competition": {
            "session": "第 22 届全国大学生智能汽车竞赛（2027 赛季）",
            "group_name": "雾境驰援",
            "alias_in_general_rules": "雾镜驰援（龙芯）",
            "general_rule_freeze_deadline": "2027-06-15",
            "sources": ["A01", "A02", "A03", "A09"],
        },
        "evidence_levels": {
            "rule_written": "专项细则或总规则当前编辑稿明确写出",
            "qa_direction": "卓晴在答疑页的回复方向（非来信提案）",
            "demo_observation": "官方或转示视频/动图画面中直接可见的事实",
            "team_reported": "参赛队赛后开源仓库或技术文档自述（原件待核）",
            "engineering_assumption": "本仿真包为闭环验证设定的可逆参数",
            "open_p0": "决定技术路线的核心未决项",
            "open_p1": "影响任务细节与计分的待定项",
        },
        "vehicle": {
            "type": {
                "value": "自制四轮阿克曼",
                "status": "rule_written",
                "sources": ["A01"],
            },
            "max_team_members": {
                "value": 4,
                "status": "rule_written",
                "sources": ["A01"],
            },
            "max_footprint_side_m": {
                "value": 0.30,
                "status": "rule_written",
                "sources": ["A01"],
            },
            "max_total_height_m": {
                "value": 0.15,
                "status": "rule_written",
                "sources": ["A01"],
            },
            "max_marker_board_height_m": {
                "value": 0.15,
                "status": "rule_written",
                "sources": ["A01", "F15"],
            },
            "assumed_demo_model": {
                "length_m": 0.28,
                "width_m": 0.22,
                "wheelbase_m": 0.18,
                "front_overhang_m": 0.05,
                "rear_overhang_m": 0.05,
                "max_steer_deg": 32.0,
                "max_steer_rate_deg_s": 180.0,
                "reference_point": "rear_axle_midpoint",
                "status": "engineering_assumption",
                "note": "满足地面最小覆盖矩形两边各 <= 0.30 m 的示范阿克曼参数，可按实车标定替换。",
            },
        },
        "arena": {
            "surface": {
                "value": "室内蓝底",
                "status": "rule_written",
                "sources": ["A01", "A05", "F14"],
            },
            "inner_width_m": {
                "value": 3.20,
                "status": "rule_written",
                "sources": ["A01", "A05"],
            },
            "inner_height_m": {
                "value": 2.40,
                "status": "rule_written",
                "sources": ["A01", "A05"],
            },
            "yellow_border_width_m": {
                "value": 0.05,
                "status": "rule_written",
                "sources": ["A01", "A05"],
            },
            "outer_width_m": {
                "value": 3.30,
                "status": "engineering_assumption",
                "derived_from": "3.20 + 2 * 0.05 (四边向外贴满黄带时外包尺寸)",
                "sources": ["A01", "A05"],
            },
            "outer_height_m": {
                "value": 2.50,
                "status": "engineering_assumption",
                "derived_from": "2.40 + 2 * 0.05 (四边向外贴满黄带时外包尺寸)",
                "sources": ["A01", "A05"],
            },
            "electromagnetic_gate": {
                "value": False,
                "status": "rule_written",
                "sources": ["A01"],
            },
        },
        "physical_objects": {
            "fog_cylinders": {
                "requirement": "雾区圆柱需由车载测距模块发现并绕行",
                "collidable": True,
                "range_detectable": True,
                "status": "rule_written",
                "sources": ["A01", "A04"],
            },
            "low_mounds_and_grid": {
                "requirement": "矮丘与网格应能正常驶过，不作为不可通行墙",
                "traversable": True,
                "collidable": False,
                "status": "rule_written",
                "sources": ["A01", "A04"],
            },
        },
        "localization": {
            "setup": {
                "value": "场外侧置摄像头与电脑估计车模位置和方向",
                "status": "rule_written",
                "sources": ["A01", "A04"],
            },
            "roof_marker": {
                "value": "拟将旧标识换成红外 LED 灯板，灯珠数量、波长与码族待公布",
                "status": "rule_written",
                "sources": ["A01", "F15"],
            },
            "supported_adapters": {
                "value": ["recorded_pose", "optical_tag_pose", "future_ir_pose"],
                "ground_truth_bypass_to_controller": False,
                "status": "engineering_assumption",
            },
        },
        "display": {
            "screen_diagonal_inch": {
                "value": 5.0,
                "status": "rule_written",
                "note": "稿中表述为约 5 英寸",
                "sources": ["A01"],
            },
            "panel_min_resolution": {
                "description": "稿中表述为大于 720×1080",
                "width_px": 720,
                "height_px": 1080,
                "status": "rule_written",
                "sources": ["A01"],
            },
            "logical_viewports": {
                "top_view": {"width_px": 720, "height_px": 540},
                "first_person": {"width_px": 720, "height_px": 540},
                "status": "rule_written",
                "sources": ["A01"],
            },
            "background_modes": {
                "value": ["pure_synthetic", "real_camera_plus_virtual"],
                "status": "qa_direction",
                "sources": ["A01", "A02", "V01"],
            },
            "assumed_pipeline_delay_ms": {
                "value": 80,
                "status": "engineering_assumption",
                "note": "仅用于演示双时钟分离与抗滞后测试，不可推断官方实际延迟。",
            },
        },
        "compute_and_sensors": {
            "main_controller": {
                "family": "龙芯",
                "qa_preferred_chips": ["2K0300", "2K0301"],
                "rk3588_allowed": False,
                "status": "qa_direction",
                "sources": ["A02", "A03", "A11", "T32"],
            },
            "sensors_referenced": {
                "special_rule": ["摄像头", "光电管", "ToF", "IMU"],
                "general_table": ["超声", "微波"],
                "status": "rule_written",
                "sources": ["A01", "A03"],
            },
            "mcu_restrictions": {
                "description": "允许惯导辅助；限制 MCU 辅助处理与带 MCU 的摄像头；允许普通机器视觉、机器学习或深度学习",
                "status": "qa_direction",
                "sources": ["A02"],
            },
        },
        "scoring": {
            "official_scoring_function": None,
            "status": "rule_written",
            "note": "第 22 届第三节与正式判罚尚为空白，禁止填充离散加减秒；仿真器只记录带双时钟的事实事件与独立训练指标。",
            "sources": ["A01", "A02"],
        },
        "open_questions": [
            {
                "id": "P0-1",
                "priority": "P0",
                "topic": "拍屏是否唯一、数字直取是否开放、可用视角",
                "conservative_design": "以真实拍屏能工作为目标，离线原图仅作调试基线，禁止真值旁路",
                "release_condition": "A02 第 8、14 问后续明确答复及官方软件实测（A10 来信非许可）",
                "status": "open_p0",
                "sources": ["A02", "A10"],
            },
            {
                "id": "P0-2",
                "priority": "P0",
                "topic": "手机支持系统与设备、实际画面布局、背景源与相机模型",
                "conservative_design": "逻辑视口与物理面板分离，PC 可独立回放，黑边/旋转/FOV/延迟参数化",
                "release_condition": "A01 安装说明、首包及现场应用配置发布",
                "status": "open_p0",
                "sources": ["A01", "A02"],
            },
            {
                "id": "P0-3",
                "priority": "P0",
                "topic": "红外灯板与帧协议、位姿参考点、时钟同步",
                "conservative_design": "支持录制位姿/可见光标记/未来红外三种输入适配器并记录帧号与双时钟",
                "release_condition": "官方硬件图、标定工具及接口说明发布",
                "status": "open_p0",
                "sources": ["A01", "A06", "A07"],
            },
            {
                "id": "P0-4",
                "priority": "P0",
                "topic": "测距模块边界限制及实体圆柱几何与判罚",
                "conservative_design": "单设物理层，半径、高度、位置、感知扇角与盲区全参数化",
                "release_condition": "物料说明、实物规格与避障判罚条款发布",
                "status": "open_p0",
                "sources": ["A01", "A04"],
            },
            {
                "id": "P1-1",
                "priority": "P1",
                "topic": "乘载条件、停车/倒车触发、交通标识与路面类型、雾效作用视图",
                "conservative_design": "做成可开关触发区、停稳计时、越线与离区状态机，默认雾只遮蔽车端视觉",
                "release_condition": "官方练习软件实测与任务细则比对",
                "status": "open_p1",
                "sources": ["A01", "V01"],
            },
            {
                "id": "P1-2",
                "priority": "P1",
                "topic": "加罚、抵扣、同分、发车与重置口径",
                "conservative_design": "所有事实事件独立落盘并保留原始双时钟，不写死任何第 22 届离散加罚分值",
                "release_condition": "正式计分表发布后按版本号重算回放",
                "status": "open_p1",
                "sources": ["A01", "A02"],
            },
        ],
        "historical_21st_reference": {
            "note": "仅作方法对照与回归测试，禁止直接照搬到第 22 届。",
            "versions": [
                {
                    "version": "2026-02 区域赛手册",
                    "core_arena_m": [5.0, 4.0],
                    "gates_per_lap": 6,
                    "min_gates_to_pass": 5,
                    "collision_penalty_s": 20,
                    "wrong_branch_penalty_s": 30,
                    "traffic_rule_penalty_s": 40,
                    "coin_bonus_s": -5,
                    "max_run_s": 600,
                    "status": "rule_written",
                    "sources": ["M03"],
                },
                {
                    "version": "2026-03-02 通知",
                    "core_arena_m": [4.0, 3.0],
                    "vehicle_max_cm": [35, 22, 15],
                    "status": "rule_written",
                    "sources": ["M04"],
                },
                {
                    "version": "2026-06 现场手册 V1",
                    "core_arena_m": [5.0, 4.0],
                    "white_cloth_m": [5.5, 4.5],
                    "outer_space_m": [8.0, 7.0],
                    "prep_max_s": 60,
                    "session_total_s": 720,
                    "max_official_attempts": 3,
                    "status": "rule_written",
                    "sources": ["M06", "M07", "H02", "H03", "H04"],
                },
                {
                    "version": "2026-07 区域赛手册 V3.0（队伍自述）",
                    "gates_per_lap": 6,
                    "min_gates_to_pass": 5,
                    "collision_penalty_s": 20,
                    "wrong_branch_penalty_s": 30,
                    "coin_bonus_s": -3,
                    "traffic_lights_and_speed_limit_removed": True,
                    "camera_max_height_cm": 15,
                    "status": "team_reported",
                    "sources": ["R03"],
                },
            ],
        },
    }


def sample_oval_centerline(
    c1: tuple[float, float],
    c2: tuple[float, float],
    r_center: float,
    half_width: float,
    straight_step_m: float = 0.01,
) -> tuple[list[dict[str, Any]], float]:
    """Sample a counterclockwise stadium oval starting from bottom straight left end."""
    x1, y1 = c1
    x2, y2 = c2
    straight_len = x2 - x1
    assert math.isclose(y1, y2), "Stadium centers must share y coordinate"
    assert straight_len > 0

    n_straight = max(1, math.ceil(straight_len / straight_step_m))
    n_arc = max(1, math.ceil((math.pi * r_center) / straight_step_m))

    rows: list[dict[str, Any]] = []
    s_acc = 0.0
    idx = 0

    def append_pt(
        x: float,
        y: float,
        heading: float,
        curvature: float,
        segment: str,
        s_val: float,
    ) -> None:
        nonlocal idx
        # Left normal (-sin, cos) points inward for CCW oval; right normal points outward.
        nx_in = -math.sin(heading)
        ny_in = math.cos(heading)
        inner_x = x + half_width * nx_in
        inner_y = y + half_width * ny_in
        outer_x = x - half_width * nx_in
        outer_y = y - half_width * ny_in
        rows.append(
            {
                "idx": idx,
                "s_m": round(s_val, 6),
                "x_m": round(x, 6),
                "y_m": round(y, 6),
                "heading_rad": round(heading, 6),
                "curvature_inv_m": round(curvature, 6),
                "inner_x_m": round(inner_x, 6),
                "inner_y_m": round(inner_y, 6),
                "outer_x_m": round(outer_x, 6),
                "outer_y_m": round(outer_y, 6),
                "segment": segment,
            }
        )
        idx += 1

    # 1. Bottom straight: (x1, y1 - r) -> (x2, y1 - r)
    ds_str = straight_len / n_straight
    for k in range(n_straight):
        x = x1 + k * ds_str
        y = y1 - r_center
        append_pt(x, y, 0.0, 0.0, "bottom_straight", s_acc)
        s_acc += ds_str

    # 2. Right semicircle: theta -pi/2 -> +pi/2
    dtheta = math.pi / n_arc
    ds_arc = r_center * dtheta
    for k in range(n_arc):
        theta = -0.5 * math.pi + k * dtheta
        x = x2 + r_center * math.cos(theta)
        y = y2 + r_center * math.sin(theta)
        heading = theta + 0.5 * math.pi
        append_pt(x, y, heading, 1.0 / r_center, "right_arc", s_acc)
        s_acc += ds_arc

    # 3. Top straight: (x2, y1 + r) -> (x1, y1 + r)
    for k in range(n_straight):
        x = x2 - k * ds_str
        y = y1 + r_center
        append_pt(x, y, math.pi, 0.0, "top_straight", s_acc)
        s_acc += ds_str

    # 4. Left semicircle: theta +pi/2 -> +3*pi/2
    for k in range(n_arc):
        theta = 0.5 * math.pi + k * dtheta
        x = x1 + r_center * math.cos(theta)
        y = y1 + r_center * math.sin(theta)
        heading = (theta + 0.5 * math.pi) % (2.0 * math.pi)
        if heading > math.pi:
            heading -= 2.0 * math.pi
        append_pt(x, y, heading, 1.0 / r_center, "left_arc", s_acc)
        s_acc += ds_arc

    # Closure point duplicating start position
    append_pt(x1, y1 - r_center, 0.0, 0.0, "closure", s_acc)
    return rows, s_acc


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    fieldnames = [
        "idx",
        "s_m",
        "x_m",
        "y_m",
        "heading_rad",
        "curvature_inv_m",
        "inner_x_m",
        "inner_y_m",
        "outer_x_m",
        "outer_y_m",
        "segment",
    ]
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def build_21_oval() -> tuple[dict[str, Any], list[dict[str, Any]]]:
    rows, total_len = sample_oval_centerline(
        c1=(1.70, 2.00),
        c2=(3.30, 2.00),
        r_center=1.30,
        half_width=0.20,
        straight_step_m=0.01,
    )
    scene = {
        "schema_version": "1.0.0",
        "scene_id": "21_oval_baseline",
        "title": "第 21 届人工智能模型组 5×4 m 示例环道",
        "coordinate_frame": {
            "origin": "bottom_left_of_core_arena",
            "axes": "+x right, +y up",
            "unit": "m",
        },
        "arena": {
            "core_width_m": 5.00,
            "core_height_m": 4.00,
            "white_cloth_width_m": 5.50,
            "white_cloth_height_m": 4.50,
            "outer_space_min_m": [8.00, 7.00],
            "sources": ["M03", "M06", "H02", "F01"],
        },
        "track": {
            "shape": "stadium_oval",
            "center_left_m": [1.70, 2.00],
            "center_right_m": [3.30, 2.00],
            "straight_length_m": 1.60,
            "radius_inner_m": 1.10,
            "radius_center_m": 1.30,
            "radius_outer_m": 1.50,
            "road_width_m": 0.40,
            "margin_left_right_m": 0.20,
            "margin_top_bottom_m": 0.50,
            "closed_centerline_length_m": round(total_len, 6),
            "sample_csv": "data/samples/21_oval.csv",
            "sample_count": len(rows),
            "sources": ["F01"],
        },
        "historical_feb_checkers": {
            "status": "rule_written_historical",
            "note": "仅用于第 21 届 2 月版裁判回归测试，不可用于第 22 届。",
            "arch_finish": {"id": "arch_finish", "x_m": 2.50, "y_m": 0.70, "normal": [1.0, 0.0], "half_width_m": 0.28},
            "hidden_gates": [
                {"id": "gate_1", "x_m": 3.30, "y_m": 0.70, "normal": [1.0, 0.0], "half_width_m": 0.28},
                {"id": "gate_2", "x_m": 4.60, "y_m": 2.00, "normal": [0.0, 1.0], "half_width_m": 0.28},
                {"id": "gate_3", "x_m": 3.30, "y_m": 3.30, "normal": [-1.0, 0.0], "half_width_m": 0.28},
                {"id": "gate_4", "x_m": 1.70, "y_m": 3.30, "normal": [-1.0, 0.0], "half_width_m": 0.28},
                {"id": "gate_5", "x_m": 0.40, "y_m": 2.00, "normal": [0.0, -1.0], "half_width_m": 0.28},
                {"id": "gate_6", "x_m": 1.70, "y_m": 0.70, "normal": [1.0, 0.0], "half_width_m": 0.28},
            ],
            "sample_coins": [
                {"id": "coin_1", "x_m": 3.95, "y_m": 0.87, "radius_m": 0.14},
                {"id": "coin_2", "x_m": 4.43, "y_m": 2.65, "radius_m": 0.14},
                {"id": "coin_3", "x_m": 2.50, "y_m": 3.30, "radius_m": 0.14},
                {"id": "coin_4", "x_m": 0.57, "y_m": 1.35, "radius_m": 0.14},
            ],
            "sources": ["M03"],
        },
    }
    return scene, rows


def build_22_fog_lab() -> tuple[dict[str, Any], list[dict[str, Any]]]:
    rows, total_len = sample_oval_centerline(
        c1=(0.95, 1.20),
        c2=(2.25, 1.20),
        r_center=0.58,
        half_width=0.25,
        straight_step_m=0.01,
    )
    scene = {
        "schema_version": "1.0.0",
        "scene_id": "22_fog_lab",
        "title": "第 22 届雾境驰援最小闭环实验场（工程假设样板）",
        "coordinate_frame": {
            "origin": "inner_bottom_left_of_yellow_border",
            "axes": "+x right, +y up",
            "unit": "m",
        },
        "arena": {
            "surface_color": "blue",
            "inner_width_m": 3.20,
            "inner_height_m": 2.40,
            "yellow_border_width_m": 0.05,
            "outer_bounds_m": [-0.05, -0.05, 3.25, 2.45],
            "outer_width_m": 3.30,
            "outer_height_m": 2.50,
            "status": "rule_written",
            "sources": ["A01", "A05"],
        },
        "virtual_road": {
            "status": "engineering_assumption",
            "note": "未对 21 届赛道直接等比缩放（等比 0.60 会导致路宽仅 0.24 m < 0.30 m 车宽上限），按阿克曼扫掠重设为 0.50 m 宽。",
            "shape": "stadium_oval",
            "center_left_m": [0.95, 1.20],
            "center_right_m": [2.25, 1.20],
            "straight_length_m": 1.30,
            "radius_inner_m": 0.33,
            "radius_center_m": 0.58,
            "radius_outer_m": 0.83,
            "road_width_m": 0.50,
            "margin_left_right_m": 0.12,
            "margin_top_bottom_m": 0.37,
            "closed_centerline_length_m": round(total_len, 6),
            "sample_csv": "data/samples/22_fog_lab.csv",
            "sample_count": len(rows),
        },
        "fog_zones": [
            {
                "id": "fog_main_bottom",
                "status": "engineering_assumption",
                "outer_rect_m": [1.18, 0.22, 2.12, 1.02],
                "core_rect_m": [1.36, 0.35, 1.94, 0.89],
                "ramp_width_m": 0.18,
                "max_fog_alpha": 0.98,
                "affects_onboard_vision": True,
                "affects_referee_view": False,
                "affects_range_sensor": False,
                "sources": ["A01", "V01"],
            }
        ],
        "physical_obstacles": [
            {
                "id": "cyl_fog_1",
                "kind": "cylinder",
                "x_m": 1.68,
                "y_m": 0.59,
                "radius_m": 0.06,
                "height_m": 0.30,
                "collidable": True,
                "range_detectable": True,
                "in_fog_zone": True,
                "status": "engineering_assumption",
                "sources": ["A01", "A04"],
            },
            {
                "id": "cyl_aux_2",
                "kind": "cylinder",
                "x_m": 1.55,
                "y_m": 2.12,
                "radius_m": 0.06,
                "height_m": 0.30,
                "collidable": True,
                "range_detectable": True,
                "in_fog_zone": False,
                "status": "engineering_assumption",
                "sources": ["A01", "A04"],
            },
        ],
        "traversable_terrain": [
            {
                "id": "mound_1",
                "kind": "low_mound",
                "x_m": 2.24,
                "y_m": 0.62,
                "radius_m": 0.12,
                "height_m": 0.015,
                "traversable": True,
                "collidable": False,
                "imu_vibration_g": 0.18,
                "sources": ["A01", "A04"],
            },
            {
                "id": "mound_2",
                "kind": "low_mound",
                "x_m": 1.15,
                "y_m": 1.78,
                "radius_m": 0.11,
                "height_m": 0.015,
                "traversable": True,
                "collidable": False,
                "imu_vibration_g": 0.16,
                "sources": ["A01", "A04"],
            },
            {
                "id": "mound_3",
                "kind": "low_mound",
                "x_m": 0.38,
                "y_m": 1.20,
                "radius_m": 0.11,
                "height_m": 0.015,
                "traversable": True,
                "collidable": False,
                "imu_vibration_g": 0.16,
                "sources": ["A01", "A04"],
            },
            {
                "id": "grid_1",
                "kind": "mesh_patch",
                "rect_m": [2.62, 1.02, 2.98, 1.38],
                "traversable": True,
                "collidable": False,
                "imu_vibration_g": 0.24,
                "sources": ["A01", "A04"],
            },
        ],
        "task_placeholders": {
            "status": "engineering_assumption",
            "note": "仅作可开关几何占位与触发框架演示，不代表第 22 届最终任务位置与计分。",
            "start_zone": {"rect_m": [0.65, 0.37, 1.05, 0.87], "heading_rad": 0.0},
            "crosswalk_and_pedestrian": {
                "enabled": True,
                "crosswalk_rect_m": [2.05, 1.53, 2.25, 2.03],
                "pedestrian_trigger_x_m": 2.35,
            },
            "dwell_zone": {
                "enabled": True,
                "rect_m": [1.55, 1.58, 1.95, 1.98],
                "target_dwell_s": 1.5,
            },
            "sign_placeholders": [
                {"id": "sign_red_1", "kind": "red_panel", "x_m": 1.28, "y_m": 0.94, "yaw_rad": -1.57},
                {"id": "sign_code_1", "kind": "coded_panel", "x_m": 2.20, "y_m": 0.94, "yaw_rad": -1.57},
                {"id": "sign_num_1", "kind": "numbered_arrow_panel", "x_m": 2.38, "y_m": 1.55, "yaw_rad": 3.14},
            ],
        },
        "display_config": {
            "panel_min_width_px": 720,
            "panel_min_height_px": 1080,
            "top_view": {"width_px": 720, "height_px": 540},
            "first_person": {"width_px": 720, "height_px": 540, "fov_deg": 78.0, "camera_height_m": 0.11},
            "display_delay_ms": 80,
            "background_mode": "pure_synthetic",
        },
        "sensor_config": {
            "tof_array": {
                "mount_offset_x_m": 0.22,
                "mount_offset_y_m": 0.0,
                "fov_deg": 56.0,
                "num_beams": 15,
                "min_range_m": 0.03,
                "max_range_m": 1.60,
                "noise_std_m": 0.004,
            }
        },
    }
    return scene, rows


def main() -> None:
    SCENES_DIR.mkdir(parents=True, exist_ok=True)
    SAMPLES_DIR.mkdir(parents=True, exist_ok=True)

    constraints = build_constraints()
    constraints_path = DATA_DIR / "constraints.json"
    constraints_path.write_text(json.dumps(constraints, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    scene_21, rows_21 = build_21_oval()
    (SCENES_DIR / "21_oval.json").write_text(json.dumps(scene_21, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    write_csv(SAMPLES_DIR / "21_oval.csv", rows_21)

    scene_22, rows_22 = build_22_fog_lab()
    (SCENES_DIR / "22_fog_lab.json").write_text(json.dumps(scene_22, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    write_csv(SAMPLES_DIR / "22_fog_lab.csv", rows_22)

    # Geometric sanity printout
    expected_21 = 3.20 + 2.0 * math.pi * 1.30
    actual_21 = rows_21[-1]["s_m"]
    assert abs(expected_21 - actual_21) < 1e-4
    print(f"[OK] constraints.json written ({len(constraints['open_questions'])} open items)")
    print(f"[OK] 21_oval: {len(rows_21)} samples, closed length = {actual_21:.6f} m (theory {expected_21:.6f} m)")
    print(f"[OK] 22_fog_lab: {len(rows_22)} samples, closed length = {rows_22[-1]['s_m']:.6f} m, inner 3.20x2.40 m")


if __name__ == "__main__":
    main()
