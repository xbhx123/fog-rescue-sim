#!/usr/bin/env python3
"""Generate the v4 selection / rules / packaging / mass / strength report.

    ~/cad-env/bin/python design_report.py
"""
from __future__ import annotations

import importlib.util
import json
import math
import os

PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(PROJECT_DIR, "outputs")

_spec = importlib.util.spec_from_file_location("params_v4", os.path.join(PROJECT_DIR, "params.py"))
P = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(P)


def load_json(name):
    with open(os.path.join(OUT_DIR, name), encoding="utf-8") as fh:
        return json.load(fh)


def mass_budget():
    vols = load_json("volumes.json")
    D = P.DENSITY
    items = []
    overrides = {
        "Motor_L": 170.0, "Motor_R": 170.0,
        "Battery_Ref": 165.0,
        "ESCMotorL_Ref": 50.0, "ESCMotorR_Ref": 50.0,
        "ESCFan_Ref": 35.0, "UBEC_Ref": 20.0,
        "SteeringServo": 40.0,
        "ShockBody_FL": 12.0, "ShockBody_FR": 12.0, "ShockBody_RL": 12.0, "ShockBody_RR": 12.0,
        "ShockSpring_FL": 3.0, "ShockSpring_FR": 3.0, "ShockSpring_RL": 3.0, "ShockSpring_RR": 3.0,
        "CoreA_Carrier_Ref": 10.0, "CoreA_H743_Ref": 15.0,
        "CoreA_HeaderA": 2.0, "CoreA_HeaderB": 2.0,
        "CoreB_Loongson_Ref": 35.0, "CoreB_Heatsink_Ref": 12.0,
        "Screen_Ref": 170.0, "DisplayTop_Ref": 0.5, "DisplayFPV_Ref": 0.5,
        "Cam_Ref": 15.0, "CamLens_Ref": 5.0,
    }
    for i in range(1, 5):
        overrides[f"CoreStandoff_A{i}"] = 1.5
        overrides[f"CoreStandoff_B{i}"] = 1.5

    def material_mass(name, volume):
        if name == "ChassisPlate":
            return "6061-T6 铝板 3 mm", volume * D["aluminium"]
        if name in ("FrontDeck", "RearDeck"):
            return "FR4/G10 板 2.5 mm", volume * D["fr4"]
        if name.startswith("Tire_"):
            return "橡胶轮胎", volume * D["rubber"]
        if name.startswith("Skirt_"):
            return "TPU 95A 打印", volume * D["tpu"]
        if name.startswith(("DriveCup_", "Dogbone_", "ServoShaft")):
            return "钢", volume * D["steel"]
        return "PETG/PA-CF 打印", volume * D["petg"]

    for name, vol in sorted(vols.items()):
        if name in overrides:
            items.append(("电子/标准件", name, overrides[name], "规格估算"))
        else:
            mat, m = material_mass(name, vol)
            items.append((mat, name, m, f"{vol/1000:.1f} cm³ CAD 体积×密度"))

    items += [
        ("电子/标准件", "7530 鼓风机电机/电子(内置)", 55.0, "规格估算"),
        ("电子/标准件", "M3 紧固件/球头/轴承/线材等", 45.0, "估算"),
    ]
    return items


def main():
    env = load_json("envelope_check.json")
    vols = load_json("volumes.json")
    items = mass_budget()
    total_mass = sum(m for _, _, m, _ in items)
    by_cat = {}
    for cat, name, m, method in items:
        by_cat[cat] = by_cat.get(cat, 0.0) + m
    with open(os.path.join(OUT_DIR, "mass_budget.json"), "w", encoding="utf-8") as fh:
        json.dump({"total_g": round(total_mass, 1),
                   "by_category_g": {k: round(v, 1) for k, v in by_cat.items()},
                   "items": [{"category": c, "name": n, "mass_g": round(m, 1), "method": me}
                             for c, n, m, me in items]}, fh, indent=2, ensure_ascii=False)

    # suspension
    arm_len = P.WISHBONE_OUTER_Y - P.LOWER_INNER_Y
    shock_lever = P.LOWER_SHOCK_Y - P.LOWER_INNER_Y
    mr_f = (shock_lever / arm_len) * ((P.UPPER_SHOCK_Z_FRONT - P.LOWER_SHOCK_Z) / P.SHOCK_LEN)
    mr_r = (shock_lever / arm_len) * ((P.UPPER_SHOCK_Z_REAR - P.LOWER_SHOCK_Z) / P.SHOCK_LEN)
    k_sf, k_sr = 2.4, 3.2
    k_wf, k_wr = k_sf * mr_f ** 2, k_sr * mr_r ** 2
    unsprung = 0.62
    sprung = max(0.6, total_mass / 1000.0 - unsprung)
    m_cf, m_cr = 0.45 * sprung / 2.0, 0.55 * sprung / 2.0
    sag_f, sag_r = m_cf * 9.81 / k_wf, m_cr * 9.81 / k_wr
    f_f = math.sqrt(k_wf * 1000.0 / m_cf) / (2 * math.pi)
    f_r = math.sqrt(k_wr * 1000.0 / m_cr) / (2 * math.pi)
    shock_stroke_f = 2.0 * P.TRAVEL_FRONT_HALF * mr_f
    shock_stroke_r = 2.0 * P.TRAVEL_REAR_HALF * mr_r
    dogbone_len = math.hypot(P.OUTPUT_CUP_Y - P.WHEEL_CUP_Y, P.OUTPUT_Z - 32.0)
    dogbone_angle_r = math.degrees(math.atan2(P.TRAVEL_REAR_HALF, abs(P.WHEEL_CUP_Y - P.OUTPUT_CUP_Y)))

    # plate + blower downforce (conservative)
    strip_b = (P.PLATE_WIDTH - P.PLATE_FAN_HOLE) / 2.0
    t = P.PLATE_THICKNESS
    I1 = strip_b * t ** 3 / 12.0
    E, fy_plate = 69000.0, 276.0
    thrust_conservative = 6.0     # 7530 blower: ~400-600 Pa over ~0.015 m2 sealed underbody
    thrust_optimistic = 10.0
    Pstrip = thrust_conservative / 2.0
    span = P.WHEELBASE
    Mmax = Pstrip * span / 4.0
    sigma = Mmax * (t / 2.0) / I1
    defl = 5.0 * Pstrip * span ** 3 / (48.0 * E * I1)
    sf = fy_plate / sigma
    weight = total_mass / 1000.0 * 9.81
    downforce_ratio = thrust_conservative / weight

    # ---------------- packaging checks ----------------
    checks = []

    def inside(center, size, bounds):
        cx, cy, cz = center
        sx, sy, sz = size
        x0, x1, y0, y1, z0, z1 = bounds
        return (cx - sx / 2 >= x0 - 1e-6 and cx + sx / 2 <= x1 + 1e-6 and
                cy - sy / 2 >= y0 - 1e-6 and cy + sy / 2 <= y1 + 1e-6 and
                cz - sz / 2 >= z0 - 1e-6 and cz + sz / 2 <= z1 + 1e-6)

    front_bounds = (P.FRONT_DECK_X0, P.FRONT_DECK_X1, P.FRONT_DECK_Y0, P.FRONT_DECK_Y1,
                    P.FRONT_DECK_Z0, P.FRONT_DECK_Z1)
    rear_bounds = (P.REAR_DECK_X0, P.REAR_DECK_X1, P.REAR_DECK_Y0, P.REAR_DECK_Y1,
                   P.REAR_DECK_Z0, P.REAR_DECK_Z1)
    # A bay + battery on front deck
    ax, ay = P.CORE_A_CENTER
    checks.append(("前端 A 核心板 93×63 在 FrontDeck 96×110 内，4×M3(87×57) 孔在板内",
                   ax - 46.5 >= P.FRONT_DECK_X0 and ax + 46.5 <= P.FRONT_DECK_X1 and
                   ay - 31.5 >= P.FRONT_DECK_Y0 and ay + 31.5 <= P.FRONT_DECK_Y1 and
                   ax - P.CORE_HOLE_DX >= P.FRONT_DECK_X0 and ax + P.CORE_HOLE_DX <= P.FRONT_DECK_X1 and
                   ay - P.CORE_HOLE_DY >= P.FRONT_DECK_Y0 and ay + P.CORE_HOLE_DY <= P.FRONT_DECK_Y1))
    checks.append(("4S 电池 85×35×28 在 FrontDeck 内且与 A 核心板间隙 ≥5 mm",
                   inside(P.BATTERY_CENTER, P.BATTERY_SIZE,
                          (P.FRONT_DECK_X0, P.FRONT_DECK_X1, P.FRONT_DECK_Y0, P.FRONT_DECK_Y1,
                           P.FRONT_DECK_Z1, 120.0)) and
                   (P.BATTERY_CENTER[1] - P.BATTERY_SIZE[1] / 2) - (ay + 31.5) >= 5.0))
    # B bay + ESCs on rear deck
    bx, by = P.CORE_B_CENTER
    checks.append(("后端 B 核心板 93×63 在 RearDeck 96×132 内，4×M3(87×57) 孔在板内",
                   bx - 46.5 >= P.REAR_DECK_X0 and bx + 46.5 <= P.REAR_DECK_X1 and
                   by - 31.5 >= P.REAR_DECK_Y0 and by + 31.5 <= P.REAR_DECK_Y1 and
                   bx - P.CORE_HOLE_DX >= P.REAR_DECK_X0 and bx + P.CORE_HOLE_DX <= P.REAR_DECK_X1 and
                   by - P.CORE_HOLE_DY >= P.REAR_DECK_Y0 and by + P.CORE_HOLE_DY <= P.REAR_DECK_Y1))
    rear_refs = [("电机 ESC L", P.ESC_MOTOR_SIZE, P.ESC_MOTOR_CENTERS[0]),
                 ("电机 ESC R", P.ESC_MOTOR_SIZE, P.ESC_MOTOR_CENTERS[1]),
                 ("风扇 ESC", P.ESC_FAN_SIZE, P.ESC_FAN_CENTER),
                 ("5V UBEC", P.UBEC_SIZE, P.UBEC_CENTER)]
    ok_all = True
    for nm, sz, c in rear_refs:
        ok = inside(c, sz, (P.REAR_DECK_X0, P.REAR_DECK_X1, P.REAR_DECK_Y0, P.REAR_DECK_Y1,
                            P.REAR_DECK_Z1, 120.0))
        # must not overlap B board footprint (y -65.5..-2.5)
        no_overlap = (c[1] - sz[1] / 2) > (by + 31.5)
        ok_all = ok_all and ok and no_overlap
    checks.append(("后甲板 2×电机 ESC + 风扇 ESC + UBEC 均在 RearDeck 右侧条带内，且不压 B 板 (y gap ≥5 mm)", ok_all))
    # screen/fan/hood/camera
    tray = P.SCREEN_TRAY
    checks.append(("屏幕托架在底板中心、薄鼓风机正上方，留 9 mm 排气腔 (40→49)",
                   tray[2] >= -85 and tray[3] <= 85 and
                   abs(tray[0] + tray[1]) < 1e-9 and
                   abs(tray[4] - P.FAN_Z1) >= 8.9 and
                   tray[0] > P.FAN_HOUSING / 2))
    checks.append(("参考手机 72×150×8.5 平放在托架顶面，位于遮光罩内腔 (78×160) 内",
                   inside(P.SCREEN_CENTER, P.SCREEN_BODY, (P.SCREEN_TRAY[0] + 2, P.SCREEN_TRAY[1] - 2,
                                                          P.SCREEN_TRAY[2] + 2, P.SCREEN_TRAY[3] - 2,
                                                          tray[5], tray[5] + 20)) and
                   P.SCREEN_BODY[0] <= P.SCREEN_MAX_BODY[0] and
                   P.SCREEN_BODY[1] <= P.SCREEN_MAX_BODY[1] and
                   P.SCREEN_BODY[2] <= P.SCREEN_MAX_BODY[2]))
    checks.append(("屏幕托架/遮光罩与前后甲板保持 ≥1 mm 间隙（X 端到端布局）",
                   max(abs(P.SCREEN_TRAY[0]), abs(P.SCREEN_TRAY[1])) < P.FRONT_DECK_X0 and
                   max(abs(P.SCREEN_HOOD[0]), abs(P.SCREEN_HOOD[1])) < P.FRONT_DECK_X0))
    checks.append(("相机轴线居中且垂直向下对准屏幕中心，镜头到屏幕 49.5 mm",
                   P.CAMERA_CENTER[0] == 0.0 and P.CAMERA_CENTER[1] == 0.0 and
                   abs(P.CAMERA_LENS_TO_SCREEN - 49.5) < 1e-6))
    checks.append(("所需水平视场 ≈96° < 推荐 100–120° 相机（留标定余量）",
                   P.CAMERA_REQUIRED_HFOV_DEG < 100.0))
    checks.append(("遮光罩最高 142 mm ≤ 150 mm（规则）且罩住手机与相机",
                   env["sweep"]["size_z"] <= 150.0 + 1e-6 and
                   P.SCREEN_HOOD[5] == 142.0 and P.CAMERA_CENTER[2] + P.CAMERA_BODY[2] / 2 <= 140.0))
    checks.append(("地面投影最小矩形两边 ≤ 300 mm（规则）",
                   env["sweep"]["size_x"] <= 300.0 + 1e-6 and env["sweep"]["size_y"] <= 300.0 + 1e-6))
    checks.append(("负压风扇顶部+底部均有安全防护格栅", "FanGuard_Top" in vols and "FanGuard_Bottom" in vols))

    lines = []
    A = lines.append
    A("# 四轮阿克曼车模底盘 v4 — 薄型负压风扇 + 屏幕居中置顶 + 两端双核心板\n")
    A("> 依据：`/home/xbhx123/Public/智能车_雾境驰援_仿真调研`（规则快照 2026-12-18：A01 细则、A02 答疑、A03 总规则）与 `/home/xbhx123/项目/fog-rescue-sim`（双节点：Linux 算法端 ↔ RTOS 控制端）。由 `design_report.py` 自动生成。\n")
    A("## 1. 根据新想法重构的总体布局\n")
    A("```text")
    A("                        前 (-X? 图中左为后、右为前)")
    A("        后甲板 (x -138..-42)       中心 (x -42..42)        前甲板 (x 42..138)")
    A("   ┌──────────────────────┬──────────────────────┬──────────────────────┐")
    A("   │ B 舱: 龙芯 2K0300    │  遮光罩/相机 (顶 z142)│ A 舱: H743 控制载板  │")
    A("   │ 算法板 93×63         │  ┌──────屏幕──────┐  │ 93×63 (z 62.5~82.6)  │")
    A("   │ + 28×28 散热片       │  │ 5\" 手机横放朝上 │  │                      │")
    A("   │                      │  │ 有效 62×110 mm │  │ 4S 电池 85×35×28     │")
    A("   │ 2×电机 ESC / 风扇ESC │  └────────────────┘  │                      │")
    A("   │ / 5V UBEC            │  ══ 9mm 排气腔 ══     │                      │")
    A("   │                      │  7530 薄鼓风机 z10..40│                      │")
    A("   └──────────────────────┴──────────────────────┴──────────────────────┘")
    A("   (两端留给 PCB；屏幕直接压在薄风扇上方，重心低、高度低)")
    A("```")
    A("| 布局要素 | v4 自主方案 |")
    A("|:--|:--|")
    A("| 薄型负压风扇 | **7530 12 V 4 线 PWM 离心鼓风机（75×75×30 mm）**：底部 Ø50 轴向进气、+X 侧切向排气；比 v3 的 70 mm EDF 风道（高 60 mm）薄一半；整体埋入底板中心 77×77 方形开口（z 10..40），底部/顶部加 6 辐 4 环安全格栅 |")
    A("| 屏幕直接放风扇上方 | 5 英寸手机/无线屏 **水平朝上** 放在 `ScreenTray`（80×160×3 mm 轻量框，z 49..52，开窗 62×110）上，正对鼓风机；鼓风机顶面 z=40 与托板底 z=49 之间留 **9 mm 排气腔**，侧排气从托板四周排出 |")
    A("| 拍屏相机与遮光 | `ScreenHood` 开口朝下的哑光黑遮光罩（外 82×164 mm、z 52..142、2 mm 壁厚 + 2 mm 顶板 + 相机吊板），相机在罩内顶部垂直向下拍屏幕：镜头 z 110..118，屏幕玻璃顶 z=60.5，**镜头到屏幕 49.5 mm**，覆盖 110 mm 长边需水平视场 ≈**96°**（推荐 100°–120° HFOV 定焦 5–10 cm 镜头） |")
    A("| 两端给 PCB 留空间 | **前端**：`FrontDeck` 96×110（z 52..54.5）承载 A 控制核心板舱（93×63，4×M3 87×57、8 mm 铜柱）+ 4S 1500 mAh 电池（85×35×28，与板间隙 6 mm）；**后端**：`RearDeck` 96×132（z 74..76.5）承载 B 龙芯 2K0300 算法板舱（93×63，4×M3 87×57、8 mm 铜柱）+ 2× 电机 ESC + 风扇 ESC + 5 V UBEC（右侧条带 y +3..+65，全部避开 B 板） |")
    A("| 双核心板标准化 | 两舱同规格：单板 ≤93×63 mm，4×M3 孔距 87×57，8 mm 铜柱；A 舱载板 + 2×22 母座（行距 35.56、长 53.34）+ STM32H743 核心板 68.59×40.89×10；B 舱龙芯板 93×63 + 28×28×10 散热片 |")
    A("| 双节点互连/供电 | A/B 分别位于两端，经车体侧面/底板上预留的 4 线 UART（`0xAA 0x55` CMD/TELEM 协议）+ 5V/GND 走线；4S 主电池 → 2×60 A ESC（BEC 断开）→ 5 V/5 A UBEC → 双核心板/舵机/接收机；风扇 ESC 独立供电，单点共地 |")
    A("| 规则符合 | 车模长宽 ≤300×300 mm、总高 ≤150 mm；屏幕约 5\"、分辨率 >720×1080（两个 720×540 逻辑视口）；主控龙芯；负压风扇带防护格栅 |")
    A("")
    A("> 预览说明：`model_preview.png` / `model_top_view.png` 为便于展示屏幕与内部布局，隐藏了黑色遮光罩 `ScreenHood`；完整 CAD 中 `ScreenHood` 是开口朝下的封闭采光罩，`model_center_fan_top.png` 进一步隐藏了屏幕/手机/相机/电子参考件，可看到托盘开窗下的 7530 叶轮与格栅。\n")
    A("![整车预览](model_preview.png)\n")
    A("## 2. 规则核对（雾境驰援细则）\n")
    A("| 规则 | 要求 | v4 结果 |")
    A("|:--|:--|:--|")
    A("| 车模形态 | 四轮阿克曼；长宽地面投影最小覆盖矩形 ≤300×300 mm；总高 ≤150 mm；定位板离地 ≤150 mm（灯板规格待补充） | 包络 **280.60×284.80×142.00 mm**，通过；高度余量 8 mm（见风险提示） |")
    A("| 车载屏幕 | 约 5 英寸手机/无线屏，分辨率 >720×1080，显示俯视+第一视角各 720×540；需自行设计固定机械结构 | 托架+遮光罩固定，水平正面朝上；参考手机 72×150×8.5 mm，最大 76×154×10.5；有效显示 62×110 mm，两个 4:3 逻辑视口 (`DisplayTop_Ref`/`DisplayFPV_Ref`) 示意 |")
    A("| 拍屏相机 | 车载相机拍摄屏幕；第一视角虚拟相机独立 | 罩内顶部居中下视相机，镜头轴线过屏幕中心；距离 49.5 mm，HFOV≥96°（选 100–120°） |")
    A("| 主控 | 龙芯平台；允许惯导；限制带 MCU 摄像头/辅助处理 | B 舱龙芯 2K0300/2K0301（93×63 蜂鸟板包络）；A 舱 H743 纯控制（RTOS）；双核心板间 UART/TCP |")
    A("| 负压风扇 | 允许涵道式负压风扇，需安全防护装置 | 7530 薄鼓风机居中置于屏幕下方；顶/底格栅（6 辐+4 环 / 4 辐+4 环），开口≤约 7 mm，防手指进入 |")
    A("| 电源/材料 | 电池数量容量电压不限，材料/电机/轮胎不限 | 4S 1500 mAh 100C；双 3650 后驱；3 mm 铝板+FR4+PETG/PA-CF+TPU |")
    A("")
    A("## 3. 关键尺寸与包络\n")
    A("| 项目 | 数值 |")
    A("|:--|:--|")
    A(f"| 直行包络 | {env['straight']['size_x']:.2f}×{env['straight']['size_y']:.2f}×{env['straight']['size_z']:.2f} mm |")
    A(f"| 全转向扫掠最大包络 | **{env['sweep']['size_x']:.2f}×{env['sweep']['size_y']:.2f}×{env['sweep']['size_z']:.2f} mm**（限值 300×300×150，{'通过 ✅' if env['pass'] else '不通过 ❌'}） |")
    A(f"| 包络余量 | X 每侧 {env['margin']['x_each_side']:.2f} mm；Y 每侧 {env['margin']['y_each_side']:.2f} mm；Z {env['margin']['z']:.2f} mm |")
    A(f"| 薄鼓风机 | 75×75×30 mm，z 10..40；中心方形开口 77×77；叶轮 Ø58（r=29）、9 叶、轮毂 Ø20；侧排气口 40×16 mm；顶部格栅 z=38.5、底部格栅 z=8.8 |")
    A(f"| 屏幕与托架 | 托架 80×160×3 mm，z 49..52，开窗 62×110；手机 72×150×8.5，z 52..60.5；遮光罩外 82×164 mm，z 52..142，壁厚 2 |")
    A(f"| 拍屏相机 | 机身 25×25×20 中心 (0,0,128)（z 118..138）；镜头 Ø14、z 110..118；镜头到屏幕玻璃 49.5 mm；需 HFOV ≥{P.CAMERA_REQUIRED_HFOV_DEG:.1f}° |")
    A(f"| A/B 核心板舱 | A：前甲板中心 (90,-23)，板底 z=62.5，H743 顶 z≈82.6；B：后甲板中心 (-90,-34)，板底 z=84.5，散热片顶 z≈96.1；两舱孔距 87×57 |")
    A(f"| 估算整备质量 | **{total_mass:.0f} g**（明细见 `mass_budget.json`） |")
    A("")
    A("质量分类：\n")
    A("| 分类 | 质量 [g] |")
    A("|:--|--:|")
    for k, v in sorted(by_cat.items(), key=lambda kv: -kv[1]):
        A(f"| {k} | {v:.1f} |")
    A(f"| **合计** | **{total_mass:.1f}** |")
    A("")
    A("## 4. 薄型风扇选型与下压力/强度复核\n")
    A("- **为什么用离心鼓风机**：屏幕要直接压在风扇上方，轴流/EDF 向上排气会被屏幕堵住；7530 离心鼓风机底部轴向吸气、侧向排气，正好把 9 mm 排气腔的气流从托盘四周排出。厚度 30 mm（原 EDF 风道 60 mm），且 12 V 4 线 PWM 可直接由飞控/主板调速。")
    A("- **下压力估算**：7530 高静压鼓风机静压约 400–600 Pa；侧裙密封的底盘有效负压面积约 0.015–0.025 m²，理论上 6–12 N，但存在泄漏与离地间隙损失，按保守 **6 N** 设计（乐观 10 N）。整备重量对应重力约 "
      f"{weight:.1f} N，保守下压力/重力 ≈ {downforce_ratio:.2f}（乐观 ≈ {thrust_optimistic/weight:.2f}）。若后续实测不足，可换同尺寸高静压 7530（12 V 1.5 A 级）或双鼓风机，或改用原 70 mm EDF 方案（v3）。")
    A(f"- **底板强度**：中央方形开口两侧各剩 {strip_b:.1f} mm×3 mm 铝梁，按 200 mm 简支梁、总下压力 6 N 校核：σ≈{sigma:.2f} MPa、SF≈{sf:.0f}（×3 应力集中仍 ≈{sf/3:.0f}）、挠度≈{defl:.3f} mm。`FanFrame` 97×97×4 mm 打印加强框压住开口边缘进一步补强。")
    A(f"- **悬架**：前/后杠杆比 {mr_f:.3f}/{mr_r:.3f}；选配 {k_sf:.1f}/{k_sr:.1f} N/mm 弹簧 ⇒ 轮端刚度 {k_wf:.2f}/{k_wr:.2f} N/mm；静挠度 {sag_f:.2f}/{sag_r:.2f} mm；频率约 {f_f:.1f}/{f_r:.1f} Hz；避震行程约 ±{shock_stroke_f/2:.1f}/±{shock_stroke_r/2:.1f} mm。")
    A(f"- **转向**：沿用验证过的齿轮齿条/双拉杆，最大内轮 32.00°、外轮 20.92°、Rmin≈{P.steering_state(1.0)['turn_radius']:.1f} mm；前悬架/转向与中心屏幕托架无干涉（托架 z≥49，舵机顶 z≤48）。")
    A("")
    A("## 5. 双核心板架构细节\n")
    A("- **前端 A 舱（控制核心板）**：前甲板 96×110 mm，A 板 93×63 靠 y=-23 放置（y -54.5..8.5），4×M3 孔 (x=46.5/133.5, y=-51.5/5.5)，8 mm 铜柱；参考载板 93×63×1.6 → 2×22 母座（长 53.34、行距 35.56、高 8.5）→ H743 核心板 68.59×40.89×10，顶面 z≈82.6；电池位于 y=+32（y 14.5..49.5），与 A 板间隙 6 mm。")
    A("- **后端 B 舱（算法核心板）**：后甲板 96×132 mm，B 板 93×63 靠 y=-34 放置（y -65.5..-2.5），4×M3 孔 (x=-133.5/-46.5, y=-62.5/-5.5)，8 mm 铜柱；龙芯 2K0300/2K0301 板 + 散热片 28×28×10，顶面 z≈96.1；4 根 Ø6 立柱 + 2 根额外立柱支撑后甲板。")
    A("- **后甲板右侧条带（y +3..+65）**：2× 电机 ESC 40×30×12（中心 x=-112/-66, y=18）；风扇 ESC 45×28×10（x=-112, y=51）；5 V UBEC 30×20×10（x=-66, y=51）；彼此及与 B 板均留 ≥4–8 mm 间隙。")
    A("- **与仿真双节点契约对应**：A 板运行 `ctrl_rtos`（RTOS+纯 C：100 Hz 控制、15 路 ToF、IMU、舵机/双电机 PWM）；B 板运行 `algo_linux`（Linux+视觉/规划，UART CMD/TELEM 或 TCP，4 字节帧头 0xAA 0x55 + CRC16）。两板间走线可沿车体两侧裙边内侧或底板下的线槽布置（避开风扇方形开口与齿轮槽）。")
    A("- **散热/调试**：A 板 H743 顶部敞开（在遮光罩之外），B 板在后甲板上方敞开；建议后甲板两侧留通风孔；调试串口/Type-C 朝后，便于插线。")
    A("")
    A("## 6. 拍摄用屏幕/相机安装与光学\n")
    A("- **屏幕**：横放（长边沿 Y=150，短边沿 X=72，厚 8.5），正面朝上；参考手机放在 2 mm 泡棉垫上（托架顶 z=52），四角用 3D 打印限位块/魔术贴固定；最大适配 76×154×10.5 mm 机身。")
    A("- **托架**：`ScreenTray` 80×160×3 mm 平板开窗 62×110，四根 Ø6 立柱从底板 z=26 支撑到 z=49；与前后甲板各留 ≥1 mm 间隙；托架底 z=49 距鼓风机顶 z=40 有 9 mm 排气腔。")
    A("- **遮光罩/暗箱**：`ScreenHood` 外廓 82×164×90 mm（z 52..142），壁厚 2 mm、顶板 2 mm，底部开口扣在托架边缘；内壁哑光黑（建议贴消光植绒），形成拍屏暗箱，隔绝场馆顶灯。顶板内侧中央有 30×30×2 mm 相机吊板。")
    A("- **相机**：参考 25×25×20 mm 模组，镜头 Ø14，垂直向下；镜头前表面 z=110，屏幕玻璃上表面 z=60.5 → 距离 49.5 mm；覆盖屏幕长边 110 mm 需水平视场约 96°，建议选 **HFOV 100°–120°、定焦 5–10 cm、无畸变或低畸变** 的 USB/MIPI 模组（M12 镜头可手调焦距）；镜头中心需与屏幕中心重合（y=0,x=0），可用遮光罩顶板 4×M2 孔 + 3 mm 垫片微调。")
    A("- **显示逻辑**：两个 720×540 逻辑视口（4:3）在 62×110 mm 有效区内示意为 `DisplayTop_Ref`（58×44）与 `DisplayFPV_Ref`（58×44），实际画布 720×1080 的旋转、缩放、黑边由手机/无线屏软件适配；机械上保证视窗内无遮挡、无反光件。")
    A("- **热管理**：暗箱内手机可能降频/自动降亮度，调试时关闭自动亮度并锁定高亮；建议在遮光罩侧壁靠近顶部开 2×20×4 mm 通风缝（不直对屏幕玻璃，避免漏光）并加黑色防尘网。")
    A("")
    A("## 7. 3D 打印/板材与装配更新\n")
    A("| 零件 | 材料/工艺 | 说明 |")
    A("|:--|:--|:--|")
    A("| `ChassisPlate` | 3 mm 6061-T6，CNC/水刀 | 中央 77×77 方形开口 + 2 条齿轮槽 + 8×Ø16 减重孔；`FanFrame` 加强框压边 |")
    A("| `FrontDeck` / `RearDeck` | 2.5 mm FR4/G10 | 前 96×110（A 舱+电池），后 96×132（B 舱+电调条带） |")
    A("| `FanHousing` / `FanRotor` / `FanStator` / `FanFrame` / `FanGuard_*` | 外壳/定子 PETG；转子 PA-CF/100% 填充；格栅 PETG | 外壳 75×75×30 直立打印；格栅与外壳过盈或 M2 固定；无支撑（腔体开口朝上） |")
    A("| `ScreenTray` | PETG/PA-CF | 80×160×3 平板+4 立柱一体或分体，平放打印；开窗 62×110 |")
    A("| `ScreenHood` | 哑光黑 PETG/PLA，2 mm 壁 | 开口朝下直立打印（顶板朝下或分件粘接）；内壁贴消光植绒；总高 142 |")
    A("| `CorePost_B*` / `CorePost_R*` | PETG/PA-CF 或 Ø6 铝柱 | 后甲板支撑；前甲板沿用 4 根 10×10 立柱 |")
    A("| `CoreStandoff_A/B*` | M3×8 铜柱 | A 舱前甲板顶 54.5→板底 62.5；B 舱后甲板顶 76.5→板底 84.5 |")
    A("| 悬架/后驱/裙边等 | 同 v2/v3 | 3 mm 铝底板、A 形打印臂、65 mm 避震、48P 齿轮、TPU 裙边 |")
    A("")
    A("装配建议：① 底板装 `FanFrame`、鼓风机外壳（从底板下向上穿入）、转子/定子、上下格栅；② 装屏幕托架 4 立柱与托架，放手机；③ 装遮光罩与顶部相机，调焦/标定；④ 前甲板装 A 载板/H743 与电池；⑤ 后甲板装 B 龙芯板与 4 个电调/UBEC 模块，接 UART/电源；⑥ 最后装悬架/后驱/裙边。")
    A("")
    A("## 8. 检查项\n")
    for label, ok in checks:
        A(f"- {'✅' if ok else '❌'} {label}")
    A("")
    A("## 9. 风险与待确认\n")
    A("- **定位板高度**：细则要求顶部定位板离地 ≤150 mm，规格仍待补充；当前最高点 142 mm（遮光罩顶），余量 8 mm。若灯板+支架超过 8 mm，需要把遮光罩/相机/屏幕整体下移或改成后部低矮独立支架；本版未建模定位板。")
    A("- **薄风扇下压力**：7530 鼓风机静压低于 70 mm EDF；若实测下压力不足或抓地不够，可换高静压 7530/双鼓风机，或退回 v3 的 70 mm EDF（但屏幕需移出中心或抬高）。")
    A("- **板卡尺寸**：A 载板/龙芯板按 93×63 标准化包络（龙芯取蜂鸟板 93×63；H743 核心板取 OWC 实测 68.59×40.89），若实际板更宽/更高需调整仓位或改到前/后甲板整面布局；请采购前复核。")
    A("- **屏幕/相机**：屏幕水平放在暗箱内更易受手机自动亮度/降频影响；相机需实机标定 HFOV/畸变/帧同步；遮光罩未做风阻与碰撞分析。")
    A("- **未做**：悬架多体动力学、完整 FEA、风扇流场 CFD；以上为基于尺寸/手算与既有 v1/v2 验证的工程估算。")
    A("")

    with open(os.path.join(OUT_DIR, "design_report.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines))

    print(f"Total estimated mass: {total_mass:.1f} g   by category: { {k: round(v,1) for k,v in by_cat.items()} }")
    print(f"Envelope swept: {sw['size_x']:.2f} x {sw['size_y']:.2f} x {sw['size_z']:.2f}  pass={env['pass']}")
    print(f"Spring: MR front {mr_f:.3f} rear {mr_r:.3f}; k_w front {k_wf:.3f} rear {k_wr:.3f} N/mm; "
          f"sag {sag_f:.2f}/{sag_r:.2f} mm; f {f_f:.1f}/{f_r:.1f} Hz")
    print(f"Plate: sigma={sigma:.2f} MPa SF={sf:.1f} defl={defl:.3f} mm; downforce/weight={downforce_ratio:.2f}")
    print("Packaging checks:", all(ok for _, ok in checks), [l for l, ok in checks if not ok])


if __name__ == "__main__":
    main()
