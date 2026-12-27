#!/usr/bin/env python3
"""Generate the v3 selection / rules / packaging / mass / strength report.

    ~/cad-env/bin/python design_report.py
"""
from __future__ import annotations

import importlib.util
import json
import math
import os

PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(PROJECT_DIR, "outputs")

_spec = importlib.util.spec_from_file_location("params_v3", os.path.join(PROJECT_DIR, "params.py"))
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
        # dual core board architecture (reference envelopes)
        "CoreA_Carrier_Ref": 10.0, "CoreA_H743_Ref": 15.0,
        "CoreA_HeaderA": 2.0, "CoreA_HeaderB": 2.0,
        "CoreB_Loongson_Ref": 35.0, "CoreB_Heatsink_Ref": 12.0,
        # shooting screen + camera
        "Screen_Ref": 170.0, "DisplayTop_Ref": 0.5, "DisplayFPV_Ref": 0.5,
        "Cam_Ref": 15.0, "CamLens_Ref": 5.0,
    }
    for i in range(1, 5):
        for tag in ("A", "B"):
            overrides[f"CoreStandoff_{tag}{i}"] = 1.5

    def material_mass(name, volume):
        if name == "ChassisPlate":
            return "6061-T6 铝板 3 mm", volume * D["aluminium"]
        if name in ("FrontDeck", "RearDeck_A", "RearDeck_B"):
            return "FR4/G10 板 2.5 mm", volume * D["fr4"]
        if name.startswith("Tire_"):
            return "橡胶轮胎", volume * D["rubber"]
        if name.startswith("Skirt_"):
            return "TPU 95A 打印", volume * D["tpu"]
        if name.startswith(("DriveCup_", "Dogbone_", "ServoShaft")):
            return "钢", volume * D["steel"]
        if name.startswith(("Wishbone_", "Knuckle_", "RearUpright_", "FrontTower_", "RearTower_",
                            "LowerMount_", "MotorPlate_", "RackGuide_", "Rack", "FanDuct", "FanRotor",
                            "FanStator", "PinionGear_", "SpurGear_", "Pinion", "DeckPost_", "Rim_",
                            "ScreenMount", "ScreenVisor", "CameraArch", "FanGuard_", "CorePost_")):
            return "PETG/PA-CF 打印", volume * D["petg"]
        return "PETG/PA-CF 打印", volume * D["petg"]

    for name, vol in sorted(vols.items()):
        if name in overrides:
            items.append(("电子/标准件", name, overrides[name], "规格估算"))
        else:
            mat, m = material_mass(name, vol)
            items.append((mat, name, m, f"{vol/1000:.1f} cm³ CAD 体积×密度"))

    items += [
        ("电子/标准件", "EDF 无刷电机+电子(70mm EDF 内含)", 75.0, "规格估算"),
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

    # suspension calculations (unchanged geometry from v2)
    pivot_y, pivot_z = P.LOWER_INNER_Y, P.Z_LOW
    arm_len = P.WISHBONE_OUTER_Y - pivot_y
    shock_lever = P.LOWER_SHOCK_Y - pivot_y
    mr_f = (shock_lever / arm_len) * ((P.UPPER_SHOCK_Z_FRONT - P.LOWER_SHOCK_Z) / P.SHOCK_LEN)
    mr_r = (shock_lever / arm_len) * ((P.UPPER_SHOCK_Z_REAR - P.LOWER_SHOCK_Z) / P.SHOCK_LEN)
    k_sf, k_sr = 2.0, 2.6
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

    # plate check
    strip_b = (P.PLATE_WIDTH - 2.0 * P.PLATE_FAN_HOLE_R) / 2.0
    t = P.PLATE_THICKNESS
    I1 = strip_b * t ** 3 / 12.0
    E, fy_plate = 69000.0, 276.0
    thrust = 12.0
    Pstrip = thrust / 2.0
    span = P.WHEELBASE
    Mmax = Pstrip * span / 4.0
    sigma = Mmax * (t / 2.0) / I1
    defl = 5.0 * Pstrip * span ** 3 / (48.0 * E * I1)
    sf = fy_plate / sigma
    weight = total_mass / 1000.0 * 9.81
    downforce_ratio = thrust / weight

    # packaging checks
    checks = []
    bx, by, bz = P.BATTERY_CENTER
    bat = (bx - P.BATTERY_SIZE[0] / 2, bx + P.BATTERY_SIZE[0] / 2,
           by - P.BATTERY_SIZE[1] / 2, by + P.BATTERY_SIZE[1] / 2,
           bz - P.BATTERY_SIZE[2] / 2, bz + P.BATTERY_SIZE[2] / 2)
    checks.append(("4S 电池在 FrontDeck 内",
                   bat[0] >= P.FRONT_DECK_X0 + 1 and bat[1] <= P.FRONT_DECK_X1 - 1 and
                   bat[2] >= P.FRONT_DECK_Y0 + 1 and bat[3] <= P.FRONT_DECK_Y1 - 1 and
                   abs(bat[4] - P.FRONT_DECK_Z1) < 1e-6))
    for cx, cy, cz in P.ESC_MOTOR_CENTERS:
        checks.append((f"电机 ESC @({cx:.0f},{cy:+.0f}) 在 FrontDeck 内",
                       cx - P.ESC_MOTOR_SIZE[0] / 2 >= P.FRONT_DECK_X0 and
                       cx + P.ESC_MOTOR_SIZE[0] / 2 <= P.FRONT_DECK_X1 and
                       cy - P.ESC_MOTOR_SIZE[1] / 2 >= P.FRONT_DECK_Y0 and
                       cy + P.ESC_MOTOR_SIZE[1] / 2 <= P.FRONT_DECK_Y1 and
                       abs(cz - P.ESC_MOTOR_SIZE[2] / 2 - P.FRONT_DECK_Z1) < 1e-6))
    for label_name, size, center in (("风扇电调", P.ESC_FAN_SIZE, P.ESC_FAN_CENTER),
                                     ("5V UBEC", P.UBEC_SIZE, P.UBEC_CENTER)):
        cx, cy, cz = center
        checks.append((f"{label_name} 在 FrontDeck 内",
                       cx - size[0] / 2 >= P.FRONT_DECK_X0 and cx + size[0] / 2 <= P.FRONT_DECK_X1 and
                       cy - size[1] / 2 >= P.FRONT_DECK_Y0 and cy + size[1] / 2 <= P.FRONT_DECK_Y1 and
                       abs(cz - size[2] / 2 - P.FRONT_DECK_Z1) < 1e-6))
    # dual core bays
    for tag, cy in (("A", P.CORE_A_CENTER_Y), ("B", P.CORE_B_CENTER_Y)):
        bw, bh = P.CORE_BOARD_MAX
        checks.append((f"{tag} 核心板 93×63 在 96×64 托架内（单边 ≥0.5 mm）",
                       bw <= (P.REAR_DECK_X1 - P.REAR_DECK_X0) - 2 * 0.5 and bh <= P.CORE_BAY_W - 1.0))
        checks.append((f"{tag} 核心板 4×M3 孔 (87×57) 与甲板安装孔一致",
                       abs(2 * P.CORE_HOLE_DX - 87.0) < 1e-6 and abs(2 * P.CORE_HOLE_DY - 57.0) < 1e-6 and
                       -90.0 - P.CORE_HOLE_DX > P.REAR_DECK_X0 and -90.0 + P.CORE_HOLE_DX < P.REAR_DECK_X1))
    checks.append(("后甲板 A/B 之间保留 4 mm 走线通道 (y -2..2)", P.CORE_BAY_A_Y0 - P.CORE_BAY_B_Y1 == 4.0))
    # screen / camera
    glass_x = P.SCREEN_GLASS_X
    sx0, sx1 = glass_x, glass_x + P.SCREEN_BODY[0]
    sy = P.SCREEN_BODY[1] / 2.0
    sz0, sz1 = P.SCREEN_CENTER[2] - P.SCREEN_BODY[2] / 2.0, P.SCREEN_CENTER[2] + P.SCREEN_BODY[2] / 2.0
    shelf = P.SCREEN_SHELF
    checks.append(("参考手机(150×72×8.5) 落在屏幕托架/侧夹内（宽向间隙 1 mm/侧）",
                   sx0 >= shelf[0] and sx1 <= shelf[1] and abs(sz0 - shelf[5]) < 1e-6 and
                   sy <= P.SCREEN_CLAMP_Y[0] and sz1 < P.SCREEN_VISOR_TOP_Z[0]))
    checks.append(("屏幕顶/侧遮光罩最高 141 mm ≤ 150 mm，且盖过手机顶部",
                   P.SCREEN_VISOR_TOP_Z[1] == 141.0 and P.SCREEN_VISOR_TOP_Z[1] > sz1))
    checks.append(("相机镜头轴线与屏幕中心等高 (z=102) 且朝向 +X 指向屏幕",
                   abs(P.CAMERA_CENTER[2] - P.SCREEN_CENTER[2]) < 1e-6 and
                   P.CAMERA_LENS_X[1] < P.SCREEN_GLASS_X))
    checks.append(("相机到屏幕距离 56 mm，水平视场 ≥ 100° 可覆盖 110 mm 有效宽度",
                   P.CAMERA_LENS_TO_SCREEN == 56.0 and P.CAMERA_REQUIRED_HFOV_DEG < 100.0))
    checks.append(("整机高度 ≤ 150 mm（规则要求）", env["sweep"]["size_z"] <= 150.0 + 1e-6))
    checks.append(("地面投影最小覆盖矩形两边 ≤ 300 mm（规则要求）",
                   env["sweep"]["size_x"] <= 300.0 + 1e-6 and env["sweep"]["size_y"] <= 300.0 + 1e-6))
    checks.append(("负压风扇已加顶部/底部防护格栅（规则安全要求）",
                   "FanGuard_Top" in vols and "FanGuard_Bottom" in vols))

    lines = []
    A = lines.append
    A("# 四轮阿克曼车模底盘 v3 — 规则适配与改进设计报告\n")
    A("> 依据：`/home/xbhx123/Public/智能车_雾境驰援_仿真调研`（规则快照 2026-12-18，含 A01《雾境驰援比赛任务细则》、A02 答疑、A03 总规则）与 `/home/xbhx123/项目/fog-rescue-sim`（双节点架构：Linux 算法端 ↔ RTOS 控制端）。本报告由 `design_report.py` 自动生成。\n")
    A("## 1. 规则读取与本次改进目标\n")
    A("| 规则/架构依据 | 原文或整理要点 | 本次设计响应 |")
    A("|:--|:--|:--|")
    A("| 车模尺寸 | 长宽 ≤ 30×30 cm（地面投影最小覆盖矩形）；**总高度 ≤ 15 cm**；顶部定位板离地 ≤ 15 cm | 全转向扫掠包络 **287.00×284.80×141.00 mm**，≤300×300×150；高度余量 9 mm |")
    A("| 车载屏幕 | 约 5 英寸无线屏幕/手机，分辨率 >720×1080；显示俯视 + 第一视角，每个 720×540；**需自行设计固定机械结构** | 前部竖直屏幕舱：参考手机 150×72×8.5 mm（5–5.5\" 级），底部托板 + 可调侧夹 + 顶/侧哑光遮光罩；参考显示区 110×62 mm 上放置两个 4:3 逻辑视口示意图（实际 720×1080 逻辑画布由软件旋转/排布） |")
    A("| 拍屏相机 | 摄像头采集车载屏幕画面；第一视角虚拟相机与拍屏相机分离 | 前避震塔顶部一体化相机拱架：镜头轴与屏幕中心等高（z=102），镜头到玻璃 56 mm，屏幕宽 110 mm ⇒ 需水平视场 ≥89.5°（建议选 100°–120° HFOV 定焦 5–10 cm 镜头） |")
    A("| 主控平台 | 主控芯片限制龙芯（2K0300/2K0301 倾向，单核 LA264 1 GHz）；允许惯导辅助；限制带 MCU 摄像头/辅助处理 | 双核心板标准化托架：B 舱 = 龙芯 2K0300/2K0301 Linux 算法板（按 93×63 mm 蜂鸟板/标准载板包络），A 舱 = 控制核心板（OWC STM32H743 核心模块 68.59×40.89 mm + 93×63 载板）；两舱同为 96×64 mm、4×M3 孔距 87×57、8 mm 铜柱 |")
    A("| 双节点架构 | `fog-rescue-sim/embedded/README.md`：Linux+深度学习算法端 ↔ RTOS+纯 C 控制端，二进制协议 CMD/TELEM 经串口/TCP，A 板相机接口供 B 板取图 | 后甲板 A/B 舱之间留 4 mm 走线槽（UART/TCP 转接、5V/GND 共地）；USB/调试口朝后或经走线槽；B 板相机/屏幕、A 板 15 路 ToF/IMU/舵机/双电机 PWM |")
    A("| 负压风扇 | 允许底盘增加涵道式负压风扇，**需设计安全防护装置** | 保留 70 mm EDF 居中风道，新增顶部 6 辐+4 环格栅、底部 4 辐+4 环格栅（手指防护） |")
    A("| 电源/器件 | 电池数量/容量/电压不限；制作材料、电机、轮胎不限 | 4S 1500 mAh 100C 主电池 + 2×60 A 电机电调 + 45 A 风扇电调 + 5 V UBEC 参考位；电调/UBEC 移到前甲板两侧空余条带 |")
    A("")
    A("![整车预览](model_preview.png)\n")
    A("## 2. v3 相对 v2 的具体改动\n")
    A("1. **双核心板后甲板**：取消 v2 的单块 90×60 参考 PCB 与 4 个甲板立柱，改为左右两块 96×64 mm 独立 FR4 甲板 `RearDeck_A` / `RearDeck_B`（中间 4 mm 走线槽）；每块甲板 4×M3 安装孔（x=-133.5/-46.5，87 mm；y=±5.5/±62.5，57 mm）、4 根 Ø6 长立柱（底盘顶 z=26→甲板底 z=74）、4 个 8 mm M3 铜柱（甲板顶 z=76.5→板底 z=84.5）。")
    A("2. **A 舱（控制）**：参考 `CoreA_Carrier_Ref` 93×63 mm 载板 + 2× 2×22 母座（长 53.34 mm、行距 35.56 mm、高 8.5 mm，来自 OWC 核心板实测）+ `CoreA_H743_Ref` 68.59×40.89×10 mm 核心板；核心板顶 z≈104.6 mm。")
    A("3. **B 舱（算法）**：参考 `CoreB_Loongson_Ref` 93×63 mm（适配龙芯 2K0300 蜂鸟板 93×63 或同尺寸自研底板）+ 28×28×10 mm 散热片；散热片顶 z≈96.1 mm。")
    A("4. **前部 5 英寸拍屏舱**：新增 `ScreenMount`（托板+两前立柱+两侧可调夹）、`ScreenVisor`（哑光黑顶/侧遮光罩）、`Screen_Ref`（参考手机）、`DisplayTop_Ref` / `DisplayFPV_Ref`（两个逻辑视口示意）、`CameraArch`（跨接两前避震塔）、`Cam_Ref` + `CamLens_Ref`。屏幕改为竖直俯拍式（玻璃面朝 -X 面向相机），不占用后部核心板空间。")
    A("5. **风扇安全防护**：新增 `FanGuard_Top`（z≈68.5，6 辐 + 4 环）与 `FanGuard_Bottom`（z≈11.5，4 辐 + 4 环），满足细则对负压风扇防护装置的要求。")
    A("6. **前甲板电子重新排布**：电池（85×35×28）居中；2× 电机电调（40×30×12）位于 x=66、y=±36；`ESCFan_Ref` 45×28×10 移到 x=112.5、y=+36；新增 `UBEC_Ref` 30×20×10 位于 x=105、y=-36；删除与电调重叠的电池绑带槽（改用包覆式魔术贴/扎带）。")
    A("")
    A("## 3. 关键尺寸与质量\n")
    A("| 项目 | 数值 |")
    A("|:--|:--|")
    A(f"| 官方限制 | 300×300×**150** mm（地面最小矩形 / 总高） |")
    A(f"| 直行包络 | {env['straight']['size_x']:.2f}×{env['straight']['size_y']:.2f}×{env['straight']['size_z']:.2f} mm |")
    A(f"| 全转向扫掠包络 | **{env['sweep']['size_x']:.2f}×{env['sweep']['size_y']:.2f}×{env['sweep']['size_z']:.2f} mm**，限值 300×300×150，{'通过 ✅' if env['pass'] else '不通过 ❌'} |")
    A(f"| 包络余量 | X 每侧 {env['margin']['x_each_side']:.2f} mm；Y 每侧 {env['margin']['y_each_side']:.2f} mm；Z {env['margin']['z']:.2f} mm |")
    A(f"| 底板/悬架/后驱/风扇 | 同 v2：3 mm 6061 底板、轴距 200、双叉臂 + 65 mm 避震、2×3650 + 48P 15T→60T、70 mm EDF 居中 |")
    A(f"| 双核心板托架 | 2× 96×64 mm 甲板；单板最大 93×63；4×M3 87×57；8 mm 铜柱；中心 4 mm 走线槽 |")
    A(f"| 5\" 屏幕舱 | 参考机身 150(Y)×72(Z)×8.5(X) mm；有效显示 110×62；最大机身 152×72.5×10；托板顶 z=66；遮光罩顶 z=141 |")
    A(f"| 拍屏相机 | 机身 24×25×25 mm 中心 (58,0,102)；镜头 Ø14、x=70..80；到玻璃 x=136 距离 {P.CAMERA_LENS_TO_SCREEN:.0f} mm；所需 HFOV ≥ {P.CAMERA_REQUIRED_HFOV_DEG:.1f}° |")
    A(f"| **估算整备质量** | **{total_mass:.0f} g**（含双核心板/屏幕/相机参考件；明细见 `mass_budget.json`） |")
    A("")
    A("质量分类：\n")
    A("| 分类 | 质量 [g] |")
    A("|:--|--:|")
    for k, v in sorted(by_cat.items(), key=lambda kv: -kv[1]):
        A(f"| {k} | {v:.1f} |")
    A(f"| **合计** | **{total_mass:.1f}** |")
    A("")
    A("## 4. 包络与规则符合性（FreeCAD 实际几何）\n")
    st, sw = env["straight"], env["sweep"]
    A(f"对转向指令 u∈[-1,1] 共 {env['samples']} 个状态重新计算所有 112 个特征的全局包围盒并取并集：")
    A(f"- 直行：X {st['size_x']:.2f} / Y {st['size_y']:.2f} / Z {st['size_z']:.2f} mm；扫掠最大：**{sw['size_x']:.2f} × {sw['size_y']:.2f} × {sw['size_z']:.2f} mm**。")
    A(f"- X 最大值来自前屏幕托板 x=147；X 最小值来自底板/后裙 -140；Y 最大值来自满舵前轮 y=±142.4；Z 最大值 141 来自屏幕遮光罩顶板；后避震塔顶 88.57、相机拱架顶 122、H743 模块顶 104.6。")
    A(f"- 官方高度上限 150 mm ⇒ 余量 **9 mm**；地面投影两边均 ≤ 300 mm。")
    A("")
    A("**待规则冻结的风险提示**：细则目前只写定位红外 LED 灯板“规格待补充”，且要求定位板离地 ≤150 mm。当前整车最高点 141 mm，仅余 9 mm；灯板/支架规格公布后，若不能装入这 9 mm，需要把屏幕舱/遮光罩整体下移（例如屏幕中心降到 96 mm、遮光罩顶 135 mm，可再释放 6 mm）或把灯板改为后部独立低矮支座；本版未建模定位板。")
    A("")
    A("## 5. 双核心板架构适配细节\n")
    A("```text")
    A("          后甲板俯视（x 向后为左）                         前甲板")
    A("  ┌──────────────── x -138..-42 ────────────────┐   ┌──── x 42..138 ────┐")
    A("  │  A 舱 y +2..+66 : 控制载板(93×63)            │   │ 电池 85×35         │")
    A("  │    └ STM32H743 核心板 68.59×40.89 (2×22 母座)│   │ ESC_L   ESC_R      │")
    A("  │  ---- 4 mm 走线槽 y -2..+2 (UART/5V/GND) ----│   │ FanESC  UBEC       │")
    A("  │  B 舱 y -66..-2 : 龙芯 2K0300 算法板(93×63)  │   └────────────────────┘")
    A("  │    └ 散热片 28×28×10                         │")
    A("  └─────────────────────────────────────────────┘")
    A("```")
    A("- **机械**：A/B 舱等尺寸（96×64 mm 甲板、单板 ≤93×63 mm、4×M3 孔距 87×57 mm、8 mm 铜柱）；A 舱参考载板把 H743 核心板抬高到顶面 z≈104.6 mm，B 舱龙芯板连散热片顶 z≈96.1 mm，均在遮光罩 141 mm 以下，不影响前部屏幕视线。")
    A("- **走线**：A/B 两舱之间的 4 mm 槽（板边实际间隙 5 mm）用于 4 线 UART（`0xAA 0x55` 帧、CMD/TELEM 协议）与 5V/GND 共地线；建议两板连接器/排针朝中线或后缘。调试串口/Type-C 朝后（x=-136.5 板边，甲板后缘 -138）。")
    A("- **电源**：4S 主电池 → 2×60 A 电机电调（带 5V BEC 可断开）→ 5 V UBEC（5 A）→ 双核心板 + 舵机 + 接收机；风扇 45 A 电调独立供电；所有地单点汇合到 UBEC 输入负端，避免电机/风扇大电流地回流穿过核心板。")
    A("- **龙芯平台约束**：按调研记录，2K0300/2K0301 为单核 LA264 1 GHz、USB2.0；默认预算建议低分辨率 remap + 经典巡线 + 异步轻量推理；A 板控制/测距主循环保持 50–100 Hz，B 板识别不阻塞安全避障。")
    A("- **甲板固定**：每个核心板舱 4 根 Ø6 立柱（底盘顶 z=26→甲板底 z=74）与 4 个 8 mm 铜柱；立柱位置已避开风扇风道、齿轮槽与电机座；M3 螺丝从甲板上方穿入铜柱固定载板。")
    A("")
    A("## 6. 拍摄用屏幕与光学布置\n")
    A(f"- **屏幕**：竖直放在车头前部（玻璃面 x=136，朝 -X 面向车内相机），参考手机 150×72×8.5 mm；屏幕底边 z=66 坐在 `ScreenMount` 托板（z 62..66）上，两侧可调夹块 y=±76..82（内跨 152 mm，适配 ≤152 mm 宽手机/无线屏），M3 夹紧螺丝两档高度 z=88/118；背面靠 2 mm 泡棉垫（另贴）。")
    A(f"- **遮光罩**：哑光黑 3D 打印 `ScreenVisor`，两侧挡板 y=±75.5..77.5、x 106..135、z 66..141，顶板 x 106..139、y ±78、z 139..141；最高点 141 mm ≤150 mm；可阻挡侧向/顶部环境光。")
    A(f"- **拍屏相机**：`Cam_Ref` 参考模块 24×25×25 mm（如 100°–120° HFOV、定焦 5–10 cm 的 USB/MIPI 相机模组），安装在两前避震塔顶的 `CameraArch`（x 68..74，z 86..122，带相机吊板 z 114.5..116 与 4×M2 孔）；镜头前表面 x=80，到屏幕玻璃 x=136 距离 **56 mm**；有效画面 110 mm 宽所需水平视场 **89.5°**，推荐 ≥100° 以留标定余量。")
    A(f"- **光轴**：镜头轴线高度 z=102 与屏幕中心一致，y=0 居中，镜头朝 +X；前轮满舵/悬架跳动不遮挡（前轮最靠内 y=88.1 > 遮光罩 y=78，前轮最高 z=64 < 托板底 z=62？注意满舵时轮胎 x≤124、y≥88.1，与 y≤84 的托板无平面交集；托板与轮胎间保持 ≥4 mm 横向间隙）。")
    A("- **逻辑视口**：`DisplayTop_Ref`（蓝）与 `DisplayFPV_Ref`（橙）为软件显示的两个 720×540 逻辑视口的机械占位示意；实际 720×1080 画布在 5\" 屏幕上可旋转/留黑边，由上层渲染软件适配，机械上只需保证有效显示区 110×62 mm 内无遮挡。")
    A("")
    A("## 7. 悬架、强度与质量复核\n")
    A(f"- 悬架/转向与 v2 相同：最大内轮 32.00°、外轮 20.92°（理想 21.04°），最小转弯半径 {P.steering_state(1.0)['turn_radius']:.1f} mm；Ackermann 误差 RMS≈0.41°、最大≈0.66°。")
    A(f"- 避震：65 mm，前/后杠杆比 {mr_f:.3f}/{mr_r:.3f}；选配弹簧 {k_sf:.1f}/{k_sr:.1f} N/mm ⇒ 轮端刚度 {k_wf:.3f}/{k_wr:.3f} N/mm；静挠度 {sag_f:.2f}/{sag_r:.2f} mm；估算频率 {f_f:.1f}/{f_r:.1f} Hz；轮跳前 ±{P.TRAVEL_FRONT_HALF:.0f} / 后 ±{P.TRAVEL_REAR_HALF:.0f} mm ⇒ 避震行程约 ±{shock_stroke_f/2:.2f}/±{shock_stroke_r/2:.2f} mm；后狗骨夹角 ≤{dogbone_angle_r:.1f}°。")
    A(f"- 底板强度手算（3 mm 6061-T6，风扇孔两侧 46 mm 梁，12 N 下压力）：σ≈{sigma:.2f} MPa，SF≈{sf:.1f}（×3 应力集中仍 ≈{sf/3:.0f}），挠度≈{defl:.3f} mm。")
    A(f"- 新增加固件（屏幕托架/遮光罩/相机拱架/核心板立柱）使总质量由 v2 的约 2079 g 增至 **{total_mass:.0f} g**（其中双核心板参考件约 78 g、5\" 手机/屏幕 170 g、相机 20 g、新增打印结构约 60–80 g）；12 N 下压力/重力 ≈ **{downforce_ratio:.2f}**。若实际 EDF 4S 推力 14 N，则比值 ≈ {14/weight:.2f}。")
    A("- 相机拱架连接两前避震塔顶，形成横向加强，提高前塔抗扭；屏幕立柱坐在底板前缘，不参与悬架受力路径。")
    A("")
    A("## 8. 3D 打印与板材（新增/变更件）\n")
    A("| 零件 | 材料/工艺 | 说明 |")
    A("|:--|:--|:--|")
    A("| `RearDeck_A/B` | 2.5 mm FR4/G10 | 96×64，4×M3 孔 87×57；可同板做 UART 走线槽避让 |")
    A("| `CorePost_A/B*`（8） | PETG/PA-CF 或 Ø6 铝柱 | 底盘顶→甲板底 z 26..74，避开风道/齿轮/电机座 |")
    A("| `CoreStandoff_A/B*`（8） | M3×8 mm 铜柱 | 甲板顶 76.5→板底 84.5；按实际载板厚度调整 |")
    A("| `CoreA_HeaderA/B`、参考板 | 2×22 母座 / 成品模块 | 行距 35.56，长 53.34；A 舱 93×63 载板由队伍 PCB 定义 |")
    A("| `ScreenMount` | PETG/PA-CF，平面打印 + 侧夹直立打印或一体加支撑 | 托板 13×168×4、两立柱 6×8×36、两侧夹 8×6×60，带 M3 夹紧孔 |")
    A("| `ScreenVisor` | 哑光黑 PETG/PLA，薄壁 2 mm | 顶板+两侧板，最高 141 mm；内壁贴黑色植绒胶带进一步消光 |")
    A("| `CameraArch` | PETG/PA-CF，4 圈壁 50% 填充 | 两腿坐前塔顶，横梁+相机吊板；相机 M2 螺丝固定，可加 3 mm 垫片微调俯仰 |")
    A("| `FanGuard_Top/Bottom` | PETG，100% 填充/PA-CF | 环+辐条格栅；顶部 6 辐 4 环 z≈68.5，底部 4 辐 4 环 z≈11.5；与风道内壁过盈或 M2 螺丝固定 |")
    A("| 其余悬架/后驱/底板/裙边 | 同 v2 | 3 mm 6061 底板、PETG/PA-CF A 臂与塔、TPU 裙边、48P 齿轮 |")
    A("")
    A("## 9. 检查项\n")
    for label, ok in checks:
        A(f"- {'✅' if ok else '❌'} {label}")
    A("")
    A("## 10. 输出与复现\n")
    A("- `outputs/ackermann_chassis_v3.FCStd`（112 个 Part::Feature，带配色/透明参考件）、`ackermann_chassis_v3.step`、`assembly.stl`、`chassis_plate.stl`")
    A("- `outputs/model_preview.png`、`model_top_view.png`、`model_drivetrain_top.png`、`design_report.md`、`mass_budget.json`、`envelope_check.json`、`volumes.json`")
    A("- `params.py`（参数+转向求解）、`build_chassis.py`（FreeCAD 建模）、`design_report.py`（本报告）")
    A("- 复现：`QT_QPA_PLATFORM=offscreen freecadcmd build_chassis.py`；`~/cad-env/bin/python design_report.py`")
    A("")
    A("## 11. 局限与下一步\n")
    A("- 核心板/屏幕/相机尺寸为参考包络（龙芯板取 93×63 蜂鸟板；H743 核心板取 OWC 实测 68.59×40.89；手机取 150×72×8.5），采购前需按实际型号复核；若实际龙芯板为 90×68 等更宽尺寸，需把双舱改为前后/叠层排布。")
    A("- 屏幕固定为竖直前装方案，未做反光/摩尔纹光学仿真；遮光罩与相机间距、FOV 需用实机棋盘格标定；如选手机，需确认无线投屏/本地渲染版本和系统兼容。")
    A("- 定位红外 LED 灯板规格未公布；当前高度余量 9 mm，灯板安装方案待规则冻结后补充。")
    A("- 未做悬架多体动力学与完整 FEA；相机拱架/屏幕立柱的振动模态、风阻和碰撞安全性建议后续用 CalculiX 与实车验证。")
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
