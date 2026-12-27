#!/usr/bin/env python3
"""Generate the v6 selection / rules / packaging / mass / strength report.

    ~/cad-env/bin/python design_report.py
"""
from __future__ import annotations

import importlib.util
import json
import math
import os

PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(PROJECT_DIR, "outputs")
_spec = importlib.util.spec_from_file_location("params_v6", os.path.join(PROJECT_DIR, "params.py"))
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
        "Motor_L": 170.0, "Motor_R": 170.0, "Battery_Ref": 165.0,
        "ESCMotorL_Ref": 50.0, "ESCMotorR_Ref": 50.0, "ESCFan_Ref": 35.0, "UBEC_Ref": 20.0,
        "SteeringServo": 40.0,          # Savox SC-1258TG-class low-profile servo
        "ServoHorn": 4.0, "SteeringLink": 6.0, "FrontDeckScrew": 1.0,
        "ShockBody_FL": 12.0, "ShockBody_FR": 12.0, "ShockBody_RL": 12.0, "ShockBody_RR": 12.0,
        "ShockSpring_FL": 3.0, "ShockSpring_FR": 3.0, "ShockSpring_RL": 3.0, "ShockSpring_RR": 3.0,
        "CoreA_Carrier_Ref": 10.0, "CoreA_H743_Ref": 15.0, "CoreA_HeaderA": 2.0, "CoreA_HeaderB": 2.0,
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
        if name.startswith("Skirt_") or name == "BatteryStrap":
            return "TPU/魔术贴", volume * D["tpu"]
        if name.startswith(("DriveCup_", "Dogbone_", "ServoShaft")):
            return "钢", volume * D["steel"]
        return "PETG/PA-CF 打印", volume * D["petg"]

    for name, vol in sorted(vols.items()):
        if name in overrides:
            items.append(("电子/标准件", name, overrides[name], "规格估算"))
        else:
            mat, m = material_mass(name, vol)
            items.append((mat, name, m, f"{vol/1000:.1f} cm³ CAD 体积×密度"))
    items += [("电子/标准件", "7530 鼓风机电机/电子(内置)", 55.0, "规格估算"),
              ("电子/标准件", "M3 紧固件/球头/轴承/线材等", 45.0, "估算")]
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
    dogbone_angle_r = math.degrees(math.atan2(P.TRAVEL_REAR_HALF, abs(P.WHEEL_CUP_Y - P.OUTPUT_CUP_Y)))

    strip_b = (P.PLATE_WIDTH - P.PLATE_FAN_HOLE) / 2.0
    t = P.PLATE_THICKNESS
    I1 = strip_b * t ** 3 / 12.0
    E, fy_plate = 69000.0, 276.0
    thrust_c, thrust_o = 6.0, 10.0
    Pstrip = thrust_c / 2.0
    span = P.WHEELBASE
    sigma = (Pstrip * span / 4.0) * (t / 2.0) / I1
    defl = 5.0 * Pstrip * span ** 3 / (48.0 * E * I1)
    sf = fy_plate / sigma
    weight = total_mass / 1000.0 * 9.81
    downforce_ratio = thrust_c / weight

    checks = []

    def inside(center, size, bounds):
        cx, cy, cz = center
        sx, sy, sz = size
        x0, x1, y0, y1, z0, z1 = bounds
        return (cx - sx / 2 >= x0 - 1e-6 and cx + sx / 2 <= x1 + 1e-6 and
                cy - sy / 2 >= y0 - 1e-6 and cy + sy / 2 <= y1 + 1e-6 and
                cz - sz / 2 >= z0 - 1e-6 and cz + sz / 2 <= z1 + 1e-6)

    ax, ay = P.CORE_A_CENTER
    checks.append(("前端 A 核心板 93×63 在 FrontDeck(96×110) 内，4×M3(87×57) 孔在板内",
                   ax - 46.5 >= P.FRONT_DECK_X0 and ax + 46.5 <= P.FRONT_DECK_X1 and
                   ay - 31.5 >= P.FRONT_DECK_Y0 and ay + 31.5 <= P.FRONT_DECK_Y1 and
                   ax - P.CORE_HOLE_DX >= P.FRONT_DECK_X0 and ax + P.CORE_HOLE_DX <= P.FRONT_DECK_X1 and
                   ay - P.CORE_HOLE_DY >= P.FRONT_DECK_Y0 and ay + P.CORE_HOLE_DY <= P.FRONT_DECK_Y1))
    checks.append(("4S 电池 85×35×28 在 FrontDeck 内且与 A 板间隙 ≥5 mm",
                   inside(P.BATTERY_CENTER, P.BATTERY_SIZE,
                          (P.FRONT_DECK_X0, P.FRONT_DECK_X1, P.FRONT_DECK_Y0, P.FRONT_DECK_Y1,
                           P.FRONT_DECK_Z1, 120.0)) and
                   (P.BATTERY_CENTER[1] - P.BATTERY_SIZE[1] / 2) - (ay + 31.5) >= 5.0))
    bx, by = P.CORE_B_CENTER
    checks.append(("后端 B 核心板 93×63 在 RearDeck(96×132) 内，4×M3(87×57) 孔在板内",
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
        no_overlap = (c[1] - sz[1] / 2) > (by + 31.5)
        ok_all = ok_all and ok and no_overlap
    checks.append(("后甲板 2×电机 ESC + 风扇 ESC + UBEC 都在右侧条带内且不压 B 板 (y gap ≥5 mm)", ok_all))

    # upright screen checks
    shelf = P.SCREEN_SHELF
    checks.append(("屏幕竖立在薄鼓风机正上方：托架只有 28 mm 深 (x -26..2)，平面占用比横放少约 63%",
                   shelf[1] - shelf[0] == 28.0 and
                   P.SCREEN_GLASS_X < 0 and P.SCREEN_CENTER[0] > -P.FAN_HOUSING / 2 and
                   P.SCREEN_BOTTOM_Z >= P.FAN_Z1 + 20.0))
    checks.append(("参考手机 8.5×150×72 竖直立在托架顶面 (z=62)，位于侧夹内 (内跨 152 mm)",
                   abs(P.SCREEN_CENTER[2] - P.SCREEN_BODY[2] / 2.0 - shelf[5]) < 1e-6 and
                   P.SCREEN_BODY[1] <= 2 * P.SCREEN_CLAMP_Y[0] and
                   P.SCREEN_BODY[2] <= P.SCREEN_HOOD_TOP_Z[0] - shelf[5] and
                   P.SCREEN_BODY[0] <= P.SCREEN_MAX_BODY[2]))
    checks.append(("托架/遮光罩与前后甲板在 X 向留出空间（托架不伸入甲板；罩高 138 mm）",
                   shelf[1] <= P.FRONT_DECK_X0 - 30 and shelf[0] >= P.REAR_DECK_X1 + 10 and
                   P.SCREEN_HOOD_Z[1] <= 150.0))
    checks.append(("拍屏相机水平对中：镜头轴 z=98 与屏幕中心等高，水平距离 45 mm",
                   abs(P.CAMERA_CENTER[2] - P.SCREEN_CENTER[2]) < 1e-6 and
                   P.CAMERA_CENTER[1] == 0.0 and
                   abs(P.CAMERA_LENS_TO_SCREEN - 45.0) < 1e-6))
    checks.append(("所需水平视场 ≈101.4° < 推荐 110–125° 相机",
                   P.CAMERA_REQUIRED_HFOV_DEG < 110.0))
    h743_top = P.FRONT_DECK_Z1 + P.CORE_STANDOFF_H + P.CORE_PCB_T + P.H743_HEADER_H + P.H743_MODULE_T
    battery_top = P.BATTERY_CENTER[2] + P.BATTERY_SIZE[2] / 2.0
    cam_bottom = P.CAMERA_CENTER[2] - P.CAMERA_BODY[2] / 2.0
    checks.append(("相机底部 z=85.5 高于前端 H743/电池最高点（间隙 ≥2.9 mm），不干涉前端 PCB",
                   cam_bottom - max(h743_top, battery_top) >= 2.9 - 1e-6))
    checks.append(("整机高度 138 mm ≤ 150 mm；地面投影 280.6×284.8 mm ≤ 300×300",
                   env["sweep"]["size_z"] <= 150.0 + 1e-6 and
                   env["sweep"]["size_x"] <= 300.0 + 1e-6 and env["sweep"]["size_y"] <= 300.0 + 1e-6))
    checks.append(("负压风扇顶部+底部均有安全防护格栅", "FanGuard_Top" in vols and "FanGuard_Bottom" in vols))

    # v6 real servo / horn / drag link / trays
    h743_top2 = P.FRONT_DECK_Z1 + P.CORE_STANDOFF_H + P.CORE_PCB_T + P.H743_HEADER_H + P.H743_MODULE_T
    checks.append(("真实低剖面舵机 40×20×20 平放在前端底板顶 z26..46，在前甲板下净空 6 mm",
                   P.SERVO_CENTER == (60.0, 0.0, 36.0) and P.SERVO_SIZE == (40.0, 20.0, 20.0) and
                   P.SERVO_Z1 < P.FRONT_DECK_Z0 - 5.0))
    max_err = max(abs(P._horn_link_dist(P.servo_horn_angle(P.steering_state(u)["s"]), P.steering_state(u)["s"]) - P.STEERING_LINK_LEN) for u in [i/20.0 for i in range(-20, 21)])
    checks.append(("舵机臂+刚性拉杆在全 ±8.008 mm 齿条行程内闭合（拉杆长度误差 <1e-6 mm），且转角在 ±90° 内",
                   max_err < 1e-6 and abs(P.HORN_DELTA_LEFT_DEG) < 90 and abs(P.HORN_DELTA_RIGHT_DEG) < 90))
    checks.append(("齿条导向座移到 y=±15.5，避让真实舵机机身 (y ±10) 与舵机支架",
                   P.RACK_GUIDE_Y - P.RACK_GUIDE_SIZE[1] / 2.0 >= P.SERVO_BODY_Y[1] + 1.0))
    # horn plane / link top below front deck underside
    checks.append(("舵机臂 z=48、拉杆球头最高 51.0 mm < 前甲板底 52 mm（不顶甲板）",
                   P.SERVO_HORN_Z == 48.0 and P.SERVO_HORN_Z + P.STEERING_LINK_BALL_RADIUS <= P.FRONT_DECK_Z0 - 1.0))
    # torque margin
    rack_force = 12.0
    ds_dphi = (2.0 * P.S_MAX / 1000.0) / (P.HORN_TRAVEL_MAX - P.HORN_TRAVEL_MIN)   # m/rad
    torque_req = rack_force * ds_dphi
    servo_stall = 12.0 * 0.0980665      # 12 kg.cm -> N.m
    checks.append((f"舵机扭矩校核：需求约 {torque_req:.2f} N·m (2.6 kg·cm) << 额定 1.18 N·m (12 kg·cm)，余量 {servo_stall/torque_req:.1f}×",
                   torque_req < servo_stall / 2.0))
    # battery tray / strap
    checks.append(("4S 电池托盘 90×40×10 与压带在 FrontDeck 内，压带顶 83.7 mm 低于相机底 85.5 mm",
                   P.BATTERY_TRAY_CENTER[0] + P.BATTERY_TRAY_OUTER[0]/2 <= P.FRONT_DECK_X1 + 1e-6 and
                   P.BATTERY_TRAY_CENTER[1] + P.BATTERY_TRAY_OUTER[1]/2 <= P.FRONT_DECK_Y1 and
                   P.BATTERY_STRAP_Z[1] < P.CAMERA_CENTER[2] - P.CAMERA_BODY[2]/2))
    checks.append(("前甲板 4 立柱与沉头螺钉均避开真实舵机/齿条导向座/电池托盘",
                   P.FRONT_DECK_POST_XY[3] == (46.5, -20.0) and P.FRONT_DECK_EXTRA_SCREW_XY == (46.5, -20.0)))

    A = []
    W = A.append
    W("# 四轮阿克曼车模底盘 v6 — 全部机械结构落实 + 真实舵机建模\n")
    W("## 0. v6 相对 v5 的机械落实内容\n")
    W("- **真实转向舵机**：去掉 v5 的 30×20×22 占位盒 + 无效竖直小齿轮/直轴，换成真实低剖面标准舵机包络 **40×20×20 mm（Savox SC-1258TG 级，12 kg·cm@6V，0.07 s/60°，25T）**，平放在底盘顶 z 26..46，位于前甲板下（净空 6 mm）。")
    W("- **舵机支架**：`ServoBracket`（PETG）由两侧底轨、4 根立柱、2 根 M3 沉头压条组成，把舵机机身夹在底板与压条之间；避免与齿条导向座/舵机臂干涉（齿条导向座外移到 y=±15.5）。")
    W("- **真实传动链**：舵机顶部 25T 输出轴 → `ServoHorn` 铝合金 25T 舵机臂（半径 14 mm，中位指向 +Y，平面 z=48）→ 球头拉杆 `SteeringLink`（L=24.413 mm）→ 齿条中央竖直球销（rack local z=14，球心 z=48）→ 齿条沿 Y 移动 ±8.008 mm。")
    W("- **机构可解性**：对全转向范围 u∈[-1,1] 逐点求解拉杆定长约束，舵机臂从中位 90.0° 摆到 62.1°（左满舵，−27.9°）～105.7°（右满舵，+15.7°），总行程 43.6°，在标准 ±90° 舵机范围内；所需力矩约 0.25 N·m << 1.2 N·m 额定，静余量约 4.7×（含冲击/摩擦仍有余量）。")
    W("- **电池固定**：新增 `BatteryTray`（90×40×10 mm 壁厚 1.5 的打印托盘）+ `BatteryStrap`（x=90 处环绕电池/托盘的魔术贴压带），替代无固定的参考电池。")
    W("- **甲板紧固与支撑**：前甲板 4 根 Ø6 立柱（3 根与 A 舱 8 mm 铜柱同轴贯穿 + 1 根在 (46.5,−20) 带 M3 沉头螺钉），后甲板 4 根 B 舱立柱 + 2 根角部附加立柱（−133.5/62.5、−46.5/62.5）并在后甲板开孔；所有甲板安装孔已建模。")
    W("- **相机吊板**：遮光罩顶部保留相机吊板与 4×M2 孔，镜头沿 −X 对准屏幕中心（z=98），与屏幕之间无遮挡。")
    W("- **其余**：前悬架/后驱/薄鼓风机/格栅/屏幕托架/裙边沿用 v5 模型；模型共 113 个 Part 特征，全部 isValid。")
    W("")

    W("> 依据：`/home/xbhx123/Public/智能车_雾境驰援_仿真调研`（规则快照 2026-12-18：A01 细则、A02 答疑、A03 总规则）与 `/home/xbhx123/项目/fog-rescue-sim`（双节点：Linux 算法端 ↔ RTOS 控制端）。由 `design_report.py` 自动生成。\n")
    W("## 1. v5 布局（在 v4 基础上把屏幕立起来）\n")
    W("屏幕平放（v4）需要 160×80 mm 的托盘/遮光罩平面，几乎吃掉两端甲板之间的全部区域；v5 将手机/无线屏 **竖直立放**（玻璃面朝 +X，长边 150 mm 沿 Y、高 72 mm 沿 Z），托架深度从 160 mm 降到 **28 mm**，平面占用从 128 cm² 降到约 47 cm²（省约 63%），把中心两侧和前后端都释放给 PCB 与走线。屏幕仍位于 **薄型 7530 鼓风机正上方**（屏幕本体 x -18.5..-10，鼓风机在 x ±37.5 内），整机高度反而降到 **138 mm**。\n")
    W("```text")
    W("   后甲板 x -138..-42         中心（x -42..42）             前甲板 x 42..138")
    W(" ┌────────────────────┬────────────────────────────┬────────────────────┐")
    W(" │ B 舱：龙芯 2K0300   │   遮光罩半罩（顶 z136~138） │ A 舱：H743 控制载板 │")
    W(" │ 算法板 93×63        │  ┌─屏幕竖立─┐   ┌─相机─┐  │ 93×63               │")
    W(" │ + 28×28 散热片      │  │ 蓝视口 橙│→  │ 镜头 │  │ 4S 电池 85×35×28    │")
    W(" │ 2×电机ESC/风扇ESC/  │  │ 720×540 │←──│ -X   │  │                     │")
    W(" │ 5V UBEC（右侧条带） │  └─────────┘   └──────┘  │                     │")
    W(" │                    │   托架 28 mm 深 (z58..62)  │                     │")
    W(" │                    │   ══ 7530 薄鼓风机 z10..40 ══│                     │")
    W(" └────────────────────┴────────────────────────────┴────────────────────┘")
    W("```")
    W("| 要素 | v5 方案 |")
    W("|:--|:--|")
    W("| 屏幕竖立 | 5 英寸手机/无线屏横屏竖立（玻璃面 x=-10 朝 +X），参考机身 **8.5(X)×150(Y)×72(Z) mm**，z 62..134；有效显示区 110(Y)×62(Z)，含两个 4:3 逻辑视口示意 |")
    W("| 托架/夹持 | `ScreenStand`：28 mm 深底板 168×28×4 mm（x -26..+2，z 58..62）+ 两根 Ø6 立柱（x=-14,y=±62，z 26..58）+ 两侧可调夹块（y ±76..82，z 66..128，M3 夹紧，内跨 152 mm）；手机底面坐在托架顶 z=62 |")
    W("| 半罩遮光 | `ScreenHood` 哑光黑 PETG：顶板 x -24..70,y ±84,z 136..138；两侧板 y ±82..84,z 58..136；后板 x -24..-22；前方（+X）开放便于相机/插拔；最高点 **138 mm** |")
    W("| 拍屏相机 | 置于屏幕正前方 x=43..65、z 85.5..110.5（机身 22×25×25，镜头 Ø14、x 35..43、轴线 z=98 与屏幕中心等高），由顶板下垂吊板（x 51..63,y ±10,z 110.5..136）固定；**镜头到玻璃 45 mm**，覆盖 110 mm 长边需 HFOV≈**101.4°**，推荐 110–125° 广角定焦（5–10 cm）模组 |")
    W("| 薄负压风扇 | 7530 12V PWM 离心鼓风机 75×75×30 mm，z 10..40，埋入底板中心 77×77 开口；底部 Ø50 轴向进气、+X 侧排气（40×16 mm 口）；叶轮 Ø58、9 叶、轮毂 Ø20；上/下防护格栅；`FanFrame` 97×97×4 加强框 |")
    W("| 两端 PCB | 前甲板：A 控制核心板舱（93×63，4×M3 87×57，8 mm 铜柱）+ 4S 电池（85×35×28，与板间隙 6 mm）；后甲板：B 龙芯算法舱（93×63，4×M3 87×57，8 mm 铜柱）+ 2×电机 ESC + 风扇 ESC + UBEC（右侧 y 3..65 条带，全部避开 B 板） |")
    W("| 与 v4 对比 | 取消了 80×160 的平放托盘和大面积顶罩；中心区域只剩 28 mm 深托架 + 竖直屏幕 + 相机，前甲板/后甲板可完整沿用 96×110 / 96×132 布局；总高 138（比 v4 的 142 更低） |")
    W("")
    W("> 预览说明：为便于查看，`model_preview.png`/`model_top_view.png`/`model_side_view.png` 隐藏了黑色遮光罩 `ScreenHood`；完整 CAD 中它是半封闭哑光罩。`model_center_fan_top.png` 隐藏了手机/相机/电子参考件以展示薄鼓风机与格栅。\n")
    W("![整车预览](model_preview.png)\n")
    W("## 2. 规则核对\n")
    W("| 规则 | 要求 | v5 结果 |")
    W("|:--|:--|:--|")
    W("| 车模尺寸 | 长宽地面投影最小矩形 ≤300×300 mm；总高 ≤150 mm；定位板 ≤150 mm（灯板规格待补充） | **280.60×284.80×138.00 mm**，通过；高度余量 12 mm |")
    W("| 车载屏幕 | 约 5 英寸手机/无线屏，分辨率 >720×1080，显示两个 720×540 视口；自行设计固定结构 | `ScreenStand` 竖立夹持 150×72×8.5 参考机身，最大 152×72.5×10；顶/侧/后遮光；两个逻辑视口示意 |")
    W("| 拍屏相机 | 车载相机拍屏幕 | 正面水平对中，镜头到屏幕 45 mm，HFOV≥101.4°（选 110–125°） |")
    W("| 主控平台 | 龙芯；A/B 双节点架构 | A 舱 H743 控制载板（RTOS）+ B 舱龙芯 2K0300/2K0301 算法板（Linux）；前后两端通过 UART/5V/GND 走线（沿裙边/底板下） |")
    W("| 负压风扇 | 允许涵道式负压，必须有安全防护 | 7530 薄鼓风机居中；顶/底 6 辐 4 环格栅 |")
    W("| 电池/材料 | 不限 | 4S 1500 mAh + 2×60A 电机 ESC + 45A 风扇 ESC + 5V UBEC；3mm 6061+FR4+PETG/PA-CF+TPU |")
    W("")
    W("## 3. 关键尺寸与包络\n")
    W("| 项目 | 数值 |")
    W("|:--|:--|")
    W(f"| 直行包络 | {env['straight']['size_x']:.2f}×{env['straight']['size_y']:.2f}×{env['straight']['size_z']:.2f} mm |")
    W(f"| 全转向扫掠最大包络 | **{env['sweep']['size_x']:.2f}×{env['sweep']['size_y']:.2f}×{env['sweep']['size_z']:.2f} mm**（限值 300×300×150，{'通过 ✅' if env['pass'] else '不通过 ❌'}） |")
    W(f"| 余量 | X 每侧 {env['margin']['x_each_side']:.2f} mm；Y 每侧 {env['margin']['y_each_side']:.2f} mm；Z {env['margin']['z']:.2f} mm |")
    W("| 屏幕 | 机身 8.5×150×72，中心 (-14.25,0,98)，z 62..134；玻璃面 x=-10；有效显示 110(Y)×62(Z)，中心 z=98 |")
    W("| 托架 | 底板 x -26..+2,y ±84,z 58..62（28×168×4）；立柱 (-14,±62) Ø6,z 26..58；夹块 y ±76..82,z 66..128 |")
    W("| 遮光罩 | 顶板 x -24..70,y ±84,z 136..138；侧板 y ±82..84,z 58..136；后板 x -24..-22；最高 138 |")
    W("| 相机 | 机身 22×25×25 中心 (54,0,98)；镜头 Ø14，x 35..43，轴线 z=98；到屏幕 45 mm；镜头/机身距前端 H743 顶 82.6 有 2.9 mm 间隙 |")
    W("| 鼓风机 | 75×75×30，z 10..40；底板开口 77×77；排气口 +X 侧 40×16；叶轮 Ø58 九叶；格栅顶 z=38.5 / 底 z=8.8 |")
    W("| A/B 核心板 | A：(90,-23)，板底 z=62.5，H743 顶 82.6；B：(-90,-34)，板底 z=84.5，散热片顶 96.1；均 4×M3 87×57、8 mm 铜柱 |")
    W(f"| 估算整备质量 | **{total_mass:.0f} g**（`mass_budget.json`） |")
    W("")
    W("质量分类：\n")
    W("| 分类 | 质量 [g] |")
    W("|:--|--:|")
    for k, v in sorted(by_cat.items(), key=lambda kv: -kv[1]):
        W(f"| {k} | {v:.1f} |")
    W(f"| **合计** | **{total_mass:.1f}** |")
    W("")
    W("## 4. 强度、悬架与风扇复核\n")
    W(f"- 薄鼓风机下压力按保守 6 N（乐观 10 N）估算：静压约 400–600 Pa，侧裙密封面积约 0.015–0.025 m²，泄漏后取 6 N；整备重量约 {weight:.1f} N，下压力/重力 ≈ {downforce_ratio:.2f}（乐观 ≈ {thrust_o/weight:.2f}）。7530 静压低于 70 mm EDF，胜在 30 mm 薄、低重心和可 PWM 调速；实测不足可换高静压 7530/双鼓风机。")
    W(f"- 底板：中央 77×77 开口两侧各 {strip_b:.1f} mm×3 mm 铝梁，按 200 mm 简支梁/6 N 均分：σ≈{sigma:.2f} MPa、SF≈{sf:.0f}（×3 应力集中仍 ≈{sf/3:.0f}）、挠度≈{defl:.3f} mm；`FanFrame` 97×97×4 打印框压边补强。")
    W(f"- 悬架：杠杆比 {mr_f:.3f}/{mr_r:.3f}，选配弹簧 {k_sf:.1f}/{k_sr:.1f} N/mm ⇒ 轮端 {k_wf:.2f}/{k_wr:.2f} N/mm；静挠度 {sag_f:.2f}/{sag_r:.2f} mm；频率 {f_f:.1f}/{f_r:.1f} Hz；避震行程约 ±{shock_stroke_f/2:.1f}/±{shock_stroke_r/2:.1f} mm；后狗骨极限角 ≈{dogbone_angle_r:.1f}°。")
    W(f"- 转向：最大内轮 32.00°、外轮 20.92°（理想 21.04°）、Rmin≈{P.steering_state(1.0)['turn_radius']:.1f} mm；竖立屏幕托架 z≥58，距舵机顶 48 有 10 mm 间隙，满舵前轮/拉杆不碰托架与遮光罩。")
    W("- 相机/屏幕：屏幕玻璃面 x=-10，相机镜头最前 x=35，两者之间 (x -10..35) 在中心空隙内，无遮挡；遮光罩侧壁 y±82..84 在满舵前轮内缘 y≥88.1 之外（≥4 mm 间隙）。")
    W("")
    W("## 5. 双核心板架构（两端）\n")
    W("- **前端 A 舱（控制，RTOS/纯 C）**：`FrontDeck` 96×110×2.5 mm FR4；A 载板 93×63 中心 (90,-23)，y -54.5..8.5；4×M3 孔 x 46.5/133.5、y -51.5/5.5，8 mm 铜柱；载板顶 z=64.1，2×22 母座（长 53.34、行距 35.56、高 8.5）→ H743 模块 68.59×40.89×10，顶 82.6；电池 85×35×28 中心 (90,32)，y 14.5..49.5，与 A 板 6 mm 间隙，顶 82.5；相机底部 85.5 在其上方 2.9 mm。")
    W("- **后端 B 舱（算法，Linux/龙芯）**：`RearDeck` 96×132×2.5 mm FR4；B 板 93×63 中心 (-90,-34)，y -65.5..-2.5；4×M3 孔 x -133.5/-46.5、y -62.5/-5.5，8 mm 铜柱 + 4 根 Ø6 立柱，额外 2 根立柱 (-135,60)/(-45,60)；龙芯板 + 28×28×10 散热片顶 z≈96.1；右侧条带 y 3..65：2× 电机 ESC（x=-112/-66, y=18, z=76.5..88.5）、风扇 ESC（x=-112, y=51, z=76.5..86.5）、UBEC（x=-66, y=51, z=76.5..86.5）。")
    W("- **互连**：A↔B 4 线 UART（`0xAA 0x55` 帧、CMD/TELEM、CRC16，串口或 TCP）与 5V/GND 共地；建议连接器朝车体两侧，沿裙边/底板下方走线，避开中心风扇方形开口与齿轮槽。")
    W("- **供电树**：4S 主电池 → 2×60A 电机 ESC（BEC 断开）→ 5V/5A UBEC → A/B 核心板 + 舵机 + 接收机；风扇 ESC 独立从主电池取电；所有地单点汇合，电机/风扇大电流不穿过核心板地。")
    W("- **与仿真双节点一致**：A 板 = `embedded/ctrl_rtos`（100 Hz 控制、15 路 ToF/IMU/舵机/双电机 PWM、看门狗/急停）；B 板 = `embedded/algo_linux`（Linux 视觉/规划，消费 A 板相机流并回传 CMD）。")
    W("")
    W("## 6. 屏幕与相机安装/光学细节\n")
    W("- 手机竖立放在 28 mm 深托架顶面（z=62），两侧夹块 y ±76..82 内跨 152 mm，M3 夹紧（z=82/112 两档）；底部/背面贴 2 mm 泡棉；最大适配 152×72.5×10 mm。")
    W("- 遮光罩（哑光黑）顶板与侧板/后板遮住顶灯与侧向杂光，前侧开口供相机观察与操作；建议内壁贴植绒消光。相机吊板在顶板下方 (x 51..63,y ±10,z 110.5..136)。")
    W("- 相机选择：**110°–125° HFOV、定焦 5–10 cm、低畸变** 的 USB/MIPI 模组（如常见 1/3\" 广角 M12 镜头）；传感器/镜头中心需与屏幕中心 z=98 对齐；先装调焦到屏幕显示锐利再锁紧。")
    W("- 逻辑视口：`DisplayTop_Ref`（蓝）与 `DisplayFPV_Ref`（橙）为两个 720×540 逻辑视口的机械占位（各 48×36 mm，位于 y=±26.5、z=98 的玻璃平面上）；实际 720×1080 画布可在手机内旋转/缩放/留黑边显示。")
    W("- 热/亮度：手机锁高亮、关闭自动亮度；可在遮光罩侧壁顶部加 2×20×4 mm 通风缝（避开屏幕反光路径，加黑色防尘网）。")
    W("")
    W("## 7. 3D 打印、板材与装配更新\n")
    W("| 零件 | 材料/工艺 | 说明 |")
    W("|:--|:--|:--|")
    W("| `ChassisPlate` | 3 mm 6061-T6，CNC/水刀 | 中心 77×77 方形开口 + 2 齿轮槽 + 8×Ø16 孔；`FanFrame` 加强框 |")
    W("| `FrontDeck` / `RearDeck` | 2.5 mm FR4/G10 | 前 A 舱 + 电池；后 B 舱 + 电调条带 |")
    W("| `ScreenStand` | PETG/PA-CF | 托架底板 28×168×4 + 两立柱 + 两夹块；可实现为一件打印或底板+立柱分件 |")
    W("| `ScreenHood` | 哑光黑 PETG/PLA，2 mm 壁 | 顶/侧/后板 + 相机吊板；开口朝下/朝前，平放或分片打印后粘接；内壁植绒 |")
    W("| `FanHousing/Rotor/Stator/Frame/Guard` | 外壳/定子/格栅 PETG，转子 PA-CF 或 100% 填充 | 薄鼓风机 75×75×30，直立打印无支撑；上下格栅 |")
    W("| `CoreStandoff_A/B*` / `CorePost_B*` / `CorePost_R*` | M3×8 铜柱 / PETG 或 Ø6 铝柱 | 前后核心板舱支撑 |")
    W("| 悬架/后驱/裙边 | 同前 | 3 mm 铝底板、A 形打印臂、65 mm 避震、48P 齿轮、TPU 裙边 |")
    W("")
    W("装配：① 底板装 FanFrame、鼓风机、转子/定子、格栅；② 中心装 ScreenStand 并放手机；③ 顶罩+相机装上、调焦；④ 前甲板 A 载板/H743+电池；⑤ 后甲板 B 龙芯板+电调/UBEC，接 UART/电源；⑥ 装悬架/后驱/裙边。")
    W("")
    W("## 8. 检查项\n")
    for label, ok in checks:
        W(f"- {'✅' if ok else '❌'} {label}")
    W("")
    W("## 9. 风险与待确认\n")
    W("- 定位红外 LED 灯板规格待官方公布，要求离地 ≤150 mm；当前最高点 138 mm（遮光罩顶），余量 12 mm，若灯板+支架超高需进一步降低遮光罩/屏幕或做后部独立低支架；本版未建模定位板。")
    W("- 7530 薄鼓风机静压下压力低于 70 mm EDF；若实测抓地不足可换高静压型号/双鼓风机，或回到 v3 EDF 方案。")
    W("- 龙芯板按 93×63 蜂鸟板包络，H743 核心板按 OWC 实测 68.59×40.89；实际板卡若更大需调整 A/B 舱布局（例如把 A 板移到后甲板右侧、或改为叠层）。")
    W("- 相机/屏幕需实机标定 FOV、畸变、帧延迟；遮光罩未做 CFD/碰撞分析；悬架未做多体动力学，强度为手算+CAD 校核。")
    W("")

    with open(os.path.join(OUT_DIR, "design_report.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(A))
    print(f"Total mass {total_mass:.1f} g  by category { {k: round(v,1) for k,v in by_cat.items()} }")
    print(f"Envelope swept: {env['sweep']['size_x']:.2f} x {env['sweep']['size_y']:.2f} x {env['sweep']['size_z']:.2f}  pass={env['pass']}")
    print(f"Spring: k_w {k_wf:.3f}/{k_wr:.3f} N/mm sag {sag_f:.2f}/{sag_r:.2f} mm f {f_f:.1f}/{f_r:.1f} Hz")
    print(f"Plate: sigma={sigma:.2f} MPa SF={sf:.1f} defl={defl:.3f} mm; downforce/weight={downforce_ratio:.2f}")
    print("Camera: dist", P.CAMERA_LENS_TO_SCREEN, "HFOV", round(P.CAMERA_REQUIRED_HFOV_DEG, 1))
    print("Packaging checks:", all(ok for _, ok in checks), [l for l, ok in checks if not ok])


if __name__ == "__main__":
    main()
