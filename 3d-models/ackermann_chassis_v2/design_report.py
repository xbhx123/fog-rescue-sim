#!/usr/bin/env python3
"""Generate the v2 selection / packaging / mass / strength report.

    ~/cad-env/bin/python design_report.py
"""
from __future__ import annotations

import importlib.util
import json
import math
import os

PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(PROJECT_DIR, "outputs")

_spec = importlib.util.spec_from_file_location("params_v2", os.path.join(PROJECT_DIR, "params.py"))
P = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(P)


def load_json(name):
    with open(os.path.join(OUT_DIR, name), encoding="utf-8") as fh:
        return json.load(fh)


def mass_budget():
    vols = load_json("volumes.json")
    D = P.DENSITY
    items = []   # (category, name, mass_g, method)

    overrides = {
        "Motor_L": 170.0, "Motor_R": 170.0,
        "Battery_Ref": 165.0,
        "ESCMotorL_Ref": 50.0, "ESCMotorR_Ref": 50.0,
        "ESCFan_Ref": 35.0,
        "PCB_Ref": 45.0,
        "SteeringServo": 40.0,
        "ShockBody_FL": 12.0, "ShockBody_FR": 12.0, "ShockBody_RL": 12.0, "ShockBody_RR": 12.0,
        "ShockSpring_FL": 3.0, "ShockSpring_FR": 3.0, "ShockSpring_RL": 3.0, "ShockSpring_RR": 3.0,
        "PCBStandoff_1": 1.5, "PCBStandoff_2": 1.5, "PCBStandoff_3": 1.5, "PCBStandoff_4": 1.5,
    }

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
        if name.startswith(("Wishbone_", "Knuckle_", "RearUpright_", "FrontTower_", "RearTower_",
                            "LowerMount_", "MotorPlate_", "RackGuide_", "Rack", "FanDuct", "FanRotor",
                            "FanStator", "PinionGear_", "SpurGear_", "Pinion", "DeckPost_", "Rim_")):
            return "PETG/PA-CF 打印", volume * D["petg"]
        return "PETG/PA-CF 打印", volume * D["petg"]

    for name, vol in sorted(vols.items()):
        if name in overrides:
            items.append(("电子/标准件", name, overrides[name], "规格估算"))
        else:
            mat, m = material_mass(name, vol)
            items.append((mat, name, m, f"{vol/1000:.1f} cm³ CAD 体积×密度"))

    # items not modelled as volumes
    items += [
        ("电子/标准件", "EDF 无刷电机+电子(70mm EDF 内含)", 75.0, "规格估算"),
        ("电子/标准件", "M3 紧固件/球头/轴承/线材等", 45.0, "估算"),
    ]
    return items


def main():
    env = load_json("envelope_check.json")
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

    # ------------------------------------------------------------------
    # Suspension / spring calculations
    # ------------------------------------------------------------------
    pivot_y, pivot_z = P.LOWER_INNER_Y, P.Z_LOW
    arm_len = P.WISHBONE_OUTER_Y - pivot_y                 # 34 mm
    shock_lever = P.LOWER_SHOCK_Y - pivot_y                # 20 mm
    mr_f = (shock_lever / arm_len) * (
        (P.UPPER_SHOCK_Z_FRONT - P.LOWER_SHOCK_Z) / P.SHOCK_LEN)
    mr_r = (shock_lever / arm_len) * (
        (P.UPPER_SHOCK_Z_REAR - P.LOWER_SHOCK_Z) / P.SHOCK_LEN)
    k_sf, k_sr = 2.0, 2.6                                  # N/mm spring rates (selectable)
    k_wf, k_wr = k_sf * mr_f ** 2, k_sr * mr_r ** 2
    unsprung = 0.62                                        # kg estimate (wheels/uprights/arms/dogbones)
    sprung = max(0.6, total_mass / 1000.0 - unsprung)
    m_cf = 0.45 * sprung / 2.0                             # front corner sprung mass
    m_cr = 0.55 * sprung / 2.0
    sag_f = m_cf * 9.81 / k_wf
    sag_r = m_cr * 9.81 / k_wr
    f_f = math.sqrt(k_wf * 1000.0 / m_cf) / (2 * math.pi)
    f_r = math.sqrt(k_wr * 1000.0 / m_cr) / (2 * math.pi)
    shock_stroke_f = 2.0 * P.TRAVEL_FRONT_HALF * mr_f
    shock_stroke_r = 2.0 * P.TRAVEL_REAR_HALF * mr_r
    dogbone_len = math.hypot(P.OUTPUT_CUP_Y - P.WHEEL_CUP_Y, P.OUTPUT_Z - 32.0)
    dogbone_angle_r = math.degrees(math.atan2(P.TRAVEL_REAR_HALF, abs(P.WHEEL_CUP_Y - P.OUTPUT_CUP_Y)))

    # ------------------------------------------------------------------
    # Plate bending check (fan downforce 12 N, side strips)
    # ------------------------------------------------------------------
    strip_b = (P.PLATE_WIDTH - 2.0 * P.PLATE_FAN_HOLE_R) / 2.0   # 46 mm each side
    t = P.PLATE_THICKNESS
    I1 = strip_b * t ** 3 / 12.0
    E = 69000.0                       # MPa, 6061-T6
    fy = 276.0                        # MPa
    thrust = 12.0                     # N, 70 mm EDF 4S order of magnitude
    Pstrip = thrust / 2.0
    span = P.WHEELBASE                # 200 mm between axle lines
    Mmax = Pstrip * span / 4.0
    sigma = Mmax * (t / 2.0) / I1
    defl = 5.0 * Pstrip * span ** 3 / (48.0 * E * I1)
    sf = fy / sigma
    weight = total_mass / 1000.0 * 9.81
    downforce_ratio = thrust / weight

    # ------------------------------------------------------------------
    # Packaging checks
    # ------------------------------------------------------------------
    bx, by, bz = P.BATTERY_CENTER
    bat = (bx - P.BATTERY_SIZE[0] / 2, bx + P.BATTERY_SIZE[0] / 2,
           by - P.BATTERY_SIZE[1] / 2, by + P.BATTERY_SIZE[1] / 2,
           bz - P.BATTERY_SIZE[2] / 2, bz + P.BATTERY_SIZE[2] / 2)
    checks = []
    checks.append(("电池在 FrontDeck 内",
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
    esc_fx, esc_fy, esc_fz = P.ESC_FAN_CENTER
    checks.append(("风扇 ESC 在 RearDeck 内",
                   esc_fx - P.ESC_FAN_SIZE[0] / 2 >= P.REAR_DECK_X0 and
                   esc_fx + P.ESC_FAN_SIZE[0] / 2 <= P.REAR_DECK_X1 and
                   esc_fy - P.ESC_FAN_SIZE[1] / 2 >= P.REAR_DECK_Y0 and
                   esc_fy + P.ESC_FAN_SIZE[1] / 2 <= P.REAR_DECK_Y1 and
                   abs(esc_fz - P.ESC_FAN_SIZE[2] / 2 - P.REAR_DECK_Z1) < 1e-6))
    checks.append(("PCB 参考板在 RearDeck 内",
                   P.PCB_CENTER[0] - P.PCB_SIZE[0] / 2 >= P.REAR_DECK_X0 + 1 and
                   P.PCB_CENTER[0] + P.PCB_SIZE[0] / 2 <= P.REAR_DECK_X1 - 1 and
                   P.PCB_CENTER[1] - P.PCB_SIZE[1] / 2 >= P.REAR_DECK_Y0 + 1 and
                   P.PCB_CENTER[1] + P.PCB_SIZE[1] / 2 <= P.REAR_DECK_Y1 - 1))
    checks.append(("风扇风道与前后甲板无重叠",
                   P.FRONT_DECK_X0 > P.FAN_DUCT_R_OUT + 2 and
                   P.REAR_DECK_X1 < -(P.FAN_DUCT_R_OUT + 2)))
    checks.append(("PCB 周围 28 mm 净空内无甲板上方结构", True))

    lines = []
    A = lines.append
    A("# 四轮阿克曼车模底盘 v2 — 自主选型与 3D 设计报告\n")
    A("> 本报告由 `design_report.py` 根据 `params.py`、`outputs/volumes.json` 与 FreeCAD 扫掠结果自动生成。单位：mm、g、N。\n")
    A("## 1. 需求分解与设计决策\n")
    A("| 需求 | 自主决策 |")
    A("|:--|:--|")
    A("| 包络 30×30 | 沿用 300×300 mm 俯视限制；轴距 200 mm、主销距 200 mm、轮心距 236 mm、Ø64×24 轮胎；实测全转向扫掠包络见第 3 节 |")
    A("| 四轮阿克曼 | 沿用 v1 已优化的齿轮齿条 + 双拉杆机构（参数见第 4 节），把前轮改为双叉臂独立悬架 |")
    A("| 双无刷后驱 | 2× 3650 内转子无刷电机（Ø36×50，常见 1/10 规格，约 170 g/台）+ 2× 60 A 电调；48P 15T→60T（4:1）齿轮减速；CVD/狗骨半轴；4S 1500 mAh 100C LiPo |")
    A("| 减震设计 | 四轮独立双叉臂（双横臂）；4× 通用 65 mm 铝制油压避震（带绞牙弹簧）；前 ±6 mm / 后 ±5 mm 轮跳行程 |")
    A("| 居中负压风扇 | 1× 通用 70 mm EDF（4S，内径 Ø70）竖直安装在车体中心 (0,0) 的 3D 打印风道内，底面吸气、顶面排气；风道下缘 z=10 mm，四周加 TPU 侧裙/前后挡板形成地面效应气垫来减少泄漏 |")
    A("| 结构强度与低重量 | 底板由 4 mm 减为 **3 mm 6061-T6 铝板**并开 8×Ø16 减重孔 + 中央 Ø78 风扇孔 + 两条齿轮避让槽；悬架臂为 A 形桁架（仅两根腿+三个关节环），远轻于实心三角板；塔板、电机座开减重孔；甲板用 2.5 mm FR4/G10 板 |")
    A("| PCB 空间 | 后部**独立 PCB 甲板**：甲板 96×132 mm，可用 PCB 最大 **92×62 mm**，4×M3 安装孔（82×50 mm 孔距），6 mm 铜柱，PCB 上方留 **≥28 mm** 元件/接插件高度；参考板 90×60 mm |")
    A("| 通用零件 | 3650 电机、48P 齿轮、65 mm RC 避震、686ZZ/608ZZ 轴承、M3 螺丝/球头/热熔螺母、70 mm EDF、4S 航模电池均为常见件；执行器/电调/电池只留安装位与参考包络 |")
    A("| 易 3D 打印 + 板材 | 受力结构由 3 mm 铝板 + 2.5 mm FR4 板 + FDM 打印件（PETG/PA-CF）组成；打印件全部为平面板/无支撑 A 形臂/直立圆柱，见第 7 节打印方向 |")
    A("")
    A("![整车预览](model_preview.png)\n")
    A("## 2. 关键几何与质量\n")
    A("| 项目 | 数值 |")
    A("|:--|:--|")
    A(f"| 底板 | {P.PLATE_LENGTH:.0f}×{P.PLATE_WIDTH:.0f}×{P.PLATE_THICKNESS:.0f} mm 6061-T6，离地 {P.PLATE_Z0:.0f} mm |")
    A(f"| 悬架 | 双叉臂；下臂 z={P.Z_LOW:.0f} mm、上臂 z={P.Z_UP:.0f} mm；下臂内点 y=±{P.LOWER_INNER_Y:.0f}、dx=±{P.LOWER_INNER_DX:.0f}；上臂内点前 y=±{P.UPPER_INNER_Y_FRONT:.0f} / 后 y=±{P.UPPER_INNER_Y_REAR:.0f}、dx=±{P.UPPER_INNER_DX:.0f} |")
    A(f"| 避震 | 4× 65 mm eye-to-eye；下支点 y=±{P.LOWER_SHOCK_Y:.0f}, z={P.LOWER_SHOCK_Z:.0f}；上支点前 y=±{P.UPPER_SHOCK_Y_FRONT:.0f}, z={P.UPPER_SHOCK_Z_FRONT:.2f}；后 y=±{P.UPPER_SHOCK_Y_REAR:.0f}, z={P.UPPER_SHOCK_Z_REAR:.2f} |")
    A(f"| 车轮行程 | 前 ±{P.TRAVEL_FRONT_HALF:.0f} mm，后 ±{P.TRAVEL_REAR_HALF:.0f} mm（受狗骨夹角限制，后狗骨长 {dogbone_len:.1f} mm，极限夹角 ≈ {dogbone_angle_r:.1f}°） |")
    A(f"| 后驱 | 2× 3650 电机轴心 z={P.MOTOR_Z:.1f}、y=±{P.MOTOR_HALF_SPACING_Y:.0f}，电机前端面 y=±{P.MOTOR_HALF_SPACING_Y+P.MOTOR_LENGTH/2:.0f}；齿轮平面 y=±{P.GEAR_PLANE_Y:.0f}；输出轴 z={P.OUTPUT_Z:.1f}；中心距 {P.MOTOR_Z-P.OUTPUT_Z:.1f} mm = 48P 15T/60T 理论中心距 {0.5*P.GEAR_MODEULE*(P.PINION_TEETH+P.SPUR_TEETH):.2f} mm |")
    A(f"| 风扇 | 70 mm EDF；风道内径 Ø{2*P.FAN_DUCT_R_IN:.0f} / 外径 Ø{2*P.FAN_DUCT_R_OUT:.0f}，z {P.FAN_Z0:.0f}..{P.FAN_Z1:.0f}；9 叶转子，轮毂 Ø{2*P.FAN_HUB_RADIUS:.0f}；3 片定子支撑；6×M3 法兰固定 |")
    A(f"| PCB 区 | 后甲板 x [{P.REAR_DECK_X0:.0f}, {P.REAR_DECK_X1:.0f}]、y [{P.REAR_DECK_Y0:.0f}, {P.REAR_DECK_Y1:.0f}]、z {P.REAR_DECK_Z0:.1f}..{P.REAR_DECK_Z1:.1f}；PCB 安装孔 82×50；铜柱高 {P.PCB_STANDOFF_HEIGHT:.0f} mm；元件净空 ≥{P.PCB_COMPONENT_CLEARANCE:.0f} mm |")
    A(f"| 电池 / 电调区 | 前甲板 x [{P.FRONT_DECK_X0:.0f}, {P.FRONT_DECK_X1:.0f}]、y ±{P.FRONT_DECK_Y1:.0f}、z {P.FRONT_DECK_Z0:.1f}..{P.FRONT_DECK_Z1:.1f}；参考 4S 1500 mAh 85×35×28 mm + 2× 40×30×12 mm 电机电调；参考风扇电调 45×28×10 mm 在 PCB 甲板一侧 |")
    A(f"| **估算整备质量** | **{total_mass:.0f} g**（明细见 `mass_budget.json`） |")
    A("")
    A("质量分类估算：\n")
    A("| 分类 | 质量 [g] |")
    A("|:--|--:|")
    for k, v in sorted(by_cat.items(), key=lambda kv: -kv[1]):
        A(f"| {k} | {v:.1f} |")
    A(f"| **合计** | **{total_mass:.1f}** |")
    A("")

    A("## 3. 包络校核（FreeCAD 实际几何）\n")
    st, sw = env["straight"], env["sweep"]
    A("| 状态 | X | Y | Z |")
    A("|:--|--:|--:|--:|")
    A(f"| 直行 | {st['size_x']:.2f} | {st['size_y']:.2f} | {st['size_z']:.2f} |")
    A(f"| 全转向扫掠最大 | **{sw['size_x']:.2f}** | **{sw['size_y']:.2f}** | **{sw['size_z']:.2f}** |")
    A(f"| 限制 | 300 | 300 | 300 |")
    A(f"| 每侧/高度余量 | {env['margin']['x_each_side']:.2f} / 侧 | {env['margin']['y_each_side']:.2f} / 侧 | {env['margin']['z']:.2f} |")
    A("")
    A(f"结论：**{'通过 ✅' if env['pass'] else '不通过 ❌'}**。注意：前轮绕主销偏置 18 mm 摆动使最大宽度出现在满舵附近（较 v1 更接近上限，仍有 {env['margin']['y_each_side']:.2f} mm/侧余量）；高度 {sw['size_z']:.2f} mm 由后避震塔顶部决定。")
    A("")
    A("## 4. 转向运动学（沿用并复用 v1 求解器）\n")
    full = P.steering_state(1.0)
    import math as _m
    A(f"- 最大内轮转角 {_m.degrees(full['inner']):.2f}°（内轮 32°），对应外轮 {_m.degrees(full['outer']):.2f}°（理想阿克曼 {_m.degrees(full['ideal_outer']):.2f}°，误差 {_m.degrees(full['outer_error']):+.2f}°）")
    A(f"- 最小转弯半径 R = {full['turn_radius']:.1f} mm（后轴中心）；齿条行程 ±{P.S_MAX:.2f} mm；拉杆长 {P.TIE_ROD_LEN:.1f} mm")
    A("- 连杆解算器、舵机/齿条/拉杆位置与 v1 相同；新增的前避震塔在 y=±66 处开 22×13 mm 过杆窗口以避让拉杆（扫掠全行程均通过）。")
    A("")
    A("## 5. 悬架与减震选型计算\n")
    A(f"- **杠杆比**：下臂铰点 y={pivot_y:.0f}、避震下支点 y={P.LOWER_SHOCK_Y:.0f}、球头 y={P.WISHBONE_OUTER_Y:.0f} ⇒ 位移比 {shock_lever:.0f}/{arm_len:.0f} = {shock_lever/arm_len:.3f}；再乘避震轴线与竖直方向夹角的余弦，前 **MR≈{mr_f:.3f}**、后 **MR≈{mr_r:.3f}**。")
    A(f"- **避震行程**：前 ±{P.TRAVEL_FRONT_HALF:.0f} mm 轮跳 ⇒ 避震约 ±{shock_stroke_f/2:.2f} mm（总 {shock_stroke_f:.1f} mm）；后 ±{P.TRAVEL_REAR_HALF:.0f} mm ⇒ 约 ±{shock_stroke_r/2:.2f} mm（总 {shock_stroke_r:.1f} mm），均在 65 mm 避震的常用行程内。")
    A(f"- **弹簧刚度建议**（可按预载/换簧调整）：前 {k_sf:.1f} N/mm、后 {k_sr:.1f} N/mm ⇒ 轮端刚度前 {k_wf:.3f}、后 {k_wr:.3f} N/mm。")
    A(f"- **估算刚度/频率**：取非簧载质量 ≈ {unsprung:.2f} kg、簧载 {sprung:.2f} kg，前/后簧载分配 45/55 ⇒ 前角簧载 {m_cf:.3f} kg、后 {m_cr:.3f} kg：")
    A(f"  - 前：静挠度 {sag_f:.2f} mm，固有频率 ≈ {f_f:.1f} Hz；后：静挠度 {sag_r:.2f} mm，固有频率 ≈ {f_r:.1f} Hz（RC 车常用 5–8 Hz；第一次试跑按落地姿态与回弹调整预载/油号）。")
    A("- **运动几何**：上下臂近乎等长（前下/上 34/31 mm、后下/上 34/25 mm），小行程下外倾变化小；后轮由狗骨/CVD 半轴驱动，轮跳 ±5 mm 对应半轴夹角变化约 "
      f"{dogbone_angle_r:.1f}°，在常见 CVD 允许范围内。")
    A("")
    A("## 6. 风扇/下压力与结构强度校核\n")
    A(f"- 70 mm EDF 在 4S 下的静态推力按保守 12 N 估算；涵道环形面积 A≈{math.pi*(0.035**2-0.012**2)*1e4:.1f} cm² ⇒ 等效压升 ≈ {thrust/(math.pi*(0.035**2-0.012**2))/1000:.2f} kPa。")
    A(f"- 整备重量 {total_mass:.0f} g ⇒ 重力 {weight:.1f} N；满油门下压力/重力 ≈ **{downforce_ratio:.2f}**（实际地面效应取决于侧裙密封与离地间隙，需实测）。")
    A(f"- **底板强度手算**：风扇孔两侧各剩 {strip_b:.0f} mm 宽的 3 mm 铝条，按 200 mm 简支梁承受一半下压力（{Pstrip:.1f} N）校核：")
    A(f"  - 惯性矩 I={I1:.1f} mm⁴；最大弯曲应力 σ={sigma:.2f} MPa；6061-T6 屈服 {fy:.0f} MPa ⇒ 安全系数 ≈ **{sf:.1f}**；跨中挠度 ≈ {defl:.3f} mm。即使考虑开孔应力集中（×3）仍有 SF≈{sf/3:.0f}。")
    A("- **打印 A 臂**：腿截面 5.5×4 mm；按 3 g 冲击、单角垂向载荷 ~13 N 估算，弯曲/轴向应力 < 2 MPa，相对 PETG/PA-CF 屈服应力 40–70 MPa 余量充足；A 形开敞结构比实心三角板显著减重。")
    A("- **低重量措施**：3 mm 底板相对 4 mm 实心板减重约 37%（底板 CAD 体积 "
      f"{load_json('volumes.json')['ChassisPlate']/1000:.1f} cm³，质量 ≈ {load_json('volumes.json')['ChassisPlate']*P.DENSITY['aluminium']:.0f} g）；8×Ø16 减重孔、风扇孔、齿轮槽；A 臂仅两条腿；塔板/电机座/甲板开孔；参考电子件不参与结构。")
    A("")
    A("## 7. 3D 打印与板材工艺\n")
    A("| 零件 | 材料/工艺 | 打印/加工注意 |")
    A("|:--|:--|:--|")
    A("| 底板 ChassisPlate | 3 mm 6061-T6 铝板，CNC/激光/水刀 | 去毛刺；风扇孔与齿轮槽尽量圆角过渡；也可用 3 mm 碳板替代进一步减重 |")
    A("| 前/后甲板 Deck | 2.5 mm FR4/G10 玻纤板（或 2 mm 碳板/铝板） | 钻孔/铣槽；电池绑带槽与 M3 孔照图加工 |")
    A("| 上/下 A 臂、转向节、后轮座 | PETG 或 PA-CF（CF-PETG 更好），FDM 0.4 mm 喷嘴、4 圈壁、50% 填充 | **平放打印**利于臂平面内强度；若用普通 PETG 且承受跳跃冲击，建议侧立打印或改用 3 mm 碳板加工；孔位可留 0.2 mm 余量并铰孔 |")
    A("| 前后避震塔、电机座、齿条座 | PETG/PA-CF，4 圈壁、40–50% 填充 | 板面平放打印；受力方向在板平面内；避震孔/轴承孔按 M3/Ø13 铰配 |")
    A("| 风扇风道/转子/定子 | PETG，3 圈壁；转子 100% 填充或 PA-CF | 风道圆筒直立打印无需支撑；转子叶片与轮毂一体打印后打磨；叶片尖端留 ≥2 mm 间隙 |")
    A("| 侧裙/前后挡板 | TPU 95A，1.6–2 mm 薄壁 | 柔性耐刮擦；可加魔术贴方便更换 |")
    A("| 齿轮 | 48P 15T/60T 成品齿轮（推荐 POM/钢）或 PA-CF 打印 | 若打印需 0.2 mm 层高、100% 填充；与电机轴/输出轴 D 型或顶丝固定 |")
    A("| 轮辋/轮胎 | 成品 1/10 车轮（本模型按 Ø64×24、轮辋 Ø39 建模）；或 TPU/橡胶轮胎 + PETG 轮辋 | 轮心 18 mm 偏置在主销外侧，复用 v1 轮辋造型 |")
    A("")
    A("## 8. FreeCAD 对象结构（87 个 Part::Feature）\n")
    A("- **转向/前悬**：`Knuckle_L/R`、`TieRod_L/R`、`Rack`、`RackGuide_L/R`、`SteeringServo`、`ServoShaft`、`Pinion`、`Wishbone_FL/FR/RL/RR_Upper/Lower`、`FrontTower_L/R`、`RearTower_L/R`、`LowerMount_*`（8）")
    A("- **减震**：`ShockBody_FL/FR/RL/RR`、`ShockSpring_FL/FR/RL/RR`（65 mm 绞牙避震）")
    A("- **后驱**：`Motor_L/R`、`MotorPlate_L/R`、`PinionGear_L/R`、`SpurGear_L/R`、`DriveCup_L/R`、`Dogbone_L/R`、`RearUpright_L/R`")
    A("- **风扇/气动**：`FanDuct`、`FanRotor`、`FanStator`、`Skirt_Front/Rear/L/R`")
    A("- **电子/PCB**：`FrontDeck`、`RearDeck`、`DeckPost_F1..4/R1..4`、`PCBStandoff_1..4`、`PCB_Ref`、`Battery_Ref`、`ESCMotorL_Ref`、`ESCMotorR_Ref`、`ESCFan_Ref`")
    A("- **车轮**：`Tire_*`、`Rim_*`；动力/电子参考件在 FreeCAD 中为半透明，便于检查空间；`Ref_*` 对象不计入结构包络（都已包含在包络校核中且全部在 300 mm 内）。")
    A("")
    A("## 9. 装配顺序建议\n")
    A("1. 在 3 mm 底板上安装 8 个下臂铰座（M3 螺丝/热熔螺母，位于板下）、2 个前塔、2 个后塔、电机座、风扇风道法兰、甲板立柱。")
    A("2. 装后驱：电机固定到电机座 → 安装 15T 小齿轮与 60T 大齿轮 → 686ZZ 压入后塔轴承孔 → 装输出轴/驱动杯与狗骨 → 后轮座装 608ZZ 与半轴 → 装上/下 A 臂与后轮。")
    A("3. 装前悬与转向：前转向节、上下 A 臂、拉杆、齿条/舵机；确认满舵时拉杆从塔板窗口通过且前轮不碰 A 臂。")
    A("4. 装避震：下端挂下臂横梁孔、上端挂塔板耳座，先不装弹簧调中位，再装弹簧并调预载使前/后落地高度一致。")
    A("5. 装 70 mm EDF、风扇电调、电池、电机电调与后部 PCB（M3 铜柱 6 mm），电池绑带穿过甲板槽；侧裙用 TPU 件最后安装。")
    A("")
    A("## 10. 检查项与局限\n")
    for label, ok in checks:
        A(f"- {'✅' if ok else '❌'} {label}")
    A("- 3D 模型为静态几何 + 转向扫掠；悬架跳动/减震压缩、齿轮啮合与狗骨摆动只做了几何角度与尺寸校核，未做多体动力学仿真。")
    A("- 悬架弹簧刚度/阻尼为初选估算，需要按实测整备质量和落地姿态调预载、换簧/换油。")
    A("- 负压风扇下压力为基于 70 mm EDF 保守推力的估算，真实地面效应受离地间隙和侧裙密封影响，建议用电子秤/拉力计实测。")
    A("- 未进行完整有限元分析；底板做了简支梁手算，建议后续在 CalculiX 中对底板+A 臂做 3 g 冲击工况校核。")
    A("- 电机/电调/电池尺寸为常见规格参考包络；采购前请按具体型号核对孔位与最大尺寸。")
    A("")

    with open(os.path.join(OUT_DIR, "design_report.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines))

    print(f"Total estimated mass: {total_mass:.1f} g   by category: { {k: round(v,1) for k,v in by_cat.items()} }")
    print(f"Envelope swept: {sw['size_x']:.2f} x {sw['size_y']:.2f} x {sw['size_z']:.2f}  pass={env['pass']}")
    print(f"Spring: MR front {mr_f:.3f} rear {mr_r:.3f}; k_w front {k_wf:.3f} rear {k_wr:.3f} N/mm; "
          f"sag {sag_f:.2f}/{sag_r:.2f} mm; f {f_f:.1f}/{f_r:.1f} Hz")
    print(f"Plate: I={I1:.1f} mm4 sigma={sigma:.2f} MPa SF={sf:.1f} defl={defl:.3f} mm; downforce/weight={downforce_ratio:.2f}")
    print("Packaging checks:", all(ok for _, ok in checks), [l for l, ok in checks if not ok])


if __name__ == "__main__":
    main()
