# 四轮阿克曼车模底盘 v2：双无刷后驱 + 双叉臂减震 + 居中负压风扇

在 v1 已验证的四轮阿克曼转向底盘基础上，按“自主选型 + 3D 设计”扩展为完整功能底盘：
**双 3650 无刷后驱、四轮独立双叉臂 + 65 mm 绞牙避震、车体中心 70 mm 负压风扇风道、独立 PCB 甲板、3 mm 铝底板 + 3D 打印桁架件**，整体仍满足 **300 × 300 mm** 包络。

![整车预览](outputs/model_preview.png)

> 完整选型理由、质量明细、弹簧/风扇/强度计算、工艺说明见 [`outputs/design_report.md`](outputs/design_report.md)。

## 核心指标

| 项目 | 结果 |
|:--|:--|
| 包络（直行，FreeCAD 实测） | 280.00 × 263.00 × 88.57 mm |
| 包络（全转向扫掠最大值） | **280.60 × 284.80 × 88.57 mm**，≤ 300 mm，通过 ✅ |
| 轴距 / 主销距 / 轮心距 | 200 / 200 / 236 mm；Ø64×24 mm 车轮 |
| 转向 | 齿轮齿条 + 双拉杆；内轮最大 32°，外轮 20.92°（理想 21.04°），Rmin ≈ 420 mm |
| 悬架 | 四轮独立双叉臂；前 ±6 mm / 后 ±5 mm 轮跳；4× 65 mm 油压避震 |
| 轮端刚度 / 估算频率 | 前 0.650 N/mm（7.1 Hz）/ 后 0.882 N/mm（7.5 Hz）；静挠度 4.95 / 4.46 mm |
| 后驱 | 2× 3650 电机 + 48P 15T→60T（4:1）+ CVD/狗骨；686ZZ 输出轴承、后轮座 608ZZ |
| 负压风扇 | 70 mm EDF，居中于 (0,0)，风道内径 Ø70 / 外径 Ø76，z 10–70 mm；9 叶转子 + 3 定子臂；TPU 侧裙/前后挡板 |
| 下压力估算 | 70 mm EDF 4S 按 12 N 保守估算，下压力/重量 ≈ 0.59；等效压升 ≈ 3.5 kPa |
| PCB 空间 | 后甲板 96×132 mm；可用 PCB 最大 **92×62 mm**；4×M3 孔 82×50；6 mm 铜柱；上方 ≥28 mm 净空 |
| 电子布置 | 前甲板：4S 1500 mAh 电池（85×35×28 参考）+ 2× 40×30×12 电调；后甲板一侧：45×28×10 风扇电调 |
| 估算整备质量 | **≈ 2079 g**（含电子/电池参考件 911 g；结构 + 车轮约 1168 g） |
| 底板强度手算 | 3 mm 6061-T6，风扇孔两侧梁 σ≈4.35 MPa，SF≈63；挠度 ≈0.70 mm（12 N 下压力） |

## 模型结构（FreeCAD，87 个 Part::Feature）

- **底板/气动**：`ChassisPlate`（3 mm 6061，8×Ø16 减重孔 + 中央 Ø78 风扇孔 + 两条齿轮避让槽）、`Skirt_Front/Rear/L/R`（TPU 侧裙）
- **悬架**：`Wishbone_{FL,FR,RL,RR}_{Lower,Upper}`（A 形桁架臂）、`Knuckle_L/R`、`RearUpright_L/R`、`FrontTower_L/R`、`RearTower_L/R`、`LowerMount_*`、`ShockBody_*` / `ShockSpring_*`
- **转向**：`Rack`、`RackGuide_L/R`、`SteeringServo`、`ServoShaft`、`Pinion`、`TieRod_L/R`
- **双电机后驱**：`Motor_L/R`、`MotorPlate_L/R`、`PinionGear_L/R`、`SpurGear_L/R`、`DriveCup_L/R`、`Dogbone_L/R`
- **风扇**：`FanDuct`、`FanRotor`、`FanStator`
- **电子/PCB**：`FrontDeck`、`RearDeck`、`DeckPost_*`、`PCBStandoff_1..4`、`PCB_Ref`、`Battery_Ref`、`ESCMotorL_Ref`、`ESCMotorR_Ref`、`ESCFan_Ref`（参考件在 GUI 中半透明）
- **车轮**：`Tire_*`、`Rim_*`

## 输出文件

| 文件 | 内容 |
|:--|:--|
| `outputs/ackermann_chassis_v2.FCStd` | FreeCAD 原生模型（87 个特征对象，带配色与透明参考件） |
| `outputs/ackermann_chassis_v2.step` | 整车 STEP（中位转向） |
| `outputs/chassis_plate.stl` | 3 mm 铝底板 STL（可直接送切片/CNC 参考） |
| `outputs/assembly.stl` | 整车 STL |
| `outputs/model_preview.png` / `model_top_view.png` / `model_drivetrain_top.png` | 等轴测、俯视电子布置、拆下甲板后的底盘/传动俯视图 |
| `outputs/design_report.md` | 自主选型、计算、工艺与装配报告 |
| `outputs/mass_budget.json` | 逐项质量估算 |
| `outputs/envelope_check.json` | 全转向扫掠包络数据 |
| `outputs/volumes.json` | 各零件 CAD 体积 |

## 复现

```bash
cd "/home/xbhx123/项目/智能车_雾境驰援/3d-models/ackermann_chassis_v2"

# 1) 重建 FreeCAD 模型（无头）：FCStd/STEP/STL + 包络/体积
QT_QPA_PLATFORM=offscreen freecadcmd build_chassis.py

# 2) 生成选型/质量/强度报告
~/cad-env/bin/python design_report.py
```

也可以在已连接 MCP 的 FreeCAD 中执行 `build_chassis.py`（会保留对象配色/透明设置）。当前 `outputs/ackermann_chassis_v2.FCStd` 是带配色的版本；`model_*.png` 由 FreeCAD 视口经 MCP 截取。

## 说明与后续

- 转向运动学沿用 v1 的同一套纯 Python 连杆求解器（`params.py`），模型层面只把前轮安装改为双叉臂悬架，保持 `s_max`、Ackermann 误差与最小转弯半径不变。
- 悬架跳动/减震压缩、齿轮啮合、狗骨摆动目前做了几何与尺寸校核，**未做多体动力学仿真**；弹簧刚度为初选值，需要实车调预载/换簧。
- 风扇下压力为保守估算，实际效果取决于侧裙密封和离地间隙；建议实测。
- 底板做了简支梁手算；后续可用 CalculiX 对底板/A 臂做 3 g 冲击 FEA 校核。
- 所有选型/参考尺寸（电机、电调、电池、EDF）为常见规格包络，采购前按具体型号复核孔位和最大外形；支架孔位可按实物微调 `params.py` 后重建。
