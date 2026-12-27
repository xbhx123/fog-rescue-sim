# 智能车 C 车模（四轮阿克曼）FreeCAD 重建与动力学仿真

本目录是对“智能车竞赛 C 车模”（四轮阿克曼、前轮舵机转向、后轮双电机独立驱动）的**工程重建**：
先用 FreeCAD 建出可打开、可检查的装配模型，再用 MuJoCo 做多体动力学与轮胎接触仿真，最后给出图表、GIF 与报告。

> ⚠️ **关于资料可信度（请先读）**
> 公开渠道**没有**找到 C 车模的官方 CAD、完整尺寸图或官方参数表。能查到的只有：
> - CSDN《智能车竞赛 C 车模》系列文章：L=26 cm、前轮距 18 cm、舵机臂约 2.5 cm、转向拉杆约 10 cm、舵机 20° 时内轮约 22.3°/外轮约 18.1°、后轮双电机差速；
> - 技术报告/经验帖：C 车模带前悬架、前舵机阿克曼转向、后双电机独立驱动；
> - 淘宝商品“22 届官方指定四轮车模 C 车模（龙邱科技）”：仅能确认形态与在售事实。
>
> 因此本模型是**“公开典型参数 + 自洽工程假设”**的参数化重建，**不是官方精确复刻**。
> 所有假设尺寸都在 `params.py` 与 `simulation_report.md` 中逐项列明，可一处修改、全局重算。

---

## 1. 成果文件

| 文件 | 说明 |
|:--|:--|
| `params.py` | 全部几何/转向/舵机连杆参数与运动学求解器（纯 Python + math） |
| `build_car.py` | FreeCAD 建模脚本（`Part` API，36 个实体特征，可无头或 GUI 运行） |
| `dynamics_sim.py` | MuJoCo 动力学建模 + 三种工况仿真 + CSV/图表/GIF 生成 |
| `simulation_report.md` | **完整技术报告**：资料依据、假设、模型结构、转向验证、动力学结果与局限 |
| `outputs/smartcar_c_ackermann.FCStd` | **FreeCAD 原生模型**（带配色，可直接打开检查） |
| `outputs/smartcar_c_ackermann.step` | STEP 中性格式交换文件 |
| `outputs/assembly.stl` / `chassis_plate.stl` | 整备 STL / 底板 STL |
| `outputs/model_preview.png` | FreeCAD 等轴测预览 |
| `outputs/model_top_view.png` | FreeCAD 俯视图（中位） |
| `outputs/model_steering_top.png` | FreeCAD 俯视图（满左舵，可见内/外轮转角差） |
| `outputs/model_steering_iso.png` | FreeCAD 满左舵等轴测图 |
| `outputs/envelope.json` / `volumes.json` | 包络（直行 / 全行程扫掠）与各零件体积 |
| `outputs/steering_ackermann.png` | 转向连杆阿克曼特性曲线（内/外轮、理想外轮、误差） |
| `outputs/dynamics_accel_brake.png` | 直线 0→2 m/s 加速与制动 |
| `outputs/dynamics_constant_turn.png` | 定半径左转轨迹与横摆/侧向加速度响应 |
| `outputs/dynamics_slalom.png` | 闭环蛇形（双移线）路径跟踪、侧倾与侧向加速度 |
| `outputs/dynamics_slalom.gif` | 蛇形工况俯视动画 |
| `outputs/trace_*.csv` | 三工况逐时刻状态量（位置、姿态、速度、转角、轮速、力矩） |
| `outputs/dynamics_summary.json` | 动力学关键指标（机器可读） |
| `outputs/c_car.xml` | 由脚本生成的 MuJoCo MJCF 模型 |

---

## 2. 模型要点（详见 `simulation_report.md`）

- **总体**：轴距 260 mm，前轮距 180 mm，后轮距 184 mm，轮胎 Ø65×22 mm，主销中心距 148 mm、偏置 16 mm；底盘碳板/FRP 约 290×150×3 mm，离地 15 mm。
- **转向**：真实低剖面舵机 40×20×20 平放 + 支架 + R14 舵机臂 + 球头拉杆 + 齿条（±4.50 mm）+ 双长拉杆（67.21 mm）+ 转向节；
  几何经 scipy 优化，`ARM_DX=11.6, ARM_DY=3.0, RACK_BACK=24.3, RACK_HALF=5.0`。
  满舵内轮 28.00°、外轮 21.96°（理想 22.20°，误差 −0.25°），全行程外轮误差 RMS 0.101°，最小转弯半径 563.0 mm。
- **后驱**：双 540 类电机 + 减速箱独立驱动后轮（模型里为简化外形；仿真用左右轮独立力矩控制实现电子差速）。
- **电子/能源**：2S LiPo 100×40×20 mm + 托盘 + 压带；75×45 mm 控制板 + 4 根铜柱。
- **CAD 包络**：直行 325.0×208.0×72.0 mm；转向全行程扫掠 332.7×226.2×72.0 mm。
  （C 车平台比“雾境驰援”300 mm 规则箱长 25~33 mm；若必须入箱，需把轴距缩到约 230 mm 或缩短前后悬伸，见报告第 7 节。）
- **动力学**：FreeCAD 没有原生多体动力学求解器，故在 MuJoCo 4.2.0 中建立 12 体/16 自由度模型：
  整车 1.092 kg、4 轮独立垂直悬架（k=1200 N/m，c=45 N·s/m）+ 前轮转向铰 + 4 轮滚动铰、刚性圆柱轮胎接触（μ=0.9）、后轮双电机力矩闭环速度控制、前轮位置伺服跟踪阿克曼转角。

---

## 3. 如何打开 / 复现

### 打开模型
```bash
freecad ~/项目/智能车_雾境驰援/3d-models/smartcar_c_ackermann/outputs/smartcar_c_ackermann.FCStd
```
在模型树 `SmartCarC_Assembly` 下可逐件查看，所有 36 个实体特征均通过 `Shape.isValid()` 检查。

### 重新生成 FreeCAD 模型
```bash
cd ~/项目/智能车_雾境驰援/3d-models/smartcar_c_ackermann
QT_QPA_PLATFORM=offscreen freecadcmd build_car.py
```
（配色在 GUI 中生成；无头模式只生成几何与中性色。本轮最终 FCStd 是在 FreeCAD GUI + MCP 中执行 `build_car.main()` 后保存的，含配色。）

### 重新运行转向自检与动力学仿真
```bash
~/cad-env/bin/python params.py        # 打印连杆长度、满舵角度与半径
~/cad-env/bin/python dynamics_sim.py  # 约 40 s，重写 outputs/ 下的 XML/CSV/JSON/图/GIF
```
`~/cad-env` 是本机已装好 numpy/scipy/matplotlib/mujoco 的 Python 3.12 虚拟环境。

---

## 4. 关键结果速览

| 工况 | 关键结果 |
|:--|:--|
| 直线 0→2 m/s 加速 | 1.70 s 达到 2.0 m/s（后轮单轮力矩上限 0.45 N·m） |
| 2.0 m/s 制动 | 制动距离 0.517 m，制动时间 0.54 s，最大俯仰 0.19° |
| 定半径左转（u=0.7, v=1.5 m/s） | 运动学 R=868.4 mm；仿真稳态 R=919.9 mm（+5.9%），横摆角速度 1.480 rad/s，侧向加速度 2.02 m/s²，侧倾 0.11°，最大侧倾 0.18° |
| 闭环蛇形（A=0.30 m, λ=4.0 m, v=1.5 m/s） | 最大横向位移 0.283 m，最大跟踪误差 0.112 m，最大侧向加速度 1.94 m/s²，最大侧倾 0.148°，无侧翻 |

**结论**：重建的 C 车模几何自洽、转向连杆阿克曼误差很小、全部零件有效；动力学上在 1.5~2.0 m/s 的典型校园赛速度区间内，转向响应、侧向加速度与侧倾都在合理范围，未出现失稳或侧翻。模型没有标定过的轮胎魔术公式与悬架 K&C 数据，定量结果应视为**趋势与量级验证**，而非官方性能数据。
