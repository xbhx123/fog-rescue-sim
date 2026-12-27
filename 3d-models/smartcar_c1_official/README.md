# 博思威龙 C1 四轮阿克曼车模 —— 官方规格纠错重建与动力学仿真

本目录是 **博思威龙 C 型（C1）四轮阿克曼智能车模** 的高细节参数化 FreeCAD 重建与 MuJoCo 动力学仿真项目。2026-12-23 已完成接手全面纠错，修正了此前误将俯视图当底视图、误将 F 车万向轮当舵机、前悬架与转向拓扑错误、后驱舱结构失真、腰形槽自交等多项问题。

## 主要修正摘要

1. **正确俯/底视图基准**：转向机构位于底盘上方（`z=25 mm`），底盘顶面增加十字毫米刻度线。
2. **真实前悬架 + 立式舵机塔**：
   - 中央镂空立式黑色舵机支架塔 `ServoTower`（顶高 `78.5 mm`），内嵌黑色 `S-U400` 舵机（`40×20×38.1 mm`）+ 银色金属立式摆臂，整套舵机/拉杆/舵机线归入 `03_SteeringAndServo` 组，可一键隐藏查看空套件外观；
   - 双叉臂 + 轮内立式主销螺旋弹簧前悬架（主销位于 `x=100, y=±63.5`，偏距 `14 mm`，零拖距，上摆臂配双黄色主销后倾调节卡扣与球头拉杆）。
3. **4 mm 平面注塑一体底盘**：去除假翻边与多余方孔/铜柱，补齐双耳蝠翼前裙（4×M3）、后侧凸耳、`2×6` 中心孔、`4×3` 正确圆角腰形槽（修复 `stadium_y()` bug）及后底板槽口。
4. **开放式后驱双电机舱**：左右外侧板 + 加厚内轴承座 + 4 颗 `6800ZZ` 轴承 + 独立分体式 Ø10 半轴 + 外置 `m=0.60` **14T 黄铜小齿轮啮合 64T 黑色 4 孔大齿轮**（零干涉）+ 双 `RS-380` 电机（带深色内端盖、冷却槽影与金色香蕉头线束）。
5. **精确 3D 阿克曼运动学**：立式摆臂绕 X 轴摆动驱动 3D 拉杆（`50.464 mm`，端点闭合误差 `9.93e-11 mm`），满舵内轮 `28.00°` / 外轮 `21.42°`（理想 `21.68°`），全行程 RMS `0.106°`，最小转弯半径 `453.6 mm`。

## 文件清单

| 文件 | 说明 |
|:--|:--|
| `params_c1.py` | 官方规格、照片标定尺寸与精确 3D 转向/主销跳动运动学求解器 |
| `build_c1.py` | FreeCAD 原生 `Assembly` 参数化建模（72 个有效实体、12 个刚体 `App::Part`、16 个装配运动副、41 状态包络与 3D 干涉校核） |
| `operate_c1.FCMacro` | FreeCAD PySide6 交互式控制面板宏（已同步安装到 `~/.local/share/FreeCAD/v26-3/Macro/`） |
| `render_views.py` | PyVista 离屏多视角渲染 + 与官方高清图并排对比 |
| `dynamics_c1.py` | MuJoCo 动力学仿真（前主销弹簧 + 64:14 后驱 + 3 个工况） |
| `outputs/boshi_c1_official.FCStd` | 带配色与原生 `Assembly` 运动副的 FreeCAD 模型 |
| `outputs/boshi_c1_official.step` / `assembly.stl` | 通用交换 STEP 与整车 STL |
| `outputs/compare_*.png` / `front_comparison.png` | 官方参考图 vs 重建模型并排对比 |
| `outputs/model_*.png` | 完整整车与满舵多角度渲染图 |
| `outputs/dynamics_*.png` / `.gif`、`steering_ackermann.png`、`dynamics_summary.json` | 仿真曲线、轨迹动画与指标汇总 |
| `report.md` | 详细纠错清单、核验数据与局限说明 |

## 在 FreeCAD 中直接操作机械结构（两种方式均已支持）

打开模型：

```bash
freecad /home/xbhx123/项目/智能车_雾境驰援/3d-models/smartcar_c1_official/outputs/boshi_c1_official.FCStd
```

### 方式一：交互式控制面板宏（推荐，最稳定）
1. 在 FreeCAD 菜单栏点击 **`宏 (Macro) → 宏... (Macros...)`**，选中 **`operate_c1.FCMacro`** 并点击 **`执行 (Execute)`**。
2. 浮窗控制面板支持：
   - **转向滑块（`u = -1 ~ +1`）+ 循环演示**：实时联动立式舵机摆臂、3D 拉杆、转向节和前轮，并显示舵机角、左右轮转角、阿克曼误差与转弯半径；
   - **左右前轮主销弹簧跳动（`±4.5 mm`）**：支持独立/同步调节，实时重解 3D 球头拉杆（含 Bump Steer）并缩放压缩螺旋弹簧；
   - **后驱运转（`64:14 = 4.57:1` 齿比 + 电子差速）**：同步驱动 14T 黄铜小齿、64T 大齿、半轴与四轮滚动；
   - **视图与显示**：一键切换“出厂空套件”、显示/隐藏 `Joints` 标记、切换视角、全部复位，或一键激活原生鼠标拖拽模式。

### 方式二：原生 `Assembly` 工作台鼠标拖拽
1. 在模型树中双击 **`Boshi_C1_Assembly`**（或在控制面板点击 **`激活原生鼠标拖拽 (Assembly)`**）进入装配编辑模式。
2. 文档内含 **12 个刚体 `App::Part`**（`ChassisBody` 已固定）和 **16 个原生运动副**（1 个 Grounded、1 个舵机摆臂 Revolute、2 个主销 Revolute、4 个球头 Ball、2 个前轮 Revolute、2 个小齿轮 Revolute、2 个后轮 Revolute、2 个 `64:14` Gears 齿轮副），可直接用鼠标拖动前轮、转向节、舵机摆臂或后轮联动。
   > 注：空间闭环球铰快速拖拽时若偶发跳解，点控制面板的 **“全部复位”** 即可一键归位。

cd /home/xbhx123/项目/智能车_雾境驰援/3d-models/smartcar_c1_official
~/cad-env/bin/python params_c1.py
QT_QPA_PLATFORM=offscreen freecadcmd build_c1.py
~/cad-env/bin/python render_views.py
~/cad-env/bin/python dynamics_c1.py
```

## 核验指标

- 直行包络：`282.70 × 182.00 × 78.50 mm`；全转向扫掠：`282.70 × 201.46 × 78.50 mm`
- 实体检查：`72` 个 `Part::Feature`，`INVALID=[]`，`ZERO_VOL=[]`
- 齿轮/轮胎/拉杆 3D 干涉：全部 `0.0 mm³`（仅舵机方角与塔内窗圆角存在 `0.2484 mm³` 轻微相切）
- MuJoCo 仿真（`0.761 kg`）：`0→2 m/s` `1.44 s`；定半径左转 `u=0.7` 稳态 `R=747.0 mm`（运动学 `687.8 mm`）；闭环蛇形最大跟踪误差 `0.150 m`，最大侧倾 `0.169°`
