# 四轮阿克曼车模底盘（FreeCAD，包络 ≤ 300 × 300 mm）

在 Linux + FreeCAD 26.3 下完成的四轮阿克曼转向车模底盘建模与基本运动学仿真。
全部尺寸使用 **mm**，坐标系为 **+X 向前、+Y 向左、+Z 向上**，地面 z = 0。

> 说明：题目的“包络限制 30×30”按 **300 × 300 mm（30 × 30 cm）俯视投影** 处理，同时对高度也按 ≤ 300 mm 校核。

![3D 预览](outputs/model_preview.png)

## 主要结果

| 项目 | 结果 |
|:--|:--|
| 包络（直行，FreeCAD 精确包围盒） | 280.00 × 263.00 × 64.00 mm |
| 包络（全转向范围扫掠最大值） | **280.60 × 281.85 × 64.00 mm**，≤ 300 mm，**通过** |
| 包络余量 | X 每侧 9.70 mm，Y 每侧 9.08 mm，Z 236 mm |
| 轴距 / 主销中心距 / 轮心距 | 200 / 200 / 236 mm |
| 轮胎 | Ø64 × 24 mm，轮辋 6 辐孔 |
| 转向形式 | 舵机 + 小齿轮 + 齿条 + 双拉杆 + 双转向节（齿轮齿条式） |
| 最大内轮转角 | 32.00°（对应齿条行程 ±8.008 mm） |
| 满舵外轮角 / 理想阿克曼外轮角 | 20.92° / 21.04° |
| 与理想阿克曼偏差 | RMS 0.41°，最大 0.66° |
| 最小转弯半径（后轴中心） | 420.1 mm |
| 满舵前轮轴线交点 | (-96.93, 415.16) mm，相对后轴线偏 +3.07 mm |
| 运动学仿真 | 满舵左转 3 s（143.2° 圆弧）与 3 s 蛇形绕桩 |

详细推理、数据表与图表见 [`outputs/kinematics_report.md`](outputs/kinematics_report.md)。

## 模型组成

| 零件 | 说明 |
|:--|:--|
| `ChassisPlate` | 280 × 170 × 4 mm 底板，带减重孔和四角安装孔，离地间隙 22 mm |
| `FrontKingpinBracket_L/R` | 固定主销支座（与底板连接） |
| `SteeringKnuckle_L/R` | 转向节：主销套筒 + 轮毂轴 + 转向臂 + 球头销 |
| `TieRod_L/R` | 拉杆（长 58 mm，两端球头），随齿条与转向臂位姿更新 |
| `SteeringRack` | 齿条，带两个球头销，沿 Y 平移 ±8 mm |
| `RackGuide_L/R` | 齿条导向座 |
| `SteeringServo` / `ServoShaft` / `SteeringPinion` | 舵机、输出轴、小齿轮（布置参考） |
| `RearAxle` / `RearBearingBlock_L/R` | Ø6 mm 后轴 + 两个带 Ø6.4 mm 孔的轴承座 |
| `Tire_FL/FR/RL/RR`、`Rim_FL/FR/RL/RR` | 轮胎（带两条环槽）与 6 孔轮辋 |

所有零件在 `.FCStd` 中按名称独立建模、带颜色，并归入 `AckermannChassis_Assembly` 组。
所有对象在 `Chassis` 属性组中带 `Material` 标注，便于后续 3D 打印/加工选材。

## 文件结构

```
ackermann_chassis/
├── params.py                  # 全部参数 + 转向连杆运动学求解（纯标准库，三处共用）
├── build_chassis.py           # FreeCAD 建模脚本（freecadcmd/FreeCAD 均可运行）
├── kinematics_sim.py          # 转向/轨迹/包络仿真 + 图表 + 报告
├── render_preview.py          # assembly.stl -> model_preview.png（PyVista，可选）
├── animate_steering.FCMacro   # FreeCAD GUI 转向动画宏（2 个完整转向循环）
├── README.md
└── outputs/
    ├── ackermann_chassis.FCStd       # FreeCAD 原生模型
    ├── ackermann_chassis.step        # 整车 STEP（中位转向）
    ├── chassis_plate.step / .stl     # 底板单件，STL 可直接切片打印
    ├── assembly.stl                  # 整车 STL（中位）
    ├── envelope_check.json           # FreeCAD 精确扫掠包围盒数据
    ├── steering_table.csv            # 转向角/齿条位移/误差/转弯半径
    ├── steering_angles.png           # 内外轮角 vs 理想阿克曼 + 误差
    ├── trajectory.png                # 满舵转弯 & 蛇形轨迹
    ├── envelope_sweep.png            # 车轮扫掠 vs 300×300 包络 + 尺寸柱状图
    ├── steering_sweep.gif            # 转向扫掠俯视动画
    ├── steering_sweep_preview.png    # 满舵俯视静态图
    ├── model_preview.png             # 等轴测 3D 预览
    ├── summary.json                  # 全部关键指标汇总
    └── kinematics_report.md          # 中文仿真报告
```

## 在 FreeCAD 中查看与动画

1. 直接用 FreeCAD 打开 `outputs/ackermann_chassis.FCStd`。  
   文档已保存为中性转向状态，含对象配色（该文件由 GUI 模式生成，包含 `GuiDocument.xml`）。
2. 运行宏 `animate_steering.FCMacro`（已复制到当前 FreeCAD 版本的宏目录
   `~/.local/share/FreeCAD/v26-3/Macro/`，也可从项目目录加载）。  
   宏会自动切换俯视图并播放 2 个完整转向循环（约 6 s），状态栏实时显示
   `u / 齿条位移 / 内轮角 / 外轮角`，结束后回到中位。

> 如果重新以无头模式构建 `.FCStd`，FreeCAD 不会写入 GUI 配色信息；打开后运行一次动画宏即可自动重新上色。

## 复现命令

```bash
cd "/home/xbhx123/项目/智能车_雾境驰援/3d-models/ackermann_chassis"

# 1) 生成 FreeCAD 模型 + STEP/STL + 包络扫掠校核（无头）
QT_QPA_PLATFORM=offscreen freecadcmd build_chassis.py

# 2) 运动学仿真、图表、GIF、报告
~/cad-env/bin/python kinematics_sim.py

# 3) 可选：3D 预览图
~/cad-env/bin/python render_preview.py
```

## 运动学实现要点

- 齿条横向位移 `s` 为输入；左右转向节各自满足拉杆定长约束  
  `|P(s) − B(θ)| = L_tie`，`P` 为齿条球头，`B` 为转向臂球头。
- 求解采用从 `θ = 0` 向外扫描的首个符号变化区间 + 二分法，保证选到物理分支
  （机构在极限附近还存在一个折叠解，已避免）。
- 参数 `ARM_DX=20, ARM_DY=12, RACK_BACK=20, RACK_HALF=30` 是围绕阿克曼误差优化后选定的圆整值。
- 理想阿克曼关系：`cot(δ_outer) = cot(δ_inner) + T_k / L`。
- 路径仿真用等效自行车模型：`R = T_k/2 + L/tan(δ_inner)`，`δ_eq = atan(L/R)`，
  `ψ̇ = v·tan(δ_eq)/L`，恒速 350 mm/s、步长 5 ms 积分。
- 包络校核不是解析估算，而是用 FreeCAD 对所有零件在每个转向状态（u 从 -1 到 1 共 41 个状态）
  的实际三维几何求全局 `BoundBox` 并取并集。

## FreeCAD MCP（交互式工具）

已安装社区 MCP 服务 [neka-nat/freecad-mcp](https://github.com/neka-nat/freecad-mcp) 作为交互式辅助工具：

| 项目 | 位置 / 值 |
|:--|:--|
| 仓库 / addon 源码 | `~/freecad-mcp` |
| FreeCAD 插件 | `~/.local/share/FreeCAD/v26-3/Mod/FreeCADMCP` |
| 插件设置 | `~/.local/share/FreeCAD/v26-3/freecad_mcp_settings.json`（`auto_start_rpc: true`，仅监听 `127.0.0.1:9875`，无远程连接） |
| OpenCode MCP 配置 | 全局 `~/.config/opencode/opencode.json` → `mcp.servers.freecad`（`/usr/bin/uvx freecad-mcp`） |
| 可用工具 | `tools.freecad.*`：`execute_code`、`get_view`、`create_object`、`edit_object`、`get_objects`、`execute_code_headless`、`run_fem_analysis` 等 |

使用约定：

- **MCP 更直接的场景**：在已打开的 FreeCAD GUI 里实时改模型、读取当前文档、用 `get_view` 截取 3D 视口做外观/配色检查、设置选中边面等交互操作。
- **脚本更可靠的场景**：批量/可复现的建模、STEP/STL 导出、包络扫掠校核、运动学数值仿真与报告生成，仍以 `build_chassis.py`、`kinematics_sim.py` 为准。
- MCP 依赖一个加载了 FreeCADMCP 插件的 FreeCAD GUI 进程（启动后自动在 9875 端口开启 RPC）。关闭该窗口后 RPC 会停止；重新打开 FreeCAD 即会自动恢复，无需重启 OpenCode。
- 默认 trusted 模式允许 `execute_code` 在 FreeCAD 内执行 Python，服务只绑定本机回环地址；不要将其暴露到公网。

## 已知简化（与真实 SolidWorks/动力学仿真的差距）

- 这是**纯运动学**模型：没有轮胎侧偏、悬架、质量/惯量、摩擦、碰撞检测或柔性体。
- 转向节绕主销的约束、拉杆两端球头按理想点约束建模；未做空间干涉/间隙公差分析。
- 不含动力总成、传动、电池与车身外壳；底板与支座按简化实体建模。
- 下一步可把 `.FCStd`/`assembly.stl` 导出为 URDF 或 MJCF，在 MuJoCo / Genesis 中加质量和接触做动力学仿真；
  或对底板/支架在 CalculiX 中做静力与模态校核。
