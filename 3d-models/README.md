# 智能车 3D 模型与动力学仿真

本目录集中存放「雾境驰援」智能车相关车模的 FreeCAD 建模与 MuJoCo/运动学仿真工程，均保留源码、输出模型（`FCStd` / `STEP` / `STL`）、图表与设计报告。

| 目录 | 主题 | 说明 |
|:--|:--|:--|
| `ackermann_chassis/` | 四轮阿克曼底盘 v1 | 300×300 mm 包络内的基础底盘、齿轮齿条转向与运动学验证 |
| `ackermann_chassis_v2/` | v2 | 双无刷后驱 + 双叉臂减震 + 居中负压风扇 |
| `ackermann_chassis_v3/` | v3 | v2 迭代 |
| `ackermann_chassis_v4/` | v4 | v3 迭代 |
| `ackermann_chassis_v5/` | v5 | 薄风扇 + 竖立屏幕 + 两端双核心板布局 |
| `ackermann_chassis_v6/` | v6 | 全部机械结构落实 + 真实转向舵机传动 |
| `smartcar_c1_official/` | 博思威龙 C1 官方重建 | 按官方规格纠错重建的高细节 FreeCAD 装配体与动力学仿真 |
| [`c1_dual_2k0300/`](c1_dual_2k0300/README.md) | 雾境驰援 C1 R1 | C1 衍生自制底板、双逐飞 LS2K0300、竖屏拍摄、测距及定位板；含载板 DXF 与净空校核 |
| [`c1_dual_2k0300_r2/`](c1_dual_2k0300_r2/README.md) | 雾境驰援 C1 R2 | 复用 C1 孔槽、标准长度铜柱、前后 PCB 直接安装；含紧固件清单、1:1 试装纸样和打印件 |
| `smartcar_c_ackermann/` | C 车模公开参数重建 | 四轮阿克曼 C 车模工程重建、MuJoCo 仿真与报告 |

每个子目录的 `README.md` 含建模说明、设计指标与复现命令；`outputs/` 下为生成的模型、图表与报告。
