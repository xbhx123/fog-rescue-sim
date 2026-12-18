# 第 22 届智能车「雾境驰援」仿真工程 (`fog-rescue-sim`)

当前处于 **第一阶段：基座精简与视频对照赛道拓扑建模 (`track_v1`)**。已清理早期过早引入的传感器/裁判/延迟耦合代码，保留干净的 FastAPI + Three.js 3D 工作台基座，并依据官网演示视频 `V01` / `V02` / `V04`、`F14` 动图与 `A05`（`3.20 × 2.40 m`）完成赛道拓扑建模。

## 拓扑设计依据与目录

详细分析见 [docs/track_topology_analysis.md](docs/track_topology_analysis.md)。

```text
fog-rescue-sim/
├── backend/
│   ├── core/          # 阿克曼运动学 (vehicle.py) 与极简 50Hz 主循环 (engine.py)
│   ├── track/         # 参数化路网采样 (rounded_loop / polyline_branch / parking_bays) 与几何校验
│   ├── schema/        # 2D <-> Three.js Y-up 坐标变换与精简状态模型
│   ├── agents/        # BaseAgent 注册表与手动试驾 (ManualKeyboardAgent)
│   └── bridge/        # FastAPI (/api/health, /api/track, /api/sim/reset, WS /ws/sim)
├── frontend/          # TypeScript + Vite + Three.js 赛道建模与第一视角对照工作台（静音）
├── docs/              # 视频赛道拓扑分析记录
├── scenes/            # constraints.json 与声明式赛道配置 track_v1.json
├── tests/             # pytest 聚焦测试 (test_track_topology.py)
└── .vscode/           # IDE 启动、调试与测试任务
```

## 快速启动

```bash
# 1. 启动后端 (8765)
uv run uvicorn backend.bridge.server:app --reload --port 8765

# 2. 启动前端 (5173)
pnpm --dir frontend dev
```

打开 `http://localhost:5173` 后：
- 左栏支持 **3D 自由视角 / 正交俯视（对照 `V04`）** 一键切换，及功能区参照框、中心线、`0.5 m` 网格开关；
- 右栏为 **`720×540` 第一视角**，配有视角高度、FOV、俯仰角滑块与传送点下拉框，支持 `WASD`/方向键试驾对照 `V01`/`V02`。

## 验证命令

```bash
uv run pytest -v
pnpm --dir frontend run typecheck && pnpm --dir frontend run build
```
