# 第 22 届智能车「雾境驰援」仿真工程 (`fog-rescue-sim`)

当前已完成 **视频同款赛道拓扑 (`track_v1`) + 全流程阿克曼自动驾驶演示 (`demo_autopilot`)**，全程路线顺序、3D 大雾白化、`720×540` 第一视角与「停靠倒计时 / 停靠完成」HUD 与官方 `F14` 279 帧 / `V01` / `V02` 视频对齐。

## 工程目录

```text
fog-rescue-sim/
├── backend/
│   ├── core/          # 阿克曼运动学 (vehicle.py) 与 50Hz 主循环 (engine.py，含雾场与停靠计时)
│   ├── track/         # 参数化路网采样 (outer_loop / inner_loop_u / parking_bays / side_bays) 与校验
│   ├── schema/        # 2D <-> Three.js Y-up 坐标变换与状态模型
│   ├── agents/        # DemoAutopilotAgent (7阶段视频路线)、ManualKeyboardAgent (WASD)
│   └── bridge/        # FastAPI (/api/health, /api/agents, /api/track, WS /ws/sim)
├── frontend/          # TypeScript + Vite + Three.js 3D 双视角工作台（静音、含体积雾与停靠 HUD）
├── docs/              # 视频赛道拓扑分析记录 (track_topology_analysis.md)
├── scenes/            # constraints.json 与赛道配置 track_v1.json
├── tests/             # pytest 自动化测试 (test_track_topology.py)
└── .vscode/           # IDE 启动、调试与测试任务
```

## 快速启动

```bash
uv run uvicorn backend.bridge.server:app --reload --port 8765
pnpm --dir frontend dev
```

打开 `http://127.0.0.1:5173/`：
- 默认模式为 **「视频同款自动驾驶（F14/V02 全流程）」**，点击 **「开始演示」** 即可观看小车从左上弯起步穿雾、绕行外环与 U 型内支路、前向左转入库并完成 `2.0 s` 停靠倒计时；
- 支持实时切换目标车位（`1 / 4 / 2 / 3`）、开关大雾效果、切换正交俯视或切到 `WASD` 手动试驾。

## 验证命令

```bash
uv run pytest -v
pnpm --dir frontend run typecheck && pnpm --dir frontend run build
```
