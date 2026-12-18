# 第 22 届智能车「雾境驰援」3D 双视角仿真工程 (`fog-rescue-sim`)

基于第 22 届「雾境驰援」比赛任务细则（`2026-12-17`）与第 21 届模型组 `X-Verse AR Engine 1.0.8` / 视觉组 `SmartCar_VR` 协议结构构建的本地 3D 双视角仿真与算法开发平台。

## 核心特点

- **规则与边界严格对齐**：
  - 室内蓝底内沿 `3.20 × 2.40 m` + `0.05 m` 黄带（外包 `3.30 × 2.50 m`）；
  - 自制四轮阿克曼车体 `0.28 × 0.22 m`（满足 `≤ 0.30 m` 最小覆盖矩形与 `≤ 0.15 m` 高度约束）；
  - 物理与视觉严格隔离：雾区实体圆柱（`Layer 1`）仅出现在裁判 3D 全局视角与 ToF 测距射线中，**绝不渲染到车端手机双 `720×540` 逻辑视口（`Layer 0`）**，也不通过 `ObservationPacket` 向控制算法泄露真值；
  - 可驶过地形（3 处矮丘 + 1 块网格）产生 IMU 振动读数但不判碰撞；
  - 兼容 `X-Verse` `PingPong` 动态行人、`appearLaps` 物体、`UDP 9000` 外部定位接口与可调显示延迟（`display_delay_ms`）；
  - 第 22 届正式计分未发布，所有接口返回 `official_score = null`，仅记录带双时钟（`referee_time_s` vs `display_time_s`）的事实事件流；同时内置第 21 届 2 月/V3.0 计分器与 6 月现场状态机作回归基线。

## 目录结构

```text
fog-rescue-sim/
├── backend/
│   ├── core/          # 阿克曼运动学、ToF/IMU、雾场、可驶过地形、X-Verse 动态物体与主循环
│   ├── schema/        # 2D <-> Three.js Y-up 坐标转换、防泄露 ObservationPacket 与 FrameState
│   ├── vision_sim/    # 延迟显示队列与 720x540 双逻辑视口 / 拍屏退化参数
│   ├── referee/       # 双时钟事实事件总线、22届空计分器与 21届历史裁判/状态机回归
│   ├── agents/        # 算法插件 SDK (BaseAgent)、纯视觉基线、融合避障、手动 WASD
│   └── bridge/        # FastAPI REST + 30Hz WebSocket 推送 + UDP 9000 定位适配器
├── frontend/          # TypeScript + Vite + Three.js 3D 双视角工作台（静音）
├── scenes/            # constraints.json、22_fog_lab.json/csv、21_oval.json/csv
├── tests/             # pytest 端到端回归测试
└── .vscode/           # IDE 启动、调试与测试配置
```

## 快速启动（IDE 或终端）

1. **安装依赖**（首次）：
   ```bash
   uv sync
   cd frontend && pnpm install --config.strict-dep-builds=false && cd ..
   ```
2. **启动后端**（端口 `8765`）：
   ```bash
   uv run uvicorn backend.bridge.server:app --reload --port 8765
   ```
3. **启动 3D 前端**（端口 `5173`，自动代理 `/api` 与 `/ws` 到 `8765`）：
   ```bash
   pnpm --dir frontend dev
   ```
   也可在 VS Code / IDE 中直接按 `Ctrl+Shift+B` 或运行 `.vscode/tasks.json` 中的前后端任务。

## 编写自定义算法插件

在 `backend/agents/` 下新建文件并继承 `BaseAgent`，用 `@register_agent` 注册即可在前端下拉框直接选中调试：

```python
from backend.agents.base import BaseAgent, register_agent
from backend.schema.models import ControlCommand, ObservationPacket

@register_agent
class MyFogAgent(BaseAgent):
    agent_id = "my_fog_agent"
    display_name = "我的融合算法"

    def step(self, obs: ObservationPacket, dt: float) -> ControlCommand:
        # 仅可访问 obs.display_time_s, obs.visual_*, obs.tof_readings, obs.imu_odom
        return ControlCommand(target_v_mps=0.4, target_steer_rad=0.0, ctrl_state="CUSTOM")
```

并在 `backend/agents/__init__.py` 中导入该类。

## 运行测试与构建

```bash
uv run pytest -v
pnpm --dir frontend run typecheck && pnpm --dir frontend run build
```
