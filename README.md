# 第 22 届智能车「雾境驰援」仿真工程 (`fog-rescue-sim`)

[![License: MITNC-1.1](https://img.shields.io/badge/License-MITNC--1.1-red.svg)](LICENSE)

面向「**Linux + 深度学习算法端** ↔ **RTOS + 纯 C 控制端**」双节点架构的 3D 双视角仿真、算法验证与文件夹工程工作台。

- **桌面前端**：`desktop/` —— Rust 原生工作台（`eframe/egui` + `wgpu`），不再依赖浏览器/WebView。
- **仿真后端**：`backend/` —— Python 物理引擎、赛道、UDP/TCP/相机桥接，以及控制端/算法端节点的构建与会话编排。
- **车模资产与动力学**：默认集成**博思威龙 C1 (BoshiweiLong C1)** 官方重建 CAD 模型（12 刚体可动装配体，`282.7 × 182.0 × 78.5 mm`）与原厂物理参数（轴距 `200 mm`、轮距 `155 mm`、主销距 `127 mm`、偏距 `14 mm`、Ø64×27 mm 轮胎、整备质量 `0.76 kg`、双 RS-380 7.2V + `64T:14T` 外露齿轮、S-U400 舵机 + 3D 摆臂阿克曼连杆、内轮最大 `28.0°` / 等效中心 `23.79°`、`R_min = 0.4536 m`、`μ_track = 0.90`）。可通过 `~/cad-env/bin/python tools/import_boshi_c1_model.py` 从源 CAD 重新导出 `desktop/assets/boshi_c1.bin` 与 `frontend/public/models/boshi_c1.glb`。
- **可执行节点**：`embedded/` —— 内置 `ctrl_rtos` 控制节点（C/CMake）与内置视觉算法节点（Python）。
- **旧 Web 前端**：`frontend/` —— 保留作视觉回归对照，不再是主界面。
- **调研资料**：`docs/research/` —— 赛题调研笔记、约束快照、场景样例、仿真内核、离线回放查看器与 PDF 报告（X-Verse/X-Guardian 仅有角色与截图级线索，尚未取得可核验协议）。

## 快速开始

```bash
uv sync
cargo run --manifest-path desktop/Cargo.toml
```

桌面程序会自动拉起 Python 后端（随机本地端口 + 随机 `FOG_API_TOKEN`），后端日志写入 `~/.local/share/fog-rescue-desktop/backend.log`。

首次使用「内置 ctrl_rtos」需要已有的或重新构建的 `embedded/ctrl_rtos/build/ctrl_rtos_sim`；在工作台左侧点击该节点的「构建」即可通过 CMake 构建到应用缓存目录，不改动源码目录。

### 验证命令

```bash
uv run pytest -v
cargo check --manifest-path desktop/Cargo.toml --all-targets
cargo test --manifest-path desktop/Cargo.toml
# 无窗口渲染检查（不弹出界面）：输出全局/FPV JPEG 到指定目录
cargo run --manifest-path desktop/Cargo.toml --example render_smoke -- /tmp/fog-render start
```

## 工作台功能

- 双视口：全局 3D（轨道相机/正交俯视）与 720×540 FPV；FPV 支持指数雾、白化叠加和停靠 HUD。
- 代理模式：自动驾驶演示、WASD 手动、内置视觉 v1，以及「项目节点」双端会话。
- 项目节点：**控制端和算法端可分别选择**内置节点或登记的源码文件夹；一个文件夹登记为控制节点或算法节点，另一端继续用内置节点。
- 构建：CMake 配置/构建在应用缓存目录进行，stdout/stderr 实时回传；支持取消任务。
- 会话：每次运行动态分配 sim UDP、TCP 链路和相机端口，真实子进程运行，收集双端日志并检测提前退出。
- FPV 上传：Rust 端 wgpu 离屏 FPV 纹理 → 异步读回 → JPEG → 后端虚拟 A 板相机。

## 文件夹节点契约

配置保存在应用数据目录（`~/.local/share/fog-rescue-sim/nodes.json`），不写入用户源码目录。字段：

| 字段 | 说明 |
|---|---|
| `role` | `control`（UDP 物理总线 + TCP 链路监听）或 `algorithm`（链路客户端 + 虚拟相机） |
| `folder` | 源码文件夹绝对路径 |
| `build.kind` | `cmake` 或 `none` |
| `build.source_dir/target/artifact/args` | 相对文件夹的 CMake 源码目录、目标名、产物相对构建目录路径、额外参数 |
| `run.program/args/cwd/env` | 按 argv 数组执行（不经过 shell）；`cwd` 默认 `.`（相对所选文件夹） |

启动占位符：`{sim_host}`、`{sim_udp_port}`、`{link_port}`、`{link_url}`、`{link_listen_url}`、`{camera_port}`、`{camera_url}`、`{folder}`、`{artifact}`、`{python}`。

控制端和算法端仍使用现有协议：

- 控制节点监听 `--link tcp://127.0.0.1:{link}` 并连接 sim UDP `{sim_udp_port}`；
- 算法节点连接 `{link_url}`，相机取流 `{camera_url}`（`a-tcp://127.0.0.1:{camera_port}`）。

新增编排与调试接口（`FOG_API_TOKEN` 存在时，编排与任务接口要求 `X-Fog-Token` 请求头）：

```text
GET    /api/projects/catalog
POST   /api/projects
PUT    /api/projects/{id}
DELETE /api/projects/{id}
POST   /api/projects/{id}/build
GET    /api/builds/{job_id}?since=N
POST   /api/builds/{job_id}/cancel
POST   /api/session/run     {"control": "...", "algorithm": "..."}
POST   /api/session/stop
GET    /api/session/run?since=N
GET    /api/task/current
GET    /api/task/presets
POST   /api/task/preset     {"preset": "..."}
POST   /api/task/custom     {"board_id": 122, "park_mode": "forward", "steps": [...], "save_name": "..."}
DELETE /api/task/presets/{name}
GET    /api/scenario
POST   /api/scenario        {"fog_seed_lock": 123, "bay_seed_lock": 456, "fog_obs_static": true, "time_scale": 1.0, "apply_reset": true}
POST   /api/physics/reset
```

原有 `/api/health`、`/api/agents`、`/api/track`、`/api/physics`、`/ws/sim`、`/ws/fpv_in` 等接口保持兼容。

## 目录

```text
desktop/                   Rust 原生桌面工作台（egui + wgpu）
backend/core/              阿克曼车辆物理与 50Hz 仿真主循环
backend/track/             参数化路网采样与校验
backend/bridge/            FastAPI、WebSocket、UDP HIL 总线、虚拟 A 板相机
backend/orchestrator/      文件夹节点登记、CMake 构建任务、双端运行会话与 API
embedded/ctrl_rtos/        纯 C11 控制节点（SIM/MCU 端口）
embedded/algo_linux/       Linux 视觉/规划算法节点
scenes/                    constraints.json 与 track_v1.json
recordings/                演示录像（demo_bay4 / vision_v2）
tests/                     pytest 自动化测试（含节点编排集成测试）
tools/                     模型导入、FPV 对照、视觉评估与录像工具
docs/                      赛道拓扑分析；docs/research/ 为调研资料与报告；docs/references/ 为赛题规则与硬件参考文档
3d-models/                 智能车车模 FreeCAD 工程与动力学仿真（底盘 v1–v6、博思威龙 C1、C 车模）
frontend/                  旧 TypeScript + Three.js 工作台（仅作视觉对照）
```

## X-Verse / X-Guardian 说明

第 21 届模型组 X-Verse（展示/计时/排名）与 X-Guardian（车端）没有随参考文件夹提供客户端、协议或真实场景包。当前实现不声称与 X-Verse 1.0.8 互通；Rust 渲染器和双节点协议均不依赖任何 X-Verse 内部格式。后续如取得真实 ZIP（`models/` + `objects.json`）或通信样本，应在后端/Rust 客户端之外增加独立适配器完成字段级兼容。

## FPV 感知对照回归（旧 Web vs Rust）

`tools/compare_fpv.py` 会驱动旧 Web 前端在选定步数暂停并截取 FPV 画布，同时记录 `VehicleStateFrame`，再用 `desktop/examples/render_frames.rs` 以同一帧离线渲染 Rust FPV，合成相同的雾层后逐帧对比 `VisionPerception` 输出（车道、雾、行人、标牌、岔路口）。

旧前端、后端和 Chromium 调试实例运行时：

```bash
PYTHONPATH=. uv run python tools/compare_fpv.py --out /tmp/fpv_compare --steps 0,80,160,240,320,420,520,650,800,950,1100,1250
```

产物：`web_*.jpg`、`rust_*.jpg`、`perception_diff.json`。最近一次采样的 12 帧中，离散决策（`lane_valid` / `in_fog` / `ped_detected` / `crosswalk` / `red` / `bay_sign_right` / `left_open` / `right_open` / `label`）已全部一致。

## 时序提示板与随机移动雾障

- `backend/tasks/`：FRS-1 时序任务（`wait` → `side_stop` → `final_bay`），含 `park_mode`（`forward` 正向入库 / `reverse` 倒车入库）、21×21 矩阵与独立账本；接口 `/api/task/current`、`/api/task/preset`、`/api/task/presets`。
- Rust 工作台右侧「时序任务」面板显示入库方向、步骤状态和违规；提示板矩阵会烘焙进纹理图集并显示在二维码牌位置。
- 雾中障碍：除 `demo_autopilot` 静态参考演示外，每次 `reset()` 都会生成新的随机种子，两个雾区圆柱在各自安全范围内随机初始位置、随机方向和速度并持续反弹移动；碰撞和 ToF 均使用实时位置，状态帧附带 `fog_seed` 与 `fog_obstacles`。设置 `FOG_OBS_SEED=<int>` 可复现固定回合，设置 `FOG_OBS_STATIC=1` 可冻结障碍。

### 时序任务执行现状

- 底直道检测到提示板后，规划器读取 `board_id / park_mode / steps`，覆盖最终车位，并按 `WAIT` 在提示板停止框（`x 0.62–0.96, y 0.05–0.36`）停稳计时；停框距离 `4.77 m` 使 v2 停稳点稳定在 `x≈0.81–0.84, y≈0.17–0.18`；
- 提示板解码使用三分区定位图案的仿射采样 + CRC-8 校验，扫描在 `OUTER_LOOP_POST_FOG` 状态开启；
- `SIDE_STOP` 已接入规划器：A/B 侧按竖直支路偏航角触发（A `-391°`、B `-377°`），右转入位 66° 后驻停 0.8 s，再倒车沿原弧退出并直线回正（A 0.20 m / B 0.32 m）回到内支路；
- `reverse` 倒车入库已接入：进入 `TURN_INTO_BAY` 后负速度 + 最大左舵沿 R≈0.28 m 弧倒车，偏航角转至 `start_yaw - 85°` 后驻停；
- 账本按车辆真实位置/速度/停靠状态独立推进，`SIDE_STOP(A/B)` 与 `reverse` 模式均已纳入完成/违规判定。

### 视觉 v2 实跑记录

- 修复图集文本基线（`baseline = center_y + (ascent+descent)/2`），车位牌数字不再顶部截断；
- v2 数字识别：按红条分量重建牌面宽度，只在红条上方的牌面内做多尺度裁剪/模板匹配（避免把红色条纹混入暗色数字掩码），并优先选择最近的高置信度可读车名牌（`score >= 0.90` 可单帧确认，或连续 2 帧确认）；
- v2 数字槽位绑定：在左转进入停车走廊阶段（竖直支路 `yaw >= -340°`）即开始识别，使最东侧车名牌在从右边缘裁出前被读到；首次确认顺序严格对应东→西物理槽位（槽位 3→0），按顺序映射走廊转弯距离 `(0.055, 0.290, 0.555, 0.805) m`，`reverse` 追加 `0.60 m` 偏移；
- 最终代码随机回归（每预设 3 轮，随机牌阵 + 随机移动雾障，`algo_v2_vision`）：
  - `wait_final_forward`：3/3 通过（`wait → final_bay4`），代表结果 x≈0.99–1.05（本轮 4 号牌槽位），`ledger.done=True, violations=[]`；
  - `wait_final_reverse`：3/3 通过（倒车入 `final_bay4`），代表结果 x≈1.55–1.58 槽位3 / x≈1.09 槽位1，`ledger.done=True, violations=[]`；
  - `wait_sideB_forward`：3/3 通过（`wait → side_stop B → final_bay2`），代表结果 x≈0.99–1.22 对应 2 号牌槽位，`ledger.done=True, violations=[]`；
  - `wait_sideA_reverse`：3/3 通过（`wait → side_stop A → final_bay1(reverse)`），代表结果 x≈1.31 槽位2 / x≈1.50–1.51 槽位3，`ledger.done=True, violations=[]`；
- 回归校验：Python `42 passed`，Rust `6 passed`，`cargo check --all-targets` 无警告。

## 许可证

本项目采用 [MIT + No Capture License (MITNC-1.1)](LICENSE)（source-available，非 OSI 开源）。

- SPDX: `LicenseRef-MITNC-1.1`
- 除 LICENSE 中定义的 Excluded Party 外，任何人可自由使用、复制、修改、分发和商用。
- 第三方代码、素材和依赖保留其各自原有的许可与版权。
