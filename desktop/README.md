# fog-rescue-desktop

Rust 原生工作台：`eframe/egui` + `wgpu`，启动时拉起仓库内的 Python 仿真后端作为 sidecar。
界面不使用 WebView、HTML 或 JavaScript；与后端通过回环 HTTP + WebSocket 通信。

## 运行

```bash
uv sync                                      # 后端依赖（仓库根目录）
cargo run --manifest-path desktop/Cargo.toml
```

- 默认使用仓库 `.venv/bin/python` 启动 `backend.bridge.server:app`（随机端口 + 随机 `FOG_API_TOKEN`）。
- 设置 `FOG_BACKEND_URL`（以及可选的 `FOG_API_TOKEN`）可改为连接已经运行的后端。
- 后端 stdout/stderr 写入 `~/.local/share/fog-rescue-desktop/backend.log`。
- 中文字体会在启动时从系统字体中加载（Source Han Sans / Noto CJK / WQY），不随仓库分发字体文件。

## 无窗口渲染检查

不需要打开界面即可用真实 wgpu 管线渲染固定场景并导出 JPEG，适合检查视觉改动或回归：

```bash
cargo run --manifest-path desktop/Cargo.toml --example render_smoke -- /tmp/fog-render start
# 场景参数：start（默认）| fog（雾区）| signs（北侧回望标牌）| top（正交俯视）
# 输出：/tmp/fog-render/render_global.jpg、render_fpv.jpg
```

测试场景来自 `desktop/tests/fixtures/track_v1_payload.json`（由后端 `SimulationEngine` 导出的完整赛道负载）。

## 结构

```text
src/
├── main.rs          eframe 窗口入口（wgpu 后端）
├── app.rs           工作台 UI：双视口、相机/图层控制、快捷键、遥测波形、时序任务、日志控制台
├── ui/              自定义弹窗（节点登记/编辑向导、FRS-1 自定义时序编辑器、物理与 HIL 设置）
├── api.rs           后端 sidecar 生命周期；异步 HTTP / WebSocket 任务；后台线程 FPV JPEG 编码上传
├── frs1.rs          纯 Rust FRS-1 提示板编码、校验与 21×21 矩阵实时预览
├── probe.rs         项目文件夹自动探测（CMake/Python）与占位符命令预览
├── prefs.rs         界面布局、图层与选中节点偏好持久化（ui_state.json）
├── widgets.rs       自绘 egui 组件（21×21 提示板、15 束 ToF 极坐标雷达、实时波形图）
├── types.rs         与 Python 后端对齐的 serde 数据契约
├── render/
│   ├── mod.rs       与 egui 共享 wgpu device 的离屏渲染器（支持增量刷新、多相机模式与 staging 复用）
│   ├── scene.rs     从 /api/track 构建静态场景、动态物体、功能区/停止框与 OBB 轮廓
│   ├── atlas.rs     程序化纹理图集（车位编号、警示牌、FRS-1 提示板、颠簸网格）
│   └── shader.wgsl  光照 + PCF 阴影 + 纹理采样 + FPV 指数雾
└── ...
```

## 数据流

1. 启动 sidecar → `GET /api/track`、`GET /api/projects/catalog`。
2. `/ws/sim` 持续推送 `VehicleStateFrame`；界面只保留最新帧。
3. wgpu 渲染全局视角与 FPV 到离屏纹理，注册为 egui 原生纹理显示。
4. 项目节点运行或启用外部代理时，每 50 ms 从 FPV 纹理读回像素、编码 JPEG，通过 `/ws/fpv_in` 送给后端虚拟 A 板相机。
5. 项目节点的构建、运行、日志和双端进程由 Python 后端 `backend/orchestrator` 管理；Rust 端只发起请求和轮询日志。

## 当前渲染范围

已覆盖：蓝色场地与黄边、道路（白色路面 + 黑色边框）、停车位/侧车位、带杆箭头、雾门、起终点棋盘格、出发区填充与边界、斑马线、计划路线预览（蓝色半透明线）、实时绿色车辆轨迹、15 束 ToF 雷达射线（随距离红/橙/青变色，仅全局视角）、雾区 6 层半透明雾帘 + 7 片纵向雾切片（柔和边缘渐变，全局与 FPV 均渲染，可随「大雾」开关隐藏）、1/4/2/3 车位编号牌、A B 侧车位牌、黄色警示牌（注意行人/注意颠簸，FPV 中面向相机 billboard）、二维码占位牌、红牌、雾区障碍柱、白色搓衣板/华夫格颠簸垫（7 mm 立体垫块 + 顶面贴图）、绿色车体/轮子/相机桅杆/IR 板与 LED、行人、全局轨道相机/正交俯视、FPV 透视相机（不含车体，与旧前端 LAYER_WORLD 分层一致）、FPV 指数雾与白化叠加、停靠 HUD；光照按旧前端的半球光 + 主方向光 + 补光重建，主方向光带 1024² PCF 软阴影；标牌朝向按东/北/西/南规则放置。

尚未对齐：车体/材质高光的二次调色、半透明雾帘按距离排序，以及更细的阴影/贴图观感。视觉对齐的剩余工作可以在无窗口渲染检查的帮助下逐项推进；协议和界面架构不受影响。
