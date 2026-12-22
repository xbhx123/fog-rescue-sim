# 双节点同构仿真架构（SIL / HIL）

面向「**Linux + 深度学习（算法端）** ↔ **RTOS + 纯 C（控制端）**」分离架构，做到**核心源码在仿真与实车之间 100% 一致**、且不绑定具体 RTOS / MCU / 深度学习框架。

## 1. 架构与数据流

```text
algo_linux/ (Linux + Python/C++ + DL)
  ├── hal_cam.py    : 仿真 HTTP/虚拟A板相机 ↔ 实车 V4L2/拍屏相机
  ├── hal_link.py   : TCP 或 POSIX 串口/socat 虚拟串口（无 pyserial 依赖）
  ├── perception.py : Baseline / PyTorch / ONNX / NCNN 可插拔推理后端
  └── planner.py    : 零真值任务规划（仅用感知结果 + 控制端上报传感）
            ▲  二进制协议 [0xAA 0x55 type len seq payload crc16]
            │  CMD   (0x10, 12B): target_v_mps, target_steer_rad, flags, fps
            │  TELEM (0x20, 92B): tick_ms, wheel_v, steer, imu(gyro/pitch/roll/az), tof[15], flags
            ▼
ctrl_rtos/ (纯 C11，核心零 #ifdef)
  ├── src/core/proto.c     : CRC16-CCITT 与流式防粘包/坏包解析器
  ├── src/core/ctrl_core.c : 100 Hz 限幅斜率、500 ms 看门狗急停、ToF 近距刹停、50 Hz 遥测打包
  ├── include/osal.h       : RTOS 抽象层 (ports/osal_posix.c ↔ ports/osal_freertos_stub.c)
  └── include/bsp.h        : 硬件抽象层   (ports/bsp_sim_udp.c ↔ ports/bsp_mcu_stub.c)
            ▲  UDP 物理总线 127.0.0.1:9001 (98B Sensor ↔ 24B Actuator, CRC16)
            ▼
fog-rescue-sim (FastAPI + Three.js, external_hil 模式)
  ├── 向控制端输出物理传感：wheel_v, steer, IMU 抖动, 15 束 ToF（无真值位姿）
  ├── 虚拟 A 板相机端口：TCP 127.0.0.1:9200（FRCA + JPEG + CRC16）
  └── 兼容旧算法端 FPV 接口：/ws/fpv_out 与 /api/fpv/latest.jpg（支持可配延迟缓冲）
```

## 2. 编译 RTOS+C 控制节点（SIL）

```bash
cmake -S embedded/ctrl_rtos -B embedded/ctrl_rtos/build -DTARGET_PORT=SIM
cmake --build embedded/ctrl_rtos/build
```

## 2.1 龙芯 2K0300 工具链适配

工程提供了可配置的 LoongArch CMake toolchain：

```text
embedded/ctrl_rtos/cmake/loongson-2k0300.cmake
```

它支持 `loongarch64-linux-gnu-gcc` 和 `loongarch64-newlib-elf-gcc`
两类工具链。使用实际 SDK 时指定工具链目录和前缀：

```bash
cmake -S embedded/ctrl_rtos -B /tmp/fog-rescue-2k0300 \
  -DCMAKE_TOOLCHAIN_FILE=embedded/ctrl_rtos/cmake/loongson-2k0300.cmake \
  -DLOONGARCH_TOOLCHAIN_ROOT=/opt/loongarch64-linux-gnu-gcc13.3 \
  -DLOONGARCH_TRIPLE=loongarch64-linux-gnu \
  -DTARGET_PORT=MCU \
  -DMCU_OSAL=BAREMETAL
cmake --build /tmp/fog-rescue-2k0300
```

当前 `MCU` target 默认生成 `libctrl_mcu_port.a` 和一个编译检查用的
`ctrl_mcu_app` object target。它不会假设某个厂商 BSP、启动文件或链接脚本。
接入 SDK 时可注入：

```bash
-DMCU_BSP_SOURCES="/path/to/bsp.c;/path/to/drivers.c" \
-DMCU_EXTRA_INCLUDE_DIRS="/path/to/sdk/include;/path/to/freertos/include" \
-DMCU_OSAL=FREERTOS
```

如果 SDK 已经提供启动文件和 linker script，再开启完整 ELF 链接：

```bash
-DMCU_BUILD_ELF=ON \
-DMCU_STARTUP_SOURCES="/path/to/startup.S" \
-DMCU_LINKER_SCRIPT=/path/to/board.ld
```

`LOONGARCH_ARCH_FLAGS` 可用于显式传入 SDK 要求的 `-march`/`-mabi`
组合，避免工程替 SDK 擅自决定 ABI。

## 3. 本机一键三端联调（SIL）

1. 启动仿真器后端与前端（分别在两个终端），并在前端顶栏模式切换为 **「外部联调」** 后点击 **「开始」**。
2. 启动 C 控制节点（默认连 UDP `127.0.0.1:9001`，并监听算法端 TCP `127.0.0.1:9100`）：
   ```bash
   ./embedded/ctrl_rtos/build/ctrl_rtos_sim --sim-host 127.0.0.1 --sim-port 9001 --link tcp://127.0.0.1:9100
   ```
3. 启动 Linux 算法节点：
   ```bash
    PYTHONPATH=. uv run python -m embedded.algo_linux.runner --link tcp://127.0.0.1:9100 --sim-http http://127.0.0.1:8765
    ```

    当 B 板程序通过 A 板相机接口取图时，使用：

    ```bash
    PYTHONPATH=. uv run python -m embedded.algo_linux.runner \
      --link tcp://127.0.0.1:9100 \
      --camera a-tcp://127.0.0.1:9200
    ```

    `9200` 是虚拟 A 板的相机流端口。前端上传的 FPV JPEG 会先进入仿真器的
    虚拟 A 板相机端点，再由该端点转发给 B 板程序。

### 无前端 B 板在环回放

后端可以直接用录制视频作为虚拟 A 板摄像头输入，并在收到第一个 A 板执行器
包后自动开始仿真：

```bash
FPV_REPLAY_PATH=recordings/fog_rescue_demo_bay4.mp4 \
SIM_AUTOSTART=1 \
A_INPUT_LOG_DIR=/tmp/fog-rescue-runs/run_001 \
uv run uvicorn backend.bridge.server:app --port 8765
```

然后启动 A 板仿真控制节点和 B 板程序：

```bash
./embedded/ctrl_rtos/build/ctrl_rtos_sim \
  --sim-host 127.0.0.1 --sim-port 9001 \
  --link tcp://127.0.0.1:9100

PYTHONPATH=. uv run python -m embedded.algo_linux.runner \
  --link tcp://127.0.0.1:9100 \
  --camera a-tcp://127.0.0.1:9200 \
  --duration-s 30
```

默认回放滤镜针对当前 `fog_rescue_demo_bay4.mp4` 的 FPV 视口。
其他视频可以通过 `FPV_REPLAY_FILTER` 指定 ffmpeg 视频滤镜。

设置 `A_INPUT_LOG_DIR` 后，仿真器会记录送入 A/B 边界的数据：

```text
run_001/
├── manifest.json
├── events.ndjson
└── camera/*.jpg
```

`events.ndjson` 包含传感器、执行器和摄像头事件，可作为后续 B 板版本
交叉验证与回放工具的输入。

### 将 A 板日志直接回放给 B 板

```bash
PYTHONPATH=. uv run python -m backend.bridge.replay_a \
  --log /tmp/fog-rescue-runs/run_001 \
  --link-port 9100 \
  --camera-port 9200
```

然后启动待验证的 B 板程序：

```bash
PYTHONPATH=. uv run python -m embedded.algo_linux.runner \
  --link tcp://127.0.0.1:9100 \
  --camera a-tcp://127.0.0.1:9200 \
  --duration-s 40
```

回放服务会将 B 板发出的指令保存到：

```text
/tmp/fog-rescue-runs/run_001/replay_commands.ndjson
```

### 模拟真实串口通信（`socat` 虚拟 PTY）

```bash
socat -d -d pty,raw,echo=0,link=/tmp/vtty_ctrl pty,raw,echo=0,link=/tmp/vtty_algo
./embedded/ctrl_rtos/build/ctrl_rtos_sim --link serial:///tmp/vtty_ctrl
PYTHONPATH=. uv run python -m embedded.algo_linux.runner --link serial:///tmp/vtty_algo
```

## 4. 切换到实车 / 更换组件

- **换 RTOS（FreeRTOS / RT-Thread）**：仅替换 `ports/osal_posix.c` 为 `osal_freertos_stub.c`（或 RT-Thread 适配），`ctrl_core.c` 与 `proto.c` 零改动。
- **换 MCU（STM32 / GD32 / CH32 / 龙芯）**：仅实现 `ports/bsp_mcu_stub.c` 的 5 个函数（PWM、编码器、I2C IMU/ToF、UART DMA）。
- **接入深度学习模型**：在 `embedded/algo_linux/perception.py` 的 `DeepLearningTemplate` 中加载 ONNX / PyTorch / NCNN 权重即可。
- **调节显示管线延迟**：`curl -X POST http://127.0.0.1:8765/api/hil/config -H 'Content-Type: application/json' -d '{"fpv_delay_ms": 80}'`。
