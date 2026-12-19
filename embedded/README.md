# 双节点同构仿真架构（SIL / HIL）

面向「**Linux + 深度学习（算法端）** ↔ **RTOS + 纯 C（控制端）**」分离架构，做到**核心源码在仿真与实车之间 100% 一致**、且不绑定具体 RTOS / MCU / 深度学习框架。

## 1. 架构与数据流

```text
algo_linux/ (Linux + Python/C++ + DL)
  ├── hal_cam.py    : 仿真 HTTP/WS FPV  ↔  实车 V4L2/拍屏相机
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
  └── 向算法端推送 FPV 图像：/ws/fpv_out 与 /api/fpv/latest.jpg（支持可配延迟缓冲）
```

## 2. 编译 RTOS+C 控制节点（SIL）

```bash
cmake -S embedded/ctrl_rtos -B embedded/ctrl_rtos/build -DTARGET_PORT=SIM
cmake --build embedded/ctrl_rtos/build
```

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
