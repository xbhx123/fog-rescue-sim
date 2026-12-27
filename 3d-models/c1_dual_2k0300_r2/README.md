# C1 R2 · 原孔安装与标准紧固件

[装配与板框图（三页 PDF）](outputs/C1_R2.pdf) · [原生 FreeCAD](outputs/C1_R2.FCStd) · [彩色 STEP](outputs/C1_R2.step) · [紧固件采购表](outputs/fasteners.csv) · [1:1 试装纸样](outputs/pcb/fit_A4.pdf)

![装配预览](outputs/preview.png)

R2 沿用 [C1 重建](../smartcar_c1_official/README.md) 的原底板、舵机塔、转向、悬架及双 RS-380 后驱，保留 [R1](../c1_dual_2k0300/README.md) 的两块逐飞 LS2K0300、竖屏拍摄、前向测距与定位板预留。取消 R1 的前后转接架及其上层铜柱，载板直接装在支柱上。**A、B 板的外形和孔位现在不同，不能套用 R1 共用板框。** 屏架降低 1 mm，电池托盘提高 1 mm。

## 采购与加工

| 分类 | 准备内容 |
|---|---|
| 复用 C1 | 原车底盘、传动与转向总成。底板相对仓库中的 C1 模型没有新增孔槽。孔位源自重建，需核实所购批次。 |
| 通用件 | [按规格汇总的紧固件 CSV](outputs/fasteners.csv) 仅统计新增件：26 根铜柱、44 颗螺钉、8 颗螺母、2 片大平垫。数量为装车净用量，不含备品；未核实特定商家库存。铜柱对边 5，双通为两端内牙，单通为下端外牙长 6、上端内牙。采购时核实内牙有效深度 ≥6 mm。 |
| PCB | A、B 各一块；另有[双 H 桥及电源板](outputs/pcb/PowerBoard.step)和[测距板](outputs/pcb/RangePCB.step)机械参考。需要完成电路设计和封装核对。 |
| 定制结构 | [3 mm 屏架横梁](outputs/OpticBridge.step)一片；[打印件目录](outputs/print/)有 6 组 STEP/STL：后槽鞍座、电池托盘、屏幕槽、相机座、遮光罩、ToF 吊耳。`ToFBracket` 文件含一对吊耳。原车孔位转接仅增加鞍座。STL 尺寸按 mm，切片前根据受力、悬垂和打印公差选方向。 |
| 待选实物 | 逐飞 [CoreBoard V1.0 尺寸图](https://gitee.com/seekfree/LS2K0300_Library/blob/master/【原理图】原理图%20丝印图%20尺寸图%20位号图/核心板/V1.0/LS2K0300_CoreBoard%20V1.0尺寸图.png) 给出板体 66×48；排母、散热片和 USB 外壳高度为估计。2S 电池包 76×34×22、横屏机身 150×72×8.5、相机、ToF、定位灯板为参考包络。另备绑带、泡棉、粘接材料、线束与接头。 |

## 上车顺序与实测要点

![原孔安装图](outputs/mounts.png)

车身原点为前后轴中点的地面投影。+X 向前、+Y 向左、+Z 向上。以下单位 mm。

1. **先试前裙。** 在 (138.5, ±36.8) 自下穿 M3×45 全牙螺钉，第一颗 M3 螺母锁紧底板。横梁旁仅通过螺杆，名义侧隙 **0.5**。实测两侧并检查打满舵、压缩悬架和受振时的间隙。若实车有接触，停止装配并重新确定支点。不要削薄横梁。
2. **组前舱。** 在 (72, ±8.8) 安装双通 40 + 单通 30（外牙另长 6）。前裙螺杆上方装第二颗锁紧螺母，35 双通铜柱底面调至 Z48，螺杆旋入约 6。用直尺跨四柱检查上端共面 Z83，再对锁。板底到舵机塔顶 4.5，塔顶区域避免背面高器件、长焊脚。核实前裙长螺杆刚度和防松。
3. **组后舱。** [鞍座](outputs/print/SlotSaddle.stl)顶面向上，低脚朝车头，5.4 宽定位舌插入原 6 宽后横槽，中心对称。槽底两片 Ø9×0.8 垫片跨槽，M3×20 自下穿过鞍座至 20 双通柱；(−53.5, ±53.5) 两孔装 30 双通柱。四处均再接 30 单通柱，上端共面 Z73。装板前确认鞍座前后两支承面贴合且不影响半轴，避免仅靠悬空垫片受力。
4. **装动力与光学组件。** 中央孔列装动力板，腰槽装托盘，电机线避开齿轮和转向机构。四根 40 双通柱托起屏架；粘接屏幕槽、相机座和前板下方的一对 ToF 吊耳。光轴 Z92，拍距 52，110×62 有效面对应最小水平/垂直视角 93.21°/61.60°。实测近焦后装罩和定位板。
5. **试套及维护。** [A4 横向纸样](outputs/pcb/fit_A4.pdf)选择 100% 实际大小，先测两根 100 mm 标尺。裁下纸样试套，复测孔距、套筒操作空间与线弯半径。A、B 各由 4 颗 M3×6 从上固定。断电拔线后可单独拆板；拆 A 时注意测距板随前板移动。先做低速颠簸和制动试验，再检查松动和擦碰。

## PCB 交接

[两板布局](outputs/pcb/layout.png) · [孔位表：板心、左下角、整车三组坐标](outputs/pcb/mounting.csv)

DXF 和载板 STEP 均以各板底面中心为原点，元件面向上，**两板都按装车方向绘制，无须再旋转 B**。厚 1.6、R4，4×Ø3.3 NPTH，建议各孔 Ø8 范围禁布铜及器件。仅 `carrier_*.dxf` 用于导入板框与机械孔；`zones_*.dxf` 的矩形与大圆均为参考线。

| 项目 | A：RTOS 控制 | B：Linux 视觉 |
|---|---|---|
| 文件 | [板框](outputs/pcb/carrier_A.dxf) / [分区](outputs/pcb/zones_A.dxf) / [STEP](outputs/pcb/carrier_A.step) | [板框](outputs/pcb/carrier_B.dxf) / [分区](outputs/pcb/zones_B.dxf) / [STEP](outputs/pcb/carrier_B.step) |
| 外形；车身中心 | 94×116；(109, 0, 83) | 80×120；(−86, 0, 73) |
| 板心相对孔位 | (−37, ±8.8)，(29.5, ±36.8) | (32.5, ±53.5)，(−28, ±13) |
| 核心板中心；USB 出口 | (−4, 15)；+Y | (0, −15)；−Y |
| 62×32×18 布件区中心 XY | (−6, −38) | (−5, 38) |

高度从 PCB 顶面量起。FreeCAD 顶层 `90 · 设计净空` 用空格显示两处布件区、USB 插拔区及拍屏视锥，参考体不进入整车 STEP。R2 相对 R1 保留两处连续布件区，但取消了独立加强架，应检查板弯、连接器插拔载荷及支柱振动。未完成新增线束、散热、电气安全与抗振试验。

## 可选的 A ↔ B 通信线束

[走线与针脚图](outputs/uart/routing.pdf) · [带线束 FreeCAD](outputs/uart/C1_R2_UART.FCStd) · [带线束 STEP](outputs/uart/C1_R2_UART.step) · [干涉检查](outputs/uart/checks.json)

独立装配沿车右侧走线，罩侧两处开口夹固定，拆罩先解夹。两插头出线口之间中心线 242.78 mm，按 Ø4、弯曲半径 10 mm 预留，距罩壳 4 mm。123 组姿态及 8 颗载板螺钉的 Ø7 工具通道未检出新增干涉。实物线长另计端子压接和拆装余量，固定后检查松弛段。夹具、接插件均为参考包络，原 R2 板框文件未添加电气封装。

4P 直通线按针号接同号，A 端新增接口，板心相对坐标 (−42, −33)；B 端占用原内侧接口区，坐标 (32, −33)。针 1–2、3–4 各绞一对，避开电机和舵机电源线。两板分路供电，先确认两端 IO 电平兼容、所选 UART 未被控制台占用。摄像头接 B，板间只传遥测和控制。

| 针号 | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| A 控制 | GND | TX | GND | RX |
| B 视觉 | GND | RX | GND | TX |

8N1 全双工时，每方向字节率为波特率除以 10，应用有效数据还需扣除帧开销。[项目协议](../../embedded/algo_linux/proto.py)每帧开销 8 B：A→B 为 100 B × 50 Hz，B→A 默认 20 B × 30 Hz；115200 下分别占 43.4% 和 5.2%。100 B 帧串行发送耗时 8.68 ms，460800 时降至 2.17 ms，不含调度和处理。建议先用 115200 联调，再按延迟需求试 460800、921600；双向满载并让电机启停、舵机动作，统计 CRC 错误、序号缺口及接收溢出。

[逐飞设备树](https://gitee.com/seekfree/LS2K0300_Library/blob/master/linux-4.19-202506/arch/loongarch/boot/dts/loongson/loongson_2k0300.dtsi)标注 160 MHz，[8250 驱动](https://gitee.com/seekfree/LS2K0300_Library/blob/master/linux-4.19-202506/drivers/tty/serial/8250/8250_port.c)与[龙芯手册第 14 章](https://www.loongson.cn/uploads/images/2026081120140475319.龙芯2K0300处理器用户手册_V1.1.pdf)给出的分频关系为 `baud ≈ UARTCLK / (16 × DL)`。按 DL=1 推算约 10 Mbaud。实际受两端时钟、驱动、串口配置和信号质量限制。[项目 Linux 串口层](../../embedded/algo_linux/hal_link.py)缺少对应 `termios.B*` 常量时会退回 115200；高波特率需在两端配置并测 TX 位宽。尚未在双板上测速。

## 核验范围

[校核数据](outputs/checks.json)：回读 12 刚体、16 运动副，直行与左满舵求解成功；STEP 回读 529 个实体。底板与源 C1 的双向差体积 0。新增件和预留区通过静态检查；前轮及转向机构取 41 档转向、3 档跳动，共 123 个姿态。活动件与新增件、净空的包围盒均已分离，因此动态精确求交候选数为零。另检查 8 个板顶螺钉位置上方 Ø7×55 直筒工具通道。未验证实车制造误差或连续动态载荷。

按[雾境驰援专项细则编辑稿](https://blog.csdn.net/zhuoqingjoking97298/article/details/171080233)及[项目约束](../../scenes/constraints.json)，直行 290.4×182×141，转向与跳动扫掠 290.4×202.46，定位板参考最高 141；假设整车上抬 4.5，最高 145.5。尺寸在 300×300×150 限制内。**组委会仍需确认原厂底盘加自制上装是否满足自主制作要求、双龙芯是否获准、正式定位板规格。** 若要求自制底板，保留 [R1 方案](../c1_dual_2k0300/README.md)供评审。

## 复现

依赖同级 `smartcar_c1_official/`、`c1_dual_2k0300/` 的源文件和原生装配。以下命令在 R2 目录运行；宏使用独立进程，结束时自动退出。日常查看直接打开 `outputs/C1_R2.FCStd`。

```bash
C1_BATCH=1 QT_QPA_PLATFORM=offscreen freecad run.FCMacro
~/cad-env/bin/python boards.py
~/cad-env/bin/python template.py
~/cad-env/bin/python report.py
# 可选线束版本
C1_BATCH=1 QT_QPA_PLATFORM=offscreen freecad uart.FCMacro
~/cad-env/bin/python uart_sheet.py
```
