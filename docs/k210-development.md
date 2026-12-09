# K210（CanMV）开发规范与注意事项

> 适用：期末场景2 设备巡检，主脚本
> [`mission/device-inspection/k210/recognize_gauge_k210.py`](../mission/device-inspection/k210/recognize_gauge_k210.py)。
> 板载基线：**MicroPython 1.0.5 CanMV + OV2640，gc heap ≈ 768432 B，无 SD 卡、只有 `/flash`**（2026-12-07 实测）。
> 最后核对：2026-12-09。
>
> 标注约定：**【官方】** 厂商文档的通用结论；**【实测】** 本项目在上述固件/板子上验证过；
> **【待实测】** 官方成立但本板/本项目尚未验证。网上大量资料是 MaixPy（而非 CanMV），
> `Maix.*`、`utils.gc_heap_size` 等接口在本固件不一定存在，不要直接照搬。

---

## 0. 红线（30 秒版）

1. 只在 K210 的 Python 层开发；**不改 C10B/C50C 固件、不改 14 字节帧/BCC/`start` 语义**（见 [`serial-protocol.md`](serial-protocol.md) 与根 `AGENTS.md`）。
2. 数字表红色七段用 **RGB565**；任何 `roi` 都传 `(x,y,w,h)` 元组，**不能传 `None`**（用全幅兜底）；所有绘制坐标先 `int()`。
3. 定时器中断回调里**只置 `g_send_tick` 标志**，`struct.pack`/`uart.write`/内存分配全部放主循环。
4. 大缓冲启动时预分配并复用，避免每帧 `copy()`；本板连续大块内存紧张（`bytearray(19456)` 已可能失败）。
5. 部署到 `/flash/main.py`，上传后按字节数校验；异常优先 `machine.reset()`/重传，**不要随意全片擦除或升级已验证固件**。
6. 改完主脚本先在 `mission/device-inspection/sim/` 跑 `python test_task_logic.py`（应 8 条 PASS）再上板；
   实车结论写日期/COM 口/现象，没验证的写“待实测”。

---

## 1. 权威资料（优先看官方，注意版本差异）

| 主题 | 链接 | 用途 |
|---|---|---|
| K210 产品页 | <https://www.kendryte.com/zh/proDetail/210> | 算力/外设/应用概览 |
| K210 规格书（中文） | <https://doc.chipmall.com/datasheet/rev_2503110851_canaan-k210_c26141219.pdf> | 硬件、寄存器、电气与外设章节 |
| K210 Datasheet（EN） | <https://www.mouser.com/datasheet/2/744/kendryte_datasheet_20181011163248_en-2487261.pdf> | CPU/缓存/中断等英文参数 |
| CanMV 文档与 API 首页 | <https://kendryte.github.io/canmv_docs/main/canmv/index.html> | `sensor/image/machine/fpioa_manager` 等入口 |
| CanMV FAQ | <https://www.kendryte.com/canmv/main/canmv/faq.html> | 文件保存、`/flash` 与 `/sd`、烧录/擦除、SD 兼容 |
| `machine.UART` | <https://kendryte.github.io/canmv_docs/main/canmv/library/micropython/spec/machine.UART.html> | FPIOA 映射、`read/write/read_buf_len` |
| `machine.Timer` | <https://kendryte.github.io/canmv_docs/main/_sources/canmv/library/micropython/spec/machine.Timer.md> | 中断上下文约束、优先级/分频 |
| AprilTag 识别 | <https://www.kendryte.com/canmv/main/canmv/get-start/apriltag.html> | 家族、生成器、`find_apriltags` |
| `image` 视觉 API（OpenMV 中文） | <https://docs.singtown.com/micropython/zh/latest/esp32/library/omv.image.html> | `find_blobs` 阈值/ROI 等语义；CanMV 继承 OpenMV，差异以板内固件和 [`../mission/device-inspection/sdk-reference/`](../mission/device-inspection/sdk-reference/) 源码为准 |
| 镜像烧录（野火） | <https://doc.embedfire.com/k210/quick_start/zh/latest/k210/environment/img_flash/img_flash.html> | CanMV IDE 擦除/烧录图解 |
| 外部 Flash 布局（正点原子） | <https://juejin.cn/post/7399985723704066086> | 固件区与文件系统区划分（具体地址以本模组/镜像为准） |
| MaixPy 内存 FAQ（**MaixPy，非 CanMV**） | <https://wiki.sipeed.com/maixpy/doc/en/faq.html> | 仅作内存/固件裁剪思路参考 |

本地可核对的一手源码：[`../mission/device-inspection/sdk-reference/`](../mission/device-inspection/sdk-reference/)
（`py_image.c`、`sensor.c`、`apriltag.c` 等，含关键断言/返回语义行号）。

---

## 2. 硬件与存储层级

**【官方】** K210 为双核 64 位 RISC-V（`RV64IMAFDC`），典型 400 MHz，每核带 FPU 与独立 I/D-Cache，
片上约 **8 MiB SRAM**，集成 KPU、DVP 摄像头接口，以及 UART×3、Timer×3（每器 4 通道）、
FPIOA 引脚矩阵、SPI/I²C/I²S/PWM 等；芯片无原生 USB，开发板通过串口桥接与 PC 通信。

存储分三层，排查“内存不足”前先分清是哪一层：

| 层级 | 介质 | 放什么 | 掉电 |
|---|---|---|---|
| 运行内存 | 片上 SRAM | MicroPython 堆、图像帧缓冲、KPU/系统占用 | 丢失 |
| 固件区 | 外置 NOR Flash 偏移 `0x0` 起 | CanMV 固件（上电加载到 SRAM 执行） | 保留 |
| 文件系统区 | NOR Flash 后段（常见 16 MB 模组为 `0xD00000`/`0x300000`，**以实际分区为准**） | `/flash` 下的 `main.py`、图片、配置 | 保留 |
| SD 卡（可选） | SPI 协议 TF 卡，FAT32 + MBR | `/sd`，存在时启动与保存优先于 `/flash` | 保留 |

**【实测】** 本项目板子**没有 SD 卡**，只有 `/flash`（约 21×128 KB 块 ≈ 2.6 MB）。
因此部署/取图路径一律用 `/flash/...`；`k210/README.md` 早期写的 `/sd/main.py`、`/sd/模板`
是带卡规划，当前硬件不适用（路标备选脚本里的 `/sd/模板` 运行时字符串也未启用，不要据此找本地目录）。

---

## 3. 内存、帧率与图像缓冲

K210 的“内存”至少有三个分配来源，报错关键字不同：

1. **MicroPython GC 堆**：Python 对象、`bytearray`、字符串等。本固件 `gc` 堆实测约 **768432 B**。
2. **图像帧缓冲栈（frame buffer / `fb_alloc`）**：`sensor.snapshot()` 帧、`img.copy()`、滤波/缩放产物。
   典型报错 `Out of fast frame buffer stack memory`。
3. **KPU/模型内存**：加载神经网络模型与特征图（本项目不用 KPU，数字表/压力表均为传统视觉）。

实践规范：

- **【实测】** 连续分配能力有限：`bytearray(16384)` 可以、`19456` 失败（与堆碎片/当前帧占用有关，不是固定上限）。
  串口/图像大缓冲在初始化时一次性分配并复用，不要每帧申请；拆分大块、及时 `del` 不再使用的图像副本。
- 一帧 QVGA（320×240）RGB565 为 `320*240*2 = 153600 B`，VGA 约为其 4 倍。默认用 **QVGA + 局部 ROI**，非必要不开 VGA。
- **【实测】** `to_grayscale(copy=True)` / `to_rgb565(copy=True)` 在本版固件会抛 `MemoryError`。
  需要灰度副本时用 `img.copy()` 后**原地**转灰度，或直接在目标色彩空间取 ROI；RGB565 帧不要再做整帧 RGB565 副本。
- 检测按状态门控、缩小 ROI：AprilTag 只在 `SEARCH/RESUME/RETURN` 扫描，tag 横带高度由 192 收到 136（留约 32 px 重叠防接缝劈裂）；
  数字表/指针表隔帧调度。实测可由 3.3 fps 提升到 **6–8 fps**，连续 1410 帧无 error、无新增 `fb_alloc`。
  标定模式全量扫描掉到约 1.5 fps 属正常，正式状态机有门控。
- 网上 MaixPy 用 `from Maix import utils; utils.gc_heap_size(...)` 调整 GC/系统堆比例
  （见 [DFRobot 社区讨论](https://mc.dfrobot.com.cn/thread-308827-1-1.html)），
  **CanMV 不一定提供该接口**；优先靠降分辨率/ROI、去拷贝、复用缓冲解决，不要先改堆配置。

---

## 4. 视觉 API 规范

初始化顺序（与主脚本一致）：

```python
sensor.reset()
sensor.set_pixformat(sensor.RGB565)   # 数字表必须 RGB565；纯灰度任务可用 GRAYSCALE
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=1000)         # 等待配置生效/曝光稳定
sensor.run(1)
```

- **色彩空间**：eTM-3010 红色七段在灰度下偏暗，数字表流程固定 **RGB565**；指针压力表可在灰度副本上检测。
  避免在主循环里反复切换 `pixformat`。
- **`find_blobs` 阈值**：RGB565 下每个颜色阈值是 LAB 六元组 `(L_lo,L_hi,A_lo,A_hi,B_lo,B_hi)`。
  `roi` 必须是 `(x,y,w,h)`；**【实测】本固件传 `roi=None` 报
  `object 'NoneType' isn't a tuple or list`**，用 `(0,0,img.width(),img.height())` 或项目内的
  `_digital_roi()` 把 `None` 兜底为全幅。
- **AprilTag**：使用 `families=image.TAG36H11`（本项目 tag id=1；`MISSION_TAG_IDS=()` 表示接受任意 id）。
  **【官方/源码】** `find_apriltags` 的 ROI 像素数必须 **< 65536**（见
  [`sdk-reference/py_image.c`](../mission/device-inspection/sdk-reference/py_image.c) 对应断言）；
  QVGA 全幅 76800 像素超限，因此用横带 ROI 或缩放后的小图检测。
- **绘制类型**：tag 角点、圆心、坐标等可能返回 `float`，RGB565 帧直接 `draw_*` 会抛
  `can't convert float to int` 并导致整帧不叠加；统一 `int()` 后再画。
- **资源文件名**：模板/图片/保存文件一律用 ASCII 文件名与 `/flash`、`/sd` 绝对路径。
  官方 IDE“自动命名保存”不支持中文文件名；显式中文路径在本固件的兼容性也**【待实测】**，不要依赖。
- 新算法先在 PC 原型 [`prototype/`](../mission/device-inspection/prototype/) 与离线仿真
  [`sim/`](../mission/device-inspection/sim/) 验证，再上板；阈值记录光照、日期与实测数值。

---

## 5. 串口、定时器与接线

本项目当前配置（以主脚本为准）：**UART1，TX=PIN1、RX=PIN0，115200 8N1**，经 FPIOA 映射；
`Timer(TIMER0, CHANNEL0, MODE_PERIODIC, ...)` 周期回调只置 `g_send_tick=1`，
主循环检测标志后完成组帧与 `uart.write`。

```python
fm.register(1, fm.fpioa.UART1_TX)
fm.register(0, fm.fpioa.UART1_RX)
uart = UART(UART.UART1, 115200, 8, None, 1, timeout=1000, read_buf_len=4096)
```

- **【官方】** 定时器回调运行在**中断上下文**：不能长时间执行、不能做动态内存分配、不要开关中断；
  硬件中断优先级取值 1–7（越小越高）。这正是“ISR 只置标志、发送放主循环”的依据——
  本项目曾因在回调里分配/组帧导致跑久后停发（数据冻结），该修复不要回退。
- UART 接收由中断填入 `read_buf_len` 缓冲，缓冲满后停止接收；主循环要按 14 字节定长帧及时取走并做滑动窗口/BCC 校验。
- 接线：K210 TX/RX 与 C10B **交叉连接、共地**，核对 3.3 V 逻辑电平，勿把高压/5 V 串入信号脚；
  详见 [`firmware/wiring-and-lab-notes.md`](../firmware/wiring-and-lab-notes.md) §4。
  本车有过误接高压烧板前科，上电前按根 `AGENTS.md` §5 核对电压与极性。

---

## 6. 部署、烧录与文件系统

启动顺序为 `boot.py` → `main.py`；存在可用 `/sd` 时优先从 SD 启动。本板无 SD，正式程序部署为 `/flash/main.py`，
仓库里的 `recognize_gauge_k210.py` 原样即正式版（`CALIB_MODE=False`）。

```powershell
# 在仓库根目录；COM 口号按设备管理器替换（2026-12-07 为 COM7；COM3/COM4 多为蓝牙，勿碰）
.\mission\device-inspection\tools\k210-serial\k210_upload.ps1 `
  -Port COM7 `
  -File ".\mission\device-inspection\k210\recognize_gauge_k210.py" `
  -Dest /flash/main.py
```

- **【实测】** 上传中断会留下 0 字节或半截 `main.py`（曾见 0 B、76800 B），开机表现为 `SyntaxError` 或空白；
  重新上传并用 `os.stat`/工具回读字节数核对即可。
- **【实测】** 连续整文件覆盖可能让 SPIFFS 进入只读态（`OSError: 24` / `[Errno 2] ENOENT`）；
  在 REPL 执行 `import machine; machine.reset()` 即可恢复写入，不必拔电。
  仍异常时再用 CanMV 烧录工具擦除**文件系统区**（会清空 `/flash`，先备份 `main.py` 与现场图片）。
- 固件烧录：CanMV IDE「工具 → K210 烧录工具」或 `kflash`；下载报错先确认串口、必要时把波特率降到 `115200`。
  固件区从 `0x0` 开始，**全片擦除会同时清掉文件系统**。当前 CanMV 1.0.5/课程镜像已完成实车验证，
  不要为“更新”随意升级；确需升级先备份 `/flash` 并记录旧版本。
- 上板前 checklist：`CALIB_MODE=False`；`test_task_logic.py` 8 条 PASS；没有新增每帧大分配/整帧拷贝；
  上传字节数一致并 reset 自启；先架空确认取图与帧发送，再落地慢速与 3 m 往返。

---

## 7. 故障速查

| 现象 | 优先处理 |
|---|---|
| 开机卡在 `[CANMV]: find ov sensor` | 连发约 45 次 Ctrl-C（每次间隔约 100 ms）抢进 REPL，或拔插 USB 真断电；检查摄像头排线 |
| 开机 `SyntaxError` / 黑屏无输出 | `main.py` 上传不完整，重传并核对字节数 |
| 写文件 `OSError: 24` / `ENOENT` | SPIFFS 只读，`machine.reset()`；无效再备份后擦文件系统区 |
| `MemoryError` / `Out of fast frame buffer` | 降分辨率/ROI、去掉 `copy=True`、缓冲预分配复用、检测隔帧 |
| `can't convert float to int` | 绘制前对坐标/尺寸 `int()` |
| `NoneType ... tuple or list` | `find_blobs/find_apriltags` 的 `roi` 传全幅元组而非 `None` |
| 跑久停发、上位机数据冻结 | 检查是否在定时器回调里组帧/分配；回调只留标志 |
| 串口连不上/乱码 | 确认 CH340 口与 115200 8N1，避开蓝牙 COM；必要时用 RTS 脉冲复位（拉高约 250 ms 再拉低） |
| 上电约 2 秒小车自行前进 | 多为 C50C 车型/陀螺仪上电自检（`Drive_Motor(0.2f,0,0)`），不是 K210 失控；不动时按 `AGENTS.md` §5 查 `_K210_Control` 模式与 K210 链路看门狗 |

---

## 8. 记录与维护

- 新的板端结论同步到 [`../mission/device-inspection/ai-handoff.md`](../mission/device-inspection/ai-handoff.md)：
  日期、固件版本、COM 口、现象、结论；官方通用结论与本板实测分开写，未上板的能力标“待实测”。
- 改动 K210↔C10B 帧时，按根 `AGENTS.md` §8 同步两端结构、BCC 与 [`serial-protocol.md`](serial-protocol.md)。
- 硬件损坏/换板/电压问题记录在 [`../recovery/`](../recovery/)；PC 原型与离线证据分别在
  `prototype/`、`sim/验证证据/`（历史 JSON 为运行记录，不随目录重命名改写）。
- 本文参考链接访问日期：2026-12-09。
