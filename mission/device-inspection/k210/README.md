# k210 · 部署总览（README）

> ⚠️ **2026-12-09 起，当前硬件无 SD 卡，部署路径以 `/flash/main.py` 为准；下文 `/sd` 目录布局是早期带卡规划。**
> 现状/标定/实测坑先读 [`../ai-handoff.md`](../ai-handoff.md)，通用开发规范与官方资料见
> [`../../../docs/k210-development.md`](../../../docs/k210-development.md)。

> **状态（2026-11-30）**：两份脚本已完成开发并通过离线仿真（`sim/`），且已新增
> 两项能力：**数字压力表 7 段 LED 读数**、**红绿灯识别**（均已 PC 验证，**待实拍标定**）；
> 但**未上板、未实车验证**。硬件已换板恢复（C50C 电压/自检正常、安全闸已恢复）。
> 在实车测试记录出现之前，任何“已经能跑”的说法仍不成立。
>
> **场景映射**：`recognize_gauge_k210.py` → 官方【场景2 设备巡检】；
> `recognize_sign_k210.py` → 官方【场景3 交通灯】。
> ⚠️ gauge 脚本默认 **RGB565**（红色 LED 在灰度下太暗，数字表需要）；指针表用灰度副本。
> 数字表读数目前只在 **LCD/控制台显示**，未进串口协议。
> 本文件只写**部署骨架与接口契约**；脚本实际行为以脚本本体及各自 README
> （压力表 / 数字仪表 / 路标 / 交通灯）为准。
>
> 目录内文件由同事分工编写（gauge-module 负责压力表模式，sign-module 负责路标模式），
> 其他人不要改动；本文件由 docs-research 维护，可随脚本落地增量修订。

---

## 1. 目录与文件放置

计划中的文件布局（脚本名以最终提交为准）：

```text
k210/
├── README.md              ← 本文件：部署/接线/协议/故障排查
├── README-pressure-gauge.md          ← 场景2：AprilTag + 指针压力表（gauge-module）
├── README-digital-meter.md        ← 场景2：数字压力表 7 段 LED 读数（task-4）
├── README-road-sign.md            ← 场景3：路标识别 + 动作（sign-module）
├── README-traffic-light.md          ← 场景3：红绿灯识别（task-5）
├── recognize_gauge_k210.py      ← 场景2：AprilTag/QR + 数字表 + 指针表
├── recognize_sign_k210.py       ← 场景3：巡线 + 路标动作 + 红绿灯
└── 模板/                        ← 场景3 的灰度模板（20 个 BMP），拷到 K210 的 /sd/模板/
```

K210 端（TF 卡，FAT32）：

| 位置 | 内容 | 说明 |
|---|---|---|
| `/sd/main.py` | 当前要跑的那个脚本的副本 | **上电自启入口**。两个脚本不要同时占 main.py，切换时改名/替换，旧文件先备份到 `/sd/backup/` |
| `/sd/模板/*.bmp` | 路标模板 | 脚本按绝对路径加载，如 `image.Image("/sd/模板/stop.bmp")`；目录名含中文时确认固件文件系统编码（建议统一用 `/sd/templates/` 更稳，最终以脚本为准） |
| `/sd/backup/` | 备份 | main.py 改坏会导致“开不了机/黑屏”，改前必备份（厂商 README 也提示无卡/坏程序会黑屏） |
| `/sd/test/`（可选） | 测试图卡照片 | 离线验证用：`image.Image("/sd/test/A2.jpg")` 读图跑识别（是否支持 jpg 解码需实测） |

运行方式二选一：

1. **CanMV IDE 连机运行**：IDE 打开脚本 → 连接 K210 串口（COMx）→ 运行；
   调试阶段用这个（可看 IDE 打印、帧缓冲、FPS）；注意**连机时 FPS 约只有脱机一半**
   （课程例程原注释）。
2. **脱机自启**：脚本另存为 `/sd/main.py`，插卡上电自动运行；答辩演示用这个。
   两个模式切换时替换 main.py 内容。

---

## 2. 运行前置

| 项目 | 要求 | 检查 |
|---|---|---|
| 软件 | CanMV IDE 2.9.2（`local/k210/software/canmv-ide-windows-2.9.2-v2.9.2-2-0-g132467a`）+ CH341/CH9102 驱动 | 设备管理器出现 COMx，IDE 能连接、能看到相机画面 |
| 固件 | 课程镜像 `canmv_202406.bin`（或已知可用版本）；**不要为“更新”随意覆盖** | 连上 IDE 后能 import sensor/image/lcd |
| TF 卡 | FAT32（厂商 README 要求）；容量/卡槽正常；先备份原内容 | 卡内可读写、上电不黑屏 |
| 供电 | K210 5 V（排针 4/6 或 USB 供电），与 C10B/C50C **共地** | 上电前断电接线，测 5V-GND 无短路 |
| 相机 | 镜头干净、对焦正常；无遮挡/排线松动 | CanMV IDE 预览正常 |
| 屏幕 | LCD 能显示 camera 例程 | 例程 `02-Hardware/camara.py` 跑通 |
| 底盘 | C10B/C50C 修复完成、烧第三版基线、C50C 处于 `_K210_Control` | 见根 `AGENTS.md` §5、[05 第三版 README](../../../firmware/README.md) |
| 电池 | 每次跑前量电压，**< 21 V 充电**（安全闸已恢复，低电压会锁车） | 万用表/APP |
| 环境 | 室内光照稳定；记录灯类型/位置 | 拍照留档 |

> 单独调试时：K210 可以**单独**用 5 V 供电 + CanMV IDE 跑（不接 C10B/C50C），
> 先验证相机/LCD/SD/识别算法；串口发送可用 USB-TTL 模块在 PC 上收（见 `field-test-plan.md` §8）。

---

## 3. 串口与接线

### 3.1 K210 ↔ C10B

依据 `../../../firmware/wiring-and-lab-notes.md` §4：

| K210 引脚 | 信号 | C10B | 说明 |
|---|---|---|---|
| 4 | 5 V | 5 V | K210 电源 |
| 6 | GND | GND | **必须共地**（不共地串口必乱码/收不到） |
| 8 | IO_0 / UART1_RX | PC10 / USART3_TX | C10B → K210 |
| 10 | IO_1 / UART1_TX | PC11 / USART3_RX | K210 → C10B |

脚本侧（沿用老师基线写法）：

```python
from fpioa_manager import fm
from machine import UART
fm.register(0, fm.fpioa.UART1_RX)   # IO0 = UART1_RX
fm.register(1, fm.fpioa.UART1_TX)   # IO1 = UART1_TX
uart1 = UART(UART.UART1, 115200)    # 115200 8N1
```

### 3.2 链路结构

```text
K210（CanMV 脚本：识别 + 组帧）
  │  UART1 115200，14 字节帧
  ▼
C10B（接收/解析/转发；第三版 c10b-k210 工程，不改）
  │  C10B→C50C 帧（第三版 17 字节帧，含 k210_start 字段）
  ▼
C50C（K210_control()：按 start 巡线/停/左转/右转；不改固件）
```

- **C10B、C50C 固件不用改**：动作码、时长都由 K210 侧决定（见 §4、§5）；
- C10B 的 USART1 是调试口（115200），可用 USB-TTL + SSCOM 看 14 字节帧，
  或直接看 C10B OLED 第 50 行 `cx`/`size` 是否变化（`AGENTS.md` §8A 的冻结排查法）；
- ⚠️ **别烧错旧脚本**：`../../../firmware/baseline-k210/linefollow_k210-串口注释版.py` 的帧格式是
  `<B5H2B`（13 字节，无 `start`），与当前 C10B 的 14 字节解析不配套，烧了会完全收不到数据。

---

## 4. K210 → C10B：14 字节帧（`<B5H3B`）

沿用老师基线 `linefollow_colour_k210.py` 的组包格式，**不新增帧型**：

| 字节 | 字段 | struct 类型 | 说明 |
|---:|---|---|---|
| 0 | `Head` | `B` | 固定 `0xCC` 帧头 |
| 1–2 | `Cam_W` | `H` | 相机宽（QVGA=320），小端 |
| 3–4 | `Cam_H` | `H` | 相机高（QVGA=240），小端 |
| 5–6 | `follow_x` / `cx` | `H` | 目标中心 X |
| 7–8 | `follow_y` / `cy` | `H` | 目标中心 Y |
| 9–10 | `size` | `H` | 目标面积（常用 `w*h` 或 `blob.pixels()`，由脚本约定） |
| 11 | `start` | `B` | **动作码**：0 巡线 / 1 停 / 2 左转 / 3 右转（见 §5） |
| 12 | `BccCheck` | `B` | BCC：前 12 字节（0–11）逐字节异或 |
| 13 | `End` | `B` | 固定 `0xDD` 帧尾 |

```python
send_pack1_format = "<B5H3B"     # 1+10+3 = 14 字节
data = struct.pack(send_pack1_format, 0xCC, 320, 240, cx, cy, size, start, bcc, 0xDD)
uart1.write(data)
```

要点：

1. **BCC 覆盖 0–11 字节**（含 `start`，不含 BCC 与帧尾；与基线脚本
   `calculate_BCC(tmp_packed, len(tmp_packed)-2)` 一致）；
2. 发送频率：基线用 **50 ms 定时器置标志、主循环组包发送**（约 20 Hz），
   **不要在中断回调里 `struct.pack`/`uart1.write`**——这是项目里已定位过的
   “跑一会儿串口停发/数据冻结”根因（堆碎片 + 中断内分配失败），见 `AGENTS.md` §8A 与
   [05 第三版 K210 README](../../../firmware/README.md)；
3. 图像识别抛异常时也要照常发帧（把识别放 `try/except` 内、发送在主循环），
   否则 C10B 会一直保留最后一帧；C50C 侧靠 `link_alive` 看门狗超时停车；
4. 帧长固定 14 字节；C10B 端已做“滑动找 `0xCC` + 定长 14 + 帧尾 `0xDD` + BCC”的健壮解析
   （第三版 11-23 修复），K210 端不要改协议。

---

## 5. 动作码表（与 C50C 固件行为对应）

现有 C50C `BALANCE/balance_task.c` 的 `K210_control()`（L191–L310）行为
（以下提到的相对路径都相对 `firmware/c50c/`）：

| `start` | C50C 行为 | K210 侧建议 |
|---:|---|---|
| 0 | 巡线（`K210_MoveX=300`→0.30 m/s，`K210_target=127`，Kp=8/Kd=9；前方 `distance<200 mm` 停车） | 正常巡线/未识别到目标 |
| 1 | 停车 90 个控制周期后回巡线 | 识别到表/停牌时**持续发 1** → 持续保持停车 |
| 2 | 原地左转（Vz=+0.3）90 个控制周期 | 左转；**持续发 2** → 持续左转（掉头也用这个） |
| 3 | 原地右转（Vz=−0.3）90 个控制周期 | 右转 |

关键机制（决定“动作时长由 K210 控制”）：

- C50C 的 `K210_control()` 运行在 `BALANCE_TASK_RATE = RATE_100_HZ = 100 Hz`
  （`balance_task.h` L10、`USER/system.h` L88），所以 **90 tick ≈ 0.9 s**；
- 进入动作状态后 C50C 会锁定 90 tick 再回 0，**中途不能被 K210 打断**——
  也就是说**动作最小粒度是 0.9 s**，K210 只能通过“持续发同一动作码”让它进入下一个 0.9 s 单位；
- **掉头（≈180°）= 持续发 `start=2` 约 2 个单位（≈1.8 s）**，实际角度需实车标定
  （见 `field-test-plan.md` §5.2 第 6 步）；
- 动作结束 K210 必须把 `start` 改回 0，否则 C50C 会继续进入下一单位。
- 如果后续要更细的动作角度，只能改 C50C 固件（本项目明确**不改固件**；yaw 闭环列在
  `solution.md` §6 增强项）。

---

## 6. 两个脚本的接口契约（计划/设计中）

> 以下是给集成、测试和 README 对齐用的**契约**，不是实现承诺。最终以脚本本体为准；
> 若与本文件不一致，以脚本 + 各模式 README 为准，并回来更新本文件。

### 6.1 `recognize_gauge_k210.py`（方案 A：二维码 + 压力表）

| 项 | 约定 |
|---|---|
| 相机 | `sensor.GRAYSCALE` + `sensor.QVGA`（可配置）；关闭自动增益/白平衡 |
| AprilTag | `img.find_apriltags(families=image.TAG36H11, roi=…)`，**ROI 像素必须 < 65536**（QVGA 全幅超限，见 00 文档 §2.7）；LCD 显示 `TAG id=x` |
| QR 兼容 | 可选 `img.find_qrcodes()` 开关（真 QR 才开，必要时 `lens_corr(1.8)`） |
| 表盘定位 | `img.find_circles(...)` + R 范围/ROI CONFIG；失败回退 `find_blobs` 亮区（近正方+填充率） |
| 读数 | 以圆心做极坐标 `get_pixel` 扫描（预计算 sin/cos 表；约 2000 次/帧预算），暗比例最高方向为指针；`value=((θ−225)%360)/450` |
| 状态机 | SEARCH → LOCK（连续 N 帧有效 + R 足够）→ 丢表 M 帧解锁；LOCK 后持续发 `start=1` |
| 串口 | 14 字节帧 `<B5H3B`；20 Hz 定时器只置标志，主循环组包发送；识别异常也照常发帧 |
| LCD | 表盘圆、指针线、读数（MPa）、TAG id、状态、FPS |
| CONFIG | 分辨率、ROI、r_min/r_max/r_step/threshold、`DARK_THRESH`、`CAL_ZERO_DEG=225`、`CAL_SPAN_DEG=270`、`CAL_FULL_SCALE=0.6`、确认帧数 N、丢帧 M、LOCK 判据 |

### 6.2 `recognize_sign_k210.py`（方案 B：路标 + 动作）

| 项 | 约定 |
|---|---|
| 相机 | `sensor.RGB565` + `sensor.QVGA`（颜色候选需要）；关闭自动增益/白平衡 |
| 巡线 | 沿用基线：下方 ROI 黑线 `find_blobs`，算 `cx`/`size` 发 `start=0` 帧 |
| 候选检测 | 黑白件：灰度/LAB 暗阈值 `find_blobs`；彩色表：蓝/红/黄 LAB 阈值；按面积/宽高比/填充率过滤 |
| 分类 | 候选框外扩 → `crop` → `to_grayscale` → 归一化到统一小图（PC 原型 48×48；K210 计划 36×36，**必须与模板尺寸一致**）→ 与 `/sd/模板/*.bmp` 做 `find_template`；黑白/彩色两版模板 |
| 动作 | 停=`1`、左=`2`、右=`3`；掉头=持续 `2` 约 2 单位（≈1.8 s，CONFIG 可调）；直行不发动作 |
| 稳定性 | 连续 3 帧同类确认；动作冷却 2~3 s；离开画面 N 帧后才允许再触发 |
| 串口 | 同 6.1：14 字节帧、20 Hz、主循环组包、异常也发帧 |
| LCD | 巡线 ROI、候选框、类别/得分、动作状态、FPS |
| CONFIG | 归一化尺寸、模板目录、分类阈值（每类）、确认帧数、冷却时间、`STOP_MS`/`TURN_MS`/`UTURN_MS`、巡线阈值/ROI |

### 6.3 两个脚本共用的约束

1. **只用保守 MicroPython 语法**（课程例程风格：`%` 格式化、不用 f-string、不依赖第三方库）；
2. **不在定时器/中断回调里分配内存或组包**（§4 第 2 点）；
3. 每帧少做 `copy/crop/resize` 等分配；模板对象启动时加载一次并复用；
   必要时 `gc.collect()`；用 `gc.mem_free()`/`maix.utils.heap_free()` 记录余量；
4. **模式切换**：两个脚本各自独立运行（同一时间 `/sd/main.py` 只能是一个）；集成测试时
   用脚本顶部 `MODE`/入口区分，不要求两个脚本同时跑；
5. **未实测不要写“已通过”**：脚本写完后先过 `sim`，再按 `field-test-plan.md` T0–T4 验证。

---

## 7. 常见问题（按现象排查）

### 7.1 收不到帧 / C10B 数据不动

| 可能原因 | 排查/处理 |
|---|---|
| 脚本帧长不是 14 / 帧格式错 | 确认 `struct.pack` 用 `<B5H3B` 且传了 `start`；别用旧的 13 字节脚本（`<B5H2B`） |
| IO0/IO1 接反 / 未共地 / 波特率不对 | 按 §3.1 核对；万用表测 GND 通断；115200 8N1 |
| C10B 未烧带 K210 解析的工程 | 烧第三版 `c10b`（11-23 修复版） |
| C50C 未切 `_K210_Control` | APP 发 `'a'` 或手柄 Y 长按；OLED 第 1 页左下看模式 |
| 数据跑一会儿“冻住” | 是否在中断里组包/分配内存（§4）；看 C10B OLED 第 50 行 `cx/size` 是否连续变化；用 USB-TTL 接 C10B USART1 抓帧，区分“K210 没发”还是“C10B 没解析”；参见 `AGENTS.md` §8A |
| 收到帧但 BCC 全错 | 帧头错位/粘帧；确认 BCC 覆盖 0–11 字节；C10B 端已做滑动窗口重同步，K210 端保证定长 14 输出 |
| 断电/拔线后车不停 | `link_alive` 看门狗应触发；若不停，检查 C50C 工程是否为第三版带 K210 超时停车的版本 |

### 7.2 识别不到 AprilTag

| 可能原因 | 排查/处理 |
|---|---|
| 没传 `families` / 传错 | `img.find_apriltags(families=image.TAG36H11)` |
| QVGA 全幅直接调用 | **ROI≥65536 像素会抛异常**；传 `roi=(0,0,320,200)` 或 `set_windowing((240,240))` 或改 QQVGA |
| 自动增益/白平衡过曝 | `set_auto_gain(False)`、`set_auto_whitebal(False)`；避免灯光直射标签 |
| 标签太小/距离太远/运动模糊 | 放大打印、靠近、停车后再识别；最小可识别像素需实测（00 文档 §6-4） |
| 标签打印质量/反光/角度太斜 | 哑光纸打印、正面（±30° 内）、避免塑料膜反光 |
| 镜头脏/失焦 | 镜头纸清洁；CanMV IDE 预览确认清晰 |

### 7.3 压力表读数跳变 / 找不到表盘

| 可能原因 | 排查/处理 |
|---|---|
| 表盘出画（`find_circles` 只找完整圆） | 拉远/调相机角度，让表盘占画面约 1/3~2/3 |
| r_min/r_max/ROI/阈值不合适 | IDE 打印所有圆候选，按实车 R 重设；`r_step` 调大降开销 |
| 表盘反光/玻璃罩 | 改变灯光角度/加遮光；多帧中值滤波；收紧 LOCK 条件 |
| `DARK_THRESH` 随光照漂移 | 用 `img.get_statistics(roi=表盘)` 重新标定；避免自动增益 |
| 指针太细/采样量不足 | 增加半径采样数（预算内）；粗扫+细化两段式 |
| 读数系统性偏 | 核对 `CAL_ZERO_DEG/CAL_SPAN_DEG`；必要时启用 PC 原型的刻度自校准思路 |

### 7.4 模板匹配失败 / 路标误识别

| 可能原因 | 排查/处理 |
|---|---|
| 候选与模板尺寸不一致 | **归一化尺寸必须等于模板尺寸**（48×48 或 36×36 二选一，全链路统一） |
| 非正方形候选被拉伸 | 先把 ROI 裁成正方形再 `resize`（避开 `resize` 灰度非等比缩放源码 bug，见 00 §2.9） |
| 极性/灰度不一致 | 黑白打印件是“白底深图案”，模板必须用同一预处理管线生成；黑白/彩色各一套 |
| 图像未灰度 / 模板未灰度 | `find_template` 要求灰度；加载后显式 `to_grayscale()` |
| 阈值（NCC）不合适 / 拿不到分数 | 本固件 `find_template` 只返回矩形/None，不返回分数（00 §2.5）；用每类阈值阶梯或小图手工 NCC |
| 整幅搜索太慢 | 只在候选小 ROI 上做（`step=1`、ROI=候选大小），不要全画面 `SEARCH_EX` |
| 模板文件放错/读不到 | 确认 `/sd/模板/xxx.bmp` 存在；路径/大小写/中文目录名兼容性需实测；模板尺寸/位深检查 |
| 光照变化/反光/尺度变化 | 多模板（不同光照/距离）、连续 3 帧确认、限制可用距离；必要时加候选过滤 |
| SEARCH_DS 结果怪 | 钻石搜索会忽略 `roi` 和 `step`（例程注释），分类场景用 `SEARCH_EX` |

### 7.6 开机后 LCD 画面卡死、控制台每帧刷 MemoryError（2026-12-07 板端定位并修复）

**现象**：上电后 LCD 停在最后一帧不动，串口/IDE 控制台每帧刷
`draw error: Out of normal MicroPython Heap Memory!` 和
`gauge gray copy error: Out of normal MicroPython Heap Memory!`，偶尔夹一条
`digital red find_blobs error: object 'NoneType' isn't a tuple or list`。
车看着像“死机”，其实主循环还在跑，只是每帧都在同一处分配失败。

**根因（板端逐项探测，非推测）**：这块 K210 上的 CanMV 固件
（`MicroPython v1.0.5-19-g530015c on 2024-06-21; Embedfire_CAM_Board`）有两条硬限制：

1. `img.to_grayscale(copy=True)` 与 `img.to_rgb565(copy=True)` 在 QVGA RGB565 下**必抛**
   `Out of normal MicroPython Heap Memory`——空闲堆 560 KB 也一样。
   而旧脚本的 LCD 叠加和指针表灰度副本正好都走这两个调用 → 每帧失败 → 画面不更新。
2. 单次大块分配上限很低：`gc.mem_free()` 报 ~590 KB 时，
   `bytearray(19456)` 直接失败，`bytearray(16384)` 成功；连续小块能吃到 ~390 KB。
   所以“堆还很多”不代表能分配大块，凡是 `copy=True` 这类整幅分配都不可靠。

**已在脚本里做的修正**：

- 灰度副本改成 `img.copy()` + 原地 `to_grayscale()`（`copy()` 实测正常，3 ms），
  两条路都不通才永久降级为 RGB565 直检（只报一次，不刷屏）；
- `draw_overlay` 对 RGB565 帧绝不再做 `to_rgb565` 副本，直绘失败就本帧不叠加；
- `GC_COLLECT_EVERY=40`、`MEM_LOW_WARN=60000` 内存看门狗。

**顺手修掉的性能问题**（同一块板实测）：`find_apriltags` 是整帧最大开销，
一条 320x192 横带单次 350~570 ms，而原 `TAG_BAND_H=192` 的 ROI 列表还会给出两条
重叠横带（y=0 与 y=48），等于同一片画面扫两遍 → 整机只有 3 fps。
现在 `TAG_BAND_H=136`、`TAG_BAND_OVERLAP=32`（y=0 与 y=104 两条，各约 195 ms，
一次扫描约 390 ms），`TAG_SCAN_EVERY=4`，并且到站读表（STOP_READ）、掉头、DONE
期间完全不扫 tag，实测约 6 fps。

**横带必须留重叠**（2026-12-07 教训）：先用 y=0/120 两条 320x120 不留缝试过，
`A6-实车黑线与到站Tag` 那张图里 cy=137、53x49 的 tag 正好被接缝劈成两半，
两条带都返回空；改成 32px 重叠后同图稳定认出 id=1。板端验证方式：把实拍图缩到
320x240 存进 `/flash`，`import main as rg; rg.detect_tags(image.Image('/flash/tag_a6.jpg'))`。

**板端验证（2026-12-07，空镜头场景，非场地实车）**：硬复位后连跑 150 s，
1150 帧、0 条 error/MEM、`gc.mem_free()` 563936（启动约 570 KB），LCD 逐帧刷新，
平均 7.7 fps（那是 120 无重叠带的版本）；换 136+重叠的最终版后同场景约 6.1 fps。
到站停车、读表、回程这些行为仍要实车验证。
带 tag 的到站/回程行为仍需实车验证（**待实测**）。

**板子被固件 hard fault 卡死时的自救**：串口发 Ctrl-C/Ctrl-D 都无响应时，
拉高 RTS 150 ms 再拉低即硬复位（本板 CH340 的 RTS 接复位），
复位后 `/flash/main.py` 会自动重跑；旧脚本备份在 `/flash/main_old.py`。

### 7.7 复位后卡在固件 boot.py 的相机初始化（2026-12-07 晚，待断电复核）

**现象**：RTS 硬复位（或按板载 reset）后串口只打到
`init i2c:2 freq:100000` / `[CANMV]: find ov2640` / `[CANMV]: find ov sensor`
就再无输出，LCD 停在黑屏或旧帧，`/flash/main.py` 一行都不执行。

**排除过程（都在板上做过，不是推测）**：

- 把 `/flash/main.py` 换成 112 字节的 `print('HELLO_FROM_MAIN')` 再复位 →
  仍然卡在同一行，与主脚本无关；
- 从 REPL 手动跑完整脚本 → 横幅正常打印、5~8.7 fps、0 报错，摄像头/LCD/UART 全好；
- `lcd.init()` 连调两次、`sensor.reset(dual_buff=1)` 连调两次都正常返回；
- `/flash/config.json`、`freq.conf` 内容正常；SPIFFS 重启后读写正常
  （`statvfs` 21 块用 3 块）。

**结论**：卡点在固件内置的 `boot.py`（不在文件系统里，`os.listdir('/')` 只有
`flash` 和 `sd`，没有 boot.py），它在跑到我们脚本之前就停住了，改脚本改不到它。
反复 Ctrl-C 打断 boot 拿到的 traceback 落在 `boot.py line 131/151`，
正好是相机初始化那一段。

**现场绕过（已验证可用）**：复位后立刻连发 Ctrl-C（`\x03`，约 45 次 × 100 ms）
抢进 `>>>`，再 `exec(open('/flash/main.py').read())` 手动启动，
脚本照常跑到 5~7 fps、LCD 逐帧刷新，跑机期间无 error。

**已解决（2026-12-07 晚，断电重上电后复核）**：拔插 USB 真正断一次 5 V 后，
自启恢复正常——`/flash/main.py` 正常打印横幅并进主循环，连跑 1410 帧、
0 条 error、0 条 `fb_alloc`，fps 4.8~7.3，`line=(148,216,1560)` 有正常输出。
所以这个卡点是"同一会话里反复 Ctrl-C 打断 boot + 反复复位"攒出来的中间态，
不是硬件坏、也不是脚本问题；下次遇到先断电重上电，别急着换排线。
若断电后仍卡在同一行，才按硬件方向查（FPC 排线、相机模组、供电）。

**SPIFFS 瞬时错误**：连续整文件覆盖 `/flash/main.py`（109~111 KB）多轮后出现过
`[CanMV]:SPIFFS Error Code -10007`，`os.remove` 抛 `OSError: 24`、
`open(...,'w')` 抛 `OSError: [Errno 2] ENOENT`，但读文件与 `statvfs` 都正常
（21 块只用 3~4 块，不是空间满）。**不用拔电**：在 REPL 里发
`import machine; machine.reset()` 软复位，起来后同一批删除/改名立刻成功
（2026-12-07 晚验证两次）。所以改板上的大文件固定走这条路：写到新名字
（`/flash/main_new.py`）→ 校验字节数 → `os.remove` 旧名 → `os.rename`，
中途报 SPIFFS 就 `machine.reset()` 再来，不要反复原地覆盖。

**`fb_alloc` 池被"反复打断的跑"耗干（2026-12-07 板端实测，已定性）**：
同一上电会话里用 Ctrl-C 掐断脚本、再 `exec` 重起几轮之后，控制台开始每帧刷
`line find_blobs error: Too many fb_alloc! no space save!` 和
`tag detect error: Too many fb_alloc! no space save!`，线检测与 tag 检测全部失败，
打印的 fps 反而飙到 29~30（识别都快速失败，帧就"变快"了）。这是 imlib 的
`fb_alloc` 帧缓冲池，和 `gc` 堆是两套东西（那次 `gc.mem_free()` 一直正常），
Python 层没有释放/查询接口（`dir(image)` 里只有 `font_free`），掐断时没释放的
缓冲回不来，只能重启。

断电重上电后同参数连跑 1410 帧、0 条 `fb_alloc`、0 条 error，说明**正常长跑不漏**，
是"打断式调试"攒出来的。现场含义：整机跑起来后不要用 Ctrl-C 反复掐脚本；
真要改脚本就断电重上电。调脚本时若看到这条 error，直接重启再看。

### 7.8 其它

| 现象 | 处理 |
|---|---|
| `MemoryError` / 跑一会儿重启 | 降分辨率（QQVGA）、关双缓冲、减少每帧 copy/crop、启动时加载模板、`gc.collect()`、记录 `gc.mem_free()`/`heap_free()` |
| 上电黑屏/不启动 | `/sd/main.py` 有语法错或死循环；拔卡/换回 backup 再用 IDE 跑；无卡坏程序会黑屏（厂商 README） |
| LCD 不显示/花屏 | 先跑 `02-Hardware/camara.py` 验证屏幕；确认脚本里 `lcd.init()`、`lcd.display(img)` |
| IDE 里 FPS 低 | 连机约只有脱机一半（例程注释）；以脱机 FPS 为准 |
| 串口助手抓到乱码 | 共地/波特率/电平；K210 UART 为 3.3 V TTL，不要接 RS232 电平 |

---

## 8. 待实车验证清单（脚本完成后逐项打勾）

- [ ] 两个脚本在 CanMV IDE 能运行、无语法/内存错误（K210 单板）
- [ ] LCD 显示正常（识别框/读数/类别/FPS）
- [ ] 脱机自启正常（**本机这块板没有 SD 卡**：脚本放 `/flash/main.py`，上电/硬复位即运行；旧版留在 `/flash/main_old.py` 备回滚）
- [ ] 14 字节帧合法（帧头/尾/BCC/字段）——USB-TTL 抓包确认
- [ ] C10B 解析正常（OLED `cx/size` 连续变化，不冻结）
- [ ] C50C `K210_control` 响应 `start=0/1/2/3`，方向正确
- [ ] 断链/断电 ≤1 s 停车（`link_alive`）
- [ ] 方案 A：AprilTag id、表盘定位、读数误差、LOCK/解锁、长时间稳定
- [ ] 方案 B：路标分类（黑白/彩色）、连续确认/冷却、动作时长/掉头角度、巡线共存
- [ ] 整流程 ≥3 次通过（按 `field-test-plan.md` T4）
- [ ] 记录到测试表：日期/固件/脚本版本/CONFIG/实测数字

---

## 9. 参考

- [K210 视觉能力与限制](../vision-capabilities.md)——API/内存/QVGA 取舍/选型结论
- [实车测试计划](../field-test-plan.md)——测试矩阵、标定步骤、安全、离线验证
- [任务拆解与方案](../solution.md)——总体方案、WBS、风险
- [第三版 K210 README](../../../firmware/README.md)、[wiring-and-lab-notes.md](../../../firmware/wiring-and-lab-notes.md)
- 串口协议：[docs/serial-protocol.md](../../../docs/serial-protocol.md)
- 仓库规则：根 `AGENTS.md`（§5 电压旁路、§8A 数据冻结、§11 安全红线）

---

*本文件 v0.1（docs-research，2026-11-30）。脚本落地后请同步修订 §6 契约与 §8 清单。*
