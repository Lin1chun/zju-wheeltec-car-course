# sim · 验证记录（初始 2026-11-30，本节数字表/闭环部分 2026-12-07 重测）

> 目的：C10B/C50C 换板前（过压损坏期间），在没有实车/无 K210 联调的情况下，验证两份真实
> K210 脚本的**逻辑/接口/状态机/串口帧**是否正确。**不能替代实车验证**。
>
> 环境：`sim/`（模拟 CanMV API 的 `maixpy_mock`），用老师给的样例照片当
> 摄像头帧；捕获脚本发出的 14 字节串口帧并解析 start 动作码；保存脚本画在 LCD 上的
> 画面（`lcd.display()` 被替换为存 PNG）。方法/已知近似见 `sim/README.md`。

## 1. 被测对象

| 脚本 | 版本 | 语法检查 |
|---|---|---|
| `k210/recognize_gauge_k210.py` | 2026-11-30 | `py_compile` 通过 |
| `k210/recognize_sign_k210.py` | 2026-11-30 | `py_compile` 通过 |

两份脚本都用 20Hz 硬件定时器只置标志、主循环组包发送（11-23 数据冻结修复写法），
14 字节帧 `<B5H3B`：0xCC | Cam_W | Cam_H | cx | cy | size | start | BCC | 0xDD。

## 2. 压力表模式（方案 A）

命令：

```powershell
& $py run_offline.py --script "..\k210\recognize_gauge_k210.py" `
    --compose-gauge "..\photos\A1-压力表特写.jpg" --frames 20
& $py run_offline.py --script "..\k210\recognize_gauge_k210.py" `
    --image "..\photos\A2-二维码（盒子近景）.jpg" --frames 9
```

| 场景 | 帧数 | start 动作码序列 (RLE) | 结论 |
|---|---:|---|---|
| A1 表盘合成场景（表盘占画面中央 200px） | 20 | `[(0,5),(1,15)]` | 前 5 帧巡线，第 5 帧 LOCK → 持续发 `start=1` 停车保持；读数 **P=0.021 MPa**（真值 0.015~0.03）；最后一帧 `cx=154,cy=117,size=146,start=1` |
| A2 AprilTag 近景（无压力表） | 9 | `[(0,9)]` | LCD 正确显示 `TAG id=2`；无表盘时**不误 LOCK**（表盘外观校验+突出度判据生效），保持巡线 `start=0` |

证据：`验证证据/压力表_A1_LOCK.png`、`验证证据/二维码_A2_TAGid2.png`、
`验证证据/压力表_A1_report.json`。

A1 的 LCD 画面可见：绿色表盘圆、红色指针线（指向左下近 0 刻度）、大字
`LOCK` / `P=0.021 MPa`，底部调参行 `R=73 prom=0.65 cand=1 deg=234`。

> 说明：仿真里 `find_circles` 是简化 Hough，候选圆与真机不会完全一致；脚本的多圆
> 候选 + 边界圆拟合精修 + 表盘外观校验 + 突出度判据都在真实执行。

## 3. 路标模式（方案 B）

命令（示例）：

```powershell
& $py run_offline.py --script "..\k210\recognize_sign_k210.py" `
    --compose-sign "..\photos\B2-路标-掉头.jpg" --frames 20
```

| 场景 | start 动作码序列 (RLE) | 说明 |
|---|---|---|
| B2-路标-掉头（箭头朝下） | `[(0,8),(2,12)]` | 识别 UTURN 0.72 → 持续 `start=2`（掉头=同向长转） |
| B3-路标-停（八边形+停字） | `[(0,8),(1,12)]` | 识别 STOP 0.90 → 持续 `start=1`（停车保持） |
| B4-路标-直行（箭头朝上） | `[(0,20)]` | 识别 STRAIGHT 0.78 → **不发动作码**，继续巡线 |
| B5 单左箭头（`tools/make_b5_scenes.py` 生成） | `[(0,8),(2,12)]` | 识别 LEFT → 持续 `start=2`（左转） |
| B5 单右箭头（左箭头水平镜像） | `[(0,8),(3,12)]` | 识别 RIGHT → 持续 `start=3`（右转），验证镜像模板 |
| B5 原页双箭头整页（`--compose-sign` 中心裁） | `[(0,8),(3,12)]` | ⚠️ 已知限制：一页两个箭头会被合成一个候选，实测输出 RIGHT；实车应只展示单个箭头 |

5 个场景均 20/20 合法帧（BCC 正确），无脚本异常。证据（截图 + report.json 均在
`验证证据/`）：`路标_B2_掉头_UTURN.png`、`路标_B3_停_STOP.png`、
`路标_B4_直行_STRAIGHT.png`、`路标_B5_左箭头_LEFT.png`、`路标_B5_右箭头_RIGHT.png`、
`路标_B5_双箭头整页_LEFT但实测RIGHT_已知限制.png`；输入场景在 `验证证据/输入场景/`。

B2 的 LCD 画面可见：路标外框（绿）、类别与分数 `UTURN 0.72`、动作状态
`ACT:UTURN`、底部巡线 ROI 与黑线框、fps。

## 4. 交通灯模式（2026-11-30 新增，场景 3 的 20% 项）

被测脚本：`k210/recognize_sign_k210.py`（集成交通灯状态机后同版本）。
输入场景：`prototype/输出/交通灯_序列_*/frame_*.png`（`traffic_light_read.py` 生成的
QVGA 合成道路帧，含底部黑线），用 `run_sign_sequence_sim.py` 按序列喂给仿真器。

命令：

```powershell
& $py run_sign_sequence_sim.py --script "..\k210\recognize_sign_k210.py" `
    --frames-dir "..\prototype\输出\交通灯_序列_红转绿" --out "输出\traffic_light_red_green"
& $py run_sign_sequence_sim.py --script "..\k210\recognize_sign_k210.py" `
    --frames-dir "..\prototype\输出\交通灯_序列_全绿" --out "输出\traffic_light_green"
# 黄灯/无灯同理；优先级测试用
& $py run_offline.py --script "..\k210\recognize_sign_k210.py" `
    --image "..\prototype\输出\交通灯_优先级_红灯加掉头路标.png" --frames 20 `
    --out "输出\traffic_light_priority_red"
```

| 场景 | start 动作码序列 (RLE) | 结论 |
|---|---|---|
| 红 12 帧 → 绿 18 帧 | `[(0,5),(1,12),(0,13)]` | 红灯确认后持续 `start=1` 停，绿灯确认后恢复 `start=0` ✅ |
| 全绿 20 帧 | `[(0,20)]` | 绿灯通行，不停 ✅ |
| 黄灯 20 帧（`YELLOW_POLICY=0`） | `[(0,20)]` | 黄灯默认只警告、继续巡线 ✅ |
| 无灯 20 帧 | `[(0,20)]` | 无误停 ✅ |
| 远红 20 帧（灯盘直径 20px） | `[(0,5),(1,15)]` | 远距离红灯也能停 ✅ |
| 红灯 + B2 掉头路标同框 | `[(0,5),(1,15)]` | 红灯优先：停车，不执行掉头动作码 2 ✅ |
| 绿灯 + B2 掉头路标同框 | `[(0,8),(2,12)]` | 绿灯通行后正常执行路标掉头 ✅ |

全部为 20/30 帧合法 14 字节帧、`report.json` 的 `error` 为 null。LCD 截图可见
`RED:STOP`+红框+`L:RED 543.0`（红灯停）与 `LINE`+`L:GREEN 543.0`（恢复巡线）。
证据：`验证证据/交通灯_红灯停_LCD.png`、`验证证据/交通灯_绿灯行_LCD.png`、
`验证证据/交通灯_*_report.json`；输入场景在 `验证证据/输入场景/交通灯_序列_*`。
同时回归验证了原路标模式 5 个场景（B2/B3/B4/B5 左右箭头），动作码序列与集成前一致。

## 5. 数字仪表读数模式（2026-12-07 重测版本）

⚠ 本节 2026-11-30 的旧记录（`D=12.34`、`D=0.300`）是**旧解码器 + 旧门控**时代的输出，
已被本轮重测取代，不再可复现，留作历史对照请查 git 历史。当前行为如下。

**行为变化**：数字表默认只在任务状态 `STOP_READ`（到站停车）时扫（`DIGITAL_ONLY_AT_STATION=True`），
所以拿单张表盘图跑 `run_offline.py` 会一直得到 `D=-`（状态机还在 SEARCH）。
单独调数字表要把该开关临时改 `False`，或改用下表的正式回归脚本。

```powershell
cd "mission\device-inspection\sim"
$py = "C:\Users\70336\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe"
& $py run_digital_size_sweep.py     # 实拍 4 张 × 7 档缩放
& $py test_task_logic.py            # 8 条逻辑/闸门测试
& $py run_full_mission_sim.py       # 帧级闭环，3 用例
```

| 场景 | 本轮结果 | 判定 |
|---|---|---|
| 实拍 `4.48V/2.92A/OFF`、`32.0V/10.1A/OFF`、`32.0V/6.44A/OFF` | 4 档缩放下逐行全对，`usable=True` | 板端代码通过（PC 上跑板端同一函数） |
| 实拍 `3.18V/0.19A/OFF` | 四档稳定读出 `31.8 / 0.19` | **真值待用户用表确认**，脚本里 `scored=False` |
| 合成「数显表」场景（只有 V/A 两行） | `V=4.48 A=2.92`（字高 49），`usable=False` | 缺 W 行 → 全行确认闸不通过；合成图不作验收依据 |
| 合成「三合一」场景（表 + tag，V/A 两行） | 同上（字高 36），`usable=False` | 同上 |
| 多路复用鬼影实拍（663/664） | 行内全 8 → 鬼影闸拒收 | 不进入确认历史 |

**已删除的旧风险条目**：旧记录写"自动小数点会把笔画当小数点（7309→7.309），
实拍后必须写死 `DIGITAL_COUNT`/`DIGITAL_DP_POS`"。本轮重写后用像素级游程证据打分
（`DIGITAL_DP_RUN_MIN`）取代了旧 blob 判据，4 张实拍 × 4 档无一次小数点错位；
`DIGITAL_DP_POS` 仍保留为可选手动覆盖项，但不再是实车必需动作。

## 6. 场景2 帧级闭环仿真（2026-12-07 新增）

`run_full_mission_sim.py` 逐帧驱动脚本真实的 `step_frame()`，虚拟时钟按帧推进，
只 stub 感知边界（tag 列表、指针表按调用次数模拟 LOCK），数字表走真实实拍图全链路。

| 用例 | 帧数 | 状态序列 | start RLE |
|---|---:|---|---|
| A_10fps | 157 | SEARCH→STOP_READ→RESUME→TURN→TURN_SETTLE→RETURN→DONE | `[(0,15),(1,8),(0,15),(2,105),(1,12),(0,1),(1,1)]` |
| B_25fps | 356 | 同上 | `[(0,15),(1,8),(0,38),(2,263),(1,30),(0,1),(1,1)]` |
| C_指针表不锁 | 209 | 同上（读表 6000ms 超时） | `[(0,15),(1,60),(0,15),(2,105),(1,12),(0,1),(1,1)]` |

帧数比上一版（174/372/225）少了十几帧，原因是 2026-12-07 把 `TAG_SCAN_EVERY` 从 3 改到 4
（板端实测 tag 检测最贵），到站被判定到的那一帧因此提前了；状态序列与判据完全不变。

断言全过：每帧 14 字节帧 BCC 合法；掉头 10fps=10500ms / 25fps=10520ms（跨帧率差 ≤1 帧周期）；
RESUME=1500ms、TURN_SETTLE=1200ms；指针表只在 STOP_READ 被调用（A/B 8 次、C 60 次）；
C 用例 `read_failed=True` 且不停在 TURN 前。证据 `验证证据/场景2帧级闭环_report.json`。

**这些全是合成事件，不是实车。**

## 6.1 K210 真机联调（2026-12-07，空镜头，无场地实物）

板子：COM5 / CH340，`MicroPython v1.0.5-19-g530015c on 2024-06-21; Embedfire_CAM_Board`，
sensor ov2640，**无 SD 卡**，`/flash` 21 块 × 128 KB（空闲 20 块）。

**固件实测限制（逐项探测，不是推测）**

| 调用 | 结果 |
|---|---|
| `img.to_grayscale(copy=True)` | 抛 `Out of normal MicroPython Heap Memory`（空闲 613 KB 也抛） |
| `img.to_grayscale()`（原地） | OK |
| `img.copy().to_grayscale()` | OK（copy 本身 3.2 ms） |
| `img.copy(roi=...)` / `copy(x_scale=0.5)` | OK |
| `find_circles` / `find_blobs` on RGB565 | OK |
| `bytearray(16384)` / `bytearray(19456)` | OK / **MemoryError**（`gc.mem_free()`=589 KB） |
| 连续 4 KB 块 / 2 KB 块 | 92 块（368 KB）/ 197 块（394 KB）合计后失败 |
| `find_apriltags` 320x192 / 320x120 / 160x64 | 350~570 ms / 约 190 ms / 约 75 ms（随像素近似线性） |
| 单帧 `snapshot` / 线检测 `find_blobs` / `lcd.display` / `copy` | 36.7 / 8.2 / 11.3 / 9.6 ms |

**AprilTag 真机验证（拿实拍照片当输入，不需要场地实物）**：把
`photos/A6-实车黑线与到站Tag.jpg` 缩到 320x240 存到 `/flash/tag_a6.jpg`，
在板上 `import main as rg; rg.detect_tags(image.Image('/flash/tag_a6.jpg'))`
→ `[(1, 213, 137, [...])]`，外接框约 53x49 px，说明真实代码路径（横带 ROI + 家族
TAG36H11）在真机上能认出这张 tag。

同一实验还暴露一个必须记住的坑：横带**不留重叠**时（y=0/120 两条 320x120），
这张图里 cy=137 的 tag 正好被接缝劈成两半，两条带都返回空。所以最终配置是
`TAG_BAND_H=136`、`TAG_BAND_OVERLAP=32`（y=0 与 y=104 两条），单次扫描约 390 ms。

另：`photos/A2-二维码（盒子近景）.jpg` 缩到 320x240 后，三种家族全 ROI 都认不出
（`36h11/16h5/25h9` 全空）。A6 里同一张实物 tag 能认出，所以问题在这张近景照片本身
（缩小后细节丢失或并非标准编码），**不能拿它当"识别器坏了"的判据**。

**结论与修复**：卡死 = LCD 叠加与指针表灰度副本都用了 `copy=True` 那条必失败的通路，
每帧抛异常 → 画面停在最后一帧。改法见 `k210/README.md` §7.6。

**跑机结果**（脚本在 `/flash/main.py`，硬复位后自动运行）：

| 项 | 数据 |
|---|---|
| 连跑时长/帧数 | 150 s / 1150 帧，0 条 error、0 条 `[MEM] low heap` |
| 平均帧率 | 7.7 fps（`TAG_BAND_H=120` 无重叠版）/ 6.1 fps（`TAG_BAND_H=136`+32px 重叠，最终采用）；改前同场景 3.3 fps |
| 堆 | 启动 569888 B → 跑完 563936 B（`gc.collect` 每 40 帧） |
| 打印 fps 口径 | 改成"两次打印之间实测平均"，单帧 fps 抖动不再误导调参 |

**仍未验证（待实测）**：AprilTag 到站距离/`MISSION_TAG_STOP_SIZE`、掉头角度、
回程原点、数字表与指针表在真机上的读数正确性（本轮相机前没有表也没有 tag）。

## 7. 复核要点（root 独立重跑）

- 两份脚本 `py_compile` 通过；
- 本记录表格中的 RLE 均为独立运行输出（不是由脚本作者提供）；
- 数字表/交通灯的读数与 RLE 也由独立重跑（见 §4/§5）；仿真通过 ≠ 实车可用，
  仍需实拍标定与实车验证；
- 第三版基线脚本 `firmware/baseline-k210/linefollow_colour_k210.py` 也曾用本
  仿真器跑通（3 帧 → 3 条合法帧），说明 mock 对真实 K210 代码兼容、串口帧解析可信；
- **仍待实车**：真机 FPS/内存、Hough 参数手感、镜头畸变/曝光、C50C 动作实际角度、
  长时间不冻结、C10B↔C50C 链路。
