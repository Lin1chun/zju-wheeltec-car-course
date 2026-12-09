# 05 · K210 脚本离线仿真（无硬件验证）

> 为什么有这个目录：C10B/C50C 换板前（过压损坏期间）K210 无法上车联调。
> 2026-11-30 硬件已换板恢复，本目录仍保留作**无硬件回归测试**。
> 这里用一套**模拟 CanMV(MaixPy) API** 把**真正的 K210 脚本**跑在 PC 上，
> 喂老师给的样例照片当摄像头帧，捕获脚本发出的串口字节流，
> 并把脚本画在 LCD 上的画面保存成 PNG。硬件恢复前的逻辑验证靠它。

## 1. 能验证什么 / 不能验证什么

| 能验证（逻辑层） | 不能验证（物理层） |
|---|---|
| 脚本语法、导入、CanMV API 调用签名 | 真实镜头畸变、曝光、白平衡、噪点 |
| 识别算法链路（blob/圆/AprilTag/模板/极坐标扫描） | K210 真实算力、FPS、内存上限 |
| 状态机（SEARCH/LOCK、动作保持/冷却） | 真实串口时序、C10B/C50C 联调 |
| 14 字节帧格式、BCC、动作码序列 | 电机/底盘实际动作角度 |
| LCD 叠加内容（直接出图看效果） | Hough/模板匹配在板端的真实参数手感 |

**结论**：仿真跑通 ≠ 实车可用；算法效果以 `prototype/` 的 PC 原型为准，
最终验收必须在硬件恢复后按 `field-test-plan.md` 实车标定。

## 2. 用法

```powershell
# 进入本目录
cd mission\device-inspection\sim

$py = "C:\Users\70336\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe"

# ① 压力表模式：用 A1 近景照片连续喂 20 帧
& $py run_offline.py --script "..\k210\recognize_gauge_k210.py" `
    --image "..\photos\A1-压力表特写.jpg" --frames 20

# ② 压力表+标签合一的场景（A3 全景，画面里同时有表盘和 AprilTag）
& $py run_offline.py --script "..\k210\recognize_gauge_k210.py" `
    --image "..\photos\A3-压力表+二维码全景.jpg" --frames 20

# ③ 路标模式：把黑白路标合成到「灰地面+底部黑线」的场景里
& $py run_offline.py --script "..\k210\recognize_sign_k210.py" `
    --compose-sign "..\photos\B3-路标-停.jpg" --frames 20

# ④ 数字压力表（7 段 LED）场景（图由 prototype/digital_meter_read.py 的 --make-scenes 生成）
& $py run_offline.py --script "..\k210\recognize_gauge_k210.py" `
    --image "..\prototype\输出\数码管_仿真场景_数显表_QVGA.png" --frames 12
& $py run_offline.py --script "..\k210\recognize_gauge_k210.py" `
    --image "..\prototype\输出\数码管_仿真场景_三合一_QVGA.png" --frames 20

# ⑤ 交通灯序列（红→绿；帧序列由 prototype/traffic_light_read.py 生成）
& $py run_sign_sequence_sim.py --script "..\k210\recognize_sign_k210.py" `
    --frames-dir "..\prototype\输出\交通灯_序列_红转绿" --out "输出\traffic_light_redgreen"
```

> `run_sign_sequence_sim.py`（帧序列入口）参数与 `run_offline.py` 类似：
> `--script` / `--frames-dir` / `--frames`（0=全部）/ `--out` / `--no-lcd`。
> 新增的数字表/交通灯验证结果见 [`validation-log.md`](validation-log.md) §4、§5。
> 场景2任务状态机可用 `run_mission_sequence_sim.py` 生成 `验证证据/场景2任务状态机_report.json`，覆盖到站停车、读表恢复、掉头、转向释放、回程和原点停车的动作码序列。

参数：

| 参数 | 说明 |
|---|---|
| `--script` | 要仿真的 K210 脚本路径（必填） |
| `--image` | 直接当摄像头帧的图片，可重复 |
| `--compose-sign` | 把路标照片合成到带黑线的仿真场景，可重复 |
| `--compose-gauge` | 把压力表照片缩放到画面中央，可重复 |
| `--frames` | 仿真跑多少帧后结束（默认 20） |
| `--out` | 输出目录（默认本目录 `输出/`） |
| `--sign-size` / `--gauge-size` | 合成场景里目标大小（像素） |
| `--no-line` | 合成路标场景时不画底部黑线 |
| `--vga` | 以 640x480 帧尺寸喂图（默认为 QVGA 320x240） |
| `--no-lcd` | 不保存 LCD 画面 |

输出：

```
输出/<脚本名>/
├── lcd/lcd_000.png ...        # 脚本画在 K210 LCD 上的画面（可视化检查）
├── report.json                # 运行摘要：快照数、串口帧、start 动作码序列等
```

控制台会打印：

- `start 动作码序列(RLE)`：例如 `[(0, 8), (1, 10), (0, 2)]` 表示先巡线 8 帧、
  停车保持 10 帧、再回巡线——用于检查状态机与动作时序；
- `最后一帧`：最后一帧 14 字节帧解析结果（cam_w/cam_h/cx/cy/size/start）；
- 串口帧数：只统计 BCC 正确、帧头帧尾合法的 14 字节帧。

## 3. 目录结构

```
sim/
├── run_offline.py          # 运行器：加载 mock、exec 真实 K210 脚本、汇总结果
├── run_full_mission_sim.py # 场景2 帧级闭环（当前验收依据，虚拟时钟）
├── run_digital_size_sweep.py # 数字表尺寸扫描（字高 vs 读对率）
├── test_task_logic.py      # 纯逻辑/质量闸单测（8 条）
├── smoke_k210_script.py    # mock 自检脚本（覆盖所有被模拟的 API）
├── validation-log.md              # 2026-11-30 两份脚本的仿真验证结果（含证据索引）
├── 验证证据/                # 已入库的 LCD 截图 + report.json + B5 单箭头输入场景
├── tools/make_b5_scenes.py # 生成 B5 左/右单箭头仿真场景（可复现）
├── maixpy_mock/            # 模拟 CanMV API
│   ├── __init__.py         # install()：替换 sys.modules 里的 sensor/image/lcd/...
│   ├── mock_image.py       # image.Image：find_blobs/find_circles/find_template/
│   │                       #   find_apriltags/get_pixel/copy/resize/draw_* 等
│   ├── mock_sensor.py      # sensor：QVGA/VGA、pixformat、snapshot 供帧
│   ├── mock_lcd.py         # lcd：display 保存 PNG
│   ├── mock_machine.py     # machine：UART 捕获字节、Timer 回调、GPIO
│   ├── mock_peripherals.py # fpioa_manager / board / maix
│   ├── mock_gc.py          # gc（mem_free 等）
│   ├── mock_time.py        # time.clock()/ticks_ms()，支持虚拟时钟 use_virtual()
│   └── mock_state.py       # 全局状态 + 简化 Hough 圆 + NCC 模板匹配 + /sd 路径映射
└── 输出/                    # 运行产物（被 .gitignore 忽略，不提交）
```

## 4. 已知近似（不要当成板端结论）

1. `find_circles`：用「亮区连通域 + 近圆筛选」近似 Hough，**忽略 threshold/r_min/r_max
   等参数**；板端 Hough 参数仍需实车调。
2. `find_apriltags`：桥接 `prototype/marker_decode.py` 的纯 Python 解码器
   （tag36h11）。它能解 A2/A4/A5 的 QVGA 帧，A3 这种小目标解不出——**真实固件的
   AprilTag 检测更鲁棒**，这里只用于验证脚本「拿到 id 后怎么显示/上报」。
3. `find_qrcodes` / `find_datamatrices` / `find_barcodes`：返回空（仿真未实现）。
4. `find_template`：numpy NCC，与板端 `imlib_template_match` 接近但不完全一致。
5. 极坐标 `get_pixel` 是真实执行的（脚本里的扫描代码逐点调用），所以**读数算法
   逻辑会被真实执行**，但输入画质与板端镜头不同。
6. 定时器：每喂一帧触发一次回调（相当于主循环每轮都收到 20Hz 发送节拍），
   不模拟真实 50ms 时序。`run_full_mission_sim.py` 不用这条路：它显式用
   `mock_time.use_virtual(step_ms)` 开虚拟时钟，每帧推进固定毫秒，
   所以"按毫秒计时"的状态机可以被确定性验证（10fps/25fps 各跑一遍对比）。
7. 帧源：把样例照片等比缩放到 QVGA/VGA 后当作相机帧，无运动模糊/噪声。
8. **RGB565+LAB 颜色阈值的近似（2026-11-30 修正）**：原 `mock_image._lab_arrays` 用
   PIL `convert('LAB')` 后各通道 -128，实测 Pillow 的 LAB 编码不是 a*+128/b*+128
   （灰度的 a/b 会变成 -128、纯红 a 从 +80 变成 -49），导致**仿真里所有 A/B 颜色阈值
   不可信**。现已改成标准 sRGB→CIELAB(D65) 的 numpy 实现（L 0~100、a/b 有符号），
   与 CanMV imlib 的 LAB 阈值约定一致；imlib 走 RGB565 查表，数值仍可能差几个单位。
9. **合成渲染图不是验收判据（2026-12-07 补充）**：`prototype/输出/数码管_仿真场景_*.png`
   里横段只有约 0.46 字宽、且只画了 V/A 两行，与实物 eTM（横段更长、三行）几何不同；
   板端代码在上面能读出 `V=4.48 A=2.92` 但 `usable=False`（缺 W 行）。
   数字表结论只认 `photos/` 的实拍多档缩放与实车原始帧。

## 5. 已验证记录

### 5.1 场景2 帧级闭环仿真（2026-12-07，当前验收依据）

命令：

```powershell
& $py test_task_logic.py            # 8 条纯逻辑/质量闸用例
& $py run_full_mission_sim.py       # 逐帧驱动 step_frame()：10fps / 25fps / 指针表不锁
& $py run_digital_size_sweep.py     # 数字表尺寸扫描：字高 vs 读对率
& $py run_mission_sequence_sim.py   # [!] 帧数口径已废弃，仅历史对照
```

`run_full_mission_sim.py` 不再"造事件"，而是**逐帧驱动脚本自己的 `step_frame()`**：
识别 → 任务状态机 → `build_frame()` 组包 → 串口字节流，世界模型按车当前动作给下一帧画面。
被 stub 的只有感知边界（`detect_tags` 按场景给固定 tag、`gauge_step` 按调用次数模拟锁定），
数字表用的是**真实 eTM 照片**走完整 `digital_scan → 质量闸 → 3 帧确认`链路。

报告：`验证证据/场景2帧级闭环_report.json`。

| 用例 | 帧数 | 状态序列 | start RLE | 数字表确认值 |
|---|---:|---|---|---|
| A_10fps（每帧 100ms） | 174 | SEARCH→STOP_READ→RESUME→TURN→TURN_SETTLE→RETURN→DONE | `[(0,11),(1,8),(0,15),(2,105),(1,12),(0,22),(1,1)]` | V=32.0 A=6.44 W=OFF |
| B_25fps（每帧 40ms） | 372 | 同上 | `[(0,11),(1,8),(0,38),(2,263),(1,30),(0,21),(1,1)]` | 同上 |
| C_指针表不锁 | 225 | 同上 | `[(0,11),(1,60),(0,15),(2,105),(1,12),(0,21),(1,1)]` | 同上，但 `read_failed=True` |

断言全部通过（`problems: []`）：

- 每个用例状态序列无跳步；174/174、372/372、225/225 帧 `0xCC…0xDD` + BCC 合法；
- **计时与帧率无关**：RESUME 1500ms、TURN 10500/10520ms、TURN_SETTLE 1200ms，
  10fps 与 25fps 差 ≤ 1 帧周期（同一段逻辑切换前是"220 帧"，25fps 下只有 8.8s，
  掉头会少转约 30°）；
- **门控生效**：`gauge_step` 只在 `STOP_READ` 被调用（8 次），`digital_update` 只在
  `STOP_READ` 被调用，巡线/掉头阶段不再白扫指针表；
  门控开关是 `MISSION_GAUGE_ONLY_AT_STATION` / `DIGITAL_ONLY_AT_STATION`（默认都 True），
  **单独用 `run_offline.py` 调数字表/指针表时加 `--force-digital` / `--force-gauge`**
  （仿真器只在本次进程里改源码里的那个 `= True`，不落盘），否则状态机停在 SEARCH、
  `digital_update` 从不调用，LCD 永远是 `D=-`；
- **到站判据按"新检测帧"计数**：tag 列表 hold 期间不累加（同一帧不会重复计数）；
- **读表要两表都就绪**：用例 C 数字表已确认、指针表始终不锁 → 停满 6000ms 超时后
  才走，并记 `read_failed=True`（以前只要数字表读到就判完成，5% 那项会白丢）。

`run_digital_size_sweep.py` 报告：`验证证据/数字表_尺寸扫描_report.json`。
3 张已确认真值的实拍 × 7 档占比共 21 次测量，**没有一次"读错却被接受"**；
读对且可确认的最小字高均值为 **15.3px**（≈ 表盘占画面宽 4/5），字高 ≤13px 开始出错。
结论：到站距离要保证 eTM-3010 显示窗在 QVGA 里宽 ≥ 70px（字高 ≥16px），
这条同时是 `DIGITAL_CONFIRM_MIN_CHAR_H` 取值和 `MISSION_TAG_STOP_SIZE` 实车标定的目标。

### 5.2 场景2任务状态机（2026-12 之前，帧数口径已废弃）

报告 `验证证据/场景2任务状态机_report.json`，`run_mission_sequence_sim.py` 生成。
它是"人为造事件 + 按帧计时"，报告里的 220 帧掉头对应旧实现；**不要再用它判断时序**，
只作历史对照（JSON 里已带 `deprecated` 字段）。

### 5.3 原有脚本验证（2026-11-30）

详细结果与证据见 [`validation-log.md`](validation-log.md)，证据文件在 `验证证据/`（LCD 截图 +
report.json；B5 单箭头输入场景在 `验证证据/输入场景/`，生成脚本为
`tools/make_b5_scenes.py`）。

- `smoke_k210_script.py`：全部 mock API 冒烟通过（blob/圆/tag/模板/极坐标/UART/LCD）。
- 现有第三版脚本 `firmware/baseline-k210/linefollow_colour_k210.py`
  经本仿真跑通：3 帧 → 3 条合法 14 字节帧，`start=0`，BCC 正确。
  （说明 mock 对真实 K210 代码的兼容性可用；也验证了 11-23 数据冻结修复版的
  定时器置标志写法在仿真下正常。）
- `recognize_gauge_k210.py`（A1 表盘场景 20 帧）：第 5 帧 LOCK，
  `start` 序列 `[(0,5),(1,15)]`，读数 0.021 MPa。
- `recognize_sign_k210.py`（20 帧/场景）：B2→`2`(掉头)、B3→`1`(停)、B4→`0`(直行)、
  B5 单左箭头→`2`(左转)、B5 单右箭头→`3`(右转)，全部 20/20 合法帧；B5 原页双箭头
  整页入镜会被合成一个候选（已知限制，见验证记录）。
- `recognize_sign_k210.py` 的**交通灯时序**（2026-11-30 集成后新增）：用
  `run_sign_sequence_sim.py` 喂 `prototype/输出/交通灯_序列_*/frame_*.png`：
  红 12 帧→绿 18 帧 `[(0,5),(1,12),(0,13)]`（红灯停→绿灯恢复）；全绿/黄灯(策略0)/无灯
  均 `[(0,20)]`；远红 `[(0,5),(1,15)]`；红灯+掉头路标同框 `[(0,5),(1,15)]`（红灯优先）、
  绿灯+掉头路标同框 `[(0,8),(2,12)]`（绿灯后正常掉头）。证据在 `验证证据/交通灯_*`，
  输入序列在 `验证证据/输入场景/交通灯_序列_*`，详见 `../k210/README-traffic-light.md`。
