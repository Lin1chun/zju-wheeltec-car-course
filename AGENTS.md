# AGENTS.md — 期末设备巡检工作守则

只保留当前期末任务必需的约定。早期课程时间线、出厂基线、厂商大资料已移出活动目录，
需要时从 Git 分支 `archive/full-main-20261209` 或仓库外归档
`E:\ZJU_Projects\Coding\_wheeltec-archive-20261209\` 找回（见根 README）。

## 1. 唯一任务

浙大自动化实训综合实验 **【场景2 设备巡检】**，工作目录
`mission/device-inspection/`。

接手顺序：先读 `mission/device-inspection/ai-handoff.md`（现状 / 板上文件 / 下一步标定 / 实测坑），
再按需读 `README.md`、`solution.md`、`field-test-plan.md`、`handoff-wbs.md`。
用户偏好直接给可执行步骤与结论，不要罗列多个方案或冗长铺垫。

流程：3 m 巡线 → AprilTag 到站停车 → 读 eTM-3010 数字表（V/A/W 七段，读哪行老师定）
+ 指针压力表 → 读数确认后恢复巡线 → 避障 / 掉头 / 返回。
评分：数字表 45%、避障/返回/初始化 40%、AprilTag 10%、指针表 5%。

## 2. 代码位置与改动边界

- 期末主脚本：`mission/device-inspection/k210/recognize_gauge_k210.py`
  （正式版 `CALIB_MODE=False`；标定模式见交接单）。`recognize_sign_k210.py` 是未选的路标/红绿灯备选。
- PC 原型 `prototype/`；离线仿真与单测 `sim/`。**改完主脚本先在 `sim/` 跑
  `python test_task_logic.py`（应 8 条 PASS）**，再上板。
- 实车固件：`firmware/c10b/`、`firmware/c50c/`。
  **红线：期末不改 C10B/C50C**；动作复用 14 字节帧 `start` 字段（1 停 / 2 左转 / 3 右转，
  掉头=持续发 2 更久）。确需改 C 代码时先向用户说明，并遵守 §3、§4。
- 帧协议：`docs/serial-protocol.md`；K210↔C10B 接线：
  `firmware/wiring-and-lab-notes.md` §4。

## 3. 文件编码红线

- C10B/C50C 老工程多为 **GBK**：禁止 UTF-8 整体另存、禁止全文件格式化（会产生巨量乱码 diff）。
  改 GBK 文件用字节级补丁：Python `open(path,'rb')` 按字节替换、`'wb'` 写回，再 `decode('gbk')` 验证。
- 例外（UTF-8，可正常编辑）：`firmware/c10b/Core/Src/main.c` 及其 `.h`、所有 K210 `.py`、新增 Markdown。
- 不要用 CubeMX 重新生成 C10B 工程（舵机/超声/字库为手工集成）；C50C 含五种底盘，
  当前麦轮用 Target `Mec_Car`，不要把其他 CarType 源文件加入同一 Target。

## 4. 串口与 K210 已知坑（均实测，勿重复排查）

> 完整 K210/CanMV 开发规范、官方资料、内存/烧录/故障速查见 `docs/k210-development.md`；本节只列最高频红线。

- K210→C10B 为 **14 字节定长帧**：帧头 `0xCC`、帧尾 `0xDD`、BCC 校验。C10B 用滑动窗口找帧、
  不保留跨次解析状态、无条件重新 arm DMA，并实现 `HAL_UART_ErrorCallback` 从 ORE 恢复。
- `firmware/baseline-k210/linefollow_k210-串口注释版.py` 是 **13 字节**旧帧（无 `start`），与现 C10B 不配套，勿烧。
- K210 硬件定时器回调里**只置 `g_send_tick`**，`struct.pack`/`uart.write` 放主循环，
  避免中断上下文分配内存导致跑久后停发（数据冻结）。
- 数字表图像处理必须 RGB565；`find_blobs(roi=None)` 在该固件要把 `None` 换成全幅；
  绘制坐标先 `int()`（float 会抛异常导致整帧不叠加）。
- 板上无 SD 卡，只有 `/flash`（21×128KB）。上传用
  `mission/device-inspection/tools/k210-serial/k210_upload.ps1 -Port <COM> -File <本地> -Dest /flash/main.py`，
  结束按字节数校验；上传中断会留下 0 字节/半截文件，重传即可。SPIFFS 只读后
  REPL 执行 `import machine; machine.reset()`；开机卡在找 sensor 时连发 Ctrl-C 抢 REPL。
- 单次分配 >16KB 基本失败，大缓冲要拆。更多见 `ai-handoff.md` §6–§8。

## 5. 硬件安全

- 上电前核对电压规格与极性（曾因误接高压烧过 C10B/C50C，2026-11-30 已换板）。
- 跑前量电池，**低于 21 V 充电**（6S，单芯 3.5 V 以下算过放）；首次运行留 ≥3.5 m 直线空间，手边可断电。
- C50C 安全闸已恢复：`BALANCE/balance_task.c` 中 `robot_control.FlagStop = Turn_Off();`
  生效，低电压/急停/自检异常会锁车，属正常保护，**不要再注释旁路**；若临时旁路，修好立即恢复。
- 开机约 2 秒前进是上电车型/陀螺仪检测（`Drive_Motor(0.2f,0,0)`），不走闸门。
  上电不动先查控制模式（需 `_K210_Control`：APP 发 `a` 或手柄 Y 长按，OLED 第 1 页左下显示）
  与 K210 链路（`K210_control()` 看门狗）。
- 换板/重烧后验证顺序：架空上电看电压与自检 → 轮子响应巡线 → 落地慢速 → 3 m 往返 → 回 K210。
  详见 `recovery/post-replacement-checklist.md`。

## 6. 工具链与串口

| 目标 | 方式 |
|---|---|
| K210 | CanMV/MaixPy，无需编译；IDE/驱动/模型在 `local/k210/`；脚本用 `mission/device-inspection/tools/k210-serial/` 上传 |
| C10B/C50C | Keil MDK：`USER/WHEELTEC.uvprojx`，Target `Mec_Car`，Rebuild（非 Build）→ 0 Error → LOAD；或 FlyMcu 烧 `firmware/prebuilt-hex/*.hex` |
| 串口 | 115200 8N1；K210 为 CH340（2026-12-07 是 **COM7**，换 USB 口会变；COM3/COM4 多为蓝牙，勿碰） |

## 7. Git 与远端

- 期末线：本地 `main` → 远端分支 `final-scene2`；清理前完整历史在 `archive/full-main-20261209`。
- 远端 `main` 是无共同祖先的早期中期发布版（3 提交，含 PR #1），**不要随手 `git pull`/强推覆盖**；
  要改默认分支先确认中期版已备份（可建 `midterm-release`）。
- 本机 git 给 github.com 固定了失效代理 `127.0.0.1:7897`（代理软件未开时连不上）。
  直连可用一次性覆盖：`git -c http.https://github.com/.proxy= fetch|push ...`。
- 提交信息沿用 `k210:` / `lab4:` / `docs:` / `fix:` / `refactor:` 前缀；提交前 `git status` 确认无大文件。
- `.gitignore` 排除 `local/`、`*.rar/exe/zip/mp4/iso`、Keil 产物与离线仿真输出；
  期末发布 hex 用 `!firmware/prebuilt-hex/**` 例外纳入。

## 8. 记录与维护

- 实车结论必须写日期 / 板卡 / COM 口 / 现象 / 结论；没验证的写“待实测”，不要写成已通过。
- 改动 C10B↔C50C 帧时同步：两端结构体字段顺序类型、`#pragma pack(1)` 与 `sizeof`、
  BCC 覆盖范围、115200 8N1、C50C 接收计数页与 `docs/serial-protocol.md`。
- 结题时间线：冬 6 结题验收 → 冬 7 答辩（演示视频/方案/分工）→ 冬 8 交报告并归还设备。
  报告素材可引用电压事故定位与恢复、串口数据冻结排查（历史在 `archive/full-main-20261209` 与 `recovery/`）。
