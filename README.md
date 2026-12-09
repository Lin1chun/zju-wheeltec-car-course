# WHEELTEC 小车 · 期末设备巡检（K210）

> 本仓库只保留期末综合实验【场景2 设备巡检】的代码、实车固件与少量协议/恢复资料。
> 早期课程内容、安装包与视频已移出活动目录：Git 历史分支 `archive/full-main-20261209`
> 和仓库外归档 `E:\ZJU_Projects\Coding\_wheeltec-archive-20261209\` 可找回。

## 从哪开始

- **接手的 AI / 新会话**：先读
  [`mission/device-inspection/ai-handoff.md`](mission/device-inspection/ai-handoff.md)
  （现状、板上文件、下一步标定、实测坑），再看根 [`AGENTS.md`](AGENTS.md) 的红线。
- **人看的总入口**：[`mission/device-inspection/README.md`](mission/device-inspection/README.md)。
- 验收/答辩时间线与清单：[`mission/defense-timeline.md`](mission/defense-timeline.md)。

## 任务

3 m 巡线 → AprilTag 到站停车 → 读 eTM-3010 数字电源（V/A/W 三行红色七段，读哪行老师现场定）
+ 指针压力表 → 确认后继续，含避障、掉头、返回。评分：数字表 45%、避障/返回/初始化 40%、AprilTag 10%、指针表 5%。

**只改 K210 脚本，C10B/C50C 固件不动**，动作复用现有 14 字节帧的 `start` 字段。

## 目录

| 路径 | 内容 |
|---|---|
| [`mission/device-inspection/`](mission/device-inspection/) | 期末全部资产 |
| `…/k210/` | K210 主脚本 `recognize_gauge_k210.py`、备选路标脚本、各模式说明 |
| `…/prototype/` | PC 算法原型（数字表/压力表/标记/红绿灯） |
| `…/sim/` | 离线仿真、帧级闭环与 `test_task_logic.py` 回归测试 |
| `…/photos/` | eTM-3010 与场地实拍、读数真值清单 |
| `…/sdk-reference/` | 精选 CanMV SDK 源码参考 |
| `…/tools/k210-serial/` | K210 串口上传/抓取/监控脚本 |
| [`firmware/c10b/`](firmware/c10b/)、[`firmware/c50c/`](firmware/c50c/) | 实车双板 Keil 工程（只读、GBK；C50C Target `Mec_Car`） |
| [`firmware/prebuilt-hex/`](firmware/prebuilt-hex/) | 2026-11-30 验证过的 C10B/C50C hex/bin，FlyMcu 可直接烧 |
| [`firmware/flash-tool/`](firmware/flash-tool/) | FlyMcu + CH9102 驱动与教程 |
| [`firmware/baseline-k210/`](firmware/baseline-k210/) | 巡线基线脚本（帧格式参考） |
| [`firmware/wiring-and-lab-notes.md`](firmware/wiring-and-lab-notes.md) | K210↔C10B 接线与串口说明 |
| [`recovery/`](recovery/) | 换板恢复清单、电压安全闸与事故记录 |
| [`docs/serial-protocol.md`](docs/serial-protocol.md) | C10B↔C50C 串口帧协议 |
| [`docs/k210-development.md`](docs/k210-development.md) | K210/CanMV 开发规范：内存、视觉 API、串口定时器、烧录部署、故障速查与官方链接 |
| `local/k210/` | 本机 K210 IDE/镜像/模型（`.gitignore` 排除） |

## 常用命令

```powershell
# 离线逻辑回归（应输出 8 条 PASS）
cd mission/device-inspection/sim
python test_task_logic.py

# 上传 K210 主脚本（COM 口按实际，2026-12-07 为 COM7）
cd mission/device-inspection
.\tools\k210-serial\k210_upload.ps1 -Port COM7 `
  -File ".\k210\recognize_gauge_k210.py" -Dest /flash/main.py
```

烧 C 固件：用 `firmware/prebuilt-hex/*.hex` + FlyMcu，或 Keil 打开
`firmware/c50c/USER/WHEELTEC.uvprojx`（Target `Mec_Car`）Rebuild + LOAD。

## Git

- `final-scene2`：期末精简线（本地 `main` 跟踪它）；`archive/full-main-20261209`：精简前完整课程历史。
- 远端 `main` 是无共同祖先的早期中期发布版，未改动；另有 `midterm-2026` 标签与
  `fix/ultrasonic-response-stability` 分支。
- 本机 git 给 github.com 固定了失效代理 `127.0.0.1:7897`，代理没开时用
  `git -c http.https://github.com/.proxy= push ...` 直连。
