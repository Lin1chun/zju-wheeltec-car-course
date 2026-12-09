# 实车固件与烧录底座

期末识别功能在 [`../mission/device-inspection/`](../mission/device-inspection/) 开发；
本目录只保留实车运行所需的 C 固件、巡线基线脚本、烧录工具和接线资料。
**期末约定：不改 C10B/C50C。** 编码与安全红线见根 [`AGENTS.md`](../AGENTS.md)。

## 目录

| 路径 | 说明 |
|---|---|
| [`c10b/`](c10b/) | K210 转接板（C10B）Keil 工程：收 K210 14 字节帧并转发底盘；`Core/Src/main.c` 为 UTF-8 例外 |
| [`c50c/`](c50c/) | 主控（C50C）Keil 工程，麦轮 Target `Mec_Car`；含电机/超声/舵机/安全闸，GBK 编码 |
| [`prebuilt-hex/`](prebuilt-hex/) | 2026-11-30 编译验证的 `C10B-k210-*.hex`、`C50C-Mec_Car-*.hex/.bin`，FlyMcu 直接烧 |
| [`flash-tool/`](flash-tool/) | FlyMcu、CH9102 串口驱动与烧录教程 |
| [`baseline-k210/`](baseline-k210/) | 巡线/颜色基线 MicroPython（注意注释串口版是 13 字节旧帧，勿与现 C10B 配套） |
| [`wiring-and-lab-notes.md`](wiring-and-lab-notes.md) | K210↔C10B 接线、串口与视觉实训记录（§4 为接线） |
| [`k210-lab-guide.pdf`](k210-lab-guide.pdf) | K210 视觉实训参考指导书（2026-11-12） |

## 烧录

1. 接线与电压核对见 [`../recovery/post-replacement-checklist.md`](../recovery/post-replacement-checklist.md)。
2. 免编译：FlyMcu 选 `prebuilt-hex/` 对应 hex，串口 115200，DTR/RTS 按板子一键下载电路设置。
3. 改代码：Keil 打开 `c50c/USER/WHEELTEC.uvprojx`，Target 选 `Mec_Car`，**Rebuild** 后 LOAD；C10B 同理。
4. 烧完先架空验证自检与轮子响应，再落地慢速，详见恢复清单。

帧格式见 [`../docs/serial-protocol.md`](../docs/serial-protocol.md)。
