# K210 交通灯巡线测试工程

本目录保存老师 2026-11-12 发布的 K210 三板联调厂商测试工程源码，用于下一次
课程 K210 视觉实验。它是**参考测试工程**，不是仓库已验收的期中版本。

## 内容

| 目录 | 内容 |
|---|---|
| `c10b-course-k210/` | C10B 接收 K210 串口并转发到 C50C 的 Keil 工程 |
| `c50c-k210/` | C50C 巡线 PID、颜色动作、超声停车和多车型工程 |

K210 Python 脚本位于
`references/k210/k210-traffic-turn/linefollow_colour_k210.py`。

## 构建

| 工程 | Target |
|---|---|
| `c10b-course-k210/MDK-ARM/C10B.uvprojx` | `C10B` |
| `c50c-k210/USER/WHEELTEC.uvprojx` | `Mec_Car` |

Keil 中先核对 STM32 型号、Pack、Flash 算法和 Target，再执行 Rebuild。
本目录过滤掉了 `OBJ/`、`.uvguix.*`、`DebugConfig/`、`.vscode/`、目标文件、
hex/bin/axf 和编辑器缓存。需要临时参考的厂商预编译文件保存在本机
`local/k210/reference-builds/`，不纳入 Git。

## 状态

- 源码来自厂商测试包，按原文件内容归档；
- 未在本仓库重新完成 T1–T10 测试矩阵；
- 不得把默认巡线参数或颜色阈值标记为课程最终答案；
- 修改协议时必须同步更新 C10B、C50C 和 `docs/07-serial-protocol.md`。

操作与预习步骤见 `docs/16-k210-vision-lab.md`。
