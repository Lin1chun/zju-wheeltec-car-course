# K210 课程参考资料

本目录归档老师于 2026-11-16 发布的 K210 视觉课程资料。原始文件内容不改写；
需要修改的课程参数和操作说明写在 `docs/16-k210-vision-lab.md`。

## 目录

| 目录/文件 | 内容 |
|---|---|
| `course/` | 2026-11-12《K210 视觉实训参考指导书》 |
| `vendor/quick-start/` | 野火 K210 最新版快速使用手册与在线文档链接 |
| `vendor/hardware/` | K210 初款/新款尺寸、位号、器件值与外壳资料 |
| `vendor/chip/` | Kendryte K210 数据手册、编程指南和测试板资料 |
| `toolchain/` | CanMV 镜像烧录方法、wheeltc C50C K210 测试工程使用指南 |

厂商教程中的 82 个 Python 例程归档到 `references/k210/vendor-examples/`；
课程巡线脚本归档到 `references/k210/k210-traffic-turn/`。安装包、镜像、SDK、
AI 模型、硬件 RAR 和参考固件体积较大，放在被 Git 忽略的 `local/k210/`。

## 使用顺序

1. 先阅读 `course/` 中的课程指导书；
2. 按 `docs/16-k210-vision-lab.md` 安装 IDE、驱动并检查 TF 卡；
3. 用 `vendor-examples/` 的基础例程确认相机、LCD 和 IDE；
4. 再阅读课程巡线脚本和串口协议；
5. 最后编译 C10B/C50C 测试工程并进行实车验证。

## 来源与状态

- 原始来源：桌面导入的 `K210课程参考资料`；
- 导入日期：2026-11-16；
- 厂商资料版本：README 标注 V1.0/V1.1，快速手册最新文件日期为 2025-05-23；
- 课程状态：参考资料已归档，K210 视觉实验尚未在本仓库完成实车验收。

版权归 WHEELTEC、Kendryte/CanMV 和浙江大学课程组所有，仅限本项目组内部课程学习。
