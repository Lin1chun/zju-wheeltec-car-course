# 野火 K210 CanMV 厂商例程

本目录原样归档老师 2026-11-16 发布的野火 K210 例程，保留原有
`01-Basics` 到 `10-KPU` 的分类。共 82 个 Python 脚本，以及例程所需模型和说明。

- `01-Basics`：MicroPython 基础；
- `02-Hardware`：摄像头、LCD、按键、LED、SD 卡、定时器和串口；
- `03-Drawing`：基础绘图；
- `04-GUI`：界面控件；
- `05-Feature-Detection`：边缘、直线、圆、矩形和模板匹配；
- `06-Codes`：条形码、二维码和 Data Matrix；
- `07-Color-Tracking`：颜色跟踪与黑线巡线；
- `08-April-Tags`：AprilTag；
- `09-Micropython-Basics`：CRC、文件、JSON、线程和内存示例；
- `10-KPU`：人脸、人体、物体识别等 KPU 模型示例。

厂商示例默认使用其对应版本的 CanMV 固件。板卡固件不一致时，API、内存分配或
模型格式都可能不兼容。`*.kmodel` 只保留在本机，不提交到 Git；完整模型包位于
`local/k210/ai-models/KPU.zip`。
