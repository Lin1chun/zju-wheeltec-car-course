# 参考资料 · CanMV K210 SDK 关键源码（只读）

这里放从课程资料包里的 K210 CanMV SDK 源码包解出的**关键源文件**，用于给
`vision-capabilities.md`、两份 K210 脚本和验证报告提供可核对的依据
（文中引用了行号）。**不是本项目的代码，不要改。**

| 文件 | 来源路径（tar 内） | 用途 |
|---|---|---|
| `imlib_config.h` | `components/micropython/port/src/omv/boards/MAIX/imlib_config.h` | 确认课程镜像启用了哪些图像能力（find_circles/apriltags/qrcodes/template/...） |
| `py_image.c` | `components/micropython/port/src/omv/py/py_image.c` | Python 绑定的参数/返回语义。关键：`find_apriltags` ROI 必须 < 65536 像素（约 L4859 断言）；`find_template` 只返回矩形/None，不返回 NCC 分数；`resize` 灰度非等比缩小有 bug |
| `sensor.c` | `components/micropython/port/src/omv/sensor.c` | 帧缓冲/分辨率相关（QVGA vs VGA 内存代价） |
| `apriltag.c` | `components/micropython/port/src/omv/img/apriltag.c` | AprilTag 家族码表（`tag36h11` 587 条码字）与检测/解码实现；已提取码本到 `prototype/apriltag_codes.py` |
| `qrcode.c` | `components/micropython/port/src/omv/img/qrcode.c` | `find_qrcodes` 实现（兼容真 QR 时参考） |
| `check_k210_api.py` | 本目录脚本 | 按字符串粗查 `py_image.c` 里 API 是否存在的辅助脚本（注意：C 源码里方法名是 `MP_QSTR_` 形式，早期版本会全部误报 MISSING，仅作辅助） |

## 重新解压方法

原始压缩包在本地工具区（被 git 忽略）：
`local/k210/images-and-sdk/SDK/k210-canmv.tar.gz`（约 696 MB）。

```powershell
$py = "C:\Users\70336\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe"
& $py -c "import tarfile; t=tarfile.open(r'local\k210\images-and-sdk\SDK\k210-canmv.tar.gz','r:gz'); t.extract('k210-canmv/components/micropython/port/src/omv/py/py_image.c', r'mission\device-inspection\sdk-reference')"
```

## 许可

这些文件来自 CanMV/OpenMV 工程（MIT）与 AprilTag（BSD-2-Clause）、quirc 等第三方库，
保留原文件头部版权声明；仅作课程学习/溯源使用，不要作为本项目源码分发或修改后再分发。
