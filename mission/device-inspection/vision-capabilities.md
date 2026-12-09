# 00 · K210 视觉能力与限制（CanMV / MaixPy 固件速查）

> 状态：2026-11-30 初稿，静态资料调研。硬件已于 2026-11-30 换板恢复（C50C 电压/自检正常），
> 但本文所有板端结论仍以**实车验证**为准；凡标「需实测」的条目，都只是源码/例程层面的
> 事实或推断，不能当作已验证的数字。
>
> 本文用途：给综合实验「K210 识别」两个候选方案（A 二维码+压力表 / B 路标+动作）
> 的选型、脚本实现和测试计划提供依据。涉及性能的结论一律不给预期 FPS，
> 以 CanMV IDE 实测为准。

路径约定：

- **仓库根** = `E:\ZJU_Projects\Coding\zju-wheeltec-car-course`
- **任务目录** = `mission/device-inspection`
- 文中 `sdk-reference/…`、`photos/…`、`prototype/…` 相对**任务目录**；
  `firmware/…`、`docs/…` 相对**仓库根**。

---

## 1. 平台与固件背景

### 1.1 硬件与固件

| 项目 | 内容 | 出处 / 说明 |
|---|---|---|
| 视觉模块 | K210 AI 视觉相机（野火 K210 相机套件） | `firmware/K210课程资料包/README.txt`（版本 V1.1，2024-03-28） |
| 固件 | CanMV K210（MaixPy 微 Python + OpenMV 系 `image` API） | 镜像 `firmware/K210课程资料包/3-镜像与SDK/镜像/canmv_202406.bin`；本机另在 `local/k210/images-and-sdk/镜像/` 有同名备份（`local/` 为 gitignore 的本地工具区） |
| SDK 源码包 | `firmware/K210课程资料包/3-镜像与SDK/SDK/k210-canmv.tar.gz`（约 696 MB，12126 个文件） | 本次调研解压出的关键文件见 `sdk-reference/` |
| 图像库配置 | tar 内 `k210-canmv/components/micropython/port/src/omv/boards/MAIX/imlib_config.h` | 本文 §1.3 的能力清单依据 |
| Python 绑定 | tar 内 `…/omv/py/py_image.c`（7230 行）、`…/omv/py/py_sensor.c`、`…/omv/sensor.c` | `sdk-reference/` 下有对应拷贝（文件名 `py_image.c`/`sensor.c`） |
| 课程基线脚本 | `firmware/baseline-k210/linefollow_colour_k210.py` | 老师 11-12 版 + 11-23 数据冻结修复；RGB565 QVGA、`find_blobs`、50 ms 定时器只置标志 |
| PC 原型 | `prototype/marker_decode.py`、`gauge_read.py` | 已解出 A2/A3=id2、A4/A5=id1；A1 读数约 0.015 MPa（详见 02 目录验证报告） |

**镜像与源码是否逐字节对应，资料里没有说明。** 本文以 `sdk-reference/` 中的源码为准；
实际板子上 API 是否存在、行为是否一致，应在 CanMV IDE 里用 `import image; dir(image)`、
小脚本逐项冒烟确认（`sdk-reference/check_k210_api.py` 只是按字符串粗查的辅助脚本，
对 `MP_QSTR_` 形式的 C 源码会误报 MISSING，不能当结论用——本次已发现该脚本在
`py_image.c` 上全部报 MISSING，实际方法都在）。

### 1.2 运行环境（MaixPy / CanMV 而非标准 OpenMV IDE 固件）

- 相机：`sensor.reset()` / `set_pixformat(sensor.RGB565|GRAYSCALE)` / `set_framesize(...)` /
  `skip_frames()`；支持 `sensor.reset(dual_buff=True)`（例程 `02-Hardware/camara.py`）。
- 显示：`lcd.init()`、`lcd.display(img)`；GUI 例程在 `04-GUI/`。
- 外设：`from machine import UART, Timer`；`from fpioa_manager import fm`；`from maix import GPIO, KPU`；
  `board.board_info`。
- 内存：`gc.mem_free()`（Python 堆）、`maix.utils.heap_free()`（MaixPy 堆）、
  `maix.utils.gc_heap_size()`（可设置，例程 `09-Micropython-Basics/demo_set_gc_heap_size.py` 示例 1 MB）。
- 帧率：`time.clock()` 的 `tick()/fps()`；**IDE 连机运行时约只有脱机一半速度**
  （例程 `07-Color-Tracking/black_grayscale_line_following.py` 末尾原注释），
  所以 IDE 里看到的 FPS 不能直接当脱机性能。

### 1.3 `imlib_config.h` 启用的图像能力（课程镜像按非 MINIMUM 构建）

`imlib_config.h` 的结构是：若 `CONFIG_MAIXPY_OMV_MINIMUM` 为真则只保留最小功能（`OMV_MINIMUM`），
否则（`#else` 分支）启用下列模块。课程镜像实际可用性有两个旁证：

1. 老师基线脚本在真实 K210 上跑 `img.find_blobs(...)` 巡线（`linefollow_colour_k210.py` L236、
   L262），而 `find_blobs` 在 `py_image.c` 中被包在 `#ifndef OMV_MINIMUM` 里 —— 说明课程镜像
   **不是** MINIMUM 构建；
2. `imlib_config.h` `#else` 分支显式 `#define` 了 `IMLIB_ENABLE_FIND_CIRCLES`、
   `IMLIB_ENABLE_FIND_RECTS`、`IMLIB_ENABLE_APRILTAGS` 等。

`#else` 分支启用清单（按源码原文归类）：

| 类别 | 启用项 |
|---|---|
| 二值/形态学 | `IMLIB_ENABLE_BINARY_OPS`（binary/invert/and/or/xor/erode/dilate/open/close）、`IMLIB_ENABLE_MORPH`、`IMLIB_ENABLE_FLOOD_FILL` |
| 数学/滤波 | `IMLIB_ENABLE_MATH_OPS`、`MEAN`、`MEDIAN`、`MODE`、`MIDPOINT`、`GAUSSIAN`、`LAPLACIAN`、`BILATERAL`、`CARTOON`、`REMOVE_SHADOWS`、`CHROMINVAR`、`ILLUMINVAR` |
| 几何变换 | `IMLIB_ENABLE_LINPOLAR`（极坐标展开）、`IMLIB_ENABLE_LOGPOLAR`、`IMLIB_ENABLE_ROTATION_CORR`、`IMLIB_ENABLE_GET_SIMILARITY` |
| 特征检测 | `IMLIB_ENABLE_FIND_LINES`、`IMLIB_ENABLE_FIND_LINE_SEGMENTS`、`IMLIB_ENABLE_FIND_CIRCLES`、`IMLIB_ENABLE_FIND_RECTS` |
| 码识别 | `IMLIB_ENABLE_QRCODES`（源码注释“14 KB”）、`IMLIB_ENABLE_APRILTAGS`（“64 KB”）、`IMLIB_ENABLE_DATAMATRICES`（“26 KB”）、`IMLIB_ENABLE_BARCODES`（“42 KB”） |
| 其它 | `IMLIB_ENABLE_LENET`、`IMLIB_ENABLE_CNN`、`IMLIB_ENABLE_FAST`、`IMLIB_ENABLE_HOG`、`IMLIB_ENABLE_SELECTIVE_SEARCH`、`IMLIB_ENABLE_FIND_DISPLACEMENT`、`IMLIB_ENABLE_YUV_LAB_FUNC`（未定义 `CONV_YUV_FAST` 时） |

注：括号里的 KB 数是源码注释给出的量级参考，不是本板实测内存占用。
`find_blobs`、`find_template`、`find_features`、`find_eye`、`find_keypoints` 等没有单独的
`IMLIB_ENABLE_*` 宏，它们由 `py_image.c` 的 `#ifndef OMV_MINIMUM` 控制，随非 MINIMUM 构建启用。

### 1.4 内存：K210 8 MB 不是“想用多少用多少”

K210 芯片标称 8 MB 片上 SRAM（以芯片手册为准），但课程固件里三块内存要共享：
**帧缓冲（framebuffer）**、**fb_alloc 临时区**（各识别算法用）、**MicroPython 堆**。

`sdk-reference/sensor.c` L1177、L1189 显示：每设一次 framesize，会同时分配

```
MAIN_FB()->pixels : w * h * OMV_INIT_BPP   // OMV_INIT_BPP = 2（RGB565 显示帧缓冲）
MAIN_FB()->pix_ai : w * h * 3              // 给 AI/DMA 的 3 字节/像素缓冲（总是分配）
```

即**每个帧缓冲至少 5 字节/像素**（`sensor.c` L1177–L1189；`OMV_INIT_BPP=2` 见 tar 内
`…/boards/MAIX/omv_boardconfig.h`）。`sensor.reset(dual_buff=True)` 时按
`SENSOR_BUFFER_NUM`（板级配置）再乘一份。估算：

| 分辨率 | 像素数 | 单缓冲下限（×5 B） | 双缓冲下限（×2） |
|---|---:|---:|---:|
| QQVGA 160×120 | 19 200 | ≈ 94 KiB | ≈ 188 KiB |
| QVGA 320×240 | 76 800 | ≈ 375 KiB | ≈ 750 KiB |
| VGA 640×480 | 307 200 | ≈ 1500 KiB | ≈ 3000 KiB |

> 以上是**按源码分配公式算的下限**，不含 lcd、KPU、`xalloc` 出来的图像、fb_alloc 临时区。
> 实际可用堆用 `maix.utils.heap_free()` / `gc.mem_free()` 在 IDE 里读，别用估算值当结论。

另外两个内存“大头”：

- **AprilTag**：`sdk-reference/apriltag.c` L11825–L11831 明确按
  `resolution * (1+1+2+1)`（即 **5 B/像素**）申请 fb_alloc 临时区，所以 ROI 越大越吃内存；
- `to_grayscale(copy=True)` / `crop()` / `resize()` 都会 `xalloc` 新图像
  （`py_image.c` L852–L907、L1224–L1373、L5622–L5778）。QVGA 上每次多分配一张图就是
  几十~三百 KB，**每帧反复 copy/crop 会造成 MicroPython 堆压力与碎片**——项目里已吃过
  “定时器中断里 `struct.pack` 反复分配 → 堆碎片 → 串口静默停发”的亏（见
  `firmware/README.md` 与根 `AGENTS.md` §8A），板端脚本应尽量避免每帧新分配大对象，
  至少 `gc.collect()` 并复用模板对象。

> **2026-12-07 板端实测补充（Embedfire_CAM_Board，`MicroPython v1.0.5-19-g530015c`）**：
> `to_grayscale(copy=True)` 与 `to_rgb565(copy=True)` 在 QVGA RGB565 下**必定抛**
> `Out of normal MicroPython Heap Memory`，与剩余堆无关；`img.copy()` 后的原地
> `to_grayscale()` 正常。另外 `gc.mem_free()` 报 589 KB 时 `bytearray(19456)` 就失败、
> `bytearray(16384)` 成功，连续小块合计能吃到约 390 KB —— 这版堆**对大块分配极不友好**，
> 写脚本时一律假设“单次分配别超过十几 KB”，整幅副本靠 `copy()`（走另一条分配路径）。
> 相关故障复盘见 `k210/README.md` §7.6。

### 1.5 传感器与可用分辨率

`sensor.c` L54–L86 的 `resolution[][]` 表与 tar 内 `…/omv/py/py_sensor.c` 暴露的 framesize 常量对应
（本任务目录 `sdk-reference/` 未单独解出 `py_sensor.c`，用 tar 内路径）：
`QQQQVGA 40×30`、`QQQVGA 80×60`、`QQVGA 160×120`、`QVGA 320×240`、`VGA 640×480`、
`HQVGA 240×160`、`QVGA2/LCD 128×160`、`B240X240`、`WVGA/SVGA` 等（`sensor.c` L54–L86 的
`resolution[][]` 表同源）。可配置的 sensor 类型含 OV2640/OV7725/OV9650 等（`py_sensor.c` 常量表），
**本机相机具体 sensor 型号与镜头参数以 `sensor.get_id()` / 实物为准**——例程注释里的
“OV7725 + 2.8 mm 镜头”是 OpenMV 原始例程遗留，未必等于课程相机。
`set_windowing((x,y,w,h))` 可裁剪取景（`sensor.c` L1256–L1273），但**帧缓冲仍按
`set_framesize` 的尺寸分配**，windowing 不会省内存，只省算法扫描面积。

---

## 2. 逐项能力速查

每项统一按「用途 → API（取自本任务目录 `sdk-reference/py_image.c` 与课程例程原文）→
关键参数 → 性能/内存注意 → 对本项目适用性」写。例程路径均相对仓库根
`firmware/K210课程资料包/1-教程文档_例程源码/例程/`。

### 2.1 `find_blobs` —— 颜色/灰度色块（连通域）

**用途**：按阈值找连通色块，是最便宜、最常用的候选检测器。黑线巡线、颜色色卡、
表盘亮区/路标深色块筛选都用它。

**API**（`py_image.c` L4124–L4179；例程 `07-Color-Tracking/single_color_code_tracking.py`、
`black_grayscale_line_following.py`）：

```python
# RGB565 图像：LAB 六元组阈值
img.find_blobs([(30, 100, 15, 127, 15, 127)],          # L_min,L_max,A_min,A_max,B_min,B_max
               roi=(0, 0, 320, 240), x_stride=2, y_stride=1,
               pixels_threshold=100, area_threshold=100,
               merge=True, margin=10, invert=False)

# GRAYSCALE 图像：单区间二元组阈值（例程原文 [(0, 64)] 找黑线；[(128,255)] 找白线）
img.find_blobs([(0, 64)], roi=(0, 200, 240, 40), merge=True)
```

**关键参数**：`thresholds`（RGB565=LAB 列表；灰度=区间列表，`code()` 是多阈值位掩码）、
`roi`、`x_stride`（默认 2，跳列）、`y_stride`（默认 1）、`pixels_threshold`（默认 10）、
`area_threshold`（默认 10）、`merge`、`margin`、`invert`。

**返回对象**（本固件实际字段，`py_image.c` L4049–L4063）：
`rect() x() y() w() h() pixels() cx() cy() rotation() code() count() area() density()`。
**注意**：本固件没有 `corners()` / `elongation()` / `major_axis_line()` / `min_corners()`
（这些是 OpenMV 4.x 文档里的字段），按形状分类只能用 `rect`/`pixels`/`density` 等。

**性能/内存注意**：结果列表在 Python 堆；`x_stride` 增大、ROI 缩小、`pixels_threshold`
提高都能降开销；`merge=True` 会合并相邻块。RGB565 的 LAB 阈值比灰度慢，能用灰度就别用彩色。

**对本项目**：
- 方案 A：表盘定位的**回退**路径——白表盘亮区 + 外接框近正方 + `density≈π/4≈0.785` 打分
  （PC 原型 `gauge_read.py` 的 `find_face()` 就是这套思路，可平移）；
- 方案 B：黑白路标是“白纸上的深色大形状”，用灰度 `[(0,64)]` 找深色主块；
  彩色总表 B1 用蓝/红/黄 LAB 阈值（阈值需按现场光照标定）；
- 巡线：沿用老师脚本的黑色阈值 `(0,15,-128,127,-128,127)`（RGB565 LAB）或灰度 `[(0,64)]`。

### 2.2 `find_circles` —— Hough 圆

**用途**：找圆（表盘、圆形路标），也可作为“多边形块”的粗候选。

**API**（`py_image.c` L4350–L4394；例程 `05-Feature-Detection/find_circles.py`）：

```python
img = sensor.snapshot().lens_corr(1.8)        # 例程原文：先做镜头矫正
for c in img.find_circles(threshold=2000, x_margin=10, y_margin=10, r_margin=10,
                          r_min=2, r_max=100, r_step=2):
    img.draw_circle(c.x(), c.y(), c.r(), color=(255, 0, 0))
# 返回对象：x() y() r() magnitude() / circle()
```

**关键参数**：`roi`、`x_stride=2`、`y_stride=1`、`threshold=2000`（Hough 累加器阈值，
越大越少）、`x_margin/y_margin/r_margin=10`（相近圆合并）、`r_min=2`、
`r_max=min(roi.w/2, roi.h/2)`（源码自动夹紧）、`r_step=2`。

**性能/内存注意**：
- 例程注释（`find_circles.py` L6–L7、L31–L32）：**只找完全在图像/ROI 内的圆，
  出界的圆会被忽略**；缩小待测半径范围能“大幅提速”（`r_step` 调大、`r_min/r_max` 夹紧）；
- 例程默认 QQVGA，并用 `lens_corr(1.8)`（2.8 mm 镜头参考值）；
- QVGA 全画面 + 大半径范围开销明显高于 QQVGA，**必须实测**（`time.clock().fps()`
  与单次调用前后 `time.ticks_ms()`）；灰度比 RGB565 快（例程 L12 原注释“grayscale is faster”）。

**对本项目（方案 A 主力）**：
- 表盘在画面里必须是**整圆**（PC 原型/01 已确认 A1 贴脸拍会超出 QVGA 画幅，实车应让表盘占
  画面约 1/3~2/3）；
- 建议灰度 QVGA + ROI 限定在表盘可能出现区域，`r_min/r_max` 按实车标定（A1 这类表在
  QVGA 下预计 r≈40~100 px，只是起点值，需实测）；
- 表盘外圈黑橡胶/金属边框可能同时检出多个圆，按 `magnitude` 最大 + 半径范围过滤；
- 失败回退 `find_blobs` 亮区（见 2.1）。

### 2.3 `find_rects` —— 四边形/矩形

**用途**：找四边形。源码用的是 AprilTag 的 quad threshold，例程注释称其对镜头畸变、
圆角矩形都很稳，比 Hough 方法好；副作用是“小半径圆也会被当成矩形”。

**API**（`py_image.c` L4485–L4521；例程 `05-Feature-Detection/find_rects.py`）：

```python
for r in img.find_rects(threshold=10000):
    img.draw_rectangle(r.rect(), color=(255, 0, 0))
    for p in r.corners(): img.draw_circle(p[0], p[1], 5, color=(0, 255, 0))
# 返回对象：rect() corners() x() y() w() h() magnitude()
```

**关键参数**：`roi`、`threshold`（默认 1000；例程用 10000 滤掉低边缘强度噪声）。
**性能**：例程 QQVGA；边缘越强、目标越大，threshold 越高越干净。

**对本项目**：路标里的“停”是八边形、“限速 10”是圆形，**不是矩形**；`find_rects` 可做
“卡片/外框”候选或彩色总表的板卡边界检测，但作为路标分类主力不可靠（`.rect()` 只是外接框，
角点对八边形也不等于 8 个角）。**不作为首选，仅备选。**

### 2.4 `find_lines` / `find_line_segments` —— 直线/线段

**用途**：检测直线（巡线、表盘刻度、指针方向）；`find_lines` 是无限长直线，
`find_line_segments` 是有限线段（LSD）。

**API**（`py_image.c` L4184–L4270；例程 `05-Feature-Detection/find_lines.py`）：

```python
# find_lines: roi, x_stride=2, y_stride=1, threshold=1000,
#             theta_margin=25, rho_margin=25
for l in img.find_lines(threshold=1000, theta_margin=25, rho_margin=25):
    img.draw_line(l.line(), color=(255, 0, 0))

# find_line_segments: roi, merge_distance=0, max_theta_diff=15
# （LSD 算法，线段非无限长）
```

返回对象有 `x1() y1() x2() y2() line() length() magnitude() theta() rho()`（`py_image.c` L3882–L3894）。

**对本项目**：巡线可用；**压力表指针不建议用直线检测**——指针短而细，刻度、数字边缘、
表盘反光都会形成线，还要额外做“过圆心”筛选，不如极坐标 `get_pixel` 扫描稳。仅作为
`get_pixel` 方案失败时的对照/备选。

### 2.5 `find_template` —— 归一化互相关（NCC）模板匹配

**用途**：在图像里找与模板最相似的位置，做“候选→分类”的一步。

**API**（`py_image.c` L5333–L5373；例程 `05-Feature-Detection/template_matching.py`）：

```python
from image import SEARCH_EX, SEARCH_DS
template = image.Image("/sd/template.bmp")
template.to_grayscale()
r = img.find_template(template, 0.70, step=4, search=SEARCH_EX)  # roi=(10,0,60,60) 可选
if r:
    img.draw_rectangle(r)
```

**关键事实与限制**（源码 + 例程注释原文）：

| 事实 | 出处 |
|---|---|
| 模板与图像都会按灰度处理；**模板应是小尺寸灰度图，例程建议约 32×32** | `template_matching.py` L26–L29 |
| `ROI` 必须 **≥ 模板**且 **≤ 图像**，否则抛异常 | `py_image.c` L5342–L5348 |
| `step` 默认 2；`search` 默认 `SEARCH_EX` | `py_image.c` L5350–L5351 |
| **`SEARCH_DS`（钻石搜索）会忽略 `step` 和 `roi`** | `template_matching.py` L44 原注释 |
| `SEARCH_EX` 的例程注释写“最大分辨率 QQVGA” | `template_matching.py` L20–L21 |
| 返回值只有 `(x,y,w,h)` 或 `None`，**没有相关系数** | `py_image.c` L5362–L5371 |
| 例程对 NCC 可靠性的直接评价：“NCC is not all to useful”、“needs to be reworked … in its current state is inadequate” | `template_matching.py` L4–L9 |

**性能/内存注意**：`SEARCH_EX` 是滑动窗口相关，开销≈ `(ROI 像素 × 模板像素 / step²)`；
在 QVGA 全画面上搜 36/48 px 模板会很慢，**只能在候选框的小 ROI 上做**（例如 48×48 候选对
48×48 模板、`step=1`、`roi=(0,0,48,48)`，只算一个位置）。

**对本项目（方案 B 的关键实现点）**：
1. 建议用途是**分类器**而不是检测器：先 `find_blobs` 拿到候选框，`crop`+`to_grayscale`+
   `resize(48,48)` 归一化（注意：PC 原型用 48×48，任务拆解里 K210 模板计划 36×36——
   **候选归一化尺寸必须与模板尺寸一致**，否则尺度失配，这是实现时要先统一的常量）；
2. 本固件 `find_template` 只给“过/不过”，**拿不到分数**。多类别分类要么给每类设
   标定好的阈值（阈值阶梯），要么自己在 36/48 px 小图上用 `get_pixel` 算 NCC 取分数
   （见 §2.9 的开销说明），要么改用 `get_similarity`（存在该 API，但返回
   mean/stdev/min/max 的相似度统计，语义需实测，不能直接当分类分数）；
3. 黑白打印件与彩色总表的同一路标外观差异大，模板要**两种外观都放**，
   并做交叉验证（PC 原型 W4 任务已包含该要求）；
4. **压力表读数不要用模板匹配**：指针角度是连续量，模板给不出连续读数；光照/反光/透视变化
   下 NCC 稳定性差（例程自己都写了不可靠）。

### 2.6 `find_qrcodes` —— 真 QR 码

**用途**：识别标准 QR 码并取 `payload`。老师给的“二维码”实际是 AprilTag（PC 已证实），
真 QR 只作兼容项。

**API**（`py_image.c` L4651–L4694；例程 `06-Codes/qrcodes_with_lens_corr.py`）：

```python
sensor.set_pixformat(sensor.GRAYSCALE)
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_gain(False)
for code in img.find_qrcodes():
    img.draw_rectangle(code.rect(), color=127)
    print(code.payload())
```

返回对象：`rect() corners() payload() version() ecc_level() mask() data_type() eci()`
及 `is_numeric()/is_alphanumeric()/is_binary()/is_kanji()`（`py_image.c` L4527–L4649）。

**关键注意**：
- 例程文件名是 `qrcodes_with_lens_corr`，但正文注释又写“without needing lens correction”；
  而 AprilTag 例程反复强调“Unlike find_qrcodes the find_apriltags method does not need lens
  correction”（`08-April-Tags/find_apriltags*.py` 原注释）——**稳妥做法是 QR 模式先试
  `lens_corr(1.8)`，特别是在画面边缘/近距离**；`lens_corr` 是整幅重采样，开销大，只在
  QR 兼容模式用；
- 例程用**灰度 QVGA**、关闭自动增益防过曝；
- `payload` 长度受 MicroPython 字符串/内存限制，实际长度需实测。

**对本项目**：方案 A 的兼容开关。若老师最终真用 QR，靠近+对正+灰度+必要时 lens_corr 再打；
不要指望远距离小 QR（对比度/像素不足）。

### 2.7 `find_apriltags` —— AprilTag（方案 A 主力，可直接用）

**用途**：识别 AprilTag 家族并返回 ID/旋转/角点。

**API**（`py_image.c` L4853–L4914；例程 `08-April-Tags/find_apriltags.py`）：

```python
sensor.set_pixformat(sensor.RGB565)      # 灰度也可（max_res 例程用 GRAYSCALE）
sensor.set_framesize(sensor.QQVGA)      # 例程原文：分辨率再大就内存不足
sensor.set_auto_gain(False)             # 必须关，防止过曝
sensor.set_auto_whitebal(False)
img = sensor.snapshot()
for tag in img.find_apriltags(families=image.TAG36H11):
    img.draw_rectangle(tag.rect(), color=(255, 0, 0))
    print(tag.id(), 180 * tag.rotation() / math.pi)   # rotation 单位：弧度
```

**返回对象**（`py_image.c` L4697–L4841）：`rect() corners() x() y() w() h() id() family()
cx() cy() rotation() decision_margin() hamming() goodness() x/y/z_translation()
x/y/z_rotation()`。其中 `rotation()` 返回的是 `z_rotation`（弧度）；`decision_margin` 在
封装里已归一化到 0~1（`apriltag.c` L11957）；`hamming` 是纠错位错误数。

**必知硬限制**：
1. **ROI 像素数必须 < 65536**，否则抛
   `The maximum supported resolution for find_apriltags() is < 64K pixels.`
   （`py_image.c` L4859）。**QVGA 全幅 320×240=76800，超限！** 所以 QVGA 下必须传
   `roi=(…)` 把面积压到 64K 以下（如 320×200=64000、240×240=57600），或者用
   `set_windowing((240,240))`，或者直接用 QQVGA（160×120=19200）。
2. 内存：算法内按 ROI **5 B/像素**申请 fb_alloc（`apriltag.c` L11825–L11831），
   64K 像素 ROI ≈ 320 KB；这也解释了例程“分辨率再大就内存不足”的注释。
3. `roi.w/h < 4` 直接返回空列表（`py_image.c` L4860–L4862）。
4. **不需要 lens_corr**（多个 AprilTag 例程原注释）；但必须关自动增益/白平衡防过曝。
5. 6 个家族可同时开（`TAG16H5/TAG25H7/TAG25H9/TAG36H10/TAG36H11/ARTOOLKIT`，
   `py_image.c` L7177–L7182）；例程建议**默认只开 TAG36H11**（家族越小看得越远但误检率越高，
   `find_apriltags.py` L29–L33 原注释）。
6. fx/fy/cx/cy 默认按“2.8 mm 镜头 + OV7725、图像中心”估算（`py_image.c` L4865–L4872），
   只影响 3D 平移/旋转输出，不影响 ID/角点；本项目用 2D 信息可不传。

**最小可识别像素（老师样例在 QVGA 下）**：SDK 和例程**都没有给出**“至少多少像素”的经验值，
源码里只有检测器阈值参数（`apriltag.c` L10986–L11004：`min_cluster_pixels=5`、
`min_white_black_diff=5`、`max_nmaxima=10`、`refine_edges=1`），这些不是最小标签尺寸。
**结论：必须实测**——测试方法见 `field-test-plan.md`：打印 A2/A4 同款标签，固定相机，
从 2.0 m 逐步靠近，记录每次 `tag.w()/h()`（像素）和“连续 30 帧识别成功次数”，
做出“标签像素尺寸 vs 识别率”表。不要引用任何未经本组实测的数字。

**对本项目**：方案 A 首选；PC 原型已确认样例是 TAG36H11（`marker_decode.py` 解出
A2/A3 id=2、A4/A5 id=1，hamming=0，码本来自 SDK `apriltag.c`）。K210 上直接
`find_apriltags(families=image.TAG36H11)` 即可，不需要自己写解码。

### 2.8 `find_datamatrices` / `find_barcodes` —— 备选码识别

**DataMatrix**（`py_image.c` L5032–L5076；例程 `06-Codes/find_datamatrices.py`）：
`img.find_datamatrices(roi=..., effort=200)`，返回 `rect/corners/payload/rotation/rows/columns/
capacity/padding`。例程用 RGB565 QVGA + `lens_corr(1.8)`。

**条形码**（`py_image.c` L5182–L5222；例程 `06-Codes/find_barcodes.py`）：
`img.find_barcodes(roi=...)`，返回 `rect/corners/payload/type/rotation/quality`；
支持 EAN/UPC/CODE39/CODE128/PDF417 等。例程注释：条形码**需要较高分辨率**，
“应该始终在 640×480 灰度下运行”。

**对本项目**：都不是主路径（老师样例是 AprilTag + 大字路标）。仅当后续题目换成
DataMatrix/条形码时再启用；`imlib_config.h` 注释分别标 26 KB / 42 KB。

### 2.9 基础图像操作（预处理/取像素/归一化）

#### `to_grayscale(copy=False)`

`py_image.c` L852–L907。RGB565→灰度在原地转换（数据从 2 B/px 变 1 B/px，安全）；
`copy=True` 时新分配 `w*h` 字节 **外加 `w*h*3` 的 `pix_ai`**（源码 L861–L862），
QVGA 下约 307 KB——**不要随手 copy=True**。

```python
img.to_grayscale()            # 原地；之后 get_pixel 返回 int，而不是 RGB565 三元组
gray = color_img.to_grayscale(copy=True)   # 需要保留彩色时才用，注意内存
```

#### `copy()` / `crop()` —— 裁剪 + 缩放

`py_image.c` L1224–L1385。两者同一实现：`copy` 是复制，`crop` 是裁剪，均支持
`roi`、`x_scale`、`y_scale`、`copy_to_fb`（copy）/`copy`（crop）关键字。**采样是最近邻**
（无抗锯齿），且默认在 Python 堆 `xalloc` 新图像。

```python
cand = img.crop(roi=(x, y, w, h))          # 分配新图；用完 del + gc.collect()
cand = cand.resize(48, 48)                  # 灰度/RGB565 缩小
```

#### `resize(width, height)` —— 缩放（CanMV 扩展，OpenMV 标准版没有）

`py_image.c` L5622–L5779。只支持 **GRAYSCALE / RGB565**，其它格式返回 `None`；
放大走双线性，缩小灰度走块平均。**注意一个源码级坑**：灰度缩小路径里 x 方向误用了
`sy`（`py_image.c` L5665–L5670，`x0 = x*sy`），非等比缩放会错位。**建议先把 ROI 裁成
正方形再 `resize(n,n)`**，此时 `sx==sy`，坑不触发，且归一化后模板匹配也不会被拉伸。
另：源码里 `resize` 的报错文案写的是“only support grayscale, 565 zoom out now”，
但代码确实有放大分支（双线性）；放大是否可用/质量如何需实测，不要依赖该文案。

#### `mean_pool(x_div, y_div)` / `mean_pooled(...)` / `midpoint_pool(...)`

`py_image.c` L675–L759。`mean_pool` **原地改图像尺寸**（会破坏 `sensor.snapshot()` 的
后续使用）；`mean_pooled` 返回新图（`xalloc`）。做“降采样到小图再分析”时注意区分。
`03-Drawing/image_drawing_advanced.py` L52 展示了 `img.mean_pooled(3,3)` 的用法。

#### `get_pixel(x, y, rgbtuple=...)` —— 逐像素读取（极坐标扫描的基础）

`py_image.c` L568–L635。越界返回 `None`；**RGB565 图默认返回 `(r,g,b)` 三元组，
灰度图返回 `int`**（源码 L577–L578：`rgbtuple` 默认值 = 图像是否为 RGB565）。
每次调用都是一次 Python→C 调用 + 边界检查，**microPython 里是昂贵操作**：

- **做极坐标扫描务必先把图转灰度**（`to_grayscale()`），这样每次只返回一个 int，
  避免每像素构造三元组；
- 先把 `sin/cos` 表在循环外算好（`math.radians`/`atan2` 不要放在内层循环）；
- 建议采样量：粗扫 **90 个角度（4°）× 20 个半径 = 1800 次**，再在峰值附近
  1° 步长细化 **9×20≈180 次**，合计约 **2000 次/帧**（这是上限预算，不是实测耗时）；
- 用 `time.ticks_ms()` 实测一次扫描的毫秒数：

```python
t0 = time.ticks_ms()
# ... 扫描循环 ...
dt = time.ticks_ms() - t0      # 记录到日志/OLED，作为标定依据
```

压力表场景的完整流程（**示意伪代码，最终脚本由方案 A 同事写**）：

```python
img = sensor.snapshot().to_grayscale()          # 灰度 QVGA
circles = img.find_circles(roi=gauge_roi, threshold=2000,
                           r_min=R_MIN, r_max=R_MAX, r_step=2)
if circles:
    c = max(circles, key=lambda c: c.magnitude())
    cx, cy, R = c.x(), c.y(), c.r()
    best = 0.0
    for deg in range(0, 360, 4):                 # 90 个方向
        s, co = SIN[deg], COS[deg]               # 预计算表
        dark = 0
        for r in R_RANGE:                        # 20 个半径
            p = img.get_pixel(int(cx + r*s), int(cy - r*co))
            if p is not None and p < DARK_THRESH:
                dark += 1
        if dark > best:
            best, needle_deg = dark, deg
    value = ((needle_deg - 225) % 360) / 450.0   # MPa
```

> 屏幕角度约定（与 `prototype/gauge_read.py` 一致）：12 点为 0°、顺时针增大；
> 0 MPa 在 225°、满量程 0.6 MPa 在 135°，跨 270°。可选的刻度自校准（找 7 条 45° 长刻度、
> 用 90° 空档定位 0 刻度）在 PC 原型里已验证思路，板端可按需移植。

#### `binary` / `dilate` / `erode` / 形态学

`py_image.c` L1746–L1802（binary）、L1961–L1993（erode/dilate）；`IMLIB_ENABLE_BINARY_OPS`、
`IMLIB_ENABLE_MORPH` 均启用。`binary(thresholds, invert=False, zero=False, mask=None,
to_bitmap=False, copy=False)` 的阈值格式与 `find_blobs` 相同；`to_bitmap=True` 可把图像压成
1 bpp（省内存），`erode(ksize, threshold=…)`/`dilate(…)` 的 `ksize` 是内核尺寸枚举/整数。
用途：路标候选去噪、把“深色块”与背景分离后再统计。**注意**这些操作原地执行，
且形态学在 QVGA 上也有成本；能靠 `pixels_threshold`/`density` 过滤就别全图形态学。

#### `lens_corr(strength=1.8, zoom=1.0)` —— 镜头畸变矫正

`py_image.c` L2790–L2806。原地整幅重采样；例程默认 `1.8`（2.8 mm 镜头）。
用途：QR/DataMatrix/直线检测前的可选预处理；**AprilTag 不需要**。
开销大，只在必要时用；`strength` 与镜头强相关，换镜头/相机要重标。

#### 其它可用但本项目少用

`json`/`math`/`struct`、`image.Image("/sd/xxx.bmp")` 读图（例程 `template_matching.py` L28）、
`img.save("/sd/xxx.jpg")`（`py_image.c` L1387–L1403，quality 1~100）、
`get_statistics(roi=…)`（直方图统计，可用于自动估阈值）、`compress()`（上传 IDE 用）、
`rotation_corr()`、`linpolar()`/`logpolar()`（极坐标展开，另有它用），以及
CanMV 扩展的 `conv3`、`dump_roi`、`warp_affine_ai`、`ImageWriter/ImageReader` 等
（`py_image.c` L6394–L6401、L7204–L7219）。**这些扩展没有对应课程例程，使用前需实测。**

### 2.10 KPU 与 `.kmodel`（本任务不选）

- API 形态（`10-KPU/` 例程）：`from maix import KPU`；`kpu = KPU()`；
  `kpu.load_kmodel("/sd/KPU/…/xxx.kmodel")`；预处理 `img.pix_to_ai()`；
  `kpu.run_with_output(img, getlist=True)` / YOLO 类用 `kpu.init_yolo2(...)` +
  `kpu.regionlayer_yolo2()`；结束 `kpu.deinit()`。
- 模型来源：`firmware/K210课程资料包/6-AI模型/`（KPU.zip）、本机
  `local/k210/ai-models/`；例程里模型都放 `/sd/KPU/…`。
- **不属本次首选路径**：需要自己采集/标注训练数据并用 nncase 转 `.kmodel`，
  当前样例只有 10 张、时间不够；如果后续路标类别大幅扩展、传统视觉不够用，再评估。
  （任务拆解 `solution.md` §6 也把 KPU 列为增强项。）

---

## 3. QVGA(320×240) vs VGA(640×480)：精度、帧率、内存的取舍

### 3.1 事实层面

| 维度 | QQVGA 160×120 | QVGA 320×240 | VGA 640×480 |
|---|---|---|---|
| 像素数 | 19 200 | 76 800 | 307 200 |
| 帧缓冲下限（×5 B，单缓冲） | ≈ 94 KiB | ≈ 375 KiB | ≈ 1500 KiB |
| 双缓冲下限 | ≈ 188 KiB | ≈ 750 KiB | ≈ 3000 KiB |
| AprilTag ROI<64K 限制 | 整幅可用（19.2K） | **整幅 76.8K 超限**；需 ROI/windowing | 同左，只能 ROI/windowing |
| `find_circles`（Hough） | 例程默认；最省 | 可用但需夹紧 r 范围/ROI | 不建议（开销大） |
| `find_template` | 例程称 SEARCH_EX 最大 QQVGA | 只建议小 ROI 分类 | 只建议小 ROI 分类 |
| 条形码 | 不够 | 勉强 | 例程建议 640×480 灰度才可靠 |
| 目标像素尺寸 | 基准 | 线性×2（同 FOV 下目标像素×4） | 线性×4（×16） |

> 帧缓冲数字是公式估算（§1.4），不是实测；VGA 双缓冲 3 MB 只是下限，实际必然更紧张。

### 3.2 结论与建议

1. **默认 QVGA**：两个方案都先在 QVGA 上调通。压力表要表盘半径足够大（角度精度），
   路标要候选框足够清楚，QVGA 在“小车离目标 0.3~1.5 m”的场景是合理平衡点。
2. **AprilTag 在 QVGA 下必须传 ROI 或 windowing**（§2.7 硬限制 64K 像素）：
   - 方案一：`img.find_apriltags(families=TAG36H11, roi=(0, 0, 320, 200))`（64000 px）；
   - 方案二：`sensor.set_windowing((240, 240))`（57600 px，中心取景，牺牲边缘视野）；
   - 方案三：标签识别单独用 QQVGA（快、内存小），表盘用 QVGA 分时切换。
   **推荐顺序：方案一优先**（实现最简单），远距离不够再试 windowing。切分辨率会重新分配
   帧缓冲、画面要 `skip_frames`，**不要每帧切换**。
3. **不要为了“更准”直接上 VGA**：同 FOV 下 VGA 目标像素是 QVGA 的 2× 线性/4× 面积，
   但帧缓冲 4 倍、Hough/NCC 慢得多、AprilTag 仍受 64K ROI 限制；更好的办法是
   增大打印标签/让小车靠近/缩小 ROI/换更适合的镜头。VGA 只在“必须更远识别且实测内存/
   帧率可接受”时用，且用 `set_windowing` 只保留关注区域。
4. **具体 FPS 一律实测**：用 `time.clock().fps()`（脱机，不连 IDE）与 `time.ticks_ms()`
   分段计时（`get_pixel` 扫描、`find_circles`、`find_apriltags`、`find_template` 各多少 ms），
   记录到测试表；本文不给任何预期 FPS 数字。

---

## 4. CanMV/本固件与 OpenMV 标准 API 的差异提醒

1. **“OpenMV 系”但版本较老（3.x 代）**：例程注释大量出现 “CanMV Cam M7”“M4 versions cannot”
   等 OpenMV 原版文字，这些是历史遗留，**不能据此判断 K210 的能力/性能**；
   以 `imlib_config.h` + 本固件源码 + 实测为准。
2. **blob 对象字段更少**：本固件只有 `rect/x/y/w/h/pixels/cx/cy/rotation/code/count/area/density`，
   没有 OpenMV 4.x 文档里的 `corners()/elongation()/major_axis_line()/min_corners()/solidity()`。
   写路标/表盘筛选时不要照抄新版 OpenMV 教程。
3. **`find_template` 只返回矩形/None，没有分数**（§2.5）；新版 OpenMV 的 `match()`/对象形态
   不能照搬。
4. **CanMV/MaixPy 扩展方法**：`img.resize()`（标准 OpenMV 没有）、`img.mean_pool()`、
   `img.cut()`、`img.pix_to_ai()/ai_to_pix()`、`img.conv3()`、`img.dump_roi()`、
   `img.warp_affine_ai()`、`image.ImageWriter/ImageReader`、`img.strech_char()`/`stretch()`、
   `img.find_domain()`、`img.find_eye()`、`img.get_similarity()`（返回统计而非单一分数）等
   （`py_image.c` 的 locals 表 L6200–L6402、全局表 L7166–L7219）。**除 resize/mean_pool 外
   课程例程基本没覆盖，使用前先在 IDE 里冒烟。**
5. **sensor 差异**：`sensor.reset(freq=..., dual_buff=...)` 支持 `dual_buff` 关键字；
   `set_windowing` 存在但不会减少帧缓冲分配（§1.5）；`sensor.set_lens_correction(...)`、
   `binocular_reset` 等 CanMV 扩展存在但没有课程例程验证。
6. **MicroPython 语法保守**：课程例程全部用 `%` 格式化、无 f-string、无第三方库。
   板端脚本沿用这个风格最稳；`struct.pack`/`OrderedDict` 可用但注意不要在中断上下文分配内存
   （`AGENTS.md` §8A 的教训）。
7. **`img.get_pixel` 在 RGB565 上默认返回三元组**（§2.9），与部分 OpenMV 文档示例不同；
   做逐像素算法前先 `to_grayscale()`。
8. **`imlib_config.h` 的 KB 注释**（QR 14 KB / AprilTag 64 KB 等）是量级参考，
   不是本板实测内存；判断能不能开某个识别器，以实测 `heap_free()`/`gc.mem_free()` 为准。

---

## 5. 本项目选型结论

### 5.1 方案 A：扫描二维码 + 读压力表

| 子任务 | 选型 | 理由 |
|---|---|---|
| “二维码” | **`find_apriltags(families=image.TAG36H11)` 直接可用** | 老师样例经 PC 原型确认为标准 AprilTag36h11（A2/A3=id2、A4/A5=id1，hamming=0）；K210 固件原生支持，无需自写解码 |
| 真 QR 兼容 | `find_qrcodes()` 开关（灰度、必要时 lens_corr） | 防止老师最终换真 QR；非主路径 |
| 表盘定位 | **`find_circles`（灰度 QVGA，ROI+r 范围夹紧）**，失败回退 `find_blobs` 亮区 | Hough 圆对圆形表盘直接；回退保证鲁棒 |
| 指针读数 | **`get_pixel` 极坐标暗比例扫描**（约 2000 次/帧：90 角度×20 半径 + 细化） | 指针是连续角度量，模板匹配给不出连续值；PC 原型已验证映射 `((θ−225)%360)/450` |
| 动作 | LOCK 后持续发 `start=1`（停车保持）；未 LOCK 发 0 | 复用现有 14 字节帧，不改 C10B/C50C |
| 分辨率 | 灰度 QVGA（AprilTag 用 ROI≤64K 或 QQVGA） | 表盘半径要够大；避免 VGA 的 Hough/内存代价 |
| 不推荐 | 模板匹配读表、KPU、VGA 全幅 Hough | NCC 对连续角度/光照不稳（例程自评不可靠）；KPU 需训练；VGA 代价大 |

**已知风险**：表盘反光/透视、近零刻度、find_circles 参数敏感、AprilTag 最小像素未知
（全部列入待实测，见 §6 与 `field-test-plan.md`）。

### 5.2 方案 B：识别路标 + 动作

| 子任务 | 选型 | 理由 |
|---|---|---|
| 候选检测 | **深色 blob（灰度 `[(0,64)]`）+ 彩色 LAB blob 双通道** | 黑白打印件 B2–B5 是白纸深色块；彩色总表 B1 用颜色加速；候选再按面积/宽高比/填充率过滤 |
| 分类 | **候选归一化到统一灰度小图（PC 原型 48×48；K210 计划 36×36，必须与模板同尺寸）+ `find_template`** | 形状+内部图案比纯颜色稳；模板可扩展；避免整幅 NCC（慢且例程自评不可靠） |
| 多类别决策 | 每类标定阈值/阈值阶梯；或小图手工 NCC 取分数（`find_template` 无分数，见 §2.5） | 本固件 API 限制；实现时必须先确认这一点 |
| 动作映射 | `start=1` 停、`2` 左转、`3` 右转；**掉头=持续发 2 更长时间**（C50C 每 90 tick≈0.9 s 重触发） | 复用现有 C50C `K210_control()`，不改固件；时长 CONFIG 可调并实车标定 |
| 稳定性 | 连续 3 帧确认 + 2~3 s 动作冷却 | 防单帧误触发/画面抖动重复执行 |
| 分辨率 | RGB565 QVGA（巡线+候选）；模板灰度 | 颜色候选需要 RGB565；QVGA 平衡算力/距离 |

**已知风险**：模板匹配尺度/旋转/光照敏感、黑白件与彩表外观差异、`find_template` 无分数、
动作时长开环（无 yaw 闭环）——均列入待实测与后续增强项。

### 5.3 明确不选

- **KPU/.kmodel**：需训练数据和转换管线，周期不允许；样例仅 10 张。
- **整幅 NCC 模板搜索**：慢 + 例程自评不可靠，只用于候选小图分类。
- **VGA 全幅 find_circles / 全幅 find_template**：开销与内存代价大，收益有限。
- **find_apriltags 在 QVGA 全幅直接调用**：会因 ROI≥64K 像素抛异常（§2.7）。

---

## 6. 待实测确认清单（不要当结论）

1. 课程镜像（`canmv_202406.bin`）实际包含的 `image` 方法：IDE 里 `dir(image)`/逐项冒烟；
2. 本机相机 sensor 型号、镜头焦距、是否需要 lens_corr；`sensor.get_id()`；
3. QVGA/QQVGA 下各算法实测耗时（`ticks_ms`）与 FPS（脱机）；内存余量
   （`gc.mem_free()`、`maix.utils.heap_free()`、`maix.utils.gc_heap_size()`）；
4. **AprilTag 最小可识别像素**：固定相机、打印 A2/A4 同款标签，2.0 m→0.2 m 逐距离记录
   `tag.w()/h()` 与连续 30 帧识别成功率（本组尚未测，任何“XX px 可识别”的说法都是猜测）；
5. QVGA 下 AprilTag `roi`/windowing 方案哪个更稳、识别距离多少；
6. `find_circles` 在实车表盘上的参数（r_min/r_max/r_step/threshold/ROI）与稳定性；
7. `get_pixel` 极坐标扫描的实际耗时与 2000 采样预算是否够（`ticks_ms`）；
8. RGB565→灰度转换（原地 vs copy）在不同调用顺序下对 LCD 显示的影响；
9. `find_template` 在 36×36/48×48 小图上分类的实际正确率、每类阈值，
   以及“无分数”限制下的多类决策方案是否可用；
10. 表盘锁定后持续 `start=1`、路标动作 `2/3` 在 C50C 上的实际转动角度/时长
    （90 tick 动作单位的实际角度、掉头需要的单位数）；
11. `lens_corr` 对 QR/DataMatrix 的实际帮助与耗时（真 QR 兼容模式才需要）；
12. `find_apriltags` 多家族（TAG16H5 等）若降距离需求，误检率如何。

---

## 7. 证据索引（便于复核）

| 证据 | 位置 |
|---|---|
| 图像能力启用清单 | tar 内 `k210-canmv/components/micropython/port/src/omv/boards/MAIX/imlib_config.h`（本次已解出原文，见调研记录） |
| `image` 方法表/各 find_* 实现 | `sdk-reference/py_image.c`（L568、L852、L1224、L1746、L1961、L2790、L4124、L4184、L4350、L4485、L4651、L4853、L5032、L5182、L5333、L5622、L6200–L6402、L7166–L7219） |
| AprilTag 内存、ROI<64K、返回字段、检测器阈值 | `sdk-reference/py_image.c` L4853–L4914；`sdk-reference/apriltag.c` L10986–L11004、L11822–L11971 |
| 帧缓冲分配（5 B/px） | `sdk-reference/sensor.c` L1177、L1189；tar 内 `…/boards/MAIX/omv_boardconfig.h`（`OMV_INIT_BPP 2`） |
| 分辨率表 | `sdk-reference/sensor.c` L54–L86 |
| AprilTag 例程/家族注释/不需要 lens_corr | `firmware/K210课程资料包/1-教程文档_例程源码/例程/08-April-Tags/find_apriltags*.py` |
| 圆检测“整圆在图内/缩半径提速” | `…/例程/05-Feature-Detection/find_circles.py` L6–L7、L31–L32 |
| NCC 可靠性自评/QQVGA/模板尺寸/SEARCH 语义 | `…/例程/05-Feature-Detection/template_matching.py` L4–L9、L20–L29、L43–L44 |
| QR 例程（灰度 QVGA） | `…/例程/06-Codes/qrcodes_with_lens_corr.py` |
| 条形码需高分辨率 | `…/例程/06-Codes/find_barcodes.py` L18–L21 |
| 灰度/LAB 阈值示例、黑线阈值 | `…/例程/07-Color-Tracking/single_color_code_tracking.py`、`black_grayscale_line_following.py` |
| KPU 例程 | `…/例程/10-KPU/mnist/mnist.py`、`…/例程/10-KPU/yolo_face_detect/yolo_face_detect_320x240.py`、`…/例程/10-KPU/self_learn_classifier/self_learning.py` |
| 内存查询/GC 堆设置 | `…/例程/09-Micropython-Basics/demo_view_mem.py`、`demo_set_gc_heap_size.py` |
| 串口/动作码现状 | `firmware/c50c/BALANCE/balance_task.c` L191–L310；`docs/serial-protocol.md` |
| 项目方案/任务拆解 | `solution.md`（lead 维护，本文与其冲突处以专项验证结果为准） |

## 7. 数字表读数的口径（2026-12-07 实拍修订）

eTM-3010 每行固定 3 个字位，第三行 W 在场景2里**始终是 OFF 或 0.00**，把它当读数读一定会出错。
现在的口径：

- `DIGITAL_READ_ROWS = ('V', 'A')`，只有这两行进判据、进多帧一致性的 key；
  老师现场指定只看某一行时改这里即可。
- `DIGITAL_STATUS_ROWS = ('W',)`：W 照样解码并打印（`W=OFF` / `W=0.00`），
  但打上 `status` 标记，不参与确认，也不让它的抖动把 V/A 的稳定判定拖垮。
- 字位切分：仍按行宽估字宽，但**切出来不是 3 个字位时按行内正文范围等分 3 格兜底**；
  每个字位再与格框取交集收缩，窄字形（`1` 只有 5~6px）才不会被粘在一起的大 blob 吞掉。
  31.8 的 `1` 和 `8` 在 QVGA 下是粘成一个 24px blob 的，不夹格会读成 `3.88`。
- 小数点：像素游程证据 + 间隙 + 量程合理性打分；含非法前导零（`01.9`）的读法只在
  分数逼近最优（差 0.8 以内）时替换，避免 `0.19` 被读成 `01.9`。

离线复现（`sim/run_digital_size_sweep.py`，4 张实拍 × 7 个尺度）：
占画面宽 0.8~0.95 时 **4/4 全对**（含 `31.8/0.19/OFF`）；0.7 尺度出现 1 例
`2.92` 读成 `2.82` 且被接受，所以**到站必须让显示窗占画面宽 ≥80px**（≈字高 ≥16px），
这条要在实车上用 tag 到站位置再核一次。
---

*本文档由 docs-research 整理，2026-11-30 初稿；依据 SDK 源码与课程例程静态分析，
不含实车实测数字。后续实测结果请补进 §6 并同步更新 `field-test-plan.md` 的记录表。*
