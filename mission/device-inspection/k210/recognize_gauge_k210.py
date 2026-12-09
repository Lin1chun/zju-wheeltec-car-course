# -*- coding: utf-8 -*-
"""
recognize_gauge_k210.py —— 压力表读数 + AprilTag 识别（K210 / CanMV(MaixPy)）

场景：「扫描二维码并读出压力表读数」综合实验。车上的 K210 用 QVGA 灰度相机：
  1. 用 image.find_apriltags() 识别贴在盒子上的 AprilTag36h11（老师说的“二维码”
     实际是 AprilTag36h11：样例 A2/A3 = id2，A4/A5 = id1），LCD 显示 TAG id=x；
     CONFIG 里另有 find_qrcodes 开关，兼容将来可能出现真二维码；
  2. 用 image.find_circles() 找压力表表盘圆（失败回退灰度高亮 blob 近圆筛选）；
  3. 以圆心做极坐标 get_pixel 扫描找指针（粗扫 4°×90 + ±4° 内 1° 细分），
     暗比例最高的方向就是指针；用“暗比例峰值 - 均值”的突出度判断可信度；
  4. 角度 -> 示值：value = ((θ-225)%360)/450  MPa（本表 0~0.6 MPa，0 在 225°、
     满量程在 135°，顺时针跨 270°；屏幕角度 θ=atan2(dx,-dy)，12 点为 0°）；
  5. 状态机：SEARCH（发 start=0 巡线）→ 最近 STABLE_WINDOW_MS 内至少
     STABLE_MIN_SAMPLES 个有效读数且极差 <= STABLE_TOL、
     表盘半径 R >= R_MIN_LOCK 时 LOCK（发 start=1 让 C50C 停车保持）→
     连续 LOST_FRAMES 帧丢失退回 SEARCH（重新发 0 巡线）。

串口协议（与 C10B 约定，14 字节，<B5H3B 小端）：
  0xCC | Cam_W(H) | Cam_H(H) | follow_x(H) | follow_y(H) | size(H) | start(B) |
  BCC(B) | 0xDD，BCC = 前 12 字节异或。
  start: 0=巡线, 1=停车, 2=左转, 3=右转（本脚本只发 0/1）。
  20Hz 硬件定时器**只置标志**，组包 + uart1.write 全部在主循环里做
  （沿用 2026-11-23 数据冻结修复的写法，绝不在中断里组包/分配内存）。

[!] 固件硬限制（已核对 CanMV SDK py_image.c）：
  - find_apriltags 的 ROI 像素数必须 < 65536（L4859 断言）。QVGA 全幅 320x240 =
    76800 会直接抛异常！所以本脚本 TAG_ROI_MODE=1 时按 TAG_BAND_H=136 竖切成
    两条 320x136（43520 < 65536）、带 32px 重叠铺满 240 行；单次检测时间基本正比于
    像素数，板端实测 320x136 约 190~200 ms、320x192 约 350~570 ms。
    **横带之间必须留重叠**：不留缝时正好跨在接缝上的 tag 会被劈成两半、两条带都认不出。
    初始化时会打印/自检 ROI 像素数，运行时 try/except 兜底，超限自动切“缩小副本”模式。
  - get_pixel 在 RGB565 下返回 (r,g,b) 元组；本脚本默认 GRAYSCALE，若把
    USE_GRAYSCALE 改 False，扫描时自动取三通道均值。
  - resize 的灰度非等比缩小在固件里有 bug（x 用 sy 采样），要用缩放请先裁正方形；
    本脚本 TAG 缩小副本用 copy(x_scale=y_scale) 等比，不用 resize。

运行方式（CanMV IDE）：把本文件保存为 SD 卡 main.py 或直接在 IDE 里点运行。
参数标定见同目录《README-pressure-gauge.md》。
"""

import math
import struct

import sensor
import image
import lcd
import time
from machine import UART, Timer
from fpioa_manager import fm

# ============================================================================
# ============================== CONFIG ======================================
# ============================================================================
# ---------------- 相机 / 显示 ----------------
USE_VGA = False             # False=QVGA 320x240（推荐，帧率/内存都轻松）
                            # True =VGA 640x480：find_circles/扫描耗时约 4 倍、
                            # 且 AprilTag 必须走缩小副本（见 TAG 注释）
USE_GRAYSCALE = False       # RGB565（推荐：7 段红色 LED 在灰度图里很暗，RGB565 才能
                            #   用 R-通道分离；压力表指针/AprilTag 在 RGB565 下也工作）
                            # 设 True 则只用灰度路径：指针表+AprilTag 可用，
                            #   DIGITAL_ENABLE 会被自动关闭（红色数码管无法可靠分割）
SENSOR_DUAL_BUFF = 1        # 双缓冲（提帧率；内存紧张可改 0）
FIX_SENSOR_GAIN = False     # True=固化自动增益/白平衡（灰度阈值稳定后锁定用）

# ---------------- AprilTag（老师说的“二维码”） ----------------
TAG_ENABLE = True
TAG_FAMILIES = image.TAG36H11   # 可组合：image.TAG36H11 | image.TAG16H5
TAG_SCAN_EVERY = 4              # 每 N 帧检测一次 tag。板端实测 320x120 单条 190ms、
                                # 320x192 单条 350~570ms，是整帧最大开销；两条 320x136
                                # 带 32px 重叠 ≈ 390ms/次，N=4 时整机约 6~7 fps。
                                # 到站读表/掉头期间根本不扫（见 step_frame 的 tag_wanted）
TAG_ROI_MODE = 1                # 1=横带 ROI 铺满全幅（分辨率最好，QVGA 默认）
                                # 0=缩小副本（VGA 只能用这个，或用 sensor.set_windowing）
TAG_BAND_H = 136                # 横带高度：320x136=43520 < 65536；240/136 两条(步长104)铺满
TAG_BAND_OVERLAP = 32           # 两条横带重叠像素。实测教训（2026-12-07）：不留重叠时
                                # A6 实拍里 cy=137、54x49 的 tag 正好被 y=120 的接缝劈成两半，
                                # 两条带都报“无 tag”。带 32px 重叠后同图 id=1 稳定识别。
TAG_DOWNSCALE = 0.5             # ROI_MODE=0 时缩小比例（QVGA->160x120=19200px）
                                # 运行时会自动再减半，直到缩小后像素 < 65536（见 main）
TAG_SCALE_ACTIVE = 0.5          # 实际生效的缩小比例（init 时按分辨率自动算）
TAG_MAX_SHOW = 2                # LCD 最多框几个 tag
TAG_KEEP_FRAMES = 15            # 没检测到后 tag 显示保持多少帧

# ---------------- 真二维码兼容（默认关） ----------------
QR_ENABLE = False               # 老师样例里不是真 QR 而是 AprilTag，故默认关
QR_LENS_CORR = 1.8              # find_qrcodes 前做镜头畸变校正（例程常用 1.8）
QR_SCAN_EVERY = 10

# ---------------- 数字仪表：eTM-3010 直流电源 红色 7 段 LED（场景2 的 45% 单项） ----------------
# 实物：eTOMMENS eTM-3010，黑显示窗内 3 行红色 7 段 LED：
#   第 1 行 电压 V（4.48 / 32.0 ...）、第 2 行 电流 A（2.92 / 10.1 ...）、
#   第 3 行 功率 W（常见显示 OFF，7 段字母）
# 算法见 README-digital-meter.md；PC 原型 prototype/digital_meter_read.py。
# 只在 RGB565 下工作；灰度模式下自动关闭。
DIGITAL_ENABLE = True
DIGITAL_REQUIRE_TAG = False     # True：只有看到 AprilTag（说明到了表位）才读数字表
DIGITAL_SCAN_EVERY = 2          # 每 N 帧扫描一次数字表（省算力）
DIGITAL_ROI = None              # None=全幅；也可 (x, y, w, h) 限定搜索区（提速）
DIGITAL_LAB_THRESH = (20, 95, 25, 127, 0, 90)
                                # 红 LED 的 LAB 阈值（L,A,B 上下限）
DIGITAL_WINDOW_LAB_THRESH = (0, 32, -25, 25, -25, 25)
                                # 黑显示窗的 LAB 阈值（L 很低、A/B 接近 0）
DIGITAL_WINDOW_MIN_AREA = 0.004 # 显示窗最小面积 / 图像面积
DIGITAL_WINDOW_MIN_W = 55     # 显示窗最小宽度(px)：QVGA 下合法窗宽 ≥70（实测），
                              # 20x25 级别的假窗（表盘/贴纸）必须挡掉
DIGITAL_WINDOW_FILL = 0.45      # 显示窗暗像素填充率下限
DIGITAL_WINDOW_ASPECT = (0.25, 4.0)  # 显示窗 宽/高 范围
DIGITAL_WINDOW_MAX = 2          # 最多尝试几个窗候选
DIGITAL_WINDOW_RED_MIN = 6      # 窗内至少几个红 blob（排除二维码黑块）
DIGITAL_ROW_GAP_FRAC = 0.35     # 红 blob 按 y 聚行：间隙 <= 该值*行高 视为同一行
DIGITAL_CHAR_W_RATIO = 0.62     # 7 段管 单字宽/字高
DIGITAL_CHAR_COUNT_MAX = 4      # 一行最多切几个字符（eTM 每行 2~3 个）
DIGITAL_CHAR_COUNT = 3          # eTM-3010 实测：V/A/W 每行固定 3 字符（0=按行宽估）
DIGITAL_CHAR_MIN_PIX = 0.04     # x run 最小宽度（相对字高），过滤 1~2px 噪声
DIGITAL_CHAR_GAP_FRAC = 0.09    # （旧）字符间隙合并阈值；现用“位数先验”法
DIGITAL_CHAR_SPLIT_RATIO = 1.35 # 组宽 > 该值*字宽 时按字宽等分（粘连字符）
DIGITAL_ROW_TYPES = ('V', 'A', 'W')  # 行号（从上到下）-> 名称；''=该行不读
DIGITAL_READ_ROWS = ('V', 'A')  # 要读/上报的读数行：老师现场指定只看某行时改这里
# 只判状态、不当数字读的行（eTM-3010 的 W 行实际是 OFF/0.00，读到有效数字一定是误读）。
# 它们仍会解码并打印，但不进"可确认"判据、也不参与多帧一致性的 key。
DIGITAL_STATUS_ROWS = ('W',)
DIGITAL_LETTER_ROWS = ('W',)    # 允许字母解码的行（W 行 OFF）
DIGITAL_DP_POS = None           # 小数点位置：None=自动打分选位；-1=无；k>=0=第 k 位后
DIGITAL_RED_FLOOR = 40          # 红度分数 red=R-max(G,B) 的 0 点
DIGITAL_RED_SCALE = 110         # 红度分数满量程
DIGITAL_SEG_MIN = 0.55          # 段点亮阈值（字高 >= 60px 时）
DIGITAL_SEG_THR_TABLE = ((60, 0.55), (45, 0.52), (30, 0.48), (22, 0.44), (0, 0.40))
                                # 段阈值随字高自适应（远距离/低分辨率放宽）
DIGITAL_BAR_MIN = 0.70          # 扫描线法：横段 a/g/d 在中间 60% 宽度上的点亮比例下限
DIGITAL_SEG_HAMMING = 1         # 扫描线码表查不到时，允许 1 段误判的唯一最近码纠正
DIGITAL_DP_RED_MIN = 95         # 小数点 blob 的红度下限
DIGITAL_DP_RUN_MIN = 0.55       # 小数点像素游程的红度分数下限（与段阈值同量级）
DIGITAL_DP_BLOB_MAX = 0.32      # 小数点 blob 宽/高上限（相对字高）
DIGITAL_DP_BLOB_MIN_PX = 3      # 小数点 blob 最小像素数
DIGITAL_UPSCALE_ENABLE = True   # 字太小/行数不够时，把显示窗 ROI 放大再解一次
DIGITAL_UPSCALE_CHAR_H = 30     # 行字高低于该值就放大
DIGITAL_UPSCALE_FACTOR = 2      # 放大倍数
DIGITAL_UPSCALE_MAX_W = 400     # 放大后 ROI 最大宽（内存限制）
DIGITAL_UPSCALE_MAX_H = 320     # 放大后 ROI 最大高
DIGITAL_STABLE_FRAMES = 3       # 连续多少帧读到相同结果才确认（LCD 显示确认值）
DIGITAL_MAX_DISPLAYS = 3        # 最多同时显示几行
DIGITAL_CONFIRM_MIN_CHAR_H = 15 # 已读行“字高均值”下限（QVGA 实测操作包线，见 sim）
DIGITAL_CONFIRM_MIN_CHAR_H_ANY = 12  # 单行字高绝对下限（防止某一行完全糊掉）
DIGITAL_BAD_TEXTS = ('11111', '1111', '11')

# ---------------- 压力表：RGB565 下的灰度处理 ----------------
GAUGE_GRAY_COPY = False         # 2026-12-07 实测：每帧 img.copy()+to_grayscale 会吃 76KB，
                                # 跑 ~150 帧后堆耗尽 → fb_alloc fail / 画面变黑。改成 RGB565 直检。
                                # 板端实测（MicroPython v1.0.5-19, Embedfire_CAM_Board）：
                                #   img.to_grayscale(copy=True) 必抛
                                #   "Out of normal MicroPython Heap Memory"（堆剩 560KB
                                #   也一样），但 img.copy() / copy(roi) 都正常 ——
                                #   所以实现改成"先 img.copy() 再原地转灰"，绕开这条坏通路；
                                #   两步都失败才会永久降级为 RGB565 直检（只报一次）。

# ---------------- 压力表：表盘圆 ----------------
GAUGE_ENABLE = True
CIRCLE_ENABLE = True            # True=用 image.find_circles（推荐，真机更稳）
CIRCLE_ROI = None               # None=全幅；也可 (x, y, w, h) 限定搜索区域
CIRCLE_X_STRIDE = 2             # 边缘扫描横向步长（越大越块，越小越稳）
CIRCLE_Y_STRIDE = 1             # 纵向步长
CIRCLE_THRESHOLD_LADDER = (1400, 1000, 700)  # 暗光下逐级降投票阈值重扫（只在没有合格表盘圆时）
CIRCLE_MIN_DIAL_R = 30          # 参与“表盘”判定的最小半径：再小就是表盘内圈/刻度圈，不是表
CIRCLE_SMOOTH_N = 3             # 表盘圆心/半径取最近 N 帧中位数，压住暗光下的边框跳动
GAUGE_TRACK = True              # 找到过的圆下一帧先做廉价复核，通过就跳过 Hough（省 ~0.4s/帧）
TRACK_MISS_MAX = 2              # 复核连续失败几帧后放弃追踪、重新找圆
CIRCLE_THRESHOLD = 2000         # 边缘/投票阈值（OpenMV 默认 2000；光照差可降到
                                # 1500~1800，虚警多则升到 2500~3000）
CIRCLE_X_MARGIN = 10            # 同心候选合并的 x 容差（px）
CIRCLE_Y_MARGIN = 10            # 同心候选合并的 y 容差（px）
CIRCLE_R_MARGIN = 10            # 同心候选合并的 r 容差（px）
CIRCLE_R_MIN_FRAC = 0.055       # 最小半径 = min(W,H) * 该比例（QVGA≈13px）
CIRCLE_R_MAX_FRAC = 0.47        # 最大半径 = min(W,H) * 该比例（QVGA≈112px）
CIRCLE_R_STEP = 2               # Hough 半径步长（px）
CIRCLE_MAX_CAND = 6             # 最多取多少个候选圆（后面按突出度挑）
BLOB_FALLBACK = True            # find_circles 失败时用亮区 blob 估圆（灰色表盘可用）
BLOB_GRAY_THRESH = (170, 255)   # 灰度亮区阈值（表盘白底）——按现场光照调
BLOB_LAB_THRESH = (70, 100, -25, 25, -25, 25)  # RGB565 模式下的白色 LAB 阈值
BLOB_MIN_PIXELS = 250           # blob 最小像素数
BLOB_MIN_RECT = 20              # blob 外接框最小边长
R_MIN_LOCK_FRAC = 0.12          # LOCK 要求 R >= min(W,H)*该比例（QVGA≈28px）
                                # 实车建议 0.18~0.30（表盘直径占画面高 36%~60%）

# ---------------- 压力表：圆心精修（find_circles 圆心可能有几像素偏差） ----------------
REFINE_ENABLE = True            # True=用“白面->黑表圈”边界再精修圆心/半径（推荐）
REFINE_N_DIR = 8                # 精修用的射线方向数（8 个方向）
REFINE_F_LO = 0.80              # 射线扫描半径下限（相对 find_circles 半径）
REFINE_F_HI = 1.44              # 射线扫描半径上限（容忍圆心偏 ~20% R）
REFINE_N = 26                   # 每条射线的采样点数（步长≈0.026R）
REFINE_RUN_MIN = 3             # 连续暗样本 >= 该值才算表圈（剔除数字/刻度笔画）
REFINE_MIN_RAYS = 5             # 至少多少条射线找到边界才接受精修
REFINE_MAX_SHIFT = 0.45         # 圆心修正量上限（相对 r，防止乱跳）
REFINE_R_MIN_RATIO = 0.75       # 精修后 R / 原 r 的允许下限
REFINE_R_MAX_RATIO = 1.35       # 精修后 R / 原 r 的允许上限

# ---------------- 压力表：指针极坐标扫描 ----------------
DARK_THRESH = 90                # 指针/刻度暗阈值（灰度 0-255，按现场光照标定）
NEEDLE_R0 = 0.15                # 采样半径下限（单位 R）
NEEDLE_R1 = 0.82                # 采样半径上限（单位 R）
NEEDLE_NR = 16                  # 每个角度的半径采样点数（16 个）
NEEDLE_COARSE_N = 90            # 粗扫角度数（360/90 = 4° 一步）
NEEDLE_FINE_HALF = 4            # 细扫范围 ±4°
NEEDLE_FINE_STEP = 1            # 细扫步长 1°
NEEDLE_VALID_FRAC = 0.40        # 指针方向暗比例 >= 该值才算有效
PROMINENCE_MIN = 0.30           # 突出度（峰值暗比例-平均暗比例）下限，防把噪点当指针
# ---------------- 压力表：表盘外观校验（防把二维码盒子/噪点圆当表盘） ----------------
FACE_BRIGHT_MIN = 70           # 表盘“白面”亮度下限（灰度 0-255）
FACE_BRIGHT_FRAC = 0.55         # 面环上亮像素比例下限（数字/指针/反光占少数）
BEZEL_DARK_FRAC = 0.20          # 表圈环上暗像素比例下限（黑表圈）
DIAL_CONTRAST_MIN = 10          # 面环平均亮度 - 圈环平均亮度 的下限

# ---------------- 读数映射（标定常数） ----------------
CAL_ZERO_DEG = 225.0            # 0 MPa 对应的屏幕角度（12点=0°，顺时针）
CAL_SPAN_DEG = 270.0            # 0 -> 满量程扫过的角度
CAL_FULL_SCALE = 0.6            # 满量程 MPa
DEG_PER_MPA = CAL_SPAN_DEG / CAL_FULL_SCALE   # 450 °/MPa
VALUE_MIN_VALID = -0.03         # 读数合理范围（小于此值视为误检，不参与 LOCK）
VALUE_MAX_VALID = 0.65          # （略超过量程也接受，防止满量程抖动）

# 【可选升级接口：刻度自校准】
# 板端若想摆脱固定 CAL_ZERO_DEG（换相机姿态/换表也能自适应），可把 PC 原型
# prototype/gauge_read.py 的 tick_calibration() 移植过来，思路：
#   1) 在 r∈[0.80R,0.88R] 的细刻度环上按 0.25°/步采样（约 1440 角度 x 8 半径
#      = 11520 次 get_pixel，约是现在指针扫描的 8 倍，需要 >5fps 时谨慎）；
#   2) 每角度统计暗像素比例，取 peak（>=0.35）得到 31 条刻度角度；
#   3) 找相邻刻度的最大空档（本表 0.6 与 0 之间是 90°，其余 9°），
#      空档起点是 0.6 满量程刻度 -> zero = 空档起点 + 90°；
#   4) 用 zero 替代 CAL_ZERO_DEG 做映射；自校准失败时回退 CAL_ZERO_DEG。
# PC 验证：A1 得 zero=225.2°（与人工 225° 一致），旋转 ±60° 后 zero 自动
# 跟随旋转（误差 <=0.4°），详见 prototype/validation-report.md §2/§4。
# 预留函数名（目前不启用，保持接口含义清晰）：
#   def tick_calibration(img, cx, cy, r):
#       """返回 (zero_deg, tick_angles) 或 None；实现按上面 4 步。"""

# ---------------- 状态机 ----------------
STABLE_WINDOW_MS = 800          # 锁定判据看“最近 800ms 的读数”，不是固定帧数
STABLE_MIN_SAMPLES = 3          # 时间窗内至少要有这么多有效读数才允许锁定               # 连续多少帧有效且稳定才 LOCK
STABLE_TOL = 0.02               # 稳定判据：5 帧读数极差 <= 0.02 MPa（≈9°）
LOST_FRAMES = 5                 # LOCK 后连续丢失多少帧退回 SEARCH

# ---------------- 巡线（SEARCH 时给 C50C 的 cx/size） ----------------
LINE_ENABLE = True              # True：SEARCH 时发 start=0 + 黑线 blob 的 cx/size
                                # False：压力表场景“手推/遥控到表前，K210 只识别+发停车”
LINE_ROI_FRAC = (0.125, 0.833, 0.75, 0.167)  # (x,y,w,h) 比例 -> QVGA=(40,200,240,40)
LINE_GRAY_THRESH = (0, 55)      # 灰度黑线阈值（LAB 模式下自动换成 LAB）
LINE_LAB_THRESH = (0, 30, -20, 20, -20, 20)
LINE_MIN_PIXELS = 100

# ---------------- 场景2 任务状态机 ----------------
# 计时一律用毫秒（time.ticks_ms），不要用帧数：
#   帧率随“是否在本帧扫指针表/数字表”波动（实测同一脚本 6~25fps），
#   按帧计时会让掉头角度、停车保持时间随帧率漂移。C50C 的动作单位也是时间
#   （90 tick = 0.9 s），只有时间基准才对得上。
# 下列阈值仍需实车标定；没有 K210 原始帧/实测秒数时不写成“已通过”。
MISSION_TAG_IDS = ()             # 空元组=任意 TAG36H11；可填 (1,) 或 (2,)
MISSION_ORIGIN_TAG_IDS = ()      # 回程看到这些 tag 才停车；空元组使用超时收尾
MISSION_TAG_STOP_SIZE = 72       # QVGA 中 tag 外接框边长，需用实车原始帧校准
MISSION_TAG_STABLE_HITS = 2      # 连续 N 次“检测帧”都看到到站 tag 才停车
MISSION_TAG_RELEASE_SIZE = 48    # tag 小于该尺寸后解除“已访问”锁存
MISSION_TAG_RELEASE_HITS = 3     # 连续 N 次检测帧都看不清才释放锁存
MISSION_READ_TIMEOUT_MS = 6000   # 停车后最多等读数的时间（原 80 帧@10fps≈8s）
MISSION_RESUME_MS = 1500         # 停车码至少保持 1.5s（> C50C 0.9s 动作单位）
MISSION_RETURN_AFTER_STATIONS = 1
MISSION_TURN_MS = 10500          # start=2 持续时长：180° / 17.2°/s ≈ 10.5s（待实测）
MISSION_TURN_SETTLE_MS = 1200    # 停止发 start=2 后等 C50C 释放转向状态
MISSION_RETURN_TIMEOUT_MS = 40000
MISSION_ORIGIN_TAG_STOP_SIZE = 72
MISSION_STATION_REQUIRE_GAUGE = True  # 到站读数=数字表(45%)+指针表(5%)都就绪才算完
MISSION_GAUGE_ONLY_AT_STATION = True  # 巡线/掉头阶段不扫指针表，省下 ~1800 get_pixel
DIGITAL_ONLY_AT_STATION = True        # 数字表只在 STOP_READ 扫；单独调数字表时改 False

# 到站标定模式（2026-12-07 加）：True 时每 PRINT_EVERY 帧额外打印一行 [CAL]，
# 把要手抄的数一次给齐——tag 外接框宽高/中心、数字表每行 text+窗宽+字高。
# 现场做法：车停到读表位 → 把此项改 True → 跑 10 秒 → 抄 [CAL] 行 → 填回
# MISSION_TAG_STOP_SIZE / MISSION_ORIGIN_TAG_STOP_SIZE / DIGITAL_CONFIRM_MIN_CHAR_H。
# 不开这个开关也能从普通行看 tag/D，但看不到字高和框宽。
CALIB_MODE = False

# 标定模式下每多少帧把当前画面存成 /flash/cal_view.jpg（0=不存）。
# 现场摆位时用它把"摄像头到底看到什么"拍下来回看，比看串口数字直观。
CALIB_SNAPSHOT_EVERY = 60

# ---------------- 串口 ----------------
UART_TX_PIN = 1                 # K210 UART1_TX -> C10B USART1_RX
UART_RX_PIN = 0                 # K210 UART1_RX <- C10B USART1_TX
UART_BAUD = 115200
SEND_PERIOD_MS = 50             # 20Hz 发送节拍

# ---------------- 调试 ----------------
PRINT_EVERY = 10                # 每 N 帧 print 一次
GC_COLLECT_EVERY = 40           # 每 N 帧 gc.collect()（板端实测长跑必须开：本固件
                                # 的 snapshot/copy 会在 GC 堆上留碎片，不主动收会逐步
                                # 逼近 "Out of normal MicroPython Heap Memory"）
MEM_LOW_WARN = 60000            # 空闲堆低于该值时报一次并强制 gc
DEBUG_DRAW_PROFILE = False      # True 时在 LCD 下方画指针暗比例曲线（调参用）
DRAW_ON_RGB565 = False          # False=直接在原图上画（RGB565 传感器下就是彩色叠加）
                                # True =先转 RGB565 副本再画（只对灰度图有意义；板端实测
                                #       这版固件 to_rgb565(copy=True) 会 MemoryError）

# ============================================================================
# ============================ 全局状态 ======================================
# ============================================================================
STATE_SEARCH = 0
STATE_LOCK = 1

# 场景2 主任务状态。压力表的 STATE_* 只表示读数状态，
# MISSION_* 决定发给 C50C 的动作码，避免“识别成功就停车”抢走巡线逻辑。
MISSION_SEARCH = 0
MISSION_STOP_READ = 1
MISSION_RESUME = 2
MISSION_TURN = 3
MISSION_TURN_SETTLE = 4
MISSION_RETURN = 5
MISSION_DONE = 6

W = 320
H = 240

# 预计算的 sin/cos 表（粗扫 90 个方向，4° 一步）
SIN_TAB = []
COS_TAB = []
# 指针采样半径（单位 R），init 时按 NEEDLE_R0..NEEDLE_R1 均分 NEEDLE_NR 点
RAD_TAB = []
# 暗比例曲线缓冲（复用，避免每帧新建列表）
FRAC_BUF = []

g_send_tick = 0          # 定时器中断只置这个标志
g_uart = None
g_clock = None
g_print_t0 = 0           # 上次打印的时刻（算平均 fps 用）

g_state = STATE_SEARCH
g_value_hist = []            # 每项 (t_ms, value)，只保留最近 STABLE_WINDOW_MS
g_lock_value = 0.0       # LOCK 时显示/上报的读数
g_lost_count = 0         # 连续无效帧计数
g_last_circle = None     # 上一次有效读数用的表盘圆 (cx, cy, r)，用于优先选同一个圆
g_circle_hist = []       # 最近几帧接受的表盘圆，用于中位数平滑（压边框抖动）
g_like_detail = (0.0, 0.0, 0.0, 0.0)  # 上次数表盘外观的分项：(亮面比例, 暗圈比例, 面均值, 圈均值)

g_cand_count = 0         # 本帧候选圆数量（LCD 调试用）
g_track_circle = None    # 追踪中的圆 (cx, cy, r)：命中即跳过 find_circles
g_track_miss = 0         # 追踪复核连续失败帧数
g_prominence = 0.0       # 本帧指针突出度
g_valid = False          # 本帧压力表读数是否有效

g_tag_list = []          # [(id, cx, cy)] 本帧检测到的 tag
g_tag_hold = 0           # tag 显示保持计数（检测周期内偶尔漏检不清屏）
g_qr_payload = ''        # 真二维码 payload（QR_ENABLE 时用）
g_draw_rgb = False       # True=绘制前先转 RGB565 副本（灰度直绘失效时自动开启）

g_digital_rows = []      # 本帧数字表结果（dict: row_name/text/value/bbox/char_h）
g_digital_texts = []     # 本帧解出的行文本列表（如 'V=4.48'）
g_digital_boxes = []     # 本帧数码管的 bbox 列表 [(x,y,w,h)]
g_digital_confirmed = '' # 连续多帧一致的确认读数
g_digital_hist = []      # 最近几次扫描的文本（稳定确认用）
g_digital_value = None   # 确认读数的 float
g_digital_try = 0        # 显示条候选轮转（多行时优先不同行）

g_mission_state = MISSION_SEARCH
g_mission_frame = 0
g_mission_t0 = 0         # 进入当前状态时的 ticks_ms（所有 MISSION_* 计时都用它）
g_mission_station_count = 0
g_mission_tag_stable = 0
g_mission_tag_latched = False
g_mission_tag_missing = 0
g_mission_last_line = (0, 0, 0)
g_mission_read_failed = False

g_gauge_gray = False     # 当前指针表处理用的图像是否为灰度（RGB 模式会用灰度副本）
g_frame_count = 0


# ============================================================================
# ============================== 初始化 ======================================
# ============================================================================
def init_tables():
    """预计算 sin/cos 与半径表（init 时一次性分配，运行期不再新建大表）。"""
    global SIN_TAB, COS_TAB, RAD_TAB, FRAC_BUF
    SIN_TAB = [0.0] * NEEDLE_COARSE_N
    COS_TAB = [0.0] * NEEDLE_COARSE_N
    for k in range(NEEDLE_COARSE_N):
        a = 2.0 * math.pi * k / NEEDLE_COARSE_N
        SIN_TAB[k] = math.sin(a)
        COS_TAB[k] = math.cos(a)
    RAD_TAB = [0.0] * NEEDLE_NR
    for i in range(NEEDLE_NR):
        if NEEDLE_NR > 1:
            RAD_TAB[i] = NEEDLE_R0 + (NEEDLE_R1 - NEEDLE_R0) * i / (NEEDLE_NR - 1)
        else:
            RAD_TAB[i] = NEEDLE_R0
    FRAC_BUF = [0.0] * NEEDLE_COARSE_N


def timer_callback(timer):
    """20Hz 硬件定时器回调（中断上下文）：只置标志，绝不组包/分配内存。"""
    global g_send_tick
    g_send_tick = 1


def setup_uart():
    global g_uart
    fm.register(UART_TX_PIN, fm.fpioa.UART1_TX)
    fm.register(UART_RX_PIN, fm.fpioa.UART1_RX)
    g_uart = UART(UART.UART1, UART_BAUD)
    timer = Timer(Timer.TIMER0, Timer.CHANNEL0, mode=Timer.MODE_PERIODIC,
                  period=SEND_PERIOD_MS, callback=timer_callback)
    timer.start()
    return timer



def mission_transition(state, event):
    """纯状态转移函数，供主循环和离线仿真共同使用。"""
    if state == MISSION_SEARCH:
        if event.get('station_ready'):
            return MISSION_STOP_READ
    elif state == MISSION_STOP_READ:
        if event.get('read_confirmed') or event.get('read_timeout'):
            return MISSION_RESUME
    elif state == MISSION_RESUME:
        if event.get('resume_done'):
            if event.get('return_requested'):
                return MISSION_TURN
            return MISSION_SEARCH
    elif state == MISSION_TURN:
        if event.get('turn_done'):
            return MISSION_TURN_SETTLE
    elif state == MISSION_TURN_SETTLE:
        if event.get('settled'):
            return MISSION_RETURN
    elif state == MISSION_RETURN:
        if event.get('origin_seen') or event.get('return_timeout'):
            return MISSION_DONE
    return state


def digital_result_is_usable(results):
    """拒绝低质量/明显粘连的识别结果，避免刷新帧污染多帧确认。

    字高闸用“已读行均高 + 单行绝对下限”两级，而不是“每行都 >= 20”：
    2026-12-07 在 3 张实拍上做尺寸扫描（sim/run_digital_size_sweep.py），
    QVGA 下字高 16~23 读对、13~15 开始出错、<=12 不可用；用“每行 >=20”会把
    本来读对的中等距离帧全部拒掉（车上永远确认不了）。
    """
    if not results:
        return False
    required = set(DIGITAL_READ_ROWS)
    seen = set()
    heights = []
    for row in results:
        name = row.get('row_name')
        text = str(row.get('text', '')).strip()
        char_h = row.get('char_h')
        if row.get('status'):
            # 状态行（W）只做展示：OFF/0.00 都正常，不参与确认
            continue
        if name not in DIGITAL_READ_ROWS or not text:
            return False
        if name in seen:
            return False
        seen.add(name)
        if char_h is not None:
            if char_h < DIGITAL_CONFIRM_MIN_CHAR_H_ANY:
                return False
            heights.append(char_h)
        if row.get('ghost'):
            # 整行全 8：多路复用鬼影 / 面板自检帧，和真实 8.88 单帧不可区分，不进确认
            return False
        if text in DIGITAL_BAD_TEXTS:
            return False
        if text == 'OFF':
            if name != 'W':
                return False
            continue
        if len(text) > 6:
            return False
        digits = 0
        dots = 0
        for ch in text:
            if ch.isdigit():
                digits += 1
            elif ch == '.':
                dots += 1
            else:
                return False
        if digits == 0 or dots > 1:
            return False
    if seen != required:
        return False
    if heights:
        total = 0
        for h in heights:
            total += h
        if total / float(len(heights)) < DIGITAL_CONFIRM_MIN_CHAR_H:
            return False
    return True


def tag_box_size(tag_item):
    """返回 tag 四边形外接框的最大边长，兼容离线 mock 与真机整数坐标。"""
    corners = tag_item[3] if len(tag_item) > 3 else None
    if not corners or len(corners) < 4:
        return 0
    xs = [int(p[0]) for p in corners]
    ys = [int(p[1]) for p in corners]
    width = max(xs) - min(xs)
    height = max(ys) - min(ys)
    return width if width > height else height


def tag_matches(tag_item, allowed_ids):
    return not allowed_ids or int(tag_item[0]) in allowed_ids


def tag_ready(tag_list, min_size, allowed_ids):
    for item in tag_list:
        if tag_matches(item, allowed_ids) and tag_box_size(item) >= min_size:
            return True
    return False


def mission_command(state, line_info):
    """返回 (start, cx, cy, size)，只复用现有 14 字节帧。"""
    if state == MISSION_TURN:
        return (2, 0, 0, 0)
    if state in (MISSION_STOP_READ, MISSION_TURN_SETTLE, MISSION_DONE):
        return (1, 0, 0, 0)
    if state in (MISSION_SEARCH, MISSION_RESUME, MISSION_RETURN):
        if line_info and len(line_info) >= 3:
            return (0, int(line_info[0]), int(line_info[1]), int(line_info[2]))
        return (0, 0, 0, 0)
    return (1, 0, 0, 0)


def reset_digital_confirmation():
    global g_digital_confirmed, g_digital_hist, g_digital_value
    g_digital_confirmed = ''
    g_digital_hist = []
    g_digital_value = None

def build_frame(follow_x, follow_y, size, start_code):
    """组 14 字节帧：0xCC | Cam_W | Cam_H | x | y | size | start | BCC | 0xDD。

    BCC = 前 12 字节异或。调用在主循环里（不在中断里）。
    注意：圆心精修后 cx/cy/r 可能是 float，这里统一 int 后再打包。
    """
    body = struct.pack('<BHHHHHB', 0xCC, W, H,
                       int(follow_x) & 0xFFFF, int(follow_y) & 0xFFFF,
                       int(size) & 0xFFFF, int(start_code) & 0xFF)
    bcc = 0
    for i in range(12):
        bcc = bcc ^ body[i]
    return body + bytes((bcc, 0xDD))


# ============================================================================
# ============================ 识别：AprilTag ================================
# ============================================================================
def _tag_rois():
    """返回 AprilTag 检测用的 ROI 列表（每个 ROI 像素数必须 < 65536）。

    QVGA：竖向切带、相邻带重叠 TAG_BAND_OVERLAP 像素，覆盖 0..240。
    重叠是必须的——不留缝时，正好跨在接缝上的 tag 会被劈成两半、两条带都认不出
    （2026-12-07 A6 实拍复现：cy=137 的 tag 在 0/120 切法下两条带全空）。
    单条 320x136 板端实测约 190~200 ms，两条一次扫描约 390 ms。
    VGA ：640 宽下任何横带都超 64K，改用“缩小副本”模式（TAG_ROI_MODE 自动改 0）。
    """
    band = TAG_BAND_H
    if band > H:
        band = H
    # 保证 W*band < 65536
    if W * band >= 65536:
        band = (65536 // W) - 4
    step = band - TAG_BAND_OVERLAP
    if step < 1:
        step = 1
    ys = []
    y = 0
    while y + band <= H:
        ys.append(y)
        y += step
    if not ys:
        ys = [0]
    if ys[-1] + band < H:
        ys.append(H - band)     # 最后一条不满高的带，贴底对齐
    return [(0, yy, W, band) for yy in ys]


def detect_tags(img):
    """AprilTag 检测，返回 [(tag_id, cx, cy, corners)]。

    corners 是 4 个角点 (x,y)（已换算回原图坐标），用于 LCD 画框；
    任何异常都返回 []，不中断主循环。
    """
    out = []
    if not TAG_ENABLE:
        return out
    try:
        if TAG_ROI_MODE == 0:
            # 缩小副本：像素数必须 < 65536，比例 TAG_SCALE_ACTIVE 由 init 自动算好
            small = img.copy(x_scale=TAG_SCALE_ACTIVE, y_scale=TAG_SCALE_ACTIVE)
            tags = small.find_apriltags(families=TAG_FAMILIES)
            inv = 1.0 / TAG_SCALE_ACTIVE
            for t in tags:
                if t.id() < 0:
                    continue
                cs = t.corners()
                corners = []
                for p in cs:
                    corners.append((int(p[0] * inv), int(p[1] * inv)))
                out.append((t.id(), int(t.cx() * inv), int(t.cy() * inv), corners))
        else:
            for roi in _tag_rois():
                tags = img.find_apriltags(roi=roi, families=TAG_FAMILIES)
                for t in tags:
                    if t.id() < 0:
                        continue
                    cs = t.corners()
                    corners = []
                    for p in cs:
                        corners.append((int(p[0]), int(p[1])))
                    out.append((t.id(), t.cx(), t.cy(), corners))
    except Exception as e:
        # 真机上若出现 "maximum supported resolution" 以外的异常也只丢本帧
        print('tag detect error:', e)
        return []
    return out


def detect_qrcodes(img):
    """真二维码兼容（默认关闭）：返回 payload 字符串列表。"""
    out = []
    if not QR_ENABLE:
        return out
    try:
        tmp = img.copy()
        tmp.lens_corr(QR_LENS_CORR)     # 例程常用：先做镜头畸变校正
        for q in tmp.find_qrcodes():
            out.append(q.payload())
    except Exception as e:
        print('qr detect error:', e)
    return out


# ============================================================================
# ============================ 识别：表盘圆 ==================================
# ============================================================================
def _circle_params():
    mn = W if W < H else H
    r_min = int(mn * CIRCLE_R_MIN_FRAC)
    r_max = int(mn * CIRCLE_R_MAX_FRAC)
    if r_min < 2:
        r_min = 2
    if r_max <= r_min:
        r_max = r_min + 2
    return r_min, r_max


def find_circle_candidates(img, threshold=None):
    """找表盘圆候选：优先 image.find_circles，失败回退亮区 blob 近圆筛选。

    threshold 可覆盖 CIRCLE_THRESHOLD：暗光下边缘对比弱、Hough 投票分变小，
    用低阈值重扫能把同一个表盘捞回来，但会多出假圆——所以只做兜底，不常开。
    """
    cands = []
    if CIRCLE_ENABLE:
        r_min, r_max = _circle_params()
        thr = CIRCLE_THRESHOLD if threshold is None else threshold
        kw = {'x_stride': CIRCLE_X_STRIDE, 'y_stride': CIRCLE_Y_STRIDE,
              'threshold': thr,
              'x_margin': CIRCLE_X_MARGIN, 'y_margin': CIRCLE_Y_MARGIN,
              'r_margin': CIRCLE_R_MARGIN,
              'r_min': r_min, 'r_max': r_max, 'r_step': CIRCLE_R_STEP}
        if CIRCLE_ROI is not None:
            kw['roi'] = CIRCLE_ROI
        try:
            circles = img.find_circles(**kw)
        except Exception as e:
            print('find_circles error:', e)
            circles = []
        n = 0
        for c in circles:
            x = c.x()
            y = c.y()
            r = c.r()
            if n >= CIRCLE_MAX_CAND:
                break
            if r < r_min or r > r_max:
                continue
            # 圆心+R 必须完整落在画面内（极坐标扫描要求整圆可见）
            if x - r < 0 or y - r < 0 or x + r >= W or y + r >= H:
                continue
            cands.append((x, y, r))
            n += 1
    if (not cands) and BLOB_FALLBACK:
        cands = find_blob_candidates(img)
    return cands


def find_blob_candidates(img):
    """回退：灰度亮区（表盘白底）blob -> 近正方 + 填充率≈π/4 -> 估圆。

    填充率 fill = pixels/(w*h)：圆≈0.785，正方形≈1.0，细长条更低。
    只取“面积大、近正方、填充率接近 0.785”的前几个。
    """
    if USE_GRAYSCALE:
        thresh = [BLOB_GRAY_THRESH]
    else:
        thresh = [BLOB_LAB_THRESH]
    small_rect = 8
    out = []
    try:
        blobs = img.find_blobs(thresh, pixels_threshold=BLOB_MIN_PIXELS,
                               area_threshold=BLOB_MIN_PIXELS, merge=True, margin=4)
    except Exception as e:
        print('find_blobs error:', e)
        return out
    best = []
    for b in blobs:
        x, y, w, h = b.rect()
        if w < BLOB_MIN_RECT or h < BLOB_MIN_RECT:
            continue
        if x < small_rect or y < small_rect or x + w > W - small_rect or y + h > H - small_rect:
            continue
        aspect = float(min(w, h)) / float(max(w, h))
        if aspect < 0.72:
            continue
        fill = float(b.pixels()) / float(w * h)
        if fill < 0.58 or fill > 0.95:
            continue
        r = (w + h) / 4.0
        r_min, r_max = _circle_params()
        if r < r_min or r > r_max:
            continue
        score = b.pixels() * aspect * (1.0 - abs(fill - 0.785) * 2.0)
        best.append((score, x + w // 2, y + h // 2, int(r)))
    best.sort(reverse=True)
    for item in best[:CIRCLE_MAX_CAND]:
        out.append((item[1], item[2], item[3]))
    return out


def pick_circle(cands):
    """从候选圆里选本帧要扫描的那个。

    1) 若上一帧有有效圆：选与之最接近的（同一块表盘，避免同心圆/噪点来回跳）；
    2) 否则：半径大 + 靠近画面中心 的表盘圆（车正对表盘时表盘在中央）。
    """
    if not cands:
        return None
    if g_last_circle is not None:
        lx, ly, lr = g_last_circle
        best, best_d = None, 1e9
        for c in cands:
            d = abs(c[0] - lx) + abs(c[1] - ly) + 2 * abs(c[2] - lr)
            if d < best_d:
                best_d, best = d, c
        if best_d < lr * 0.8 + 20:
            return best
    best, best_score = None, -1e9
    for c in cands:
        x, y, r = c
        dist = math.sqrt((x - W / 2.0) ** 2 + (y - H / 2.0) ** 2)
        score = r - 0.35 * dist          # 大圆优先，但别偏太远
        if score > best_score:
            best_score, best = score, c
    return best


def _any_dial_like(img, cands):
    for c in cands:
        ok, fm, bm = dial_likeness(img, c[0], c[1], c[2])
        if ok:
            return True
    return False


def find_dial_by_bezel(img):
    """直接检测黑色表圈（暗色圆环）来定位表盘。

    原理：压力表的外缘是黑色圆环，白色表盘在内部。
    用 find_blobs 找亮色区域（白色表盘），筛选圆形度高的 blob，
    用质心作为圆心，等效半径作为半径。

    返回 (cx, cy, r) 或 None。
    """
    try:
        # 找亮色 blob（白色表盘）
        blobs = img.find_blobs([(FACE_BRIGHT_MIN, 255)],
                              pixels_threshold=200,
                              area_threshold=200,
                              merge=False)
    except Exception:
        return None

    best = None
    best_score = 0

    for b in blobs:
        x, y, w, h = b.x(), b.y(), b.w(), b.h()
        pixels = b.pixels()
        if w < 30 or h < 30:
            continue
        # 排除覆盖整个画面的 blob
        if w > W * 0.95 or h > H * 0.95:
            continue
        # 等效半径
        r_eq = int(math.sqrt(pixels / math.pi))
        if r_eq < CIRCLE_MIN_DIAL_R:
            continue
        # 圆形度：面积 / 外接矩形面积（圆约为 π/4 ≈ 0.785）
        circularity = float(pixels) / (w * h)
        if circularity < 0.5:  # 白色表盘应该是比较圆的
            continue
        # 中心
        cx, cy = x + w // 2, y + h // 2
        if cx < 0 or cx >= W or cy < 0 or cy >= H:
            continue
        # 验证：中心应该是亮的
        center_v = img.get_pixel(cx, cy)
        if center_v is None:
            continue
        if not g_gauge_gray:
            center_v = (center_v[0] + center_v[1] + center_v[2]) // 3
        if center_v < FACE_BRIGHT_MIN:
            continue
        # 打分：圆形度 * 半径
        score = circularity * r_eq
        if score > best_score:
            best_score = score
            best = (cx, cy, r_eq)

    return best

def find_circle_candidates_adaptive(img):
    """当前阈值找不到“像表盘的圆”时，逐级降阈值重扫（暗光兜底）。

    正常光照第一轮就有合格圆，不会多花时间；只有变暗、模糊、反光不足时
    才多跑 1~2 次 Hough。返回候选列表（可能跨阈值累积）。
    """
    cands = find_circle_candidates(img)
    if CALIB_MODE and (g_frame_count % 20) < 2 and cands:
        for c in sorted(cands, key=lambda t: -t[2])[:3]:
            ok, fm, bm = dial_likeness(img, c[0], c[1], c[2])
            d = g_like_detail
            print('[GAUGE] raw (%d,%d,R=%d) ok=%d 亮面=%.2f 暗圈=%.2f 面=%d 圈=%d'
                  % (c[0], c[1], c[2], 1 if ok else 0, d[0], d[1], fm, bm))
    if any(c[2] >= CIRCLE_MIN_DIAL_R for c in cands):
        # 已经有“表盘尺寸”的候选：不管外观过没过，都不再降阈值重扫（省 0.5s/帧）
        return cands
    if _any_dial_like(img, cands):
        return cands
    for th in CIRCLE_THRESHOLD_LADDER:
        extra = find_circle_candidates(img, threshold=th)
        for c in extra:
            if c not in cands:
                cands.append(c)
        if _any_dial_like(img, cands):
            print('[GAUGE] 降阈值重扫 thr=%d cands=%d' % (th, len(cands)))
            break
    else:
        # 全部阈值都没通过外观闸：把最大的 3 个候选的分项打出来（标定用）
        if cands and (g_frame_count % 10) < 2:
            for c in sorted(cands, key=lambda t: -t[2])[:3]:
                ok, fm, bm = dial_likeness(img, c[0], c[1], c[2])
                d = g_like_detail
                print('[GAUGE] cand (%d,%d,R=%d) ok=%d 亮面=%.2f 暗圈=%.2f 面=%d 圈=%d'
                      % (c[0], c[1], c[2], 1 if ok else 0, d[0], d[1], fm, bm))
    return cands


def pick_circle_scored(img, cands):
    """按“表盘外观”打分选圆，而不是只看大小/靠近画面中心。

    打分 = 面-圈反差（白面黑圈）+ 0.15R + 与上一帧同一个圆的加成。
    暗光下白纸、墙角的假圆往往“面很亮但圈不黑”，反差分会把它压下去；
    上一帧已经锁定的圆只要外观仍合格，就继续用它，避免同心圆之间来回跳。

    返回 (circle, ok_face, face_mean, bezel_mean)；都不合格时 circle=None。
    """
    best, best_score, best_like = None, None, None
    for c in cands:
        if c[2] < CIRCLE_MIN_DIAL_R:
            continue
        ok, fm, bm = dial_likeness(img, c[0], c[1], c[2])
        if not ok:
            continue
        score = (fm - bm) + 0.15 * c[2]
        if g_last_circle is not None:
            lx, ly, lr = g_last_circle
            d = abs(c[0] - lx) + abs(c[1] - ly) + 2 * abs(c[2] - lr)
            if d < lr * 0.6 + 16:
                score += 30.0
        if best_score is None or score > best_score:
            best_score, best, best_like = score, c, (fm, bm)
    if best is None:
        return None, False, 0.0, 0.0
    return best, True, best_like[0], best_like[1]


def _smooth_circle(cx, cy, r):
    """最近 CIRCLE_SMOOTH_N 帧的圆心/半径取中位数：单帧跳动不传到极坐标扫描。"""
    g_circle_hist.append((cx, cy, r))
    while len(g_circle_hist) > CIRCLE_SMOOTH_N:
        g_circle_hist.pop(0)
    xs = sorted(c[0] for c in g_circle_hist)
    ys = sorted(c[1] for c in g_circle_hist)
    rs = sorted(c[2] for c in g_circle_hist)
    m = len(g_circle_hist) // 2
    return int(xs[m]), int(ys[m]), int(rs[m])


# ============================================================================
# ======================= 识别：7 段 LED 数字仪表 ============================
# eTM-3010 实拍标定版，与 prototype/digital_meter_read.py 的 decode_rows_v2 同构：
#   黑显示窗 find_blobs -> 窗内红 blob 按 y 聚行 -> 行内按“位数先验 K + 最小间隙
#   合并”切字符 -> 每个字符在 7 段中心线上取 get_pixel 红度 -> 码表/字母表解码
#   -> 小数点用“像素证据 + 间隙证据 + 量程合理性”打分选位。
# 每行字符数会变（V 行 2~3 位+小数点），所以不能靠亮段 bbox 的间隙切位。

# 7 段“探测点”（相对字符 bbox 的归一化 u,v）；d 只用左半避开右下角小数点
DIG_SEG_PROBES = {
    'a': [(0.35, 0.07), (0.50, 0.07), (0.65, 0.07)],
    'b': [(0.84, 0.25), (0.84, 0.33), (0.84, 0.41), (0.90, 0.33)],
    'c': [(0.84, 0.59), (0.84, 0.67), (0.84, 0.75), (0.90, 0.67)],
    'd': [(0.30, 0.93), (0.38, 0.93), (0.46, 0.93)],
    'e': [(0.06, 0.59), (0.06, 0.67), (0.06, 0.75),
          (0.11, 0.59), (0.11, 0.67), (0.11, 0.75), (0.17, 0.67)],
    'f': [(0.06, 0.25), (0.06, 0.33), (0.06, 0.41),
          (0.11, 0.25), (0.11, 0.33), (0.11, 0.41), (0.17, 0.33)],
    'g': [(0.42, 0.50), (0.50, 0.50), (0.58, 0.50)],
}
DIG_SEG_ORDER = ('a', 'b', 'c', 'd', 'e', 'f', 'g')
DIG_SEG_CODE = {
    0x3F: '0', 0x06: '1', 0x5B: '2', 0x4F: '3', 0x66: '4',
    0x6D: '5', 0x7D: '6', 0x07: '7', 0x7F: '8', 0x6F: '9',
    0x40: '-', 0x00: ' ',
}
DIG_LETTER_CODE = {0x71: 'F', 0x75: 'F', 0x55: 'F', 0x73: 'P',
                   0x77: 'A', 0x79: 'E', 0x38: 'L', 0x5E: 'd',
                   0x76: 'H', 0x50: 'r', 0x54: 'n', 0x5C: 'o',
                   0x39: 'C', 0x7C: 'b', 0x78: 't', 0x3E: 'U'}
DIG_CODE_DIGIT = {}
for _k in DIG_SEG_CODE:
    if DIG_SEG_CODE[_k] not in (' ', '-', ''):
        DIG_CODE_DIGIT[DIG_SEG_CODE[_k]] = _k


def _rgb_red(img, x, y):
    """取像素红度分数 R - max(G,B)；越界/灰度图返回 -1。"""
    if x < 0 or y < 0 or x >= W or y >= H:
        return -1
    p = img.get_pixel(x, y)
    if p is None:
        return -1
    if isinstance(p, int):
        # 灰度图（或 ROI 被转灰度）没有红色信息，判暗而不是抛异常：
        # 识别循环在车上是关键路径，异常会直接打断任务状态机。
        return -1
    r = p[0]
    g = p[1]
    b = p[2]
    m = g if g > b else b
    return r - m


def _red_score(red):
    p = (red - DIGITAL_RED_FLOOR) / float(DIGITAL_RED_SCALE)
    if p < 0.0:
        return 0.0
    if p > 1.0:
        return 1.0
    return p


def _probe_score(img, x0, cw, y0, ch, probes):
    """一组归一化探测点的最大红度分数（单点采样）。"""
    best = -1
    for (u, v) in probes:
        x = int(x0 + u * cw + 0.5)
        y = int(y0 + v * ch + 0.5)
        r = _rgb_red(img, x, y)
        if r > best:
            best = r
    return _red_score(best)


def _digital_roi():
    """本固件 find_blobs 不接受 roi=None（会抛 object 'NoneType' isn't a tuple
    or list），None 必须换成全幅矩形（2026-12-07 板端实测）。"""
    if DIGITAL_ROI:
        return DIGITAL_ROI
    return (0, 0, W, H)


def digital_find_red_blobs(img):
    """find_blobs 找红色 LED 亮段（行/字符切分用）。"""
    try:
        blobs = img.find_blobs([DIGITAL_LAB_THRESH], roi=_digital_roi(),
                               pixels_threshold=3, area_threshold=3,
                               merge=False, margin=0)
    except Exception as e:
        print('digital red find_blobs error:', e)
        return []
    out = []
    for b in blobs:
        x, y, w, h = b.rect()
        if w < 2 or h < 2:
            continue
        out.append({'x': x, 'y': y, 'w': w, 'h': h,
                    'x1': x + w, 'y1': y + h,
                    'cx': b.cx(), 'cy': b.cy(), 'px': b.pixels()})
    return out


def digital_find_windows(img, red_blobs):
    """找黑色显示窗（暗 LAB 大块 + 窗内有红 LED）。"""
    try:
        blobs = img.find_blobs([DIGITAL_WINDOW_LAB_THRESH], roi=_digital_roi(),
                               pixels_threshold=200, area_threshold=200,
                               merge=False, margin=0)
    except Exception as e:
        print('digital window find_blobs error:', e)
        return []
    img_area = float(W * H)
    wins = []
    for b in blobs:
        x, y, w, h = b.rect()
        if w <= 3 or h <= 3:
            continue
        if w < DIGITAL_WINDOW_MIN_W:
            continue
        if w * h < DIGITAL_WINDOW_MIN_AREA * img_area:
            continue
        asp = w / float(h)
        if asp < DIGITAL_WINDOW_ASPECT[0] or asp > DIGITAL_WINDOW_ASPECT[1]:
            continue
        if b.pixels() < DIGITAL_WINDOW_FILL * w * h:
            continue
        cnt = 0
        for rb in red_blobs:
            if x <= rb['cx'] < x + w and y <= rb['cy'] < y + h:
                cnt += 1
        if cnt < DIGITAL_WINDOW_RED_MIN:
            continue
        wins.append({'x': x, 'y': y, 'w': w, 'h': h,
                     'x1': x + w, 'y1': y + h, 'red': cnt})
    wins.sort(key=lambda d: -d['red'])
    if len(wins) > DIGITAL_WINDOW_MAX:
        wins = wins[:DIGITAL_WINDOW_MAX]
    return wins


def _blobs_in_box(blobs, x0, y0, x1, y1):
    out = []
    for b in blobs:
        if b['cx'] >= x0 and b['cx'] < x1 and b['cy'] >= y0 and b['cy'] < y1:
            out.append(b)
    return out


def digital_rows(red_blobs, win):
    """窗内红 blob 按 y 聚行。返回 [{'y','y1','h','x','x1','blobs'}]。"""
    inside = _blobs_in_box(red_blobs, win['x'], win['y'], win['x1'], win['y1'])
    inside.sort(key=lambda b: b['y'])
    rows = []
    for b in inside:
        placed = False
        for row in rows:
            hmax = b['h'] if b['h'] > row['h'] else row['h']
            if b['y'] <= row['y1'] + DIGITAL_ROW_GAP_FRAC * hmax:
                row['blobs'].append(b)
                if b['y1'] > row['y1']:
                    row['y1'] = b['y1']
                if b['y'] < row['y']:
                    row['y'] = b['y']
                if b['x'] < row['x']:
                    row['x'] = b['x']
                if b['x1'] > row['x1']:
                    row['x1'] = b['x1']
                row['h'] = row['y1'] - row['y']
                placed = True
                break
        if not placed:
            rows.append({'y': b['y'], 'y1': b['y1'], 'h': b['h'],
                         'x': b['x'], 'x1': b['x1'], 'blobs': [b]})
    out = []
    for row in rows:
        if row['h'] < 4:
            continue
        out.append(row)
    out.sort(key=lambda r: r['y'])
    return out


def _digital_x_runs(blobs, x0, x1):
    """用 blob 的 x 区间重建“列占用”，返回连续覆盖的 x 区间列表。"""
    ncol = x1 - x0 + 1
    if ncol <= 0:
        return []
    cov = bytearray(ncol)
    for b in blobs:
        a = b['x'] - x0
        c = b['x1'] - x0
        if a < 0:
            a = 0
        if c > ncol:
            c = ncol
        for i in range(a, c):
            cov[i] = 1
    runs = []
    i = 0
    while i < ncol:
        if cov[i]:
            j = i
            while j < ncol and cov[j]:
                j += 1
            runs.append([x0 + i, x0 + j])
            i = j
        else:
            i += 1
    return runs


def _merge_runs_to_k(runs, k):
    """反复合并“间隙最小”的两个 run，直到 run 数 <= k。"""
    runs = list(runs)
    while len(runs) > k:
        best_i = -1
        best_gap = None
        for i in range(len(runs) - 1):
            gap = runs[i + 1][0] - runs[i][1]
            if best_gap is None or gap < best_gap:
                best_gap = gap
                best_i = i
        if best_i < 0:
            break
        runs[best_i] = [runs[best_i][0], runs[best_i + 1][1]]
        del runs[best_i + 1]
    return runs


def digital_row_chars(red_blobs, row):
    """行内切字符：位数先验 K（行宽/字宽） + 最小间隙合并 + 粘连组等分。

    返回 (chars, char_w_est)；chars=[{'x','x1','y','y1','blobs'}]
    """
    row_h = float(row['h'])
    char_w = DIGITAL_CHAR_W_RATIO * row_h
    if char_w <= 2.0:
        return [], 0.0
    if DIGITAL_CHAR_COUNT > 0:
        k_est = DIGITAL_CHAR_COUNT
    else:
        extent = row['x1'] - row['x']
        k_est = int((extent / char_w + 0.16) / 1.16 + 0.5)
        if k_est < 1:
            k_est = 1
        if k_est > DIGITAL_CHAR_COUNT_MAX:
            k_est = DIGITAL_CHAR_COUNT_MAX
    runs = _digital_x_runs(row['blobs'], row['x'], row['x1'])
    min_w = DIGITAL_CHAR_MIN_PIX * row_h
    if min_w < 2.0:
        min_w = 2.0
    runs = [r for r in runs if (r[1] - r[0]) >= min_w]
    if not runs:
        return [], char_w
    runs = _merge_runs_to_k(runs, k_est)
    chars = []
    for (a, b) in runs:
        gw = b - a
        nsplit = 1
        if gw > DIGITAL_CHAR_SPLIT_RATIO * char_w:
            nsplit = int(gw / char_w + 0.5)
        if nsplit < 1:
            nsplit = 1
        if nsplit > 3:
            nsplit = 3
        step = gw / float(nsplit)
        for kk in range(nsplit):
            sx0 = int(a + kk * step + 0.5)
            sx1 = int(a + (kk + 1) * step + 0.5)
            if sx1 <= sx0:
                continue
            bl = [x for x in row['blobs'] if x['cx'] >= sx0 and x['cx'] < sx1]
            if not bl:
                continue
            y0 = min(x['y'] for x in bl)
            y1 = max(x['y1'] for x in bl)
            chars.append({'x': sx0, 'x1': sx1, 'y': y0, 'y1': y1, 'blobs': bl})
    if DIGITAL_CHAR_COUNT > 0 and len(chars) != DIGITAL_CHAR_COUNT:
        # 定长字位兜底：eTM-3010 每行就是 3 个固定间距的字位，
        # 粘连（31.8 的 1 和 8 贴成一个 24px 大 blob）或 1 太窄被 min_w 滤掉时，
        # 直接按行内正文范围等分 3 格，比按间隙猜字宽稳。
        alt = _digital_fixed_cells(row, DIGITAL_CHAR_COUNT)
        if alt:
            chars = alt
    return chars, char_w


def _digital_fixed_cells(row, k):
    """把行内红字范围等分成 k 个字位，按“与格重叠”归属 blob（跨格 blob 两边都用）。"""
    x0 = row['x']
    x1 = row['x1']
    span = x1 - x0
    if span <= k * 2:
        return []
    cells = []
    step = span / float(k)
    for kk in range(k):
        sx0 = int(x0 + kk * step + 0.5)
        sx1 = int(x0 + (kk + 1) * step + 0.5)
        if sx1 <= sx0:
            continue
        bl = [x for x in row['blobs'] if x['x'] < sx1 and x['x1'] > sx0]
        if not bl:
            continue
        y0 = min(x['y'] for x in bl)
        y1 = max(x['y1'] for x in bl)
        cells.append({'x': sx0, 'x1': sx1, 'y': y0, 'y1': y1, 'blobs': bl})
    if len(cells) != k:
        return []
    return cells


def _digital_char_y(ch, row_h):
    """字符的局部 y 范围：7 段字符按“基线对齐”（底边 + 整行高），字母用行范围。

    '4' 这类没有 a 段的字符顶部从 f 段开始，若直接用自己的 y 范围归一化，
    g/d 段探测点会整体偏移；7 段管各字符是底边对齐的，所以用底边 + 行高。
    """
    y0 = ch['y']
    y1 = ch['y1']
    if (y1 - y0) < 0.80 * row_h:
        return ch['row_y'], ch['row_y1']
    ny0 = y1 - int(row_h + 0.5)
    if ny0 < 0:
        ny0 = 0
    if y1 - ny0 < 0.6 * row_h:
        return ch['row_y'], ch['row_y1']
    return ny0, y1


def _lit(img, x, y, thr):
    """单点是否点亮（红度分数 >= 阈值）。越界/取不到像素都算暗。"""
    r = _rgb_red(img, x, y)
    if r < 0:
        return 0
    if _red_score(r) >= thr:
        return 1
    return 0



def _bar_lit_frac(img, x0, x1, ys, thr):
    """横段判定：在给定的一小组 y 上取“行内点亮比例”的最大值。

    只取单行时，字高 20~30px 下横段厚 2~3px，`_digital_char_y` 的基线估计差 1px
    就会整段丢失（实测 '7' 的 a 段漏判 → 读成 '1'）。取 3 行的最大值即可。
    """
    w = x1 - x0
    if w < 3:
        return 0.0
    # 只取中间 60%：横段两端是圆角/光晕，按全长算会把“短横段”的数字（合成图里
    # 的模型横段只有 0.46 字宽）判成没点亮；中间段任何真实横段一定是亮的。
    ins = int(0.20 * w)
    xa = x0 + ins
    xb = x1 - ins
    if xb <= xa:
        xa = x0
        xb = x1 - 1
    best = 0.0
    for y in ys:
        n = 0
        lit = 0
        x = xa
        while x <= xb:
            n += 1
            lit += _lit(img, x, y, thr)
            x += 1
        if n == 0:
            continue
        fr = lit / float(n)
        if fr > best:
            best = fr
    return best


def _stroke_on(img, xa, xb, ya, yb, thr):
    """竖段判定：窄条内任一条 x 上 3 个 y 采样至少 2 个点亮。

    比原来的单点探测稳：低分辨率（字高 20px、笔画 2px）时单点偏 1 px 就整段丢失，
    条带内取“2/3 点亮”既容忍横向 ±1 px，也不会因为一个噪点误判。
    """
    if xb < xa or yb < ya:
        return False
    step = (yb - ya) // 2
    if step < 1:
        step = 1
    x = xa
    while x <= xb:
        cnt = 0
        y = ya
        while y <= yb:
            cnt += _lit(img, x, y, thr)
            if cnt >= 2:
                return True
            y += step
        x += 1
    return False


def digital_decode_segments(img, ch, row, seg_thr):
    """扫描线法解 7 段码（低分辨率主路径）。

    横段 a/g/d 用“行内点亮比例”：连续亮才判亮，避免把小数点/相邻笔画算进来；
    竖段 b/c/f/e 用“左/右窄条内 2/3 点亮”：容忍低分辨率下 1 px 的探测偏差。
    返回 (code, detail)；detail 供调试/质量闸使用。
    """
    row_h = float(row['h'])
    y0, y1 = _digital_char_y(ch, row_h)
    x0 = ch['x']
    x1 = ch['x1']
    # 收缩到本字位框内红字的实际范围（bbox 可能带光晕 padding）。
    # 必须与字位框取交集：31.8 的 '1' 和 '8' 在 QVGA 下会粘成一个大 blob，
    # 若直接用 blob 全宽，第二格会把两位一起当 '8' 读成 3.88。
    lo = None
    hi = None
    for b in ch['blobs']:
        bl = b['x'] if b['x'] > x0 else x0
        br = b['x1'] if b['x1'] < x1 else x1
        if br <= bl:
            continue
        if lo is None or bl < lo:
            lo = bl
        if hi is None or br > hi:
            hi = br
    if lo is not None and hi is not None and (hi - lo) >= 3:
        # 窄字形（'1'）只有 5~6px，若坚持用整格宽度，左右取样带会落在空白处
        # 把 1 读成 8/7；这里直接收缩到格内红字范围。
        x0 = lo
        x1 = hi
    w = x1 - x0
    h = y1 - y0
    if w < 3 or h < 5:
        return 0, {'a': 0.0, 'g': 0.0, 'd': 0.0, 'b': 0, 'c': 0, 'e': 0, 'f': 0}
    y_a = y0 + int(0.10 * h + 0.5)
    y_g = y0 + int(0.50 * h + 0.5)
    y_d = y0 + int(0.90 * h + 0.5)
    ys_a = (y_a - 1, y_a, y_a + 1)
    ys_g = (y_g - 1, y_g, y_g + 1)
    ys_d = (y_d - 1, y_d, y_d + 1)
    fa = _bar_lit_frac(img, x0, x1, ys_a, seg_thr)
    fg = _bar_lit_frac(img, x0, x1, ys_g, seg_thr)
    fd = _bar_lit_frac(img, x0, x1, ys_d, seg_thr)
    band = int(0.22 * w) + 1
    xl0, xl1 = x0, x0 + band
    xr0, xr1 = x1 - band, x1
    # 竖段取样带避开 a/g/d 横段的两端（实拍 QVGA 下横段端头余光会落到 0.16h 处，
    # 让 "3" 误判出 e/f 变成 "8"）：上下各留 0.22h / 0.78h。
    yu0 = y0 + int(0.22 * h + 0.5)
    yu1 = y0 + int(0.46 * h + 0.5)
    yl0 = y0 + int(0.54 * h + 0.5)
    yl1 = y0 + int(0.78 * h + 0.5)
    sb = _stroke_on(img, xr0, xr1, yu0, yu1, seg_thr)
    sc = _stroke_on(img, xr0, xr1, yl0, yl1, seg_thr)
    sf = _stroke_on(img, xl0, xl1, yu0, yu1, seg_thr)
    se = _stroke_on(img, xl0, xl1, yl0, yl1, seg_thr)
    code = 0
    if fa >= DIGITAL_BAR_MIN:
        code |= 1 << 0          # a
    if sb:
        code |= 1 << 1          # b
    if sc:
        code |= 1 << 2          # c
    if fd >= DIGITAL_BAR_MIN:
        code |= 1 << 3          # d
    if se:
        code |= 1 << 4          # e
    if sf:
        code |= 1 << 5          # f
    if fg >= DIGITAL_BAR_MIN:
        code |= 1 << 6          # g
    return code, {'a': fa, 'g': fg, 'd': fd,
                  'b': 1 if sb else 0, 'c': 1 if sc else 0,
                  'e': 1 if se else 0, 'f': 1 if sf else 0}


def _code_nearest(code, table):
    """单段误判纠正：只在“汉明距离 1 且唯一”时接受，否则返回 None。"""
    best = None
    best_d = 9
    tie = False
    for key in table:
        d = 0
        x = code ^ key
        while x:
            d += x & 1
            x >>= 1
        if d < best_d:
            best_d = d
            best = key
            tie = False
        elif d == best_d:
            tie = True
    if best is None or best_d > DIGITAL_SEG_HAMMING or tie:
        return None
    return table[best]


def digital_decode_char(img, ch, row, seg_thr, row_name):
    """解一个字符：返回 (digit/letter/None, code)。"""
    row_h = float(row['h'])
    y0, y1 = _digital_char_y(ch, row_h)
    x0 = ch['x']
    x1 = ch['x1']
    # 水平归一化收缩到“本字位框内亮 blob 的实际范围”：字符 bbox 可能带暗光晕 padding，
    # 直接用 bbox 宽度会让右竖段(b/c)探测点落到光晕上；同时必须与字位框取交集，
    # 否则 31.8 里粘在一起的 '1'+'8' 大 blob 会把这个格子撑成 24px，'1' 认不出来。
    lo = None
    hi = None
    for b in ch['blobs']:
        bl = b['x'] if b['x'] > x0 else x0
        br = b['x1'] if b['x1'] < x1 else x1
        if br <= bl:
            continue
        if lo is None or bl < lo:
            lo = bl
        if hi is None or br > hi:
            hi = br
    if lo is not None and hi is not None and (hi - lo) >= 3:
        x0 = lo
        x1 = hi
    cw = float(x1 - x0)
    chh = float(y1 - y0)
    if cw < 2.0 or chh < 2.0:
        return None, 0
    # 窄 "1"：字宽 < 0.45 倍字高且高度 > 0.5 倍行高
    if cw < 0.45 * chh and (y1 - y0) > 0.5 * row_h:
        return '1', 0x06
    # 主路径：扫描线解段（横段看行内连续点亮，竖段看窄条 2/3 点亮）
    code, _detail = digital_decode_segments(img, ch, row, seg_thr)
    ch_code = DIG_SEG_CODE.get(code)
    if ch_code is not None and ch_code != ' ':
        return ch_code, code
    if row_name in DIGITAL_LETTER_ROWS:
        letter = DIG_LETTER_CODE.get(code)
        if letter is not None:
            return letter, code
    # 次路径：原单点探测（高分辨率、段与段分离时更准），与扫描线结果互为备份
    pcode = 0
    for i, name in enumerate(DIG_SEG_ORDER):
        sc = _probe_score(img, x0, cw, y0, chh, DIG_SEG_PROBES[name])
        if sc >= seg_thr:
            pcode |= (1 << i)
    if pcode != code:
        p_ch = DIG_SEG_CODE.get(pcode)
        if p_ch is not None and p_ch != ' ':
            return p_ch, pcode
        if row_name in DIGITAL_LETTER_ROWS:
            letter = DIG_LETTER_CODE.get(pcode)
            if letter is not None:
                return letter, pcode
    # 末级：单段误判纠正（低分辨率常丢一段），只接受“唯一最近码”
    fix = _code_nearest(code, DIG_SEG_CODE)
    if fix is not None and fix != ' ':
        return fix, code
    if row_name in DIGITAL_LETTER_ROWS:
        letter = _code_nearest(code, DIG_LETTER_CODE)
        if letter is not None:
            return letter, code
    return None, code


def _digit_plausible(text, row_name):
    """量程合理性（eTM-3010：V 0~32V、A 0~10A；前导零排除）。"""
    try:
        v = float(text)
    except ValueError:
        return False
    if row_name == 'V':
        if v < 0.0 or v > 32.5:
            return False
    elif row_name == 'A':
        if v < 0.0 or v > 10.5:
            return False
    else:
        if v < 0.0 or v > 9999.0:
            return False
    if '.' in text:
        ip = text.split('.')[0]
        if len(ip) > 1 and ip[0] == '0':
            return False
    return True


def _dp_run_evidence(img, row, chars, char_w):
    """像素级小数点证据（低分辨率主路径）。

    QVGA 实测：小数点在 320x240 下会和前一位数字的 blob 粘连（4 张 eTM 样例里
    3 张查不到独立的小数点 blob），blob 证据恒为 0，只能退回“间隙大就是小数点”，
    于是 `32.0` 被选成 `3.20`。这里直接扫像素，并用两个约束排除笔画：
      1) 亮游程要短（<= 0.35 字宽）且左侧留 1px 暗 —— 排除横段 d 的右端；
      2) 该点上方 0.22 字高处必须暗 —— 排除竖笔画（b/c 的下半段）。
    返回每个“位间隙”的证据值（0~1，取该处短亮点的红度分数）。
    """
    row_h = float(row['h'])
    ya = row['y'] + int(0.74 * row_h + 0.5)
    yb = row['y1']
    max_run = 0.35 * char_w
    up_probe = int(0.22 * row_h + 0.5)
    if up_probe < 2:
        up_probe = 2
    ev = []
    for k in range(len(chars) - 1):
        x1 = int(chars[k]['x1'])
        xa = int(x1 - 0.35 * char_w)
        # 搜索到“下一位数字的 bbox 内 +0.25 字宽”：实拍里小数点常被 x-run 并进
        # 下一位的字符组（3.18 的 “.” 就贴在 “1” 的左端），只扫间隙会漏掉。
        xb = int(chars[k + 1]['x'] + 0.25 * char_w)
        if xb >= W:
            xb = W - 1
        best = 0.0
        yy = ya
        while yy <= yb:
            run = 0
            run_start = -1
            run_best = 0.0
            x = xa
            while x <= xb + 1:
                s = 0.0
                if x <= xb:
                    s = _red_score(_rgb_red(img, x, yy))
                if s >= DIGITAL_DP_RUN_MIN:
                    if run == 0:
                        run_start = x
                    run += 1
                    if s > run_best:
                        run_best = s
                else:
                    if run > 0 and run <= max_run and run_best > best:
                        # 约束 1：左边要有暗像素（孤立小点，不是横段延续）
                        left_dark = (run_start - 1 >= xa - 1) and \
                            _red_score(_rgb_red(img, run_start - 1, yy)) < DIGITAL_DP_RUN_MIN
                        # 约束 2：上方要暗（不是竖笔画）
                        cx = run_start + run // 2
                        above_dark = _red_score(
                            _rgb_red(img, cx, yy - up_probe)) < DIGITAL_DP_RUN_MIN
                        if left_dark and above_dark:
                            best = run_best
                    run = 0
                    run_best = 0.0
                x += 1
            yy += 1
        ev.append(best)
    return ev


def _dp_blob_evidence(red_blobs, row, chars, char_w):
    """用红 blob 里的小块（小数点）算每位后的“像素证据”（0~1）。"""
    row_h = float(row['h'])
    max_sz = DIGITAL_DP_BLOB_MAX * row_h
    expected = (0.20 * char_w) * (0.18 * row_h)
    if expected < 4.0:
        expected = 4.0
    ev = []
    for k in range(len(chars) - 1):
        xa = int(chars[k]['x1'] - 0.45 * char_w)
        xb = int(chars[k]['x1'] + 0.60 * char_w)
        ya = int(row['y'] + 0.68 * row_h)
        yb = row['y1']
        best = 0.0
        for b in red_blobs:
            if b['cx'] < xa or b['cx'] > xb:
                continue
            if b['cy'] < ya or b['cy'] > yb:
                continue
            if b['w'] > max_sz or b['h'] > max_sz:
                continue
            if b['w'] < 2 or b['h'] < 2:
                continue
            # 小数点近似方形；底横段(d)被条带截断后是“扁条”，用长宽比排除
            asp = b['w'] / float(b['h'])
            if asp < 0.55 or asp > 1.90:
                continue
            # 贴行底部条带顶边的不是小数点（是竖笔画被截断）
            if b['y'] <= ya + 1:
                continue
            area = float(b['w'] * b['h'])
            if area > best:
                best = area
        v = best / expected
        if v > 1.0:
            v = 1.0
        ev.append(v)
    return ev


def _dp_gap_evidence(chars, char_w):
    ev = []
    for k in range(len(chars) - 1):
        gap = (chars[k + 1]['x'] - chars[k]['x1']) / char_w
        v = (gap - 0.18) / 0.45
        if v < 0.0:
            v = 0.0
        if v > 1.0:
            v = 1.0
        ev.append(v)
    return ev


def digital_choose_dp(img, red_blobs, row, chars, char_w, digits, row_name):
    """选小数点位置：像素游程证据 + blob 证据 + 间隙证据 + 量程合理性 打分。"""
    k = len(digits)
    if k <= 1:
        text = ''.join(digits)
        try:
            return [False], text, float(text)
        except ValueError:
            return [False], text, None
    pix_run = _dp_run_evidence(img, row, chars, char_w)
    pix_blob = _dp_blob_evidence(red_blobs, row, chars, char_w)
    gap = _dp_gap_evidence(chars, char_w)
    best = None
    best_plain = None
    for idx in range(k - 1):
        text = ''
        for j in range(k):
            text += digits[j]
            if j == idx:
                text += '.'
        plausible = _digit_plausible(text, row_name)
        pix = pix_run[idx]
        if pix_blob[idx] > pix:
            pix = pix_blob[idx]
        # 像素证据权重最高：32.0 / 4.48 这类只差小数点的读法，间隙证据区分不了
        score = 4.0 * pix + 1.2 * gap[idx] + (3.0 if plausible else 0.0)
        if best is None or score > best[0]:
            best = (score, idx, text, plausible)
        # 前导零只在“0.xx”这种一位整数时合法；01.9 这类记成候选，只在逼近最优时替换
        ip = text.split('.')[0]
        if not (len(ip) > 1 and ip[0] == '0'):
            if best_plain is None or score > best_plain[0]:
                best_plain = (score, idx, text, plausible)
    if best_plain is not None and best_plain[1] != best[1] \
            and best_plain[0] >= best[0] - 0.8:
        # 小数点证据接近时，优先不含非法前导零的读法（0.19 而不是 01.9）
        best = best_plain
    idx = best[1]
    text = best[2]
    dp_after = [False] * k
    dp_after[idx] = True
    value = None
    if best[3]:
        try:
            value = float(text)
        except ValueError:
            value = None
    return dp_after, text, value


def _normalize_letter_text(text):
    """W 行状态字母归一化（7 段 F 可能被解成 P）。"""
    if not text:
        return text
    t = text
    if len(t) >= 2 and (t[0] == 'O' or t[0] == '0'):
        tail = t[1:].replace('P', 'F')
        ok = True
        for c in tail:
            if c not in ('F', 'O', 'E'):
                ok = False
                break
        if ok and tail:
            return 'O' + tail
    return t


def digital_decode_window(img, win, red_blobs, read_rows):
    """解一个显示窗；返回 [{'row_name','text','value','bbox','char_h','upscaled'}]。"""
    rows = digital_rows(red_blobs, win)
    if not rows:
        return []
    out = []
    for ri in range(len(rows)):
        if ri >= len(DIGITAL_ROW_TYPES):
            break
        row_name = DIGITAL_ROW_TYPES[ri]
        if row_name == '':
            continue
        if row_name not in read_rows and row_name not in DIGITAL_STATUS_ROWS:
            continue
        row = rows[ri]
        chars, char_w = digital_row_chars(red_blobs, row)
        if not chars:
            continue
        row_h = float(row['h'])
        seg_thr = DIGITAL_SEG_MIN
        for (min_h, thr) in DIGITAL_SEG_THR_TABLE:
            if row_h >= min_h:
                seg_thr = thr
                break
        digits = []
        codes = []
        n_letter = 0
        failed = False
        for ch in chars:
            ch['row_y'] = row['y']
            ch['row_y1'] = row['y1']
            d, code = digital_decode_char(img, ch, row, seg_thr, row_name)
            if d is None:
                failed = True
                break
            if not d.isdigit():
                n_letter += 1
            digits.append(d)
            codes.append(code)
        if failed or not digits:
            continue
        if n_letter > 0:
            dp_after = [False] * len(digits)
            text = ''.join(digits)
            text = text.replace('0', 'O')
            text = _normalize_letter_text(text)
            value = None
        else:
            dp_after, text, value = digital_choose_dp(img, red_blobs, row, chars,
                                                      char_w, digits, row_name)
        text = text.strip()
        if not text or len(text) > 6:
            continue
        row_red = _digital_row_red(img, row)
        ghost = _digital_is_ghost_text(text)
        out.append({'row_name': row_name, 'text': text, 'value': value,
                    'bbox': (int(row['x']), int(row['y']),
                             int(row['x1'] - row['x']), int(row['y1'] - row['y'])),
                    'char_h': row['h'], 'upscaled': 1,
                    'row_red': row_red, 'ghost': ghost,
                    'status': row_name in DIGITAL_STATUS_ROWS})
    return out


def _digital_row_red(img, row):
    """一行内最亮处的红度（在亮段 blob 中心取最大），用于判断“鬼影/暗行”。"""
    best = -1
    for b in row['blobs']:
        r = _rgb_red(img, int(b['cx']), int(b['cy']))
        if r > best:
            best = r
    return best


def _digital_is_ghost_text(text):
    """多路复用鬼影/自检帧的典型输出：整行全是 8（所有段都点亮）。

    实拍 663/664（2026-11-30 补拍）证明这块表在短曝光/多路复用相位不对时，
    未选中的行会以“全部笔画同时微亮”的方式出现，解码结果就是 8.88 / 888。
    这种结果和真实读数 8.88 在单帧上不可区分，所以一律不进入多帧确认历史。
    """
    if not text:
        return False
    n8 = 0
    n = 0
    for c in text:
        if c == '.':
            continue
        n += 1
        if c == '8':
            n8 += 1
    return n >= 2 and n8 == n


def _digital_upscale(img, win, factor):
    """把显示窗 ROI 放大 factor 倍（K210: image.copy(roi, x_scale, y_scale)）。"""
    if factor <= 1 or not DIGITAL_UPSCALE_ENABLE:
        return None
    x0 = win['x']
    y0 = win['y']
    w = win['w']
    h = win['h']
    if x0 < 0:
        x0 = 0
    if y0 < 0:
        y0 = 0
    if x0 + w > W:
        w = W - x0
    if y0 + h > H:
        h = H - y0
    if w < 8 or h < 8:
        return None
    if w * factor > DIGITAL_UPSCALE_MAX_W or h * factor > DIGITAL_UPSCALE_MAX_H:
        return None
    try:
        up = img.copy(roi=(x0, y0, w, h), x_scale=factor, y_scale=factor)
    except Exception as e:
        print('digital upscale error:', e)
        return None
    return up


def digital_find_rows(img):
    """数字表识别：返回 [{'row_name','text','value','bbox','char_h'}]。"""
    red_blobs = digital_find_red_blobs(img)
    if not red_blobs:
        return []
    wins = digital_find_windows(img, red_blobs)
    read_rows = DIGITAL_READ_ROWS
    for win in wins:
        res = digital_decode_window(img, win, red_blobs, read_rows)
        rows0 = digital_rows(red_blobs, win)
        max_h = 0
        for r in rows0:
            if r['h'] > max_h:
                max_h = r['h']
        want = len(rows0)
        if want > len(read_rows):
            want = len(read_rows)
        need_up = (max_h > 0 and max_h < DIGITAL_UPSCALE_CHAR_H) or len(res) < want
        if need_up:
            up = _digital_upscale(img, win, DIGITAL_UPSCALE_FACTOR)
            if up is not None:
                up_red = digital_find_red_blobs(up)
                if up_red:
                    up_w = up.width()
                    up_h = up.height()
                    # 窗内所有红 blob 的 bbox 并集作为放大图里的“窗”
                    x0 = W
                    y0 = H
                    x1 = 0
                    y1 = 0
                    for b in up_red:
                        if b['x'] < x0:
                            x0 = b['x']
                        if b['y'] < y0:
                            y0 = b['y']
                        if b['x1'] > x1:
                            x1 = b['x1']
                        if b['y1'] > y1:
                            y1 = b['y1']
                    if x1 > x0 and y1 > y0:
                        win2 = {'x': 0, 'y': 0, 'w': up_w, 'h': up_h,
                                'x1': up_w, 'y1': up_h}
                        res2 = digital_decode_window(up, win2, up_red, read_rows)
                        if len(res2) > len(res):
                            # 坐标缩回原图
                            for r in res2:
                                bx, by, bw, bh = r['bbox']
                                r['bbox'] = (win['x'] + int(bx / float(DIGITAL_UPSCALE_FACTOR) + 0.5),
                                             win['y'] + int(by / float(DIGITAL_UPSCALE_FACTOR) + 0.5),
                                             int(bw / float(DIGITAL_UPSCALE_FACTOR) + 0.5),
                                             int(bh / float(DIGITAL_UPSCALE_FACTOR) + 0.5))
                                r['char_h'] = int(r['char_h'] / float(DIGITAL_UPSCALE_FACTOR) + 0.5)
                                r['upscaled'] = DIGITAL_UPSCALE_FACTOR
                            return res2
        if res:
            return res
    return []


def digital_scan(img):
    """一帧数字表识别（返回结果列表；供 digital_update 使用）。"""
    if not DIGITAL_ENABLE:
        return []
    res = digital_find_rows(img)
    if len(res) > DIGITAL_MAX_DISPLAYS:
        res = res[:DIGITAL_MAX_DISPLAYS]
    return res


def digital_update(img):
    """更新数字表状态（整组结果连续多帧一致才确认）。"""
    global g_digital_rows, g_digital_confirmed, g_digital_hist
    global g_digital_value, g_digital_texts, g_digital_boxes
    if DIGITAL_REQUIRE_TAG and not g_tag_list:
        return
    res = digital_scan(img)
    g_digital_rows = res
    g_digital_texts = [r['row_name'] + '=' + r['text'] for r in res]
    g_digital_boxes = [r['bbox'] for r in res]
    if not digital_result_is_usable(res):
        # 保留本帧画面供调试，但不让刷新撕裂/粘连字符污染稳定历史。
        g_digital_hist = []
        return
    # 一致性只看读数行：W 行的 OFF/0.00 抖动不该把 V/A 的稳定判定拖垮
    key = ' '.join([r['row_name'] + '=' + r['text'] for r in res
                    if not r.get('status')])
    g_digital_hist.append(key)
    while len(g_digital_hist) > DIGITAL_STABLE_FRAMES:
        g_digital_hist.pop(0)
    if len(g_digital_hist) >= DIGITAL_STABLE_FRAMES:
        same = True
        for t in g_digital_hist:
            if t != g_digital_hist[0]:
                same = False
                break
        if same:
            g_digital_confirmed = ' '.join(g_digital_texts)
            g_digital_value = None
            for r in res:
                if r['row_name'] == 'V' and r['value'] is not None:
                    g_digital_value = r['value']
                    break
            if g_digital_value is None:
                for r in res:
                    if r['value'] is not None:
                        g_digital_value = r['value']
                        break


# ============================ 识别：指针角度 ================================
# ============================================================================
def _solve3(a, b):
    """3x3 线性方程组求解（Cramer 法则，纯 MicroPython 可用）。"""
    det = (a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
           - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
           + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]))
    if det > -1e-9 and det < 1e-9:
        return None
    out = [0.0, 0.0, 0.0]
    for k in range(3):
        m = [[a[i][j] for j in range(3)] for i in range(3)]
        for i in range(3):
            m[i][k] = b[i]
        d = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
             - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
             + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
        out[k] = d / det
    return out


def refine_dial_center(img, cx, cy, r):
    """用 8 条射线的“白面->黑表圈”边界精修表盘圆心/R，返回 (cx, cy, R, ok)。

    原理：find_circles 给的圆心可能偏几像素（Hough 投票离散化/表圈内沿外沿），
    而极坐标扫描对圆心误差很敏感（r 小的地方 1px 就是几度）。
    每条射线从 REFINE_F_LO*r 扫到 REFINE_F_HI*r，用 (亮max+暗min)/2 作阈值，
    找**第一段长度 >= REFINE_RUN_MIN 的连续暗样本**作为白面外缘（数字/刻度笔画
    太窄会被 run 长度条件剔除）；再对 8 个边界做 d = R + dx*sinθ - dy*cosθ
    三参数最小二乘 + 残差剪除，得到圆心修正量。

    代价：8 方向 x REFINE_N 采样 ≈ 208 次 get_pixel/帧。
    """
    if r < 8:
        return cx, cy, r, False
    rs = []
    ths = []
    for k in range(REFINE_N_DIR):
        a = 2.0 * math.pi * k / REFINE_N_DIR
        s = math.sin(a)
        c = math.cos(a)
        vals = [0] * REFINE_N
        vmax = 0
        vmin = 255
        for i in range(REFINE_N):
            f = REFINE_F_LO + (REFINE_F_HI - REFINE_F_LO) * i / (REFINE_N - 1)
            rr = f * r
            x = int(cx + rr * s + 0.5)
            y = int(cy - rr * c + 0.5)
            v = 255
            if x >= 0 and y >= 0 and x < W and y < H:
                v = img.get_pixel(x, y)
                if v is None:
                    v = 255
                elif not g_gauge_gray:
                    v = (v[0] + v[1] + v[2]) // 3
            vals[i] = v
            if v > vmax:
                vmax = v
            if v < vmin:
                vmin = v
        if vmax - vmin < 25:      # 这条射线没有“白面-黑圈”对比（可能出画/反光）
            continue
        mid = (vmax + vmin) / 2.0
        found = -1
        i = 0
        while i < REFINE_N:
            if vals[i] < mid:
                j = i
                while j < REFINE_N and vals[j] < mid:
                    j += 1
                if j - i >= REFINE_RUN_MIN:
                    found = i
                    break
                i = j
            else:
                i += 1
        if found >= 0:
            f = REFINE_F_LO + (REFINE_F_HI - REFINE_F_LO) * found / (REFINE_N - 1)
            rs.append(f * r)
            ths.append(math.atan2(s, c))
    if len(rs) < REFINE_MIN_RAYS:
        return cx, cy, r, False
    R = r
    dx = 0.0
    dy = 0.0
    for _ in range(3):
        n = len(rs)
        N = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
        b = [0.0, 0.0, 0.0]
        for i in range(n):
            row = [1.0, math.sin(ths[i]), -math.cos(ths[i])]
            for p in range(3):
                b[p] += row[p] * rs[i]
                for q in range(3):
                    N[p][q] += row[p] * row[q]
        sol = _solve3(N, b)
        if sol is None:
            return cx, cy, r, False
        R, dx, dy = sol
        if R < 4.0:
            return cx, cy, r, False
        # 残差剪除，抑制个别射线被数字/反光带偏
        keep_r = []
        keep_t = []
        for i in range(n):
            pred = R + dx * math.sin(ths[i]) - dy * math.cos(ths[i])
            if abs(rs[i] - pred) < 0.06 * R:
                keep_r.append(rs[i])
                keep_t.append(ths[i])
        if len(keep_r) < REFINE_MIN_RAYS:
            break
        rs = keep_r
        ths = keep_t
    shift = abs(dx) + abs(dy)
    if shift > REFINE_MAX_SHIFT * r:
        return cx, cy, r, False
    if R < REFINE_R_MIN_RATIO * r or R > REFINE_R_MAX_RATIO * r:
        return cx, cy, r, False
    return cx + dx, cy + dy, R, True


def _ring_stats(img, cx, cy, r, frac, n=16):
    """在半径 frac*R 的环上采 n 点，返回 (亮度列表, 均值)。"""
    vals = []
    total = 0
    for k in range(n):
        a = 2.0 * math.pi * k / n
        x = int(cx + frac * r * math.sin(a) + 0.5)
        y = int(cy - frac * r * math.cos(a) + 0.5)
        v = 255
        if 0 <= x < W and 0 <= y < H:
            v = img.get_pixel(x, y)
            if v is None:
                v = 255
            elif not g_gauge_gray:
                v = (v[0] + v[1] + v[2]) // 3
        vals.append(v)
        total += v
    return vals, total / float(n)


def dial_likeness(img, cx, cy, r):
    """表盘外观校验：白面 + 黑表圈，返回 (ok, face_mean, bezel_mean)。

    面环固定取 0.45R（一定是白表盘内部）。圈环不固定死 1.0R：
    Hough 给出的 R 有时是白面半径、有时是外圈半径，1.0R 可能落在灰金属圈上。
    先看 1.0R，不够黑再依次看 1.2R / 1.4R / 1.55R，取最黑的那圈，
    只要任意一圈够黑且与白面对比明显，就认为这是表盘。
    """
    global g_like_detail
    face_vals, face_mean = _ring_stats(img, cx, cy, r, 0.45)
    face_bright = 0
    for v in face_vals:
        if v >= FACE_BRIGHT_MIN:
            face_bright += 1
    fb = float(face_bright) / 16.0

    best_frac = 1.0
    best_vals, best_mean = _ring_stats(img, cx, cy, r, 1.0)
    best_dark = _dark_frac(best_vals, face_mean)
    if best_dark < BEZEL_DARK_FRAC:
        for frac in (1.2, 1.4, 1.55):
            vals, mean = _ring_stats(img, cx, cy, r, frac)
            d = _dark_frac(vals, face_mean)
            if d > best_dark:
                best_frac, best_vals, best_mean, best_dark = frac, vals, mean, d
            if best_dark >= BEZEL_DARK_FRAC:
                break
    ok = (fb >= FACE_BRIGHT_FRAC and best_dark >= BEZEL_DARK_FRAC and
          face_mean - best_mean >= DIAL_CONTRAST_MIN)
    g_like_detail = (fb, best_dark, face_mean, best_mean)
    return ok, face_mean, best_mean


def _dark_frac(vals, face_mean):
    """暗光下自动曝光会把整体亮度往下压，用“比白面暗 28%”做相对判据。"""
    thr = face_mean * 0.72
    if thr < DARK_THRESH:
        thr = DARK_THRESH
    n = 0
    for v in vals:
        if v < thr:
            n += 1
    return float(n) / len(vals)


def _dark_frac_at(img, cx, cy, r, s, c):
    """沿角度 (s,c) 采样 NEEDLE_NR 个半径点，返回暗像素比例。

    内层循环直接调 img.get_pixel（不经过函数转发），RGB565 时取三通道均值。
    """
    dark = 0
    for i in range(NEEDLE_NR):
        rr = RAD_TAB[i] * r
        x = int(cx + rr * s + 0.5)
        y = int(cy - rr * c + 0.5)
        if x >= 0 and y >= 0 and x < W and y < H:
            v = img.get_pixel(x, y)
            if v is None:
                continue
            if not g_gauge_gray:
                v = (v[0] + v[1] + v[2]) // 3
            if v < DARK_THRESH:
                dark += 1
    if NEEDLE_NR <= 0:
        return 0.0
    return float(dark) / NEEDLE_NR


def _in_scale_arc(deg):
    """只认刻度弧上的角度：0 MPa 在 CAL_ZERO_DEG，满量程顺时针扫 CAL_SPAN_DEG。

    表盘下方（刻度弧以外）常印着厂标、型号和指针对重块，它们的暗度很高，
    不限角度的话“最暗方向”经常落到 190° 附近，读出来就是 0.7 MPa 的假值。
    """
    lo = CAL_ZERO_DEG - 8.0
    hi = CAL_ZERO_DEG + CAL_SPAN_DEG + 8.0
    d = (deg - lo) % 360.0
    return d <= (hi - lo)


def needle_scan(img, cx, cy, r):
    """极坐标扫描指针。返回 (ok, deg, peak_frac, prominence)。

    coarse: 90 个角度 × 16 半径 = 1440 次 get_pixel
    fine  : ±4° 内 1° 共 9 个角度 × 16 半径 = 144 次
    合计约 1584 次/帧，满足“~2000 次以内”。
    fracs 用全局缓冲复用，避免每帧新建 90 元素列表产生堆碎片。
    """
    total = 0.0
    best_k = 0
    best_f = -1.0
    n_valid = 0
    for k in range(NEEDLE_COARSE_N):
        deg_k = k * 360.0 / NEEDLE_COARSE_N
        if not _in_scale_arc(deg_k):
            FRAC_BUF[k] = 0.0
            continue
        f = _dark_frac_at(img, cx, cy, r, SIN_TAB[k], COS_TAB[k])
        FRAC_BUF[k] = f
        total += f
        n_valid += 1
        if f > best_f:
            best_f, best_k = f, k
    if n_valid <= 0:
        return (False, 0.0, 0.0, 0.0)
    mean_f = total / n_valid
    prominence = best_f - mean_f
    if best_f < NEEDLE_VALID_FRAC or prominence < PROMINENCE_MIN:
        return (False, best_k * 360.0 / NEEDLE_COARSE_N, best_f, prominence)

    # 细扫：在最暗角 ±NEEDLE_FINE_HALF 内按 NEEDLE_FINE_STEP 细分，
    # 用暗比例加权质心得到亚度角度（对“指针有宽度”的暗平台更稳定）
    center_deg = best_k * 360.0 / NEEDLE_COARSE_N
    acc_sin = 0.0
    acc_cos = 0.0
    wsum = 0.0
    d = -NEEDLE_FINE_HALF
    while d <= NEEDLE_FINE_HALF:
        deg = center_deg + d
        a = math.radians(deg)
        f = _dark_frac_at(img, cx, cy, r, math.sin(a), math.cos(a))
        if f >= best_f - 0.02:      # 只统计峰值平台，避免边缘拉偏
            w = f
            acc_sin += w * math.sin(a)
            acc_cos += w * math.cos(a)
            wsum += w
        d += NEEDLE_FINE_STEP
    if wsum > 0.0:
        deg = math.degrees(math.atan2(acc_sin, acc_cos))
    else:
        deg = center_deg
    if deg < 0.0:
        deg += 360.0
    return (True, deg, best_f, prominence)


# ============================================================================
# ============================ 识别：读数 ====================================
# ============================================================================
def angle_to_value(deg):
    """角度 -> 有符号 MPa（指针略在 0 刻度另一侧时为小负值；避免 0/360 环绕）。"""
    d = (deg - CAL_ZERO_DEG + 180.0) % 360.0 - 180.0
    return d / DEG_PER_MPA


def median_of(values):
    """小列表中位数（5 点中值滤波；对“读数”做中值，天然避开 0/360 环绕）。"""
    n = len(values)
    if n == 0:
        return 0.0
    s = sorted(values)
    return s[n // 2]


def _disable_gray_copy():
    """灰度副本不可用（本机固件 copy=True 通路失效）时永久关闭，只报一次。"""
    global GAUGE_GRAY_COPY
    GAUGE_GRAY_COPY = False


def _gauge_eval(img, cx, cy, r, res):
    """已定圆心：验外观 -> 扫指针 -> 更新状态机。两条路（找圆 / 追踪）共用。"""
    global g_valid, g_prominence, g_lost_count, g_state, g_value_hist, g_lock_value
    global g_last_circle, g_track_circle, g_track_miss
    ok_face2, face_mean2, bez_mean2 = dial_likeness(img, cx, cy, r)
    res['face_mean'] = face_mean2
    res['bezel_mean'] = bez_mean2
    if not ok_face2:
        g_valid = False
        g_prominence = 0.0
        g_lost_count += 1
        _state_after_invalid()
        return res
    ok, deg, peak, prom = needle_scan(img, cx, cy, r)
    g_prominence = prom
    res['deg'] = deg
    res['peak'] = peak
    res['prom'] = prom
    if (not ok):
        g_valid = False
        g_lost_count += 1
        _state_after_invalid()
        return res

    value = angle_to_value(deg)
    if value < VALUE_MIN_VALID or value > VALUE_MAX_VALID:
        g_valid = False
        g_lost_count += 1
        _state_after_invalid()
        return res

    # 有效帧：刷新历史与状态机
    g_track_circle = (cx, cy, r)
    g_track_miss = 0
    g_valid = True
    res['ok'] = True
    res['value'] = value
    g_lost_count = 0
    g_last_circle = (cx, cy, r)
    now = time.ticks_ms()
    g_value_hist.append((now, value))
    while g_value_hist and time.ticks_diff(now, g_value_hist[0][0]) > STABLE_WINDOW_MS:
        g_value_hist.pop(0)
    vals = [v for (_, v) in g_value_hist]
    med = median_of(vals)
    res['value_clip'] = _clamp_value(med)

    if g_state == STATE_SEARCH:
        if (len(vals) >= STABLE_MIN_SAMPLES and r >= _r_min_lock()
                and (max(vals) - min(vals)) <= STABLE_TOL):
            g_state = STATE_LOCK
            g_lock_value = med
            print('[LOCK] P=%.3f MPa  R=%d  needle=%.1f  n=%d'
                  % (_clamp_value(med), r, deg, len(vals)))
    else:
        g_lock_value = med
    return res


def gauge_step(img):
    """一帧压力表处理：找圆 -> 选圆 -> 扫指针 -> 更新状态机。

    返回本帧结果 dict（供 LCD/打印用）。
    """
    global g_state, g_value_hist, g_lock_value, g_lost_count
    global g_last_circle, g_cand_count, g_prominence, g_valid
    global g_gauge_gray, g_track_circle, g_track_miss

    res = {'ok': False, 'cx': 0, 'cy': 0, 'r': 0, 'deg': 0.0,
           'peak': 0.0, 'prom': 0.0, 'value': 0.0, 'value_clip': 0.0,
           'cands': 0, 'track': 0, 'bezel': 0}
    if not GAUGE_ENABLE:
        return res

    gimg = img
    if (not USE_GRAYSCALE) and GAUGE_GRAY_COPY:
        try:
            # 板端实测（2026-12-07）：本固件 to_grayscale(copy=True) 必抛 MemoryError，
            # 但 img.copy() 正常 → 先复制一份再原地转灰，等价且不碰原帧
            src = None
            try:
                src = img.copy()
            except Exception:
                src = None
            if src is not None:
                gimg = src.to_grayscale()
                src = None
            else:
                gimg = img.to_grayscale(copy=True)
            g_gauge_gray = True
        except Exception as e:
            # 两条路都不通：永久降级为 RGB565 直检，避免每帧报错刷屏
            print('gauge gray copy error, 永久改用 RGB565 直检:', e)
            gimg = img
            g_gauge_gray = False
            _disable_gray_copy()
    else:
        g_gauge_gray = USE_GRAYSCALE

    # 追踪快路：上一帧确认过的圆先做一次廉价外观复核，通过就完全跳过 Hough 找圆
    if GAUGE_TRACK and g_track_circle is not None:
        tcx, tcy, tr = g_track_circle
        if dial_likeness(gimg, tcx, tcy, tr)[0]:
            # 追踪帧固定圆心：精修每帧会给几像素修正，指针角度跟着漂，
            # 偶尔整帧判无效，丢够 LOST_FRAMES 就退回 SEARCH。
            # 圆心只在“重新找圆”时更新；追踪失败 2 帧后会自动回去找圆。
            res['track'] = 1
            res['cx'], res['cy'], res['r'] = tcx, tcy, tr
            return _gauge_eval(gimg, tcx, tcy, tr, res)
        g_track_miss += 1
        if g_track_miss >= TRACK_MISS_MAX:
            g_track_circle = None

    # 优先用黑色表圈直接定位（比 Hough 稳定）
    bezel_circle = find_dial_by_bezel(gimg)
    if bezel_circle is not None:
        cx, cy, r = bezel_circle
        res['cands'] = 1
        res['bezel'] = 1
    else:
        # 回退到 Hough 找圆
        cands = find_circle_candidates_adaptive(gimg)
        g_cand_count = len(cands)
        res['cands'] = len(cands)
        res['bezel'] = 0
        # 选圆直接按“白面+黑圈”外观打分：暗光下白纸/墙角假圆面亮但圈不黑，会被压下去
        circle, ok_face, face_mean, bez_mean = pick_circle_scored(gimg, cands)
        if circle is None:
            g_valid = False
            g_prominence = 0.0
            g_lost_count += 1
            _state_after_invalid()
            return res
        cx, cy, r = circle
    # 圆心精修：find_circles 的圆心可能有几像素偏差，极坐标扫描对圆心很敏感
    if REFINE_ENABLE:
        ncx, ncy, nr, ok_refine = refine_dial_center(gimg, cx, cy, r)
        if ok_refine:
            cx, cy, r = ncx, ncy, nr
    # 时域中位数：暗光下单帧半径能跳 5~10px，指针角度会跟着乱摆
    cx, cy, r = _smooth_circle(cx, cy, r)
    res['cx'], res['cy'], res['r'] = cx, cy, r
    return _gauge_eval(gimg, cx, cy, r, res)

def _r_min_lock():
    mn = W if W < H else H
    return int(mn * R_MIN_LOCK_FRAC)


def _clamp_value(v):
    if v < 0.0:
        return 0.0
    if v > CAL_FULL_SCALE:
        return CAL_FULL_SCALE
    return v


def _state_after_invalid():
    """无效帧：LOCK 中连续丢帧到 LOST_FRAMES 就退回 SEARCH。"""
    global g_state, g_value_hist, g_lock_value, g_last_circle
    if g_state == STATE_LOCK:
        if g_lost_count >= LOST_FRAMES:
            g_state = STATE_SEARCH
            g_value_hist = []
            g_last_circle = None
            print('[SEARCH] 连续 %d 帧丢失，退回巡线' % g_lost_count)
    else:
        # SEARCH 中长期无效：清掉“上一帧好圆”的记忆，重新挑候选
        if g_lost_count >= LOST_FRAMES:
            g_last_circle = None



def _now_ms():
    """当前毫秒。CanMV 部分固件把 ticks_ms 放在 utime/time 上，两边都兜住。"""
    try:
        return time.ticks_ms()
    except AttributeError:
        pass
    try:
        return int(time.time() * 1000)
    except Exception:
        return 0


def _ms_since(t0):
    now = _now_ms()
    try:
        return time.ticks_diff(now, t0)
    except AttributeError:
        return now - t0


def mission_update(tag_list, tag_fresh=False):
    """按当前 tag/数字读数推进场景2任务。

    tag_fresh：本帧 tag 列表是否由 find_apriltags 新产生。tag 列表会 hold
    TAG_KEEP_FRAMES 帧，若每帧都累加稳定计数，同一次检测能被重复计数，
    “连续 N 帧确认”就退化成“一次检测即可触发”。
    计时全部走 ticks_ms，掉头时长不随帧率漂移。
    """
    global g_mission_state, g_mission_frame, g_mission_t0
    global g_mission_station_count, g_mission_tag_stable
    global g_mission_tag_latched, g_mission_tag_missing
    global g_mission_read_failed

    station_present = tag_ready(tag_list, MISSION_TAG_STOP_SIZE, MISSION_TAG_IDS)
    release_present = tag_ready(tag_list, MISSION_TAG_RELEASE_SIZE, MISSION_TAG_IDS)
    origin_present = tag_ready(tag_list, MISSION_ORIGIN_TAG_STOP_SIZE,
                               MISSION_ORIGIN_TAG_IDS)
    if tag_fresh:
        if release_present:
            g_mission_tag_missing = 0
        else:
            g_mission_tag_missing += 1
            if g_mission_tag_missing >= MISSION_TAG_RELEASE_HITS:
                g_mission_tag_latched = False
                g_mission_tag_stable = 0

    if g_mission_state == MISSION_SEARCH:
        if tag_fresh:
            if station_present and not g_mission_tag_latched:
                g_mission_tag_stable += 1
            else:
                g_mission_tag_stable = 0
        station_ready = g_mission_tag_stable >= MISSION_TAG_STABLE_HITS
        next_state = mission_transition(g_mission_state,
                                        {'station_ready': station_ready})
        if next_state != g_mission_state:
            g_mission_state = next_state
            g_mission_frame = 0
            g_mission_t0 = _now_ms()
            g_mission_station_count += 1
            g_mission_tag_latched = True
            g_mission_tag_stable = 0
            g_mission_tag_missing = 0
            g_mission_read_failed = False
            reset_digital_confirmation()
            print('[MISSION] 到站，停车读表 station=%d' % g_mission_station_count)
        return

    g_mission_frame += 1
    elapsed = _ms_since(g_mission_t0)
    if g_mission_state == MISSION_STOP_READ:
        digital_ok = bool(g_digital_confirmed)
        gauge_ok = True
        if MISSION_STATION_REQUIRE_GAUGE and GAUGE_ENABLE:
            gauge_ok = bool(g_state == STATE_LOCK)
        read_confirmed = digital_ok and gauge_ok
        read_timeout = elapsed >= MISSION_READ_TIMEOUT_MS
        next_state = mission_transition(
            g_mission_state,
            {'read_confirmed': read_confirmed, 'read_timeout': read_timeout})
        if next_state != g_mission_state:
            g_mission_state = next_state
            g_mission_frame = 0
            g_mission_t0 = _now_ms()
            g_mission_read_failed = not read_confirmed
            print('[MISSION] %s，恢复巡线 (数字=%s 指针=%s)' %
                  ('读表确认' if read_confirmed else '读表超时',
                   g_digital_confirmed or '-', 'LOCK' if gauge_ok else '-'))
    elif g_mission_state == MISSION_RESUME:
        return_requested = (g_mission_station_count >=
                            MISSION_RETURN_AFTER_STATIONS)
        next_state = mission_transition(
            g_mission_state,
            {'resume_done': elapsed >= MISSION_RESUME_MS,
             'return_requested': return_requested})
        if next_state != g_mission_state:
            g_mission_state = next_state
            g_mission_frame = 0
            g_mission_t0 = _now_ms()
            print('[MISSION] %s' %
                  ('开始掉头' if next_state == MISSION_TURN else '继续巡检'))
    elif g_mission_state == MISSION_TURN:
        if elapsed >= MISSION_TURN_MS:
            g_mission_state = mission_transition(g_mission_state,
                                                 {'turn_done': True})
            g_mission_frame = 0
            g_mission_t0 = _now_ms()
            print('[MISSION] 掉头指令结束(%.1fs)，等待 C50C 转向状态释放' %
                  (elapsed / 1000.0))
    elif g_mission_state == MISSION_TURN_SETTLE:
        if elapsed >= MISSION_TURN_SETTLE_MS:
            g_mission_state = mission_transition(g_mission_state,
                                                 {'settled': True})
            g_mission_frame = 0
            g_mission_t0 = _now_ms()
            print('[MISSION] 进入回程巡线')
    elif g_mission_state == MISSION_RETURN:
        origin_seen = bool(MISSION_ORIGIN_TAG_IDS) and origin_present
        return_timeout = elapsed >= MISSION_RETURN_TIMEOUT_MS
        if origin_seen or return_timeout:
            g_mission_state = mission_transition(
                g_mission_state,
                {'origin_seen': origin_seen, 'return_timeout': return_timeout})
            g_mission_frame = 0
            g_mission_t0 = _now_ms()
            print('[MISSION] %s' %
                  ('回到原点，停车' if origin_seen else '回程超时，停车待查'))

# ============================================================================
# ============================== 巡线 ========================================
# ============================================================================
def line_step(img):
    """SEARCH 时找底部黑线，返回 (cx, cy, size)；找不到返回 (0,0,0)。"""
    if not LINE_ENABLE:
        return (0, 0, 0)
    x = int(W * LINE_ROI_FRAC[0])
    y = int(H * LINE_ROI_FRAC[1])
    w = int(W * LINE_ROI_FRAC[2])
    h = int(H * LINE_ROI_FRAC[3])
    if USE_GRAYSCALE:
        thresh = [LINE_GRAY_THRESH]
    else:
        thresh = [LINE_LAB_THRESH]
    try:
        blobs = img.find_blobs(thresh, roi=(x, y, w, h),
                               pixels_threshold=LINE_MIN_PIXELS,
                               area_threshold=LINE_MIN_PIXELS,
                               merge=True, margin=8)
    except Exception as e:
        print('line find_blobs error:', e)
        return (0, 0, 0)
    if not blobs:
        return (0, 0, 0)
    best = blobs[0]
    for b in blobs:
        if b.rect()[2] * b.rect()[3] > best.rect()[2] * best.rect()[3]:
            best = b
    return (best.cx(), best.cy(), best.rect()[2] * best.rect()[3])


# ============================================================================
# ============================ 绘制 / LCD ====================================
# ============================================================================
def draw_needle_profile(img, cx, cy, r):
    """调参辅助：在画面底部画一条“暗比例-角度”曲线（DEBUG_DRAW_PROFILE）。"""
    base_y = H - 8
    prev_x = None
    prev_y = None
    for k in range(0, NEEDLE_COARSE_N, 2):
        a = math.radians(k * 360.0 / NEEDLE_COARSE_N)
        f = _dark_frac_at(img, cx, cy, r, math.sin(a), math.cos(a))
        px = int(k * W / NEEDLE_COARSE_N)
        py = int(base_y - f * 40)
        if prev_x is not None:
            img.draw_line(prev_x, prev_y, px, py, color=(0, 0, 0), thickness=1)
        prev_x, prev_y = px, py


def _draw_core(img, gauge_res, tag_list, line_info, fps):
    """真正往图像上画叠加（灰度图用彩色 tuple，固件会自动转成灰度值）。

    所有坐标先 int()：find_circles / corners 回来的是 float，
    RGB565 直绘时固件不做隐式转换，会抛 "can't convert float to int" 导致整帧不叠加
    （2026-12-07 板端实测）。
    """
    if gauge_res['r'] > 0:
        gauge_res['cx'] = int(gauge_res['cx'])
        gauge_res['cy'] = int(gauge_res['cy'])
        gauge_res['r'] = int(gauge_res['r'])
    # ---- 调参辅助：暗比例-角度曲线 ----
    if DEBUG_DRAW_PROFILE and gauge_res['r'] > 0:
        draw_needle_profile(img, gauge_res['cx'], gauge_res['cy'], gauge_res['r'])
    # ---- 表盘与指针 ----
    if gauge_res['ok']:
        cx, cy, r = gauge_res['cx'], gauge_res['cy'], gauge_res['r']
        img.draw_circle(cx, cy, r, color=(0, 255, 0), thickness=2)
        img.draw_cross(cx, cy, color=(255, 0, 0), size=4, thickness=1)
        a = math.radians(gauge_res['deg'])
        img.draw_line(cx, cy,
                      int(cx + 0.92 * r * math.sin(a)),
                      int(cy - 0.92 * r * math.cos(a)),
                      color=(255, 0, 0), thickness=2)
    elif gauge_res['r'] > 0:
        # 找到圆但本帧读数无效：灰色画圆提示
        img.draw_circle(gauge_res['cx'], gauge_res['cy'], gauge_res['r'],
                        color=(128, 128, 128), thickness=2)

    # ---- 巡线 blob（SEARCH 时） ----
    if line_info[2] > 0:
        lx, ly, lsize = line_info
        img.draw_cross(int(lx), int(ly), color=(0, 0, 0), size=5, thickness=1)

    # ---- AprilTag 框（四角连线 + ID） ----
    n = 0
    for item in tag_list:
        if n >= TAG_MAX_SHOW:
            break
        tid = item[0]
        tx = int(item[1])
        ty = int(item[2])
        corners = item[3]
        if corners is not None and len(corners) >= 4:
            for i in range(4):
                x1 = int(corners[i][0])
                y1 = int(corners[i][1])
                x2 = int(corners[(i + 1) % 4][0])
                y2 = int(corners[(i + 1) % 4][1])
                img.draw_line(x1, y1, x2, y2, color=(255, 0, 255), thickness=2)
        img.draw_cross(tx, ty, color=(255, 0, 255), size=10, thickness=1)
        img.draw_string(tx + 12, ty - 8, 'TAG %d' % tid, color=(255, 0, 255), scale=1)
        n += 1

    # ---- 状态 / fps ----
    if g_state == STATE_LOCK:
        img.draw_string(2, 2, 'LOCK', color=(255, 0, 0), scale=2)
    else:
        img.draw_string(2, 2, 'SEARCH', color=(255, 255, 255), scale=2)
    img.draw_string(W - 84, 2, '%2.1ffps' % fps, color=(0, 0, 0), scale=2)
    mission_names = ('SEARCH', 'STOP_READ', 'RESUME', 'TURN',
                     'TURN_WAIT', 'RETURN', 'DONE')
    mission_name = mission_names[g_mission_state] if 0 <= g_mission_state < len(mission_names) else '?'
    img.draw_string(2, 70, 'M:%s' % mission_name, color=(255, 255, 0), scale=1)
    if g_mission_read_failed:
        img.draw_string(2, 82, 'READ FAIL', color=(255, 0, 0), scale=1)

    # ---- 读数大字 ----
    if g_state == STATE_LOCK:
        img.draw_string(2, 26, 'P=%.3f MPa' % g_lock_value,
                        color=(255, 255, 255), scale=2)
    elif gauge_res['ok']:
        img.draw_string(2, 26, 'P=%.3f MPa' % gauge_res['value_clip'],
                        color=(200, 200, 200), scale=2)
    # ---- tag id 大字（LOCK 期间也刷新） ----
    if tag_list:
        img.draw_string(2, 48, 'TAG id=%d' % tag_list[0][0],
                        color=(255, 0, 255), scale=2)
    # ---- 数字仪表（eTM-3010）：每行框 + 行名读数；大字显示 'V=4.48 A=2.92 W=OFF' ----
    for i in range(len(g_digital_boxes)):
        bx = g_digital_boxes[i]
        img.draw_rectangle(bx, color=(255, 128, 0), thickness=2)
        if i < len(g_digital_texts):
            img.draw_string(bx[0], bx[1] - 12, g_digital_texts[i],
                            color=(255, 128, 0), scale=1)
    dig_txt = ''
    if g_digital_confirmed:
        dig_txt = g_digital_confirmed
    elif g_digital_texts:
        dig_txt = '~' + ' '.join(g_digital_texts)
    if dig_txt:
        dsc = 2
        if len(dig_txt) > 13:
            dsc = 1
        img.draw_string(2, 86, dig_txt,
                        color=(255, 128, 0) if g_digital_confirmed else (160, 90, 0),
                        scale=dsc)

    # ---- 真二维码 payload（QR_ENABLE 时） ----
    if g_qr_payload:
        img.draw_string(2, 70, 'QR:%s' % g_qr_payload[:30],
                        color=(255, 255, 255), scale=1)

    # ---- 调试行：候选数 / 突出度 / R / 指针角 / 面-圈亮度 ----
    fm = gauge_res.get('face_mean', 0.0)
    bm = gauge_res.get('bezel_mean', 0.0)
    img.draw_string(2, H - 24,
                    'R=%d prom=%.2f cand=%d' % (
                        gauge_res['r'], gauge_res['prom'], gauge_res['cands']),
                    color=(0, 0, 0), scale=1)
    img.draw_string(2, H - 12,
                    'deg=%.0f F=%.0f B=%.0f' % (
                        gauge_res['deg'], fm, bm),
                    color=(0, 0, 0), scale=1)


def _to_rgb565_copy(img):
    """灰度图 -> RGB565 副本。

    真固件：img.to_rgb565(copy=True)（copy=True 必须给，否则灰度原地转会 assert）。
    离线仿真 mock：to_rgb565() 不接受 copy 参数，退回无参调用。
    """
    try:
        return img.to_rgb565(copy=True)
    except TypeError:
        return img.to_rgb565()


def draw_overlay(img, gauge_res, tag_list, line_info, fps):
    """LCD 叠加入口，返回要送 LCD 的图像。

    默认直接在原图上画。只有“灰度图 + 固件灰度高不能画彩色”这种情况才退回
    “先转 RGB565 副本再画”；RGB565 图像绝不做这件事——板端实测这版固件
    to_rgb565(copy=True) 与 to_grayscale(copy=True) 都会抛
    "Out of normal MicroPython Heap Memory"，这也是 2026-12-07 画面卡死的直接原因。
    """
    global g_draw_rgb
    if not DRAW_ON_RGB565 and not g_draw_rgb:
        try:
            _draw_core(img, gauge_res, tag_list, line_info, fps)
            return img
        except Exception as e:
            if img.format() == 2:       # 2 == RGB565，没有可转的东西
                print('draw error（RGB565 直绘失败，本帧不叠加）:', e)
                return img
            g_draw_rgb = True
            print('灰度直绘失败，改用 RGB565 副本绘制:', e)
    if img.format() == 2:
        return img
    canvas = _to_rgb565_copy(img)
    _draw_core(canvas, gauge_res, tag_list, line_info, fps)
    return canvas


# ============================================================================
# ================================ 主循环 ====================================
# ============================================================================
def mission_name_of(state):
    names = ('SEARCH', 'STOP_READ', 'RESUME', 'TURN',
             'TURN_WAIT', 'RETURN', 'DONE')
    if 0 <= state < len(names):
        return names[state]
    return '?'


def step_frame(img):
    """处理一帧：识别 → 任务状态机 → 串口发送，返回本帧摘要。

    把主循环体抽成函数，是为了让 sim 能逐帧驱动同一条代码路径
    （合成帧序列 → 断言状态序列/串口动作码），不必启动摄像头和 while True。

    开销门控：巡线/掉头/回程阶段不跑指针表 find_circles + 极坐标扫描
    （约 1800 次 get_pixel/帧），数字表只在到站停车后扫，帧率留给巡线和 tag。
    """
    global g_frame_count, g_send_tick, g_tag_list, g_tag_hold
    global g_mission_last_line, g_qr_payload

    g_frame_count += 1
    gauge_res = {'ok': False, 'cx': 0, 'cy': 0, 'r': 0, 'deg': 0.0,
                 'peak': 0.0, 'prom': 0.0, 'value': 0.0, 'value_clip': 0.0,
                 'cands': 0}
    line_info = (0, 0, 0)
    digital_res = []
    sent = None
    tag_fresh = False
    at_station = (g_mission_state == MISSION_STOP_READ)
    want_gauge = GAUGE_ENABLE and (at_station or not MISSION_GAUGE_ONLY_AT_STATION)
    if CALIB_MODE:
        # 标定模式：取"停车读表"的语义读指针表/数字表，但不推进任务状态机
        # （不锁车、不掉头、不读表超时），摆好位就能连续刷 [CAL]。
        at_station = True
        want_gauge = GAUGE_ENABLE

    # ① 指针表 + 巡线（try/except 包住：任何一帧出错都不能打断主循环/串口）
    try:
        if want_gauge:
            gauge_res = gauge_step(img)
        if g_mission_state in (MISSION_SEARCH, MISSION_RESUME, MISSION_RETURN):
            line_info = line_step(img)
            g_mission_last_line = line_info
    except Exception as e:
        print('gauge/line error:', e)

    # ② AprilTag（每 TAG_SCAN_EVERY 帧一次；偶尔漏检时保持 TAG_KEEP_FRAMES 帧）
    # 板端实测（2026-12-07，QVGA RGB565）：一条 320x192 横带的 find_apriltags
    # 单次 350~570 ms（320x120 约 190 ms、160x64 约 75 ms，基本按像素数线性），
    # 它是整帧耗时的大头。所以只在“要找站/回原点”的状态里扫：
    # 到站读表（STOP_READ）、掉头、DONE 期间扫 tag 纯属浪费，直接跳过。
    tag_wanted = TAG_ENABLE and (CALIB_MODE or
                                 g_mission_state in
                                 (MISSION_SEARCH, MISSION_RESUME, MISSION_RETURN))
    try:
        if tag_wanted and (g_frame_count % TAG_SCAN_EVERY == 0):
            tag_fresh = True
            new_tags = detect_tags(img)
            if new_tags:
                g_tag_list = new_tags
                g_tag_hold = TAG_KEEP_FRAMES
            else:
                g_tag_hold -= TAG_SCAN_EVERY
                if g_tag_hold <= 0:
                    g_tag_list = []
    except Exception as e:
        print('tag error:', e)

    # ③ 数字 7 段 LED 仪表（场景2 的 45% 单项）：默认只在到站停车后扫
    want_digital = DIGITAL_ENABLE and (at_station or not DIGITAL_ONLY_AT_STATION)
    try:
        if want_digital and (g_frame_count % DIGITAL_SCAN_EVERY == 0):
            digital_update(img)
            digital_res = g_digital_rows
    except Exception as e:
        print('digital error:', e)

    # ④ 场景2状态机：tag 到站停车读表，读完恢复巡线，最后掉头回程。
    #    标定模式下冻结状态，避免摆位时把车带进掉头/回程动作。
    try:
        if not CALIB_MODE:
            mission_update(g_tag_list, tag_fresh)
    except Exception as e:
        print('mission error:', e)

    # ⑤ 串口发送：20Hz 定时器只置标志，这里用本帧巡线结果组包+发送。
    #    定时器回调不分配内存，14 字节协议和 BCC 保持不变。
    if g_send_tick:
        g_send_tick = 0
        try:
            start_code, sx, sy, sz = mission_command(g_mission_state, line_info)
            sent = build_frame(sx, sy, sz, start_code)
            g_uart.write(sent)
        except Exception as e:
            print('uart send error:', e)

    # ⑥ 真二维码（默认关；找到就 print 出来）
    if QR_ENABLE and (g_frame_count % QR_SCAN_EVERY == 0):
        try:
            qr = detect_qrcodes(img)
            if qr:
                g_qr_payload = qr[0]
                print('[QR] payload=%s' % g_qr_payload)
        except Exception as e:
            print('qr error:', e)

    return {'gauge': gauge_res, 'line': line_info, 'digital': digital_res,
            'sent': sent, 'state': g_mission_state,
            'station': at_station, 'tag_fresh': tag_fresh}


def main():
    global W, H, g_clock, g_tag_list, g_tag_hold, g_qr_payload, g_print_t0
    global g_frame_count, g_value_hist, g_send_tick, TAG_ROI_MODE, TAG_SCALE_ACTIVE
    global g_state, g_lock_value, g_lost_count, g_last_circle
    global g_mission_state, g_mission_frame, g_mission_station_count
    global g_mission_tag_stable, g_mission_tag_latched, g_mission_tag_missing
    global g_mission_last_line, g_mission_read_failed

    # ---------- 1. 外设初始化 ----------
    lcd.init()
    sensor.reset(freq=24000000, dual_buff=SENSOR_DUAL_BUFF)
    sensor.set_pixformat(sensor.GRAYSCALE if USE_GRAYSCALE else sensor.RGB565)
    sensor.set_framesize(sensor.VGA if USE_VGA else sensor.QVGA)
    if FIX_SENSOR_GAIN:
        sensor.set_auto_gain(False)
        sensor.set_auto_whitebal(False)
    sensor.skip_frames(time=1000)

    W = sensor.width()
    H = sensor.height()

    init_tables()
    setup_uart()
    g_clock = time.clock()
    g_mission_state = MISSION_SEARCH
    g_mission_frame = 0
    g_mission_station_count = 0
    g_mission_tag_stable = 0
    g_mission_tag_latched = False
    g_mission_tag_missing = 0
    g_mission_last_line = (0, 0, 0)
    g_mission_read_failed = False
    reset_digital_confirmation()

    # AprilTag ROI 自检：ROI 像素数必须 < 65536，否则真机会 assert 抛异常
    print('==================================================')
    print('recognize_gauge_k210.py  %dx%d  %s' %
          (W, H, 'GRAYSCALE' if USE_GRAYSCALE else 'RGB565'))
    # 双横带模式可行性：单带 < 64K 且两条带能覆盖全高（QVGA 可以；VGA 不行）
    if TAG_ROI_MODE == 1 and not (W * TAG_BAND_H < 65536 and H <= 2 * TAG_BAND_H):
        print('[TAG] [!] %dx%d 下双横带 ROI 无法同时满足 <65536 且覆盖全幅，'
              '自动改 TAG_ROI_MODE=0（缩小副本）' % (W, H))
        TAG_ROI_MODE = 0
    # 缩小副本模式下，自动选缩小比例直到 (W*s)*(H*s) < 65536
    s = TAG_DOWNSCALE
    while s > 0.05 and int(W * s) * int(H * s) >= 65536:
        s *= 0.5
    TAG_SCALE_ACTIVE = s
    rois = _tag_rois()
    if TAG_ROI_MODE == 1:
        for roi in rois:
            print('[TAG] ROI=(%d,%d,%d,%d) 像素=%d (<65536 要求)' %
                  (roi[0], roi[1], roi[2], roi[3], roi[2] * roi[3]))
            if roi[2] * roi[3] >= 65536:
                print('[TAG] [!] ROI 超 64K，请改 TAG_ROI_MODE=0 或减小 TAG_BAND_H')
    else:
        print('[TAG] 缩小副本模式 x%.2f -> %dx%d=%d px (<65536)' %
              (TAG_SCALE_ACTIVE, int(W * TAG_SCALE_ACTIVE), int(H * TAG_SCALE_ACTIVE),
               int(W * TAG_SCALE_ACTIVE) * int(H * TAG_SCALE_ACTIVE)))
    print('[TAG] 家族=%d 每 %d 帧检测一次' % (TAG_FAMILIES, TAG_SCAN_EVERY))
    print('[GAUGE] find_circles r_min=%d r_max=%d thr=%d, R_MIN_LOCK=%d px' %
          (_circle_params()[0], _circle_params()[1], CIRCLE_THRESHOLD, _r_min_lock()))
    print('[GAUGE] 指针扫描 %d 角 x %d 半径 = %d get_pixel/帧 (另加细扫 %d)' %
          (NEEDLE_COARSE_N, NEEDLE_NR, NEEDLE_COARSE_N * NEEDLE_NR,
           (2 * NEEDLE_FINE_HALF + 1) * NEEDLE_NR))
    print('[MAP] value = ((deg-%.1f)%%360)/%.0f  MPa' %
          (CAL_ZERO_DEG, DEG_PER_MPA))
    print('[UART] %d bps, %dms 定时器置标志，主循环组包' % (UART_BAUD, SEND_PERIOD_MS))
    print('[LINE] %s' % ('SEARCH 时发 start=0 + 黑线 cx/size' if LINE_ENABLE
                         else '手动模式：始终 start=1（车由人推/遥控到位）'))
    global DIGITAL_ENABLE
    if DIGITAL_ENABLE and USE_GRAYSCALE:
        DIGITAL_ENABLE = False
        print('[DIG] [!] USE_GRAYSCALE=True：红色 7 段 LED 在灰度图里很暗，'
              '数字表功能已自动关闭（改用 RGB565 才能读数字表）')
    if DIGITAL_ENABLE:
        print('[DIG] 数字表=eTM-3010 三行V/A/W 每%d帧扫描, 稳定%d帧, 行=%s, '
              '读行=%s, 红LAB=%s, 窗LAB=%s'
              % (DIGITAL_SCAN_EVERY, DIGITAL_STABLE_FRAMES,
                 str(DIGITAL_ROW_TYPES), str(DIGITAL_READ_ROWS),
                 str(DIGITAL_LAB_THRESH), str(DIGITAL_WINDOW_LAB_THRESH)))
        print('[DIG] 小数点=%s, 低分辨率放大x%d(字高<%d时), 字母行=%s'
              % (DIGITAL_DP_POS if DIGITAL_DP_POS is not None else '自动打分',
                 DIGITAL_UPSCALE_FACTOR, DIGITAL_UPSCALE_CHAR_H,
                 str(DIGITAL_LETTER_ROWS)))
        print('[DIG] get_pixel 预算: 指针扫描 1584 + 圆心精修 208 + 表盘校验 32 + '
              '数字表 ~%d/帧(每%d帧扫一次, 3行x3字x~24点)'
              % (3 * 3 * 24 // DIGITAL_SCAN_EVERY, DIGITAL_SCAN_EVERY))
    print('==================================================')

    # ---------- 2. 主循环 ----------
    while True:
        g_clock.tick()
        img = sensor.snapshot()
        info = step_frame(img)

        # 绘制 + 显示
        try:
            disp = draw_overlay(img, info['gauge'], g_tag_list, info['line'],
                                g_clock.fps())
            lcd.display(disp)
        except Exception as e:
            print('draw error:', e)

        # 标定模式：定期存一张原图，方便回看摄像头实际取景
        if CALIB_MODE and CALIB_SNAPSHOT_EVERY > 0 and \
                (g_frame_count % CALIB_SNAPSHOT_EVERY == 0):
            try:
                img.save('/flash/cal_view.jpg', quality=85)
                print('[CAL] 已存 /flash/cal_view.jpg frame=%d' % g_frame_count)
            except Exception as e:
                print('snapshot save error:', e)

        # 打印同步（每 PRINT_EVERY 帧）
        # fps 用两次打印之间的实测平均：单帧 fps 会被 tag 扫描帧拉成 2fps、
        # 无 tag 帧冲到 50fps，跳来跳去没法看，平均值才是调参该看的数。
        if PRINT_EVERY > 0 and (g_frame_count % PRINT_EVERY == 0):
            mission_name = mission_name_of(g_mission_state)
            gauge_res = info['gauge']
            now_ms = time.ticks_ms()
            if g_print_t0:
                avg_fps = PRINT_EVERY * 1000.0 / max(1, time.ticks_diff(now_ms, g_print_t0))
            else:
                avg_fps = g_clock.fps()
            g_print_t0 = now_ms
            print('[%5d] mission=%s state=%s P=%.3fMPa R=%d prom=%.2f cand=%d '
                  'needle=%.1fdeg tag=%s D=%s line=%s fps=%.1f'
                  % (g_frame_count, mission_name,
                     'LOCK' if g_state == STATE_LOCK else 'SEARCH',
                     g_lock_value if g_state == STATE_LOCK else gauge_res['value_clip'],
                     gauge_res['r'], gauge_res['prom'], gauge_res['cands'],
                     gauge_res['deg'],
                     g_tag_list[0][0] if g_tag_list else '-',
                     g_digital_confirmed if g_digital_confirmed else
                     (('~' + ' '.join(g_digital_texts)) if g_digital_texts else '-'),
                     str(info['line']), avg_fps))

            # 标定模式：把要手抄的数单独打一行（tag 框、数字表字高、窗宽）
            if CALIB_MODE:
                if g_tag_list:
                    tid = g_tag_list[0][0]
                    tcx = g_tag_list[0][1]
                    tcy = g_tag_list[0][2]
                    cs = g_tag_list[0][3]
                    xs = [p[0] for p in cs]
                    ys = [p[1] for p in cs]
                    tw = max(xs) - min(xs)
                    th = max(ys) - min(ys)
                else:
                    tid, tcx, tcy, tw, th = '-', 0, 0, 0, 0
                cells = []
                for r in g_digital_rows:
                    bx = r.get('bbox', (0, 0, 0, 0))
                    cells.append('%s=%s win=%dx%d char_h=%.1f' %
                                 (r.get('row_name'), r.get('text'),
                                  bx[2], bx[3], r.get('char_h', 0)))
                print('[CAL] tag=%s box=%dx%d center=(%d,%d) D=%s | %s'
                      % (tid, tw, th, tcx, tcy,
                         g_digital_value if g_digital_value else '-',
                         ' ; '.join(cells) if cells else 'digit=none'))

        # 可选 GC（长时间运行防堆碎片）
        if GC_COLLECT_EVERY > 0 and (g_frame_count % GC_COLLECT_EVERY == 0):
            try:
                import gc
                gc.collect()
            except Exception:
                pass

        # 内存看门狗：本固件在堆紧张时只会抛异常，不会自动救；提前收一次
        try:
            import gc
            if gc.mem_free() < MEM_LOW_WARN:
                gc.collect()
                if PRINT_EVERY > 0 and (g_frame_count % PRINT_EVERY == 0):
                    print('[MEM] low heap %d -> after gc %d'
                          % (MEM_LOW_WARN, gc.mem_free()))
        except Exception:
            pass


if __name__ == '__main__':
    main()
