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
  5. 状态机：SEARCH（发 start=0 巡线）→ 连续 STABLE_FRAMES 帧有效且读数稳定、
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
    76800 会直接抛异常！所以本脚本 TAG_ROI_MODE=1 时用两条 320x192 横带
    （61440 < 65536）覆盖全幅；初始化时会打印/自检 ROI 像素数，运行时 try/except
    兜底，超限自动切“缩小副本”模式。
  - get_pixel 在 RGB565 下返回 (r,g,b) 元组；本脚本默认 GRAYSCALE，若把
    USE_GRAYSCALE 改 False，扫描时自动取三通道均值。
  - resize 的灰度非等比缩小在固件里有 bug（x 用 sy 采样），要用缩放请先裁正方形；
    本脚本 TAG 缩小副本用 copy(x_scale=y_scale) 等比，不用 resize。

运行方式（CanMV IDE）：把本文件保存为 SD 卡 main.py 或直接在 IDE 里点运行。
参数标定见同目录《README-压力表模式.md》。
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
TAG_SCAN_EVERY = 3              # 每 N 帧检测一次 tag（省时间；LOCK 期间照常刷新）
TAG_ROI_MODE = 1                # 1=两条横带 ROI 覆盖全幅（分辨率最好，QVGA 默认）
                                # 0=缩小副本（VGA 只能用这个，或用 sensor.set_windowing）
TAG_BAND_H = 192                # 横带高度：QVGA 320x192=61440 < 65536
TAG_DOWNSCALE = 0.5             # ROI_MODE=0 时缩小比例（QVGA->160x120=19200px）
                                # 运行时会自动再减半，直到缩小后像素 < 65536（见 main）
TAG_SCALE_ACTIVE = 0.5          # 实际生效的缩小比例（init 时按分辨率自动算）
TAG_MAX_SHOW = 2                # LCD 最多框几个 tag
TAG_KEEP_FRAMES = 15            # 没检测到后 tag 显示保持多少帧

# ---------------- 真二维码兼容（默认关） ----------------
QR_ENABLE = False               # 老师样例里不是真 QR 而是 AprilTag，故默认关
QR_LENS_CORR = 1.8              # find_qrcodes 前做镜头畸变校正（例程常用 1.8）
QR_SCAN_EVERY = 10

# ---------------- 数字压力表：红色 7 段 LED 数码管（场景2 的 45% 单项） ----------------
# 只在 RGB565 下工作；灰度模式下自动关闭。算法见 README-数字仪表读数.md。
DIGITAL_ENABLE = True
DIGITAL_REQUIRE_TAG = False     # True：只有看到 AprilTag（说明到了表位）才读数字表
DIGITAL_SCAN_EVERY = 2          # 每 N 帧扫描一次数字表（省算力；稳定确认另有帧数）
DIGITAL_ROI = None              # None=全幅；也可 (x, y, w, h) 限定搜索区
DIGITAL_LAB_THRESH = (20, 95, 25, 127, 0, 90)
                                # find_blobs 找红色 LED 的 LAB 阈值（L,A,B 上下限）
                                # 红色 LED: L 较高、A 大正、B 中等正；蓝/黑面板 A≈0
DIGITAL_MIN_H = 8               # 显示条最小高度（px）
DIGITAL_MAX_DISPLAYS = 2        # 最多同时读几行数码管（A5 电源就有 2 行）
DIGITAL_RATIO = 0.62            # 7 段管 单字宽/字高（估位数用）
DIGITAL_COUNT = 4               # 位数：0=自动估；默认 4（老师参考图/数显压力表为 4 位，
                                #   实测若为 3 位改成 3；固定位数比自动估更稳）
DIGITAL_DP_POS = None           # 小数点位置：None=自动探测；-1=无小数点；k>=0=第 k 位后
DIGITAL_RED_FLOOR = 40          # 红度分数 red=R-max(G,B) 的 0 点
DIGITAL_RED_SCALE = 110         # 红度分数满量程
DIGITAL_SEG_MIN = 0.55          # 段点亮判据（探测点最大红度分数）
DIGITAL_STABLE_FRAMES = 3       # 连续多少帧读到相同文本才确认（LCD 显示确认值）

# ---------------- 压力表：RGB565 下的灰度处理 ----------------
GAUGE_GRAY_COPY = True          # RGB565 模式下，指针表检测先转一份灰度副本再跑
                                # （与灰度路径结果完全一致；代价：QVGA 每次约 76KB+230KB
                                #   临时分配，帧率高/内存紧时改 False —— 真机 imlib 对
                                #   RGB565 的 find_circles 正常，只有离线 mock 的近似
                                #   Hough 在 RGB565 下偏差大）

# ---------------- 压力表：表盘圆 ----------------
GAUGE_ENABLE = True
CIRCLE_ENABLE = True            # True=用 image.find_circles（推荐，真机更稳）
CIRCLE_ROI = None               # None=全幅；也可 (x, y, w, h) 限定搜索区域
CIRCLE_X_STRIDE = 2             # 边缘扫描横向步长（越大越块，越小越稳）
CIRCLE_Y_STRIDE = 1             # 纵向步长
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
FACE_BRIGHT_MIN = 110           # 表盘“白面”亮度下限（灰度 0-255）
FACE_BRIGHT_FRAC = 0.55         # 面环上亮像素比例下限（数字/指针/反光占少数）
BEZEL_DARK_FRAC = 0.35          # 表圈环上暗像素比例下限（黑表圈）
DIAL_CONTRAST_MIN = 25          # 面环平均亮度 - 圈环平均亮度 的下限

# ---------------- 读数映射（标定常数） ----------------
CAL_ZERO_DEG = 225.0            # 0 MPa 对应的屏幕角度（12点=0°，顺时针）
CAL_SPAN_DEG = 270.0            # 0 -> 满量程扫过的角度
CAL_FULL_SCALE = 0.6            # 满量程 MPa
DEG_PER_MPA = CAL_SPAN_DEG / CAL_FULL_SCALE   # 450 °/MPa
VALUE_MIN_VALID = -0.03         # 读数合理范围（小于此值视为误检，不参与 LOCK）
VALUE_MAX_VALID = 0.65          # （略超过量程也接受，防止满量程抖动）

# 【可选升级接口：刻度自校准】
# 板端若想摆脱固定 CAL_ZERO_DEG（换相机姿态/换表也能自适应），可把 PC 原型
# 02-原型验证/gauge_read.py 的 tick_calibration() 移植过来，思路：
#   1) 在 r∈[0.80R,0.88R] 的细刻度环上按 0.25°/步采样（约 1440 角度 x 8 半径
#      = 11520 次 get_pixel，约是现在指针扫描的 8 倍，需要 >5fps 时谨慎）；
#   2) 每角度统计暗像素比例，取 peak（>=0.35）得到 31 条刻度角度；
#   3) 找相邻刻度的最大空档（本表 0.6 与 0 之间是 90°，其余 9°），
#      空档起点是 0.6 满量程刻度 -> zero = 空档起点 + 90°；
#   4) 用 zero 替代 CAL_ZERO_DEG 做映射；自校准失败时回退 CAL_ZERO_DEG。
# PC 验证：A1 得 zero=225.2°（与人工 225° 一致），旋转 ±60° 后 zero 自动
# 跟随旋转（误差 <=0.4°），详见 02-原型验证/验证报告-压力表与标记.md §2/§4。
# 预留函数名（目前不启用，保持接口含义清晰）：
#   def tick_calibration(img, cx, cy, r):
#       """返回 (zero_deg, tick_angles) 或 None；实现按上面 4 步。"""

# ---------------- 状态机 ----------------
STABLE_FRAMES = 5               # 连续多少帧有效且稳定才 LOCK
STABLE_TOL = 0.02               # 稳定判据：5 帧读数极差 <= 0.02 MPa（≈9°）
LOST_FRAMES = 5                 # LOCK 后连续丢失多少帧退回 SEARCH

# ---------------- 巡线（SEARCH 时给 C50C 的 cx/size） ----------------
LINE_ENABLE = True              # True：SEARCH 时发 start=0 + 黑线 blob 的 cx/size
                                # False：压力表场景“手推/遥控到表前，K210 只识别+发停车”
LINE_ROI_FRAC = (0.125, 0.833, 0.75, 0.167)  # (x,y,w,h) 比例 -> QVGA=(40,200,240,40)
LINE_GRAY_THRESH = (0, 55)      # 灰度黑线阈值（LAB 模式下自动换成 LAB）
LINE_LAB_THRESH = (0, 30, -20, 20, -20, 20)
LINE_MIN_PIXELS = 100

# ---------------- 串口 ----------------
UART_TX_PIN = 1                 # K210 UART1_TX -> C10B USART1_RX
UART_RX_PIN = 0                 # K210 UART1_RX <- C10B USART1_TX
UART_BAUD = 115200
SEND_PERIOD_MS = 50             # 20Hz 发送节拍

# ---------------- 调试 ----------------
PRINT_EVERY = 10                # 每 N 帧 print 一次
GC_COLLECT_EVERY = 0            # >0 时每 N 帧 gc.collect()（长时间运行防碎片）
DEBUG_DRAW_PROFILE = False      # True 时在 LCD 下方画指针暗比例曲线（调参用）
DRAW_ON_RGB565 = False          # False=直接在灰度图上画（省内存；固件会把彩色转灰度，
                                #       所以 LCD 上叠加是灰阶的）
                                # True =先转 RGB565 副本再画（LCD 叠加是彩色的，
                                #       代价：每帧多一次 QVGA 153KB 分配）

# ============================================================================
# ============================ 全局状态 ======================================
# ============================================================================
STATE_SEARCH = 0
STATE_LOCK = 1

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

g_state = STATE_SEARCH
g_value_hist = []        # 最近若干个有效读数（MPa，有符号）
g_lock_value = 0.0       # LOCK 时显示/上报的读数
g_lost_count = 0         # 连续无效帧计数
g_last_circle = None     # 上一次有效读数用的表盘圆 (cx, cy, r)，用于优先选同一个圆

g_cand_count = 0         # 本帧候选圆数量（LCD 调试用）
g_prominence = 0.0       # 本帧指针突出度
g_valid = False          # 本帧压力表读数是否有效

g_tag_list = []          # [(id, cx, cy)] 本帧检测到的 tag
g_tag_hold = 0           # tag 显示保持计数（检测周期内偶尔漏检不清屏）
g_qr_payload = ''        # 真二维码 payload（QR_ENABLE 时用）
g_draw_rgb = False       # True=绘制前先转 RGB565 副本（灰度直绘失效时自动开启）

g_digital_texts = []     # 本帧解出的数码管文本列表（按从上到下）
g_digital_boxes = []     # 本帧数码管的 bbox 列表 [(x,y,w,h)]
g_digital_confirmed = '' # 连续多帧一致的确认读数
g_digital_hist = []      # 最近几次扫描的文本（稳定确认用）
g_digital_value = None   # 确认读数的 float
g_digital_try = 0        # 显示条候选轮转（多行时优先不同行）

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

    QVGA：两条 320x192 横带（y=0 与 y=48）重叠覆盖 0..240，全幅分辨率不降。
    VGA ：640 宽下任何横带都超 64K，改用“缩小副本”模式（TAG_ROI_MODE 自动改 0）。
    """
    band = TAG_BAND_H
    if band > H:
        band = H
    # 保证 W*band < 65536
    if W * band >= 65536:
        band = (65536 // W) - 4
    ys = []
    y = 0
    step = max(1, H - band)
    while y + band < H:
        ys.append(y)
        y += step
    if not ys:
        ys = [0]
    if ys[-1] + band < H - 1:
        ys.append(H - band)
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


def find_circle_candidates(img):
    """找表盘圆候选：优先 image.find_circles，失败回退亮区 blob 近圆筛选。"""
    cands = []
    if CIRCLE_ENABLE:
        r_min, r_max = _circle_params()
        kw = {'x_stride': CIRCLE_X_STRIDE, 'y_stride': CIRCLE_Y_STRIDE,
              'threshold': CIRCLE_THRESHOLD,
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


# ============================================================================
# ======================= 识别：7 段 LED 数字仪表 ============================
# ============================================================================
# 与 PC 原型 02-原型验证/digital_meter_read.py 同构：
#   find_blobs(LAB 红色阈值) 找亮段 -> 二维包围盒聚类成显示条 -> 按位数假设
#   （等分/右对齐）划数字位 -> 每个数字位在 7 段中心线上取探测点，用红度分数
#   R-max(G,B) 判段是否点亮 -> 7 段码表解码 -> 小数点 -> 文本/数值。
# 相比 PC 版简化：探测点更少（省 get_pixel），位数/小数点可用 CONFIG 写死。

# 7 段“探测点”（相对数字位 cell 的归一化 u,v）；单点采样（K210 省算力）
DIG_SEG_PROBES = {
    'a': [(0.35, 0.07), (0.50, 0.07), (0.65, 0.07)],
    'b': [(0.84, 0.25), (0.84, 0.33), (0.84, 0.41), (0.90, 0.33)],
    'c': [(0.84, 0.59), (0.84, 0.67), (0.84, 0.75), (0.90, 0.67)],
    'd': [(0.35, 0.93), (0.50, 0.93), (0.65, 0.93)],
    'e': [(0.06, 0.59), (0.06, 0.67), (0.06, 0.75), (0.11, 0.67)],
    'f': [(0.06, 0.25), (0.06, 0.33), (0.06, 0.41), (0.11, 0.33)],
    'g': [(0.42, 0.50), (0.50, 0.50), (0.58, 0.50)],
}
DIG_SEG_ORDER = ('a', 'b', 'c', 'd', 'e', 'f', 'g')
DIG_DP_PROBES = [(0.86, 0.93), (0.94, 0.93), (0.90, 1.00)]
DIG_SEG_CODE = {
    0x3F: '0', 0x06: '1', 0x5B: '2', 0x4F: '3', 0x66: '4',
    0x6D: '5', 0x7D: '6', 0x07: '7', 0x7F: '8', 0x6F: '9',
    0x40: '-', 0x00: ' ',
}


def _rgb_red(img, x, y):
    """取像素红度分数 R - max(G,B)；越界返回 -1。"""
    if x < 0 or y < 0 or x >= W or y >= H:
        return -1
    p = img.get_pixel(x, y)
    if p is None:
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
    """一组探测点的最大红度分数（[0,1]）。"""
    best = -1
    for (u, v) in probes:
        x = int(x0 + u * cw + 0.5)
        y = int(y0 + v * ch + 0.5)
        r = _rgb_red(img, x, y)
        if r > best:
            best = r
    return _red_score(best)


def _digital_cluster(blobs, h):
    """把 find_blobs 的亮段按二维包围盒距离聚成显示条（x/y 阈值不同）。"""
    n = len(blobs)
    parent = list(range(n))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for i in range(n):
        a = blobs[i]
        for j in range(i + 1, n):
            b = blobs[j]
            hmax = a['h'] if a['h'] > b['h'] else b['h']
            gx = (a['x'] if a['x'] > b['x'] else b['x']) - \
                 (a['x'] + a['w'] if a['x'] + a['w'] < b['x'] + b['w']
                  else b['x'] + b['w'])
            gy = (a['y'] if a['y'] > b['y'] else b['y']) - \
                 (a['y'] + a['h'] if a['y'] + a['h'] < b['y'] + b['h']
                  else b['y'] + b['h'])
            if gx <= 0.7 * hmax and gy <= 0.2 * hmax:
                ra, rb = find(i), find(j)
                if ra != rb:
                    parent[rb] = ra
    groups = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(blobs[i])
    rows = []
    for g in groups.values():
        x0 = min(b['x'] for b in g)
        x1 = max(b['x'] + b['w'] for b in g)
        y0 = min(b['y'] for b in g)
        y1 = max(b['y'] + b['h'] for b in g)
        w = x1 - x0
        hh = y1 - y0
        if hh < DIGITAL_MIN_H:
            continue
        if w < hh * 0.12:
            continue
        rows.append({'x': x0, 'y': y0, 'w': w, 'h': hh, 'blobs': g})
    rows.sort(key=lambda r: r['y'])
    return rows


def digital_find_displays(img):
    """find_blobs(LAB 红阈值) -> 显示条候选列表。"""
    try:
        blobs = img.find_blobs([DIGITAL_LAB_THRESH],
                               roi=DIGITAL_ROI,
                               pixels_threshold=3, area_threshold=3,
                               merge=False, margin=0)
    except Exception as e:
        print('digital find_blobs error:', e)
        return []
    if not blobs:
        return []
    segs = []
    for b in blobs:
        x, y, w, h = b.rect()
        if w < 2 or h < 2:
            continue
        segs.append({'x': x, 'y': y, 'w': w, 'h': h,
                     'cx': b.cx(), 'cy': b.cy(), 'pixels': b.pixels()})
    return _digital_cluster(segs, 0)[:DIGITAL_MAX_DISPLAYS]


def digital_decode_cell(img, blobs, cx0, cx1, ry0, ry1, row_h):
    """解一位数字（K210 简化版）：返回 (digit|None, dp, code)。"""
    # 该 cell 内的 blob 用来估“局部 y 范围”（容忍斜拍导致各数字基线不同）
    in_cell = []
    for b in blobs:
        if cx0 - 1 <= b['cx'] < cx1 + 1:
            in_cell.append(b)
    if not in_cell:
        return ' ', False, 0
    # 局部 y 范围只统计“数字笔画”级别的 blob（高度 > 0.25*字高），
    # 否则小数点(小方点)会把 y 范围拉长，后续 v 归一化就偏了。
    tall = [b for b in in_cell if b['h'] > 0.25 * row_h or b['w'] > 0.25 * row_h]
    if not tall:
        tall = in_cell
    ly0 = min(b['y'] for b in tall)
    ly1 = max(b['y'] + b['h'] for b in tall)
    # 窄数字位特判 = "1"（只有右竖段，宽度远小于字高）
    gw = max(b['x'] + b['w'] for b in in_cell) - min(b['x'] for b in in_cell)
    gh = ly1 - ly0
    if gh > 0.5 * row_h and gw < 0.30 * gh:
        return '1', False, DIG_SEG_CODE_REV['1']
    cw = float(cx1 - cx0)
    ch = float(ly1 - ly0)
    if ch < 0.4 * row_h:
        return None, False, 0
    code = 0
    for i, name in enumerate(DIG_SEG_ORDER):
        sc = _probe_score(img, cx0, cw, ly0, ch, DIG_SEG_PROBES[name])
        if sc >= DIGITAL_SEG_MIN:
            code |= (1 << i)
    digit = DIG_SEG_CODE.get(code)
    # 小数点：红度分数 + 左右邻域校验（邻域是数字笔画时不算 DP）
    dp_sc = _probe_score(img, cx0, cw, ly0, ch, DIG_DP_PROBES)
    dp = dp_sc >= DIGITAL_SEG_MIN
    return digit, dp, code


DIG_SEG_CODE_REV = dict((v, k) for k, v in DIG_SEG_CODE.items())


def _digital_x_runs(row):
    """用 blob 的 x 区间重建“列占用”，返回连续覆盖的 x 区间列表。

    find_blobs 的每个亮段都带 bbox；把它们的 x 区间投影到一条轴上并合并，
    就近似得到像素级投影——同一数字位的笔画在 x 上连成一段，数字位之间
    有间隙。这样即使 "1" 这种窄数字位把整个显示条 bbox 拉偏，也能正确分位。
    """
    if not row['blobs']:
        return []
    x0 = row['x']
    x1 = row['x'] + row['w']
    ncol = x1 - x0 + 1
    if ncol <= 0:
        return []
    cov = bytearray(ncol)
    for b in row['blobs']:
        a = b['x'] - x0
        c = b['x'] + b['w'] - x0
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
            runs.append((x0 + i, x0 + j))
            i = j
        else:
            i += 1
    return runs


def _digital_estimate_pitch(runs, n, h):
    """用 run 右边缘的“等差序列”估数字节距（更稳）。

    7 段模块每个数字位最右端都有一段亮笔画（1/3/7 也有右侧端点），所以数字位
    右边缘在 x 上构成等差数列，公差 = 数字节距（字宽+间隙）。真实拍照时一个
    数字位会拆成 2~3 个 run，不能直接数 run；这里在 run 右边缘里搜索“长度 n、
    间距 p、误差 <=2px”的等差数列，取匹配最好/跨度最大的那个。
    """
    edges = sorted(set([r[1] for r in runs]))
    if len(edges) < n:
        return None
    p_lo = int(0.50 * h)
    p_hi = int(1.15 * h)
    if p_lo < 3:
        p_lo = 3
    best = None    # (score, p, start_x)
    for i in range(len(edges)):
        for p in range(p_lo, p_hi + 1):
            x0 = edges[i]
            score = 0
            for k in range(n):
                target = x0 + k * p
                ok = False
                for e in edges:
                    if abs(e - target) <= 2:
                        ok = True
                        break
                if ok:
                    score += 1
            if score < n:
                continue
            span = x0 + (n - 1) * p
            if best is None or score > best[0] or (score == best[0] and span > best[3]):
                best = (score, p, x0, span)
    if best is None:
        return None
    return (best[1], best[2] + (n - 1) * best[1])


def _digital_cells_from_runs(runs, n, h, x1=None):
    """用 run / 节距推数字位 cell；失败返回 (None, [])。

    优先用“节距 + 右边缘”锚定：7 段模块每个数字位最右端都有亮笔画，数字位
    右边缘近似等差，各种数字图案（1/3/7 内缩、笔画分裂）都不影响；
    节距估不出来时退回“宽 run 中点”法（数字位之间有清晰暗缝的简单情况）。
    """
    wide = []
    narrow = []
    for r in runs:
        if (r[1] - r[0]) >= 0.12 * h:
            wide.append(r)
        else:
            narrow.append(r)
    cells = None
    dp_flags = [False] * n
    est = _digital_estimate_pitch(runs, n, h)
    if est is not None:
        pitch, x_end = est
        cw = pitch * 0.86
        cells = []
        for k in range(n):
            rx1 = x_end - (n - 1 - k) * pitch
            cells.append((rx1 - cw, rx1))
    elif len(wide) == n:
        cells = []
        for k in range(n):
            rx0 = wide[k][0]
            rx1 = wide[k][1]
            if k > 0:
                cx0 = (wide[k - 1][1] + rx0) / 2.0
            else:
                cx0 = rx0 - 0.08 * h
            if k < n - 1:
                cx1 = (rx1 + wide[k + 1][0]) / 2.0
            else:
                cx1 = rx1 + 0.08 * h
            cells.append((cx0, cx1))
    else:
        return None, []
    for (nx0, nx1) in narrow:
        nmid = (nx0 + nx1) / 2.0
        for k in range(n - 1):
            if cells[k][1] - 0.06 * h <= nmid <= cells[k + 1][0] + 0.06 * h:
                dp_flags[k] = True
    return cells, dp_flags


def _digital_decode_with_n(img, row, n, anchor):
    """按给定位数 + 网格锚定方式解一条显示；失败返回 None。

    优先用 blob 的 x 投影 run 锚定数字位（对齐 PC 版流程）；run 数不等时
    再退回等分 / 右对齐。
    """
    x0 = row['x']
    x1 = row['x'] + row['w']
    y0 = row['y']
    y1 = row['y'] + row['h']
    h = float(row['h'])
    cells, dp_flags = _digital_cells_from_runs(_digital_x_runs(row), n, h, x1)
    used_runs = cells is not None
    if not used_runs:
        if anchor == 'right':
            cw = DIGITAL_RATIO * h
            pitch = cw * 1.16
            cells = []
            for k in range(n):
                rx1 = x1 - (n - 1 - k) * pitch
                cells.append((rx1 - cw, rx1))
        else:
            cw = (x1 - x0) / float(n)
            cells = [(x0 + k * cw, x0 + (k + 1) * cw) for k in range(n)]
        dp_flags = [False] * n
    digits = []
    dp_after = []
    for k in range(n):
        d, dp, code = digital_decode_cell(img, row['blobs'], cells[k][0],
                                          cells[k][1], y0, y1, h)
        if d is None:
            return None
        digits.append(d)
        if used_runs and dp_flags[k]:
            dp = True
        if DIGITAL_DP_POS is not None:
            dp = (k == DIGITAL_DP_POS)
        dp_after.append(dp)
    non_blank = 0
    for d in digits:
        if d != ' ':
            non_blank += 1
    if n > 1 and non_blank < 2:
        return None
    text = ''
    for k in range(n):
        text += digits[k]
        if dp_after[k] and k < n - 1:
            text += '.'
    text = text.strip()
    if not text or '.' in text[-1:]:
        return None
    # 文本长度合理范围（数字表一般 1~6 个字符，含小数点）
    if len(text) < 1 or len(text) > 6:
        return None
    return {'text': text, 'digit_count': n, 'anchor': anchor}


def digital_decode_display(img, row):
    """解一条显示：多假设（位数 N/±1 × 等分/右对齐）取第一个成功结果。"""
    h = float(row['h'])
    if DIGITAL_COUNT and DIGITAL_COUNT > 0:
        trials = [(DIGITAL_COUNT, 'equal'), (DIGITAL_COUNT, 'right')]
    else:
        base = int(round(row['w'] / (DIGITAL_RATIO * h)))
        if base < 1:
            base = 1
        if base > 5:
            base = 5
        trials = [(base, 'equal'), (base, 'right'),
                  (base + 1, 'equal'), (base + 1, 'right'),
                  (base - 1, 'equal')]
    for (n, anchor) in trials:
        if n < 1 or n > 6:
            continue
        r = _digital_decode_with_n(img, row, n, anchor)
        if r is not None:
            return r
    return None


def digital_scan(img):
    """一帧数字仪表识别：返回 [(text, bbox), ...]（按从上到下）。"""
    out = []
    if not DIGITAL_ENABLE:
        return out
    rows = digital_find_displays(img)
    for row in rows:
        r = digital_decode_display(img, row)
        if r is None:
            continue
        out.append((r['text'], (row['x'], row['y'], row['w'], row['h'])))
    return out


def digital_update(img):
    """更新数字表状态（多次一致才确认）。"""
    global g_digital_texts, g_digital_boxes, g_digital_confirmed
    global g_digital_hist, g_digital_value
    if DIGITAL_REQUIRE_TAG and not g_tag_list:
        return
    res = digital_scan(img)
    g_digital_texts = [t for (t, b) in res]
    g_digital_boxes = [b for (t, b) in res]
    if not g_digital_texts:
        g_digital_hist = []
        return
    g_digital_hist.append(g_digital_texts[0])
    while len(g_digital_hist) > DIGITAL_STABLE_FRAMES:
        g_digital_hist.pop(0)
    if len(g_digital_hist) >= DIGITAL_STABLE_FRAMES:
        same = True
        for t in g_digital_hist:
            if t != g_digital_hist[0]:
                same = False
                break
        if same:
            g_digital_confirmed = g_digital_hist[0]
            try:
                g_digital_value = float(g_digital_confirmed)
            except ValueError:
                g_digital_value = None


# ============================================================================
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


def dial_likeness(img, cx, cy, r):
    """表盘外观校验：白面 + 黑表圈，返回 (ok, face_mean, bezel_mean)。

    在 r≈0.45R 的“面环”和 r≈1.0R 的“圈环”各采 16 个点：
      - 面环应大部分是亮的（白表盘），数字/指针/刻度只占少数角度；
      - 圈环应明显偏暗（黑色表圈），且面-圈平均亮度差足够大。
    这一步很便宜（32 次 get_pixel），用来防止把二维码盒子/纸箱边缘的
    “近似圆”当成表盘（否则会误 LOCK 停车）。
    """
    n = 16
    face_sum = 0.0
    face_bright = 0
    bez_sum = 0.0
    bez_dark = 0
    for k in range(n):
        a = 2.0 * math.pi * k / n
        s = math.sin(a)
        c = math.cos(a)
        # 面环 r=0.45R
        x = int(cx + 0.45 * r * s + 0.5)
        y = int(cy - 0.45 * r * c + 0.5)
        v = 255
        if x >= 0 and y >= 0 and x < W and y < H:
            v = img.get_pixel(x, y)
            if v is None:
                v = 255
            elif not g_gauge_gray:
                v = (v[0] + v[1] + v[2]) // 3
        face_sum += v
        if v >= FACE_BRIGHT_MIN:
            face_bright += 1
        # 圈环 r=1.0R
        x = int(cx + r * s + 0.5)
        y = int(cy - r * c + 0.5)
        v = 255
        if 0 <= x < W and 0 <= y < H:
            v = img.get_pixel(x, y)
            if v is None:
                v = 255
            elif not g_gauge_gray:
                v = (v[0] + v[1] + v[2]) // 3
        bez_sum += v
        if v < DARK_THRESH:
            bez_dark += 1
    face_mean = face_sum / n
    bez_mean = bez_sum / n
    ok = (face_bright >= FACE_BRIGHT_FRAC * n and
          bez_dark >= BEZEL_DARK_FRAC * n and
          face_mean - bez_mean >= DIAL_CONTRAST_MIN)
    return ok, face_mean, bez_mean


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
    for k in range(NEEDLE_COARSE_N):
        f = _dark_frac_at(img, cx, cy, r, SIN_TAB[k], COS_TAB[k])
        FRAC_BUF[k] = f
        total += f
        if f > best_f:
            best_f, best_k = f, k
    mean_f = total / NEEDLE_COARSE_N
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


def gauge_step(img):
    """一帧压力表处理：找圆 -> 选圆 -> 扫指针 -> 更新状态机。

    返回本帧结果 dict（供 LCD/打印用）。
    """
    global g_state, g_value_hist, g_lock_value, g_lost_count
    global g_last_circle, g_cand_count, g_prominence, g_valid
    global g_gauge_gray

    res = {'ok': False, 'cx': 0, 'cy': 0, 'r': 0, 'deg': 0.0,
           'peak': 0.0, 'prom': 0.0, 'value': 0.0, 'value_clip': 0.0,
           'cands': 0}
    if not GAUGE_ENABLE:
        return res

    gimg = img
    if (not USE_GRAYSCALE) and GAUGE_GRAY_COPY:
        try:
            # 真固件：to_grayscale(copy=True)（copy=True 必须给，否则原地转会 assert）；
            # 离线仿真 mock 不接受 copy 参数，退回无参调用。
            try:
                gimg = img.to_grayscale(copy=True)
            except TypeError:
                gimg = img.to_grayscale()
            g_gauge_gray = True
        except Exception as e:
            print('gauge gray copy error:', e)
            gimg = img
            g_gauge_gray = False
    else:
        g_gauge_gray = USE_GRAYSCALE

    cands = find_circle_candidates(gimg)
    g_cand_count = len(cands)
    res['cands'] = len(cands)
    circle = pick_circle(cands)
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
    res['cx'], res['cy'], res['r'] = cx, cy, r
    # 表盘外观校验：白面+黑表圈；不像表盘（如二维码盒子边缘的假圆）直接判无效
    ok_face, face_mean, bez_mean = dial_likeness(gimg, cx, cy, r)
    res['face_mean'] = face_mean
    res['bezel_mean'] = bez_mean
    if not ok_face:
        g_valid = False
        g_prominence = 0.0
        g_lost_count += 1
        _state_after_invalid()
        return res
    ok, deg, peak, prom = needle_scan(gimg, cx, cy, r)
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
    g_valid = True
    res['ok'] = True
    res['value'] = value
    g_lost_count = 0
    g_last_circle = (cx, cy, r)
    g_value_hist.append(value)
    while len(g_value_hist) > STABLE_FRAMES:
        g_value_hist.pop(0)
    med = median_of(g_value_hist)
    res['value_clip'] = _clamp_value(med)

    if g_state == STATE_SEARCH:
        if (len(g_value_hist) >= STABLE_FRAMES and r >= _r_min_lock()
                and (max(g_value_hist) - min(g_value_hist)) <= STABLE_TOL):
            g_state = STATE_LOCK
            g_lock_value = med
            print('[LOCK] P=%.3f MPa  R=%d  needle=%.1f  n=%d'
                  % (_clamp_value(med), r, deg, len(g_value_hist)))
    else:
        g_lock_value = med
    return res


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
    """真正往图像上画叠加（灰度图用彩色 tuple，固件会自动转成灰度值）。"""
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
        img.draw_cross(lx, ly, color=(0, 0, 0), size=5, thickness=1)

    # ---- AprilTag 框（四角连线 + ID） ----
    n = 0
    for item in tag_list:
        if n >= TAG_MAX_SHOW:
            break
        tid = item[0]
        tx = item[1]
        ty = item[2]
        corners = item[3]
        if corners is not None and len(corners) >= 4:
            for i in range(4):
                x1 = corners[i][0]
                y1 = corners[i][1]
                x2 = corners[(i + 1) % 4][0]
                y2 = corners[(i + 1) % 4][1]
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
    # ---- 数字仪表：显示条框 + 读数大字 ----
    for i in range(len(g_digital_boxes)):
        bx = g_digital_boxes[i]
        img.draw_rectangle(bx, color=(255, 128, 0), thickness=2)
        if i < len(g_digital_texts):
            img.draw_string(bx[0], bx[1] - 12, 'D%d=%s' % (i + 1, g_digital_texts[i]),
                            color=(255, 128, 0), scale=1)
    if g_digital_confirmed:
        img.draw_string(2, 92, 'D=%s' % g_digital_confirmed,
                        color=(255, 128, 0), scale=2)
    elif g_digital_texts:
        img.draw_string(2, 92, 'D~%s' % g_digital_texts[0],
                        color=(160, 90, 0), scale=2)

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

    默认直接在灰度原图上画（K210 固件支持灰度高/彩色 color 自动转换）。
    万一固件灰度绘制异常（例如离线仿真 mock 的限制），自动退回“先转 RGB565
    副本再画”的模式（会多一次 QVGA 153KB 分配，所以只做兜底）。
    """
    global g_draw_rgb
    if not DRAW_ON_RGB565 and not g_draw_rgb:
        try:
            _draw_core(img, gauge_res, tag_list, line_info, fps)
            return img
        except Exception as e:
            g_draw_rgb = True
            print('灰度直绘失败，改用 RGB565 副本绘制:', e)
    canvas = _to_rgb565_copy(img)
    _draw_core(canvas, gauge_res, tag_list, line_info, fps)
    return canvas


# ============================================================================
# ================================ 主循环 ====================================
# ============================================================================
def main():
    global W, H, g_clock, g_tag_list, g_tag_hold, g_qr_payload
    global g_frame_count, g_value_hist, g_send_tick, TAG_ROI_MODE, TAG_SCALE_ACTIVE
    global g_state, g_lock_value, g_lost_count, g_last_circle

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
        print('[DIG] 7段LED数字表: LAB阈值=%s 每 %d 帧扫描, 稳定 %d 帧, '
              '位数=%s, 小数点=%s, 最多 %d 行'
              % (str(DIGITAL_LAB_THRESH), DIGITAL_SCAN_EVERY,
                 DIGITAL_STABLE_FRAMES,
                 DIGITAL_COUNT if DIGITAL_COUNT > 0 else '自动',
                 DIGITAL_DP_POS if DIGITAL_DP_POS is not None else '自动',
                 DIGITAL_MAX_DISPLAYS))
        print('[DIG] 每帧 get_pixel 预算: 指针扫描 1584 + 圆心精修 208 + '
              '表盘校验 32 + 数字表 ~108/帧(每%d帧扫一次) < 2000' % DIGITAL_SCAN_EVERY)
    print('==================================================')

    # ---------- 2. 主循环 ----------
    while True:
        g_clock.tick()
        g_frame_count += 1
        img = sensor.snapshot()

        # ① 串口发送：20Hz 定时器只置标志，这里组包+发送（与识别解耦；
        #    即使下面的识别抛异常，链路也持续发帧）。
        if g_send_tick:
            g_send_tick = 0
            try:
                if g_state == STATE_LOCK:
                    start_code = 1
                    sx = g_last_circle[0] if g_last_circle is not None else 0
                    sy = g_last_circle[1] if g_last_circle is not None else 0
                    sz = (2 * g_last_circle[2]) if g_last_circle is not None else 0
                else:
                    start_code = 0 if LINE_ENABLE else 1
                    sx, sy, sz = 0, 0, 0
                g_uart.write(build_frame(sx, sy, sz, start_code))
            except Exception as e:
                print('uart send error:', e)

        # ② 识别（try/except 包住：任何一帧出错都不能打断主循环/串口）
        gauge_res = {'ok': False, 'cx': 0, 'cy': 0, 'r': 0, 'deg': 0.0,
                     'peak': 0.0, 'prom': 0.0, 'value': 0.0, 'value_clip': 0.0,
                     'cands': 0}
        line_info = (0, 0, 0)
        try:
            gauge_res = gauge_step(img)
            if g_state == STATE_SEARCH:
                line_info = line_step(img)
        except Exception as e:
            print('gauge error:', e)

        # ③ AprilTag（每 TAG_SCAN_EVERY 帧一次；偶尔漏检时保持 TAG_KEEP_FRAMES 帧）
        try:
            if TAG_ENABLE and (g_frame_count % TAG_SCAN_EVERY == 0):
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

        # ③.5 数字 7 段 LED 仪表（场景2 的 45% 单项）
        try:
            if DIGITAL_ENABLE and (g_frame_count % DIGITAL_SCAN_EVERY == 0):
                digital_update(img)
        except Exception as e:
            print('digital error:', e)

        # ④ 真二维码（默认关；找到就 print 出来，LCD 显示 payload）
        if QR_ENABLE and (g_frame_count % QR_SCAN_EVERY == 0):
            try:
                qr = detect_qrcodes(img)
                if qr:
                    g_qr_payload = qr[0]
                    print('[QR] payload=%s' % g_qr_payload)
            except Exception as e:
                print('qr error:', e)

        # ⑤ 绘制 + 显示
        try:
            disp = draw_overlay(img, gauge_res, g_tag_list, line_info, g_clock.fps())
            lcd.display(disp)
        except Exception as e:
            print('draw error:', e)

        # ⑥ 打印同步（每 PRINT_EVERY 帧）
        if PRINT_EVERY > 0 and (g_frame_count % PRINT_EVERY == 0):
            print('[%5d] state=%s P=%.3fMPa R=%d prom=%.2f cand=%d '
                  'needle=%.1fdeg tag=%s D=%s fps=%.1f'
                  % (g_frame_count, 'LOCK' if g_state == STATE_LOCK else 'SEARCH',
                     g_lock_value if g_state == STATE_LOCK else gauge_res['value_clip'],
                     gauge_res['r'], gauge_res['prom'], gauge_res['cands'],
                     gauge_res['deg'],
                     g_tag_list[0][0] if g_tag_list else '-',
                     g_digital_confirmed if g_digital_confirmed else
                     (g_digital_texts[0] if g_digital_texts else '-'),
                     g_clock.fps()))

        # ⑦ 可选 GC（长时间运行防堆碎片）
        if GC_COLLECT_EVERY > 0 and (g_frame_count % GC_COLLECT_EVERY == 0):
            try:
                import gc
                gc.collect()
            except Exception:
                pass


if __name__ == '__main__':
    main()
