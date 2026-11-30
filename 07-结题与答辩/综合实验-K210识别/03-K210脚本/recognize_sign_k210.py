# -*- coding: utf-8 -*-
"""K210 CanMV 路标识别 + 动作执行脚本（可直接在 CanMV IDE 运行）。

功能
====
1. 黑线巡线：复用第三版 linefollow_colour_k210.py 的思路
   （底部 ROI + 黑色 LAB 阈值 + 最大 blob → cx / size）。
2. 路标识别：每 SIGN_DETECT_INTERVAL 帧检测一次候选
   （深色大 blob + 蓝/红/黄色 blob 两条路径），候选按面积/宽高比过滤；
   外扩 10% 取正方形 ROI → resize(48,48) → 灰度；
   结构分析（牌面填充率 + 内部图案连通域数）决定「圆盘牌 / 条形箭头」；
   再用 /sd/模板/ 下 48×48 灰度模板做 find_template（递减阈值得到分数分档）。
3. 动作状态机：连续 CONFIRM_FRAMES 帧同一类别才确认 → 按类别保持对应动作码
   （STOP=1、LEFT=2、RIGHT=3、UTURN=保持 2 更长、STRAIGHT 不动作），
   动作结束后 COOLDOWN_MS 冷却防同一路标重复触发。
4. 交通灯识别（场景 3 的 20% 项）：红/黄/绿灯 LAB 颜色阈值 + 亮圆斑 + 灯箱校验；
   红灯 → 持续发 start=1 停车直到绿灯；绿灯 → 恢复 start=0；黄灯按 CONFIG 策略。
   与路标动作状态机协调：路标动作/冷却期间不响应交通灯，红灯停车期间不触发路标动作。
5. 串口：沿用 14 字节帧 <B5H3B（0xCC, Cam_W, Cam_H, follow_x, follow_y, size,
   start, BCC, 0xDD），20Hz 硬件定时器只置发送标志，组包与 uart1.write 都在
   主循环里做（2026-11-23 数据冻结修复的写法，绝不能在中断里 struct.pack）。
6. LCD 叠加：巡线 ROI、路标候选框、类别/分数、交通灯灯色、动作状态、fps；print 输出同样信息。

硬件/固件前提
============
- CanMV(MaixPy) K210 固件，sensor RGB565 QVGA(320×240)，UART1 引脚：
  fm.register(0, fm.fpioa.UART1_RX) / fm.register(1, fm.fpioa.UART1_TX)，115200。
- 模板文件放在 SD 卡 /sd/模板/ 目录（tpl_*.bmp，48×48 8bit 灰度 BMP）；
  由 02-原型验证/sign_classify.py 自动生成。

与 PC 原型的关系
================
- 归一化（外扩 10% 正方形 → 48×48 灰度）与 PC 完全一致；
- 模板匹配等价于 PC 的「48×48 模板 = 48×48 候选、单点 Pearson NCC」；
- 结构分析的判据与 PC 相同（牌面填充率 >0.56、图案连通域数、方向条带），
  只是板端用 find_blobs / get_pixel 实现、PC 用 numpy 实现；
- 阈值/时长集中在本文件顶部 CONFIG，标定方法见 03-K210脚本/README-路标模式.md。

⚠️ 本脚本尚未实车验证（C10B/C50C 过压损坏待修），已用 05-离线仿真/ 的
   CanMV API 模拟器跑通逻辑（见 README 的证据一节）。
"""

import sensor
import image
import lcd
import time
import os
import struct
import gc

from machine import UART, Timer
from fpioa_manager import fm


# ===========================================================================
# CONFIG：所有需要实车标定的参数集中在这里（标定方法见 README）
# ===========================================================================
# ---- 1. 相机 ----
CAM_W = 320
CAM_H = 240
# sensor.reset(freq=24000000, dual_buff=1) 与第三版一致

# ---- 2. 巡线（沿用第三版参数，可按场地调） ----
LINE_ROI = (40, 200, 240, 40)                 # 底部巡线 ROI (x, y, w, h)
THRESH_BLACK = (0, 25, -128, 127, -128, 127)  # 黑线 LAB 阈值（第三版为 L<=15，放宽到 25）
LINE_MIN_PIXELS = 200                         # 巡线 blob 最少像素
LINE_MIN_AREA = 200                           # 巡线 blob 最小外接框面积
LINE_MERGE_MARGIN = 10                        # 合并相邻色块的间距

# ---- 3. 路标候选检测 ----
SIGN_ROI = (0, 0, 320, 180)      # 路标只在画面上部找（底部留给巡线，避免把黑线当路标）
SIGN_DETECT_INTERVAL = 3         # 每 N 帧做一次路标检测（省算力；1=每帧）
THRESH_DARK = (0, 55, -128, 127, -128, 127)   # 深色路标/牌面（黑白打印件）
THRESH_BLUE = (10, 60, 10, 90, -128, -25)     # 彩色总表里的蓝色牌（需按现场光照标定）
THRESH_RED = (15, 60, 25, 100, 0, 80)         # 红色牌（八边形停牌等）
THRESH_YELLOW = (55, 100, -40, 30, 40, 120)   # 黄色牌（可选）
SIGN_MIN_PIXELS = 250            # 候选 blob 最少像素（QVGA 下约 16×16 像素的路标才处理）
SIGN_MIN_AREA = 300              # 候选 blob 最小外接框面积
SIGN_MAX_AREA = 30000            # 候选最大外接框面积（防止把整块背景当路标）
SIGN_ASPECT_MIN = 0.45           # 候选最小宽高比
SIGN_ASPECT_MAX = 2.40           # 候选最大宽高比
SIGN_MIN_FILL = 0.18             # 候选框内 blob 像素占比下限
SIGN_MERGE_MARGIN = 8            # find_blobs 合并间距
MAX_CANDIDATES = 2               # 每帧最多精分类几个候选（越大越慢）
SIGN_BORDER_MARGIN = 2           # 候选框离画面边缘 < 该值视为被截断，直接丢弃

# ---- 4. 归一化（必须与 PC 原型 sign_classify.py 一致） ----
EXPAND = 0.10                    # 候选外接框外扩比例
NORM = 48                        # 归一化尺寸 = 模板尺寸
INNER_RATIO = 0.72               # 圆盘牌「内圈图案」：中心 72% 再放大回 48×48
INNER_CROP = 35                  # int(round(48*0.72)) = 35
INNER_ROI = (6, 6, 35, 35)       # (48-35)//2 = 6

# ---- 5. 结构分析（与 PC 判据一致） ----
BODY_BORDER_MARGIN = 2           # 牌面不能贴归一化图边缘
BODY_MIN_PIXELS = 20             # 牌面连通域最少像素
DISC_FILL_MIN = 0.56             # 牌面填充率 > 该值 → 圆盘牌（圆盘实测 0.62~0.84，条形箭头 0.48~0.50）
BODY_MIN_W_FRAC = 0.45           # 牌面宽度至少占 48 的 45%
GLYPH_MARGIN_FRAC = 0.04         # 图案距牌面外框最小内缩比例
RING_BBOX_FRAC = 0.75            # 亮连通域外框 > 牌面 75% → 整圈白边，不算图案
GLYPH_MIN_PIXELS = 6             # 图案连通域最少像素
TIP_STRIP_PX = 2                 # 条形箭头方向特征：外侧条带厚度

# ---- 6. 模板匹配 ----
TEMPLATE_DIR = "/sd/模板"                          # 模板目录（SD 卡）
TEMPLATE_DIR_FALLBACK = ("模板", "../03-K210脚本/模板", "03-K210脚本/模板")
# 递减阈值分档：find_template 只返回矩形/None，用阶梯阈值近似「分数档位」。
# 先以 COARSE_THRESHOLD 粗筛一遍（每个模板 1 次），命中的模板再用阶梯细分，
# 这样比「每个模板从头走阶梯」省一半以上调用次数（每次 find_template 都要
# 建积分图 + 算一次 NCC，是板端最贵的操作）。
THRESHOLD_LADDER = (0.90, 0.84, 0.78, 0.72, 0.66)   # 粗筛之上逐级细分
COARSE_THRESHOLD = 0.60                            # 粗筛阈值（低于它的模板直接放弃）
DISC_TPL_MIN = 0.60              # 圆盘牌单箭头：模板分数下限（分档值）
BAR_TPL_MIN = 0.60               # 条形箭头：模板分数下限，低于它改用方向特征
# 若模板文件缺失时的硬编码文件名兜底（与 PC 导出的 20 个模板一致）
TEMPLATE_FALLBACK_NAMES = (
    "tpl_stop_b1_r0.bmp", "tpl_stop_b1_r90.bmp", "tpl_stop_b1_r180.bmp",
    "tpl_stop_b1_r270.bmp", "tpl_stop_b3_r0.bmp", "tpl_stop_b3_r90.bmp",
    "tpl_stop_b3_r180.bmp", "tpl_stop_b3_r270.bmp",
    "tpl_uturn_b1_r0.bmp", "tpl_uturn_b1_m.bmp", "tpl_uturn_b2_r0.bmp",
    "tpl_uturn_b2_m.bmp",
    "tpl_straight_b1_r0.bmp", "tpl_straight_b1_m.bmp",
    "tpl_straight_b4_r0.bmp", "tpl_straight_b4_m.bmp",
    "tpl_left_b5a_r0.bmp", "tpl_right_b5a_m.bmp",
    "tpl_left_b5b_r0.bmp", "tpl_right_b5b_m.bmp",
)
TPL_ROI = (0, 0, NORM, NORM)     # 模板=候选同尺寸 → 滑窗只有 1 个位置，等价一次 NCC

# ---- 7. 动作时长（C50C 动作码：1=停, 2=左转, 3=右转；「保持同一动作码」= 持续执行） ----
# C50C 的 K210_control() 在 100Hz 任务里每 90 tick(0.9s) 为一个动作单位，
# case2/3 给 Vz=±0.3 rad/s（正=左转）→ 转速约 17.2°/s；动作单位不可中途打断，
# 停发后 C50C 还会把当前 0.9s 单位执行完。
# 标定：让车原地保持某动作码 T 毫秒，用量角器量实际转角 θ，
#       转速 k = θ/T (°/ms)，再按目标角度反推时长。
# 初值按「角度 ≈ 时长 × 17.2°/s」估算，并预留 0.5 个单位的余量：
STOP_MS = 3000                   # 停车保持时长（须 >= 一个 0.9s 动作单位）
TURN_MS = 5500                   # 左/右转保持时长，约 90°（≈ 6 个动作单位）
UTURN_MS = 11500                 # 掉头保持时长（保持动作码 2 同向更长），约 180°（≈12 个单位）
COOLDOWN_MS = 2500               # 动作结束后的冷却时间，防同一路标重复触发
CONFIRM_FRAMES = 3               # 连续 N 次检测到同一类别才确认（防单帧误检）

# ---- 8. 其它 ----
PRINT_DEBUG = True               # 是否在串口/IDE 控制台打印识别信息（调试用）
LCD_FONT_SCALE = 1.0             # LCD 文字缩放
FRAME_SEND_HZ = 20               # 串口发送频率（沿用 20Hz 定时器）
MAX_LOOP_ERRORS = 100            # 连续异常次数上限（超了打印后继续，不退出）
LAMINATE = 0

# ---- 9. 动作表：类别 → (动作码, 保持时长 ms) ----
# STRAIGHT 不动作（动作码 0 = 巡线）；掉头 = 保持左转码 2 更长的时间
ACTION_TABLE = {
    "STOP": (1, STOP_MS),
    "UTURN": (2, UTURN_MS),
    "LEFT": (2, TURN_MS),
    "RIGHT": (3, TURN_MS),
    "STRAIGHT": (0, 0),
}
CLASSES = ("STOP", "UTURN", "STRAIGHT", "LEFT", "RIGHT")
DISC_CLASSES = ("STOP", "UTURN", "STRAIGHT")
TIP2CLASS = {"UP": "STRAIGHT", "DOWN": "UTURN", "LEFT": "LEFT", "RIGHT": "RIGHT"}
ACTION_NAMES = {0: "LINE", 1: "STOP", 2: "LEFT", 3: "RIGHT"}

# ---- 10. 交通灯识别（场景 3：直行路口红绿灯，按指示通行/停止）----
# 判据与 02-原型验证/traffic_light_read.py 完全一致（改一边要同步另一边）：
#   LAB 颜色阈值找亮圆斑 → 面积/宽高比/填充率过滤 → 灯珠亮度校验 → 灯箱环采样校验
TRAFFIC_LIGHT_ENABLE = True
LIGHT_ROI = (0, 0, 320, 190)       # 红绿灯检测 ROI（QVGA 上部，含竖排三灯；不碰底部巡线区）
LIGHT_DETECT_INTERVAL = 2          # 每 N 帧检测一次（红灯要停得及时，比路标检测更频繁）
# LAB 阈值 (Lmin, Lmax, Amin, Amax, Bmin, Bmax)：亮 LED 的饱和红/黄/绿色
THRESH_LIGHT_RED = (28, 100, 42, 127, 20, 127)
THRESH_LIGHT_YELLOW = (52, 100, -25, 20, 30, 127)
THRESH_LIGHT_GREEN = (30, 100, -128, -35, 15, 127)
LIGHT_MIN_PIXELS = 25              # 灯珠最少像素（QVGA 下约 14px 直径的亮灯盘约 150px）
LIGHT_MIN_AREA = 30                # 灯珠外接框最小面积
LIGHT_ASPECT_MIN = 0.55            # 宽高比范围（圆灯 ≈1，允许透视压扁）
LIGHT_ASPECT_MAX = 1.80
LIGHT_MIN_FILL = 0.38              # 外接框内灯珠占比（过曝灯心发白时只剩环带 ~0.43）
LIGHT_MERGE_MARGIN = 3             # find_blobs 合并间距
LIGHT_BRIGHT_CHECK = True          # 亮度校验（排除印刷色块/深色图案）
LIGHT_BRIGHT_PASS = 3              # 9 个采样点里至少几个满足 LED 亮度规则
LIGHT_REQUIRE_HOUSING = True       # 灯箱校验（排除红色路标/绿色植物等干扰）
LIGHT_HOUSING_RING = 1.18          # 灯箱环采样：半径 = 该系数 × 灯珠半宽
LIGHT_HOUSING_SAMPLES = 12         # 环上采样点数
LIGHT_HOUSING_DARK_FRAC = 0.60     # 环上暗像素比例 >= 该值才算有黑色灯箱
LIGHT_HOUSING_DARK_GRAY = 80       # 「暗」判据：RGB 灰度 <= 该值（黑灯箱 ~28，路面 ~110）
LIGHT_CONFIRM_FRAMES = 3           # 连续 N 次检测到同一灯色才确认（防单帧误检）
YELLOW_POLICY = 0                  # 黄灯策略：0=继续巡线（只显示警告）；1=按红灯停车；2=忽略
LIGHT_LOST_RESUME_MS = 3000        # 红灯停车中灯丢失超过该时长 → 自动恢复巡线（安全兜底）
# RGB 亮度规则参数（LED 亮灯时的饱和度/亮度门槛；印刷色块达不到）
LIGHT_RED_MIN_R = 150
LIGHT_RED_DIFF = 65
LIGHT_YELLOW_MIN_R = 160
LIGHT_YELLOW_MIN_G = 130
LIGHT_YELLOW_DIFF = 60
LIGHT_GREEN_MIN_G = 130
LIGHT_GREEN_DIFF = 45


# ===========================================================================
# 一、串口：14 字节帧 <B5H3B（Head, Cam_W, Cam_H, follow_x, follow_y, size,
#                          start, BCC, End）
# ===========================================================================
g_send_tick = 0          # 定时器里只置这个标志（不在中断里组包/发送）
g_send_ok = 0


def timer_callback(timer):
    """20Hz 硬件定时器回调：只置发送标志。

    【2026-11-23 数据冻结修复】中断上下文里做 struct.pack + uart.write 会每 50ms
    分配内存，跑久了堆碎片 → 回调静默异常 → 停止发送 → C10B 数据冻结。
    这里只置标志，组包与发送放主循环。
    """
    global g_send_tick
    g_send_tick = 1


def build_frame(follow_x, follow_y, size, start):
    """组 14 字节帧：<B5H3B = 1+5*2+3 = 14 字节，BCC=前 12 字节异或。"""
    head = 0xCC
    end = 0xDD
    if size > 65535:
        size = 65535
    if follow_x > CAM_W:
        follow_x = CAM_W
    if follow_y > CAM_H:
        follow_y = CAM_H
    raw = struct.pack("<B5H3B", head, CAM_W, CAM_H,
                      follow_x & 0xFFFF, follow_y & 0xFFFF,
                      size & 0xFFFF, start & 0xFF, 0, end)
    bcc = 0
    for i in range(12):
        bcc = bcc ^ raw[i]
    return raw[0:12] + struct.pack("BB", bcc & 0xFF, end)


# ===========================================================================
# 二、模板加载
# ===========================================================================
def template_class_from_name(name):
    """从 tpl_<class>_<variant>.bmp 解析类别；解析失败返回 None。"""
    if not name.startswith("tpl_"):
        return None
    parts = name.split("_")
    if len(parts) < 3:
        return None
    cls = parts[1].upper()
    if cls in CLASSES:
        return cls
    return None


def template_rep(cls):
    """圆盘牌模板是「内圈图案」表示，条形箭头模板是整幅表示。"""
    if cls in DISC_CLASSES:
        return "inner"
    return "full"


def load_templates():
    """从 SD 卡 /sd/模板/ 加载全部 48×48 灰度模板。

    返回列表 [(cls, image, filename)]；失败返回 []（脚本退化为只巡线）。
    加载失败时依次尝试 TEMPLATE_DIR_FALLBACK（便于在 PC 离线仿真里直接跑）。
    """
    dirs = [TEMPLATE_DIR]
    for d in TEMPLATE_DIR_FALLBACK:
        dirs.append(d)
    for d in dirs:
        names = None
        try:
            names = os.listdir(d)
        except Exception:
            names = None
        if names is None:
            continue
        used = []
        for name in names:
            if name in used:
                continue
            cls = template_class_from_name(name)
            if cls is None:
                continue
            path = d + "/" + name
            try:
                tpl = image.Image(path)        # 8bit BMP 解码后就是灰度图
            except Exception:
                print("模板加载失败: %s" % path)
                continue
            if tpl.width() != NORM or tpl.height() != NORM:
                print("模板尺寸不对(应为 %dx%d): %s" % (NORM, NORM, path))
                continue
            used.append(name)
            tpl_set.append_tpl(cls, tpl, name)
        if tpl_set.count() > 0:
            print("模板加载成功: %d 个，目录 %s" % (tpl_set.count(), d))
            return
    # os.listdir 不可用（某些固件/路径）时用硬编码文件名兜底
    for d in dirs:
        loaded = 0
        for name in TEMPLATE_FALLBACK_NAMES:
            cls = template_class_from_name(name)
            if cls is None:
                continue
            try:
                tpl = image.Image(d + "/" + name)
            except Exception:
                continue
            tpl_set.append_tpl(cls, tpl, name)
            loaded += 1
        if loaded > 0:
            print("模板加载成功(兜底清单): %d 个，目录 %s" % (loaded, d))
            return
    print("!! 未找到模板：识别功能关闭，只跑巡线。请把 tpl_*.bmp 放到 /sd/模板/")


class TemplateSet(object):
    """模板集合。为避免运行时反复分配列表，用固定大小的对象保存。"""

    def __init__(self, max_n=32):
        self.max_n = max_n
        self.n = 0
        self.cls = [None] * max_n
        self.img = [None] * max_n
        self.name = [None] * max_n
        self.rep = [None] * max_n

    def append_tpl(self, cls, img, name):
        if self.n >= self.max_n:
            return
        self.cls[self.n] = cls
        self.img[self.n] = img
        self.name[self.n] = name
        self.rep[self.n] = template_rep(cls)
        self.n += 1

    def count(self):
        return self.n


tpl_set = TemplateSet()


# ===========================================================================
# 三、路标候选检测
# ===========================================================================
def sign_blob_pass(img, thresholds, out, max_n):
    """对给定 LAB 阈值跑一次 find_blobs，把符合面积/宽高比/填充率的候选塞进 out。"""
    try:
        blobs = img.find_blobs([thresholds], roi=SIGN_ROI,
                               pixels_threshold=SIGN_MIN_PIXELS,
                               area_threshold=SIGN_MIN_AREA,
                               merge=True, margin=SIGN_MERGE_MARGIN)
    except Exception as e:
        print("find_blobs error: %s" % e)
        return
    for b in blobs:
        r = b.rect()
        x = r[0]
        y = r[1]
        w = r[2]
        h = r[3]
        if w <= 0 or h <= 0:
            continue
        if len(out) >= max_n:
            return
        if w * h > SIGN_MAX_AREA or w * h < SIGN_MIN_AREA:
            continue
        aspect = w / float(h)
        if aspect < SIGN_ASPECT_MIN or aspect > SIGN_ASPECT_MAX:
            continue
        if b.pixels() / float(w * h) < SIGN_MIN_FILL:
            continue
        # 贴边候选多为被截断的路标/背景条，丢弃（实车拍照时路标应在画面内）
        if x <= SIGN_BORDER_MARGIN or y <= SIGN_BORDER_MARGIN:
            continue
        if x + w >= CAM_W - SIGN_BORDER_MARGIN or y + h >= CAM_H - SIGN_BORDER_MARGIN:
            continue
        # 与已有候选重叠过半则跳过（深色路径与彩色路径可能检出同一块路标）
        cur = (x, y, w, h)
        dup = False
        for c in out:
            if overlap_ratio(cur, c) > 0.6:
                dup = True
                break
        if dup:
            continue
        out.append(cur)
        if len(out) >= max_n:
            return


def overlap_ratio(a, b):
    """交集面积 / 较小框面积。a、b 都是 (x, y, w, h)。"""
    ax0 = a[0]
    ay0 = a[1]
    ax1 = a[0] + a[2]
    ay1 = a[1] + a[3]
    bx0 = b[0]
    by0 = b[1]
    bx1 = b[0] + b[2]
    by1 = b[1] + b[3]
    ix = min(ax1, bx1) - max(ax0, bx0)
    iy = min(ay1, by1) - max(ay0, by0)
    if ix <= 0 or iy <= 0:
        return 0.0
    inter = ix * iy
    small = min(a[2] * a[3], b[2] * b[3])
    if small <= 0:
        return 0.0
    return inter / float(small)


def find_sign_candidates(img):
    """两条路径找路标候选：深色大形状 + 彩色 blobs；返回 [(x, y, w, h)]，按面积降序。"""
    raw = []
    sign_blob_pass(img, THRESH_DARK, raw, 8)
    sign_blob_pass(img, THRESH_BLUE, raw, 8)
    sign_blob_pass(img, THRESH_RED, raw, 8)
    sign_blob_pass(img, THRESH_YELLOW, raw, 8)
    # 去重（深色/彩色路径重复检出的同一块）
    cands = []
    for r in raw:
        dup = False
        for c in cands:
            if overlap_ratio(r, c) > 0.5:
                dup = True
                break
        if not dup:
            cands.append(r)
    # 按面积降序（冒泡即可，候选很少）
    i = 0
    while i < len(cands):
        j = i + 1
        while j < len(cands):
            if cands[j][2] * cands[j][3] > cands[i][2] * cands[i][3]:
                tmp = cands[i]
                cands[i] = cands[j]
                cands[j] = tmp
            j += 1
        i += 1
    return cands


# ===========================================================================
# 四、归一化（与 PC 原型完全一致：外扩 10% 正方形 → 48×48 灰度）
# ===========================================================================
def make_norm_roi(rect):
    """候选框 → 归一化用的正方形 ROI，并平移回画面内（K210 copy(roi) 不能越界）。"""
    x = rect[0]
    y = rect[1]
    w = rect[2]
    h = rect[3]
    cx = x + w // 2
    cy = y + h // 2
    side = max(w, h)
    side = int(side * (1.0 + 2.0 * EXPAND) + 0.5)
    if side < 8:
        side = 8
    # 路标贴脸时正方形会超过画面 → 缩小到画面内（此时路标相对变小，见 README 限制）
    if side > CAM_W:
        side = CAM_W
    if side > CAM_H:
        side = CAM_H
    x0 = cx - side // 2
    y0 = cy - side // 2
    if x0 < 0:
        x0 = 0
    if y0 < 0:
        y0 = 0
    if x0 + side > CAM_W:
        x0 = CAM_W - side
    if y0 + side > CAM_H:
        y0 = CAM_H - side
    return (x0, y0, side, side)


def normalize_candidate(img, rect):
    """copy(roi) → to_grayscale → resize(48,48)，返回灰度 Image（与 PC 同预处理）。"""
    roi = make_norm_roi(rect)
    cand = img.copy(roi=roi)
    cand = cand.to_grayscale()
    if cand.width() != NORM or cand.height() != NORM:
        # 裁剪出来是正方形（width==height），等比缩放不会踩到固件里
        # 灰度非等比缩小用错缩放系数的 bug（py_image.c 的 resize 灰度分支）。
        cand = cand.resize(NORM, NORM)
    return cand


# ===========================================================================
# 五、结构分析（判据与 PC 原型一致）
# ===========================================================================
def estimate_threshold(g48):
    """用稀疏采样估计二值化阈值（不依赖 get_histogram，仿真器也支持）。

    每 4 像素采 1 个（48/4=12 → 144 个样本），取 20%/80% 分位点的中点。
    路标是高反差图案（暗图案 + 亮底/亮图案 + 暗底），这个中点能把两者分开。
    """
    vals = []
    y = 2
    while y < NORM:
        x = 2
        while x < NORM:
            vals.append(g48.get_pixel(x, y))
            x += 4
        y += 4
    n = len(vals)
    if n == 0:
        return 128
    # 插入排序（n=144，MicroPython 下够快）
    i = 1
    while i < n:
        v = vals[i]
        j = i - 1
        while j >= 0 and vals[j] > v:
            vals[j + 1] = vals[j]
            j -= 1
        vals[j + 1] = v
        i += 1
    lo = vals[n // 5]
    hi = vals[n * 4 // 5]
    t = (lo + hi) // 2
    if t < 30:
        t = 30
    if t > 220:
        t = 220
    return t


def find_body(g48, t):
    """48×48 图里最大的非贴边暗连通域 = 牌面/箭头本体。"""
    try:
        blobs = g48.find_blobs([(0, t)], x_stride=1, y_stride=1,
                               pixels_threshold=BODY_MIN_PIXELS,
                               area_threshold=BODY_MIN_PIXELS,
                               merge=True, margin=2)
    except Exception as e:
        print("find_body error: %s" % e)
        return None
    body = None
    best_px = 0
    for b in blobs:
        r = b.rect()
        if r[0] <= BODY_BORDER_MARGIN or r[1] <= BODY_BORDER_MARGIN:
            continue
        if r[0] + r[2] >= NORM - BODY_BORDER_MARGIN:
            continue
        if r[1] + r[3] >= NORM - BODY_BORDER_MARGIN:
            continue
        if b.pixels() > best_px:
            best_px = b.pixels()
            body = b
    return body


def strip_span(g48, rect, side, t):
    """方向特征：图案某侧最外侧 TIP_STRIP_PX 像素条带里，最外侧连通块的跨度/位置。

    返回 (span, center)：span 用该方向边长归一化；center 为垂直方向相对中心。
    与 PC 原型 strip_probe 的算法一致（PC 用 numpy 连通域，板端用 find_blobs）。
    """
    x = rect[0]
    y = rect[1]
    w = rect[2]
    h = rect[3]
    if side == 0:            # LEFT
        roi = (x, y, TIP_STRIP_PX, h)
    elif side == 1:          # RIGHT
        roi = (x + w - TIP_STRIP_PX, y, TIP_STRIP_PX, h)
    elif side == 2:          # UP
        roi = (x, y, w, TIP_STRIP_PX)
    else:                    # DOWN
        roi = (x, y + h - TIP_STRIP_PX, w, TIP_STRIP_PX)
    try:
        blobs = g48.find_blobs([(0, t)], roi=roi, x_stride=1, y_stride=1,
                               pixels_threshold=1, area_threshold=1)
    except Exception:
        return None
    if not blobs:
        return None
    pick = None
    if side == 0:
        for b in blobs:
            if pick is None or b.x() < pick.x():
                pick = b
    elif side == 1:
        for b in blobs:
            if pick is None or b.x() + b.w() > pick.x() + pick.w():
                pick = b
    elif side == 2:
        for b in blobs:
            if pick is None or b.y() < pick.y():
                pick = b
    else:
        for b in blobs:
            if pick is None or b.y() + b.h() > pick.y() + pick.h():
                pick = b
    if pick is None:
        return None
    if side == 0 or side == 1:
        span = pick.h() / float(h)
        center = (pick.cy() - y) / float(h)
    else:
        span = pick.w() / float(w)
        center = (pick.cx() - x) / float(w)
    return (span, center)


def bar_tip_direction(g48, rect, t):
    """条形箭头尖端朝向：尖端对侧是箭杆平头（跨度最大），取跨度最大一侧的反方向。"""
    spans = [0.0, 0.0, 0.0, 0.0]     # LEFT RIGHT UP DOWN
    sides = (0, 1, 2, 3)
    for s in sides:
        r = strip_span(g48, rect, s, t)
        if r is None:
            continue
        spans[s] = r[0]
    tail = 0
    for s in sides:
        if spans[s] > spans[tail]:
            tail = s
    if tail == 0:
        return "RIGHT", spans
    if tail == 1:
        return "LEFT", spans
    if tail == 2:
        return "DOWN", spans
    return "UP", spans


def analyze_sign(g48):
    """48×48 灰度图结构分析，返回 dict 或 None。

    返回字段：disc / body_fill / body_rect / n_glyph / tip / tip_spans / t
    """
    t = estimate_threshold(g48)
    body = find_body(g48, t)
    if body is None:
        return None
    r = body.rect()
    info = {"disc": False, "body_fill": 0.0, "body_rect": r, "n_glyph": 0,
            "tip": None, "tip_spans": None, "t": t}
    w = r[2]
    h = r[3]
    if w <= 0 or h <= 0:
        return None
    fill = body.pixels() / float(w * h)
    aspect = w / float(h)
    info["body_fill"] = fill
    disc = (fill > DISC_FILL_MIN and aspect > 0.6 and aspect < 1.7 and
            w > BODY_MIN_W_FRAC * NORM)
    info["disc"] = disc
    if disc:
        # 牌面内部图案：亮色连通域，去掉整圈白边/纸角
        margin = int(min(w, h) * GLYPH_MARGIN_FRAC)
        if margin < 1:
            margin = 1
        try:
            glyphs = g48.find_blobs([(t + 1, 255)], roi=(r[0], r[1], w, h),
                                    x_stride=1, y_stride=1,
                                    pixels_threshold=GLYPH_MIN_PIXELS,
                                    area_threshold=GLYPH_MIN_PIXELS)
        except Exception:
            glyphs = []
        n = 0
        for gb in glyphs:
            gr = gb.rect()
            if gr[0] < r[0] + margin or gr[1] < r[1] + margin:
                continue
            if gr[0] + gr[2] > r[0] + w - margin:
                continue
            if gr[1] + gr[3] > r[1] + h - margin:
                continue
            if gr[2] > RING_BBOX_FRAC * w and gr[3] > RING_BBOX_FRAC * h:
                continue          # 整圈白边
            n += 1
        info["n_glyph"] = n
    else:
        # 条形箭头：本体就是图案，直接测四边条带
        tip, spans = bar_tip_direction(g48, r, t)
        info["tip"] = tip
        info["tip_spans"] = spans
    return info


# ===========================================================================
# 六、模板匹配分类
# ===========================================================================
def template_score(cand, tpl):
    """单个模板得分（递减阈值分档）。返回 0 / 0.66 / 0.72 / 0.78 / 0.84 / 0.90。"""
    for th in THRESHOLD_LADDER:
        try:
            hit = cand.find_template(tpl, th, roi=TPL_ROI, step=1,
                                     search=image.SEARCH_EX)
        except Exception:
            hit = None
        if hit:
            return th
    # 粗筛已过（>=COARSE_THRESHOLD）但没到 0.66 档 → 记粗筛下限，别当 0 分
    try:
        if cand.find_template(tpl, COARSE_THRESHOLD, roi=TPL_ROI, step=1,
                              search=image.SEARCH_EX):
            return COARSE_THRESHOLD
    except Exception:
        pass
    return 0.0


def score_group(cand, group):
    """一组模板里逐类取最高分。

    group 是 [(cls, tpl), ...]（已按 rep 过滤）。
    先粗筛（COARSE_THRESHOLD 一次），只对命中的模板做阶梯细分，省调用次数。
    返回 (per_cls, best_tpl_name)：per_cls 是 {cls: score} 的定长数组。
    """
    per = {}
    names = {}
    for cls, tpl, name in group:
        hit = None
        try:
            hit = cand.find_template(tpl, COARSE_THRESHOLD, roi=TPL_ROI, step=1,
                                     search=image.SEARCH_EX)
        except Exception:
            hit = None
        if not hit:
            continue
        s = template_score(cand, tpl)
        if s > per.get(cls, 0.0):
            per[cls] = s
            names[cls] = name
    return per, names


def build_group(rep, classes):
    """按「模板表示 + 允许类别」筛模板，返回定长列表。"""
    g = []
    for i in range(tpl_set.count()):
        if tpl_set.rep[i] != rep:
            continue
        if tpl_set.cls[i] not in classes:
            continue
        g.append((tpl_set.cls[i], tpl_set.img[i], tpl_set.name[i]))
    return g


def classify_sign(g48):
    """返回 dict(cls, score, via, info) 或 None。

    分类流程（与 PC 原型 sign_classify.py 相同）：
      1) 结构分析：牌面填充率 → 圆盘牌 / 条形箭头；
      2) 圆盘牌：牌面内图案连通域数 != 1（实心或多笔画，如「停」）→ STOP；
         图案数 == 1（单箭头）→ 内圈图案表示 + UTURN/STRAIGHT 模板 NCC →
         朝下=掉头(UTURN)、朝上=直行(STRAIGHT)；
      3) 条形箭头：LEFT/RIGHT 模板 NCC；模板分数不够时用方向条带特征兜底。
    """
    info = analyze_sign(g48)
    if info is None:
        return None
    out = {"cls": None, "score": 0.0, "via": None, "info": info, "why": ""}
    if info["disc"]:
        if info["n_glyph"] != 1:
            # 结构性 STOP 规则（不依赖模板；模板分只作为置信度参考）
            inner = inner_crop(g48)
            per, names = score_group(inner, build_group("inner", ("STOP",)))
            out["cls"] = "STOP"
            out["score"] = per.get("STOP", 0.0)
            out["via"] = "stop-rule"
            out["why"] = "n_glyph=%d" % info["n_glyph"]
            return out
        inner = inner_crop(g48)
        per, names = score_group(inner, build_group("inner", ("UTURN", "STRAIGHT")))
        if not per:
            return out
        best_cls = None
        best_score = 0.0
        for cls in per:
            if per[cls] > best_score:
                best_score = per[cls]
                best_cls = cls
        out["cls"] = best_cls
        out["score"] = best_score
        out["via"] = "tpl-disc"
        out["why"] = "glyph arrow"
        if best_score < DISC_TPL_MIN:
            out["cls"] = None
        return out
    # 条形箭头
    per, names = score_group(g48, build_group("full", ("LEFT", "RIGHT")))
    tip_cls = TIP2CLASS.get(info["tip"]) if info["tip"] else None
    if per:
        best_cls = None
        best_score = 0.0
        for cls in per:
            if per[cls] > best_score:
                best_score = per[cls]
                best_cls = cls
        if best_score >= BAR_TPL_MIN:
            out["cls"] = best_cls
            out["score"] = best_score
            out["via"] = "tpl-bar"
        elif tip_cls is not None:
            out["cls"] = tip_cls
            out["via"] = "tip"
    elif tip_cls is not None:
        out["cls"] = tip_cls
        out["via"] = "tip"
    return out


def inner_crop(g48):
    """圆盘牌内圈图案表示：中心 72% 裁出再放大回 48×48（与 PC 模板一致）。"""
    inner = g48.copy(roi=INNER_ROI)
    if inner.width() != NORM or inner.height() != NORM:
        inner = inner.resize(NORM, NORM)
    return inner


# ===========================================================================
# 七、交通灯识别（场景 3：红灯停 / 绿灯行 / 黄灯可配）
# ===========================================================================
LIGHT_CLASSES = ("RED", "YELLOW", "GREEN")
LIGHT_THRESH = (("RED", THRESH_LIGHT_RED),
                ("YELLOW", THRESH_LIGHT_YELLOW),
                ("GREEN", THRESH_LIGHT_GREEN))
# 预计算单位圆采样点（避免在 K210 上引入 math 三角函数/浮点开销）
RING8 = ((1.0, 0.0), (0.7071, 0.7071), (0.0, 1.0), (-0.7071, 0.7071),
         (-1.0, 0.0), (-0.7071, -0.7071), (0.0, -1.0), (0.7071, -0.7071))
RING12 = ((1.0, 0.0), (0.8660, 0.5), (0.5, 0.8660), (0.0, 1.0),
          (-0.5, 0.8660), (-0.8660, 0.5), (-1.0, 0.0), (-0.8660, -0.5),
          (-0.5, -0.8660), (0.0, -1.0), (0.5, -0.8660), (0.8660, -0.5))


def light_bright_ok(r, g, b, color):
    """LED 亮度/饱和度判据（与 PC 原型 traffic_light_read.BRIGHT_RULES 一致）。"""
    if color == "RED":
        mx = g
        if b > mx:
            mx = b
        return (r >= LIGHT_RED_MIN_R) and (r - mx >= LIGHT_RED_DIFF)
    if color == "YELLOW":
        mn = r
        if g < mn:
            mn = g
        return (r >= LIGHT_YELLOW_MIN_R) and (g >= LIGHT_YELLOW_MIN_G) and \
               (mn - b >= LIGHT_YELLOW_DIFF)
    mx = r
    if b > mx:
        mx = b
    return (g >= LIGHT_GREEN_MIN_G) and (g - mx >= LIGHT_GREEN_DIFF)


def light_pixel_rgb(img, px, py):
    """取像素并返回 (r,g,b)；超出画面/非彩色图返回 None。"""
    if px < 0 or py < 0 or px >= CAM_W or py >= CAM_H:
        return None
    try:
        p = img.get_pixel(int(px), int(py))
    except Exception:
        return None
    if p is None:
        return None
    try:
        return (p[0], p[1], p[2])
    except Exception:
        # 灰度图 get_pixel 返回 int：三通道当一样处理
        return (p, p, p)


def light_bright_check(img, rect, color):
    """灯珠亮度校验：中心 + 半径 0.72 倍的环带 8 点（与 PC 原型采样点一致）。"""
    x = rect[0]
    y = rect[1]
    w = rect[2]
    h = rect[3]
    cx = x + w * 0.5
    cy = y + h * 0.5
    rx = w * 0.5 * 0.72
    ry = h * 0.5 * 0.72
    if rx < 1.0:
        rx = 1.0
    if ry < 1.0:
        ry = 1.0
    passed = 0
    p = light_pixel_rgb(img, cx, cy)
    if p is not None and light_bright_ok(p[0], p[1], p[2], color):
        passed += 1
    for uv in RING8:
        p = light_pixel_rgb(img, cx + rx * uv[0], cy + ry * uv[1])
        if p is not None and light_bright_ok(p[0], p[1], p[2], color):
            passed += 1
    return passed >= LIGHT_BRIGHT_PASS


def light_housing_check(img, rect):
    """灯箱校验：灯珠周围一圈 12 点是否几乎全黑（排除红色路标/绿色植物等）。"""
    x = rect[0]
    y = rect[1]
    w = rect[2]
    h = rect[3]
    cx = x + w * 0.5
    cy = y + h * 0.5
    rx = w * 0.5 * LIGHT_HOUSING_RING
    ry = h * 0.5 * LIGHT_HOUSING_RING
    if rx < 2.0:
        rx = 2.0
    if ry < 2.0:
        ry = 2.0
    dark = 0
    for uv in RING12:
        p = light_pixel_rgb(img, cx + rx * uv[0], cy + ry * uv[1])
        if p is None:
            continue
        gray = (p[0] * 299 + p[1] * 587 + p[2] * 114) // 1000
        if gray <= LIGHT_HOUSING_DARK_GRAY:
            dark += 1
    return dark * 5 >= LIGHT_HOUSING_SAMPLES * 3


def detect_traffic_light(img):
    """检测交通灯。返回 (cls, score, pixels, rect) 或 None（取得分最高的一个）。

    score = 灯珠像素 × 填充率；同帧出现多个灯（如远处另一方向绿灯）时取最大的
    （= 离车最近的灯），与 PC 原型的冲突规则一致。
    """
    best = None
    for item in LIGHT_THRESH:
        color = item[0]
        th = item[1]
        try:
            blobs = img.find_blobs([th], roi=LIGHT_ROI,
                                   pixels_threshold=LIGHT_MIN_PIXELS,
                                   area_threshold=LIGHT_MIN_AREA,
                                   merge=True, margin=LIGHT_MERGE_MARGIN)
        except Exception as e:
            print("交通灯 find_blobs error: %s" % e)
            continue
        for b in blobs:
            r = b.rect()
            x = r[0]
            y = r[1]
            w = r[2]
            h = r[3]
            if w <= 0 or h <= 0:
                continue
            area = w * h
            if area < LIGHT_MIN_AREA or b.pixels() < LIGHT_MIN_PIXELS:
                continue
            aspect = w / float(h)
            if aspect < LIGHT_ASPECT_MIN or aspect > LIGHT_ASPECT_MAX:
                continue
            fill = b.pixels() / float(area)
            if fill < LIGHT_MIN_FILL:
                continue
            # 灯珠不应被画面边缘截断（截断色块多为背景）
            if x <= 0 or y <= 0 or x + w >= CAM_W or y + h >= CAM_H:
                continue
            if LIGHT_BRIGHT_CHECK and not light_bright_check(img, r, color):
                continue
            if LIGHT_REQUIRE_HOUSING and not light_housing_check(img, r):
                continue
            score = b.pixels() * fill
            if best is None or score > best[1]:
                best = (color, score, b.pixels(), (x, y, w, h))
    return best


# ===========================================================================
# 八、主程序：初始化
# ===========================================================================
lcd.init()
sensor.reset(freq=24000000, dual_buff=1)
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_gain(False)       # 颜色阈值必须关自动增益
sensor.set_auto_whitebal(False)   # 颜色阈值必须关自动白平衡
sensor.skip_frames(time=1000)

clock = time.clock()

# 串口：UART1 引脚 IO0=RX / IO1=TX，115200（与 C10B 约定）
fm.register(0, fm.fpioa.UART1_RX)
fm.register(1, fm.fpioa.UART1_TX)
uart1 = UART(UART.UART1, 115200)

# 20Hz 发送定时器：回调里只置标志
timer = Timer(Timer.TIMER0, Timer.CHANNEL0, mode=Timer.MODE_PERIODIC,
              period=int(1000 / FRAME_SEND_HZ), callback=timer_callback)
timer.start()

# 加载路标模板
load_templates()

# ===========================================================================
# 九、主程序：状态机与主循环
# ===========================================================================
STATE_PATROL = 0      # 巡线，等待路标
STATE_ACTION = 1      # 正在执行动作（持续发动作码）
STATE_COOLDOWN = 2    # 动作结束冷却（防重复触发）

g_state = STATE_PATROL
g_action_code = 0
g_action_class = None
g_action_ms = 0
g_action_start = 0
g_cooldown_start = 0
g_confirm_cls = None
g_confirm_n = 0
g_last_detect = None
g_frame = 0
g_fps = 0.0
g_send_ok = 0
g_loop_errors = 0
g_follow_x = 0
g_follow_y = 0
g_follow_size = 0
g_follow_rect = None
g_last_print = 0
# 交通灯状态（与路标动作状态机正交）
g_light_hold = 0            # 1 = 因红灯停车保持（持续发 start=1）
g_light_cls = None          # 最近检测到的灯色
g_light_rect = None         # 最近检测到的灯珠框（LCD 显示用）
g_light_score = 0.0
g_light_confirm_cls = None
g_light_confirm_n = 0
g_light_last_seen = 0       # 最近一次看到灯的时间（用于灯丢失兜底）

print("=== 路标识别模式启动：模板 %d 个 ===" % tpl_set.count())
print("动作码: 0巡线 1停 2左转 3右转；掉头=保持2共%dms" % UTURN_MS)
if TRAFFIC_LIGHT_ENABLE:
    print("交通灯: 红→停车保持 start=1，绿→恢复 start=0，黄策略 YELLOW_POLICY=%d" % YELLOW_POLICY)


def now_ms():
    return time.ticks_ms()


def start_action(cls):
    """确认路标后进入动作状态。"""
    global g_state, g_action_code, g_action_class, g_action_ms, g_action_start, g_cooldown_start
    if TRAFFIC_LIGHT_ENABLE and g_light_hold:
        # 红灯停车期间不执行路标动作（路口乱转不安全；优先级见 README）
        if PRINT_DEBUG:
            print("红灯停车中，忽略路标动作 %s" % cls)
        return
    act = ACTION_TABLE.get(cls)
    if act is None:
        return
    code = act[0]
    ms = act[1]
    if code == 0:
        # STRAIGHT：不动作，直接进冷却，避免同一路标反复触发
        g_state = STATE_COOLDOWN
        g_action_start = now_ms()
        g_cooldown_start = g_action_start
        print("确认路标: %s → 直行(不动作)，进入冷却 %dms" % (cls, COOLDOWN_MS))
        return
    g_state = STATE_ACTION
    g_action_code = code
    g_action_class = cls
    g_action_ms = ms
    g_action_start = now_ms()
    print("确认路标: %s → 动作码 %d（%s），保持 %dms"
          % (cls, code, ACTION_NAMES.get(code, "?"), ms))


def update_state():
    """动作/冷却计时，返回当前要发送的动作码。"""
    global g_state, g_action_code, g_action_class, g_cooldown_start
    now = now_ms()
    if g_state == STATE_ACTION:
        if time.ticks_diff(now, g_action_start) >= g_action_ms:
            g_state = STATE_COOLDOWN
            g_cooldown_start = now
            g_action_code = 0
            g_action_class = None
            print("动作结束，进入冷却 %dms" % COOLDOWN_MS)
    elif g_state == STATE_COOLDOWN:
        if time.ticks_diff(now, g_cooldown_start) >= COOLDOWN_MS:
            g_state = STATE_PATROL
            print("冷却结束，恢复巡线")
    if g_state == STATE_ACTION:
        return g_action_code
    # 巡线状态：红灯确认后持续发 start=1 停车，直到绿灯确认（或灯丢失超时兜底）
    if TRAFFIC_LIGHT_ENABLE and g_light_hold:
        return 1
    return 0


def update_light_state(light):
    """交通灯状态机（与路标动作正交）。

    优先级（详见 README-交通灯模式.md）：
      1. C50C 侧超声避障刹车（不经过本脚本）最高；
      2. 路标动作 ACTION 执行中不响应交通灯（C50C 动作单位不可打断）；
      3. 红灯确认 → start=1 停车保持；绿灯确认 → 恢复 start=0；
      4. 黄灯按 YELLOW_POLICY（0=继续巡线 / 1=停车 / 2=忽略）；
      5. 灯丢失超过 LIGHT_LOST_RESUME_MS 自动恢复巡线（防止一直停在原地）。
    """
    global g_light_hold, g_light_cls, g_light_rect, g_light_score
    global g_light_confirm_cls, g_light_confirm_n, g_light_last_seen
    now = now_ms()
    if light is None:
        g_light_cls = None
        g_light_rect = None
        g_light_confirm_cls = None
        g_light_confirm_n = 0
        if g_light_hold and g_state == STATE_PATROL and \
                time.ticks_diff(now, g_light_last_seen) >= LIGHT_LOST_RESUME_MS:
            g_light_hold = 0
            print("交通灯丢失 %dms，自动恢复巡线（安全兜底）" % LIGHT_LOST_RESUME_MS)
        return
    cls = light[0]
    g_light_cls = cls
    g_light_score = light[1]
    g_light_rect = light[3]
    g_light_last_seen = now
    if cls == g_light_confirm_cls:
        g_light_confirm_n += 1
    else:
        g_light_confirm_cls = cls
        g_light_confirm_n = 1
    if g_light_confirm_n < LIGHT_CONFIRM_FRAMES:
        return
    if g_state != STATE_PATROL:
        # 路标动作/冷却期间不响应交通灯
        if PRINT_DEBUG and g_light_confirm_n == LIGHT_CONFIRM_FRAMES:
            print("交通灯 %s 已确认，但路标动作中，按优先级忽略" % cls)
        return
    if cls == "RED":
        if not g_light_hold:
            g_light_hold = 1
            print("确认红灯 → 停车保持 start=1（直到绿灯/灯丢失兜底）")
    elif cls == "GREEN":
        if g_light_hold:
            g_light_hold = 0
            print("确认绿灯 → 恢复巡线 start=0")
    else:
        if YELLOW_POLICY == 1:
            if not g_light_hold:
                g_light_hold = 1
                print("确认黄灯（策略1）→ 停车保持 start=1")
        elif YELLOW_POLICY == 0:
            if g_light_confirm_n == LIGHT_CONFIRM_FRAMES:
                print("确认黄灯（策略0）→ 继续巡线，仅显示警告")
        # YELLOW_POLICY == 2：忽略黄灯


def do_sign_detect(img):
    """做一次路标检测；返回 (cls, score, via, info, rect) 或 None。"""
    cands = find_sign_candidates(img)
    if not cands:
        return None
    n = len(cands)
    if n > MAX_CANDIDATES:
        n = MAX_CANDIDATES
    i = 0
    while i < n:
        rect = cands[i]
        try:
            g48 = normalize_candidate(img, rect)
            ret = classify_sign(g48)
        except Exception as e:
            print("分类异常: %s" % e)
            ret = None
        if ret is not None and ret["cls"] is not None:
            return (ret["cls"], ret["score"], ret["via"], ret["info"], rect)
        if PRINT_DEBUG:
            if ret is None:
                print("分类失败: 归一化/结构分析返回 None, rect=%s" % str(rect))
            else:
                info = ret["info"]
                print("分类未达阈值: rect=%s disc=%s fill=%.2f n_glyph=%d tip=%s score=%.2f"
                      % (str(rect), str(info["disc"]), info["body_fill"],
                         info["n_glyph"], str(info["tip"]), ret["score"]))
        i += 1
    return None


while True:
    clock.tick()
    g_frame += 1
    # ---------------------------------------------------------------
    # ① 串口发送（主循环上下文；定时器只置标志）
    # ---------------------------------------------------------------
    if g_send_tick:
        g_send_tick = 0
        try:
            start_code = update_state()
            uart1.write(build_frame(g_follow_x, g_follow_y, g_follow_size,
                                    start_code))
            g_send_ok += 1
        except Exception as e:
            print("uart send error: %s" % e)

    try:
        # -----------------------------------------------------------
        # ② 取图 + 黑线巡线（底部 ROI）
        # -----------------------------------------------------------
        img = sensor.snapshot()
        # ⚠️ 所有 draw_* 必须放在识别之后：画在画面上的像素会被 find_blobs
        #    当成真实目标（彩色/深色都算），导致候选框变成整个 ROI。
        g_follow_x = 0
        g_follow_y = 0
        g_follow_size = 0
        try:
            line_blobs = img.find_blobs([THRESH_BLACK], roi=LINE_ROI,
                                        pixels_threshold=LINE_MIN_PIXELS,
                                        area_threshold=LINE_MIN_AREA,
                                        merge=True, margin=LINE_MERGE_MARGIN)
        except Exception as e:
            line_blobs = None
            print("巡线 find_blobs error: %s" % e)
        if line_blobs:
            best = line_blobs[0]
            for b in line_blobs:
                if b.rect()[2] * b.rect()[3] > best.rect()[2] * best.rect()[3]:
                    best = b
            g_follow_x = best.cx()
            g_follow_y = best.cy()
            g_follow_size = best.rect()[2] * best.rect()[3]
            g_follow_rect = best.rect()
        else:
            g_follow_rect = None

        # -----------------------------------------------------------
        # ③ 交通灯检测（每 LIGHT_DETECT_INTERVAL 帧一次；比路标更频繁，红灯要及时停）
        # -----------------------------------------------------------
        if TRAFFIC_LIGHT_ENABLE and g_frame % LIGHT_DETECT_INTERVAL == 0:
            try:
                light = detect_traffic_light(img)
            except Exception as e:
                light = None
                print("交通灯检测异常: %s" % e)
            update_light_state(light)
            if PRINT_DEBUG and light is not None:
                print("交通灯: cls=%s px=%d score=%.1f rect=%s 保持=%d"
                      % (light[0], light[2], light[1], str(light[3]),
                         g_light_hold))

        # -----------------------------------------------------------
        # ④ 路标检测（每 SIGN_DETECT_INTERVAL 帧一次）+ 连续确认
        #    —— 红灯停车期间 / 看到红灯时跳过（避免把红灯当路标、也避免闯红灯时乱转）；
    #       绿灯/黄灯时路标识别照常工作（绿灯通行后仍可按路标转弯/掉头）
        # -----------------------------------------------------------
        if g_frame % SIGN_DETECT_INTERVAL == 0 and tpl_set.count() > 0 \
                and not g_light_hold and g_light_cls != "RED":
            det = do_sign_detect(img)
            if det is None:
                g_confirm_cls = None
                g_confirm_n = 0
                g_last_detect = None
            else:
                cls = det[0]
                g_last_detect = det
                if cls == g_confirm_cls:
                    g_confirm_n += 1
                else:
                    g_confirm_cls = cls
                    g_confirm_n = 1
                if g_state != STATE_PATROL:
                    # 动作/冷却期间不做确认，冷却结束后要重新连续确认
                    g_confirm_n = 0
                    g_confirm_cls = None
                elif g_confirm_n >= CONFIRM_FRAMES:
                    start_action(cls)
                    g_confirm_n = 0
                    g_confirm_cls = None
                if PRINT_DEBUG:
                    print("检测: cls=%s score=%.2f via=%s rect=%s disc=%s fill=%.2f n_glyph=%d tip=%s 确认=%d"
                          % (cls, det[1], det[2], str(det[4]),
                             str(det[3]["disc"]), det[3]["body_fill"],
                             det[3]["n_glyph"], str(det[3]["tip"]), g_confirm_n))
        else:
            det = None
            if g_light_hold:
                # 红灯停车中：不累计路标确认（避免恢复巡线瞬间误触发）
                g_confirm_cls = None
                g_confirm_n = 0

        # -----------------------------------------------------------
        # ⑤ LCD 叠加
        # -----------------------------------------------------------
        img.draw_rectangle(LINE_ROI, color=(255, 255, 255), thickness=1)
        img.draw_rectangle(SIGN_ROI, color=(80, 80, 80), thickness=1)
        if g_follow_rect is not None:
            img.draw_rectangle(g_follow_rect, color=(255, 0, 0), thickness=1)
            img.draw_cross(g_follow_x, g_follow_y, color=(255, 0, 0))
        if g_last_detect is not None:
            det = g_last_detect
            rect = det[4]
            img.draw_rectangle(rect, color=(0, 255, 0), thickness=2)
            img.draw_string(rect[0], max(0, rect[1] - 12),
                            "%s %.2f" % (det[0], det[1]),
                            color=(0, 255, 0), scale=LCD_FONT_SCALE)
        g_fps = clock.fps()
        img.draw_string(0, 0, "%.1ffps" % g_fps, color=(0, 60, 255),
                        scale=LCD_FONT_SCALE)
        if g_state == STATE_ACTION:
            if g_action_class is not None:
                state_txt = "ACT:%s" % g_action_class
            else:
                state_txt = "ACT:%s" % ACTION_NAMES.get(g_action_code, "?")
            state_col = (255, 0, 0)
        elif g_state == STATE_COOLDOWN:
            state_txt = "COOL"
            state_col = (255, 255, 0)
        elif g_light_hold:
            state_txt = "RED:STOP"
            state_col = (255, 0, 0)
        else:
            state_txt = "LINE"
            state_col = (0, 255, 0)
        img.draw_string(0, 18, state_txt, color=state_col, scale=LCD_FONT_SCALE)
        img.draw_string(0, 36, "size:%d" % g_follow_size, color=(255, 0, 255),
                        scale=LCD_FONT_SCALE)
        # 交通灯：框 + 灯色/状态
        if TRAFFIC_LIGHT_ENABLE:
            if g_light_rect is not None:
                img.draw_rectangle(g_light_rect, color=(0, 255, 255), thickness=2)
            if g_light_cls is None:
                light_txt = "L:-"
                light_col = (160, 160, 160)
            else:
                light_txt = "L:%s %.1f" % (g_light_cls, g_light_score)
                if g_light_cls == "RED":
                    light_col = (255, 60, 60)
                elif g_light_cls == "GREEN":
                    light_col = (0, 255, 0)
                else:
                    light_col = (255, 255, 0)
            img.draw_string(0, 54, light_txt, color=light_col,
                            scale=LCD_FONT_SCALE)
        if tpl_set.count() == 0:
            img.draw_string(0, 72, "NO TPL!", color=(255, 0, 0),
                            scale=LCD_FONT_SCALE)
        lcd.display(img)

        # 定期打印状态（避免每帧刷屏拖慢）
        if PRINT_DEBUG and g_frame - g_last_print >= 30:
            g_last_print = g_frame
            print("状态=%s fps=%.1f 巡线size=%d 发送帧=%d"
                  % (state_txt, g_fps, g_follow_size, g_send_ok))

    except Exception as e:
        # 识别/显示异常不影响串口链路（链路发送在 ① 里，独立）
        g_loop_errors += 1
        print("loop error: %s" % e)
        if g_loop_errors > MAX_LOOP_ERRORS:
            g_loop_errors = 0
            gc.collect()
