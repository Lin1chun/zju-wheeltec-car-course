# -*- coding: utf-8 -*-
"""7 段 LED 数字仪表读数 PC 原型（numpy + Pillow，不依赖 OpenCV）。

用途：老师实训【场景2 设备巡检机器人】里「数字压力表准确读数」占 45%。
参考图（photos/任务说明-场景2_数显压力表参考.png）是蓝色表面 + 红色 7 段
LED 数码管的圆形数字压力表；样例 A5 里 eTM-3010 电源的红色数码管
（"20.2 V / 0.0 A"）提供真实 7 段 LED 测试素材。

与 K210 板端 recognize_gauge_k210.py 的 digital_meter_*() 同构的算法：
  1. 红色 LED 掩膜：R 足够大且 R 明显大于 G/B（LED 是自发光红段，蓝表面对
     R 贡献很小）—— 灰度图里红 LED 会变暗，所以板端建议 RGB565 路线；
  2. 找显示面板：掩膜连通域按行聚类 → 每行一个「显示条」候选
     （宽高比 >= 1.2、高度 >= LED_MIN_HEIGHT、红像素密度在合理区间、
     周围一圈不能也是红的）—— 天然排除红色按钮/红色背景物；
  3. 估位数 N：N = round(显示条宽 / (DIGIT_CELL_RATIO * 显示条高))，
     DIGIT_CELL_RATIO 是 7 段数码管的「字宽/字高」几何常数（≈0.62）；
  4. 逐位解码：按 N 等分显示条得到每个数字位 cell，在 cell 内取 7 个
     “段窗口”（a 上 / b 右上 / c 右下 / d 下 / e 左下 / f 左上 / g 中），
     统计窗口内红掩膜覆盖率，>= SEG_LIT_THR 判该段点亮 → 7 bit 码 →
     查 7 段码表得数字；未知码视为解码失败；
  5. 小数点：每个 cell 右下角再取一个 DP 窗口，点亮则“该位后面有小数点”；
  6. 拼接：数字串 + 小数点位置 → 文本 "20.2" + float 20.2。

自检 / 生成测试素材：
  & <python> digital_meter_read.py            # 跑 A5 真实数码管 + 标注图
  & <python> digital_meter_read.py --verify   # 追加合成 0-9/随机数/增广准确率测试
  & <python> digital_meter_read.py --make-scenes  # 生成 sim 用的 QVGA 场景图
"""
import math
import os
import random
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # 任务目录
OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '输出')

# ============================ CONFIG（PC 原型阈值） ============================
LED_R_MIN = 110            # 红色 LED 的 R 通道下限（0-255）——用于“找显示条/连通域”
LED_R_DOM = 25             # R - max(G,B) 下限：越大越只认“红得明显”的像素
LED_MIN_PIXELS = 5         # 连通域最小像素数（去噪）
LED_MIN_HEIGHT = 8         # 显示条最小高度（像素）；太小无法分段
LED_MAX_HEIGHT_FRAC = 0.85 # 显示条最大高度 / 图像高（排除大到离谱的红色物体；
                           # 近景拍摄时数显可占画面高度一半以上，所以放宽）
LED_MIN_ASPECT = 0.12      # 显示条宽/高 下限（"1" 这种窄数字位只有 ~0.15 倍字高，
                           # 所以放得很宽；靠“面板暗 + 解码严格”兜底假读数）
LED_DENSITY_MIN = 0.05     # 红像素密度（红像素/显示条面积）下限：太稀是噪声
LED_DENSITY_MAX = 0.98     # 上限：接近 1.0 是“整块红”，不是 7 段数码管
                           # （贴近拍时 LED 光晕会把相邻段糊成一片，A5 的 "0.0"
                           #  密度就到 0.73，所以上限不能太严；靠外圈/面板/解码兜底）
# 段探测采样用更严的阈值：亮段核心 R 很高，而“空心/光晕”区域 R 只有 ~100，
# 用 LED_R_MIN 会把空心也算成亮段（A5 的 "0.0" 就会解成 "8.8"）。
SEG_R_MIN = 120            # 段探测采样：R 下限
SEG_RED_MIN = 45           # 段探测采样：R - max(G,B) 下限
LED_RING_RED_MAX = 0.42    # 显示条外扩一圈里红像素比例上限（排除红物体内部）
PANEL_DARK_FRAC_MIN = 0.50 # 面板背景暗像素比例下限（LED 数码管背景通常是黑面板）
PANEL_LUM_MAX = 115        # “暗”的亮度阈值（亮度 = (R+G+B)/3）
PANEL_PAD = 0.15           # 面板采样外扩（相对显示条高度）
DIGIT_CELL_RATIO = 0.62    # 7 段管 字宽/字高（用于估位数 N）
DIGIT_COUNT = 0            # 0=按宽高比自动估；>0 强制位数（实拍标定用）
DIGIT_MIN, DIGIT_MAX = 1, 5

# 7 个段的“探测点”（相对数字位 cell 的归一化坐标 u,v）。
# 不用整块窗口，而用每条段中心线上的若干点：真实 LED 拍照时亮段会有光晕
# （A5 实拍里 7 段被晕成粗条），窗口法会被粗条填满而误判，中心线采样更稳。
# u 位置：横段取 0.35~0.65（避开左右竖条），竖段取 0.08/0.16（左）与 0.82/0.88（右）；
# v 位置：a≈0.07、g≈0.50、d≈0.93、上方竖段≈0.25/0.33/0.41、下方≈0.59/0.67/0.75。
SEG_PROBES = {
    'a': [(0.35, 0.07), (0.50, 0.07), (0.65, 0.07)],
    'b': [(0.82, 0.25), (0.82, 0.33), (0.82, 0.41),
          (0.88, 0.25), (0.88, 0.33), (0.88, 0.41)],
    'c': [(0.82, 0.59), (0.82, 0.67), (0.82, 0.75),
          (0.88, 0.59), (0.88, 0.67), (0.88, 0.75)],
    # d 段（底横）只用左半：右半在“数字位+小数点”同一 bbox 时会采到小数点
    'd': [(0.30, 0.93), (0.38, 0.93), (0.46, 0.93)],
    # e/f：左竖段。u 取 0.06/0.11 为主（避开 g 段光晕），再补一个 u=0.17 的
    # 点（实拍里 "F" 字母的竖条约在 0.10~0.25 处，只有 0.06/0.11 会漏采）。
    'e': [(0.06, 0.59), (0.06, 0.67), (0.06, 0.75),
          (0.11, 0.59), (0.11, 0.67), (0.11, 0.75), (0.17, 0.67)],
    'f': [(0.06, 0.25), (0.06, 0.33), (0.06, 0.41),
          (0.11, 0.25), (0.11, 0.33), (0.11, 0.41), (0.17, 0.33)],
    'g': [(0.42, 0.50), (0.50, 0.50), (0.58, 0.50)],
}
# 小数点探测点：在数字位 cell 内部右下角（u<1.0，避免采到相邻数字的笔画），
# 真实 7 段模块的 DP 一般在“本数字位右下角、紧贴下边缘”（A5 eTM-3010 实测
# dp 位于前一位 cell 的 u≈0.80~0.98、v≈0.78~0.95）。
DP_PROBES = [(0.86, 0.93), (0.86, 1.00), (0.94, 0.93), (0.94, 1.00)]
DP_MODE_OVERRIDE = None    # 小数点位置的“已知格式”覆盖（None=自动探测）
                           #   None = 自动探测（通用，可能误判）
                           #   -1   = 该显示没有小数点（整数表）
                           #   k>=0 = 小数点在 digit[k] 之后（实拍标定时按表格式写死）
SEG_OK_FRAC = 0.50         # （旧二值判据，保留兼容）
DP_OK_FRAC = 0.50
# 红度分数（red = R - max(G,B)）归一化后判段：p = clip((red-FLOOR)/SCALE, 0, 1)。
# 用“分数”而不是二值掩膜，对“暗一档的显示行/相机曝光差”更稳：
# A5 实拍里空心/光晕 red≈60~110，亮段核心 red≈120~220。
SEG_RED_FLOOR = 40         # red 分数的 0 点
SEG_RED_SCALE = 110        # red 分数的满量程
SEG_SCORE_THR = 0.55       # 段点亮判据：该段探测点最大 p 值 >= 该值
                           # 取 0.55：A5 实拍里 "2" 的中间段因光晕偏低(≈0.59)，
                           # 而 "0" 的空心≈0.44；再高会把 "2" 判错。
DP_SCORE_THR = 0.55        # 小数点判据
BLANK_CODE = 0x00          # 全灭（空白位）
SEG_ORDER = ('a', 'b', 'c', 'd', 'e', 'f', 'g')

# 7 段码表：bit 顺序 a b c d e f g（a=1, b=2, c=4, d=8, e=16, f=32, g=64）
SEG_CODE = {
    '0': 0x3F, '1': 0x06, '2': 0x5B, '3': 0x4F, '4': 0x66,
    '5': 0x6D, '6': 0x7D, '7': 0x07, '8': 0x7F, '9': 0x6F,
    '-': 0x40, ' ': 0x00,
}
CODE_SEG = dict((v, k) for k, v in SEG_CODE.items())

# ---------------- eTM-3010 实拍标定版：黑显示窗 + 行 + 字符分组 ----------------
# 实物：eTOMMENS eTM-3010 直流电源（场景2 的数字仪表实物）。
# 黑色显示窗里 3 行红色 7 段 LED：
#   第 1 行 电压 V（4.48 / 20.2 …）  第 2 行 电流 A（2.92 / 0.0 …）
#   第 3 行 功率 W（OFF 或数字）
# 每行字符数不固定（V 行可能 2~3 位+小数点；A5 的 "0.0" 只有 2 位），
# 所以不能靠亮段 bbox 的间隙切位，必须：先找黑窗 → 窗内切行 → 行内按
# “字宽=0.62×字高”切字符（相邻字符粘连时按字宽等分）。
WINDOW_ENABLE = True          # True: 先找黑色显示窗再切行（实拍推荐；合成图同样适用）
WINDOW_LUM_MAX = 70           # 显示窗“暗”的亮度上限（0-255）
WINDOW_MIN_AREA_FRAC = 0.004  # 显示窗最小面积 / 图像面积
WINDOW_FILL_MIN = 0.45        # 显示窗暗像素填充率下限（窗内红 LED 会挖掉一部分）
WINDOW_ASPECT_MIN = 0.25      # 显示窗 宽/高 下限
WINDOW_ASPECT_MAX = 4.00      # 显示窗 宽/高 上限
WINDOW_RED_MIN_PX = 150       # 窗内红色像素下限（排除二维码黑块等无 LED 的暗块）
WINDOW_MAX = 3                # 最多尝试几个窗候选（按窗内红像素数降序）
ROW_GAP_MERGE_FRAC = 0.55     # 行分段合并：行间距 <= 该值*上一行高度 视为同一行
CHAR_GAP_MERGE_FRAC = 0.09    # （旧）行内字符 x 分组间隙阈值；K 先验法不用这个值
CHAR_COUNT_MAX = 4            # 一行最多几个字符（eTM-3010 每行 2~3 个，留余量）
CHAR_COUNT_KNOWN = 3          # eTM-3010 实测：V/A/W 每行固定 3 个字符（x.xx / xx.x / OFF）
                              # 0=按行宽自动估；>0=直接定（实测更稳，窄 '1' 不会数错）
CHAR_MIN_PIXELS = 0.04        # 字符 x run 最小宽度（相对字高）——过滤 1~2px 噪声 run
DP_RED_MIN = 95               # 小数点小 blob 的红度下限（LED 小数点通常比笔画像暗）
DP_BLOB_MAX_FRAC = 0.32       # 小数点 blob 的宽/高上限（相对字高）
DP_BLOB_MIN_PX = 3            # 小数点 blob 最小像素数（QVGA 下点只有 3~5px）
DP_SEARCH_LEFT = 0.55         # 小数点搜索窗：cell 右边缘往左 0.55*字宽
DP_SEARCH_RIGHT = 0.50        # 小数点搜索窗：cell 右边缘往右 0.50*字宽
DP_SEARCH_TOP = 0.55          # 小数点搜索窗：行底部 45% 区域（相对字高）
CHAR_W_RATIO = DIGIT_CELL_RATIO   # 字宽/字高（7 段几何，和 DIGIT_CELL_RATIO 一致）
CHAR_SPLIT_RATIO = 1.35       # 字符组宽度 > 该值*字宽 时按字宽等分（A5 光晕粘连用）
LETTER_DECODE = True          # True: 数字码解不出时用字母表（OFF 等）
LETTER_CODE = {0x71: 'F', 0x75: 'F', 0x55: 'F',   # 实拍里 F 的码会多/少竖段
               0x77: 'A', 0x79: 'E', 0x38: 'L', 0x5E: 'd',
               0x76: 'H', 0x73: 'P', 0x50: 'r', 0x54: 'n', 0x5C: 'o',
               0x39: 'C', 0x7C: 'b', 0x78: 't', 0x3E: 'U'}
LETTER_ROWS = ('W',)          # 允许字母解码的行（eTM-3010 的 W 行会显示 OFF）
# 段判定阈值随“字高（像素）”自适应：
#   近拍（字高>=60px）用 0.55；中等 0.50；远/低分辨率（<25px）放宽到 0.40，
#   否则 LED 笔画在缩略图里变细变暗，竖/横段探测点会漏判（eTM 4 张实拍缩到
#   QVGA 时字高只有 18~22px，就是这个原因）。
SEG_SCORE_THR_TABLE = ((60, 0.55), (45, 0.52), (30, 0.48), (22, 0.44), (0, 0.40))
# 低分辨率兜底：行字高 < UPSCALE_CHAR_H 时，把黑窗 ROI 放大 UPSCALE_FACTOR 倍
# 再解码（K210 上用 img.copy(roi, x_scale, y_scale) 同一套逻辑）。
UPSCALE_ENABLE = True
UPSCALE_CHAR_H = 30           # 行字高低于该值就放大窗口
UPSCALE_FACTOR = 2            # 放大倍数（1 次，够把 QVGA 的 ~20px 字高抬到 ~40px）
UPSCALE_MAX_W = 480           # 放大后 ROI 最大宽度（K210 内存/算力限制）
UPSCALE_MAX_H = 320           # 放大后 ROI 最大高度
LETTER_SUBST_ZERO = True      # 字母行里 "0" 与 "O" 同码：有字母时把 0 改成 O（0FF→OFF）
TARGET_ROWS = ('V', 'A', 'W') # 行号（从上到下）-> 名称；''=该行不读
READ_ROWS = ('V', 'A', 'W')   # 要解码/上报的行（老师现场指定只看某行时改这里）


# ============================ 基础工具 ============================
def load_rgb(path):
    return np.asarray(Image.open(path).convert('RGB'), dtype=np.uint8)


def led_mask(rgb, r_min=None, r_dom=None):
    """红色 LED 掩膜：R 足够大且明显红于 G/B。返回 bool ndarray (h,w)。"""
    r_min = LED_R_MIN if r_min is None else r_min
    r_dom = LED_R_DOM if r_dom is None else r_dom
    a = rgb.astype(np.int16)
    R = a[:, :, 0]
    G = a[:, :, 1]
    B = a[:, :, 2]
    mx = np.maximum(G, B)
    return (R >= r_min) & ((R - mx) >= r_dom)


def connected_blobs(mask, min_pixels=1):
    """按行游程 + 并查集做 4/8 邻域连通域，返回 blob 字典列表。"""
    h, w = mask.shape
    parent = []
    n_lab = 0
    labels_pts = []
    prev_runs = []

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    for y in range(h):
        row = mask[y]
        if not row.any():
            prev_runs = []
            continue
        xs = np.nonzero(row)[0]
        runs = []
        s = p = int(xs[0])
        for x in xs[1:].tolist():
            if x == p + 1:
                p = x
            else:
                runs.append((s, p))
                s = p = x
        runs.append((s, p))
        cur = []
        pi = 0
        for (a0, b0) in runs:
            lab = -1
            while pi < len(prev_runs) and prev_runs[pi][1] < a0 - 1:
                pi += 1
            k = pi
            while k < len(prev_runs) and prev_runs[k][0] <= b0 + 1:
                cand = prev_runs[k][2]
                if lab < 0:
                    lab = cand
                else:
                    union(lab, cand)
                k += 1
            if lab < 0:
                lab = n_lab
                parent.append(lab)
                labels_pts.append([])
                n_lab += 1
            cur.append((a0, b0, lab))
        prev_runs = cur
        for (a0, b0, lab) in cur:
            labels_pts[find(lab)].extend((y, x) for x in range(a0, b0 + 1))
    out = {}
    for i in range(n_lab):
        r = find(i)
        out.setdefault(r, []).extend(labels_pts[i])
    blobs = []
    for pts in out.values():
        if len(pts) < min_pixels:
            continue
        ys = [p[0] for p in pts]
        xs = [p[1] for p in pts]
        x0, x1 = min(xs), max(xs)
        y0, y1 = min(ys), max(ys)
        blobs.append({'x': x0, 'y': y0, 'w': x1 - x0 + 1, 'h': y1 - y0 + 1,
                      'cx': sum(xs) / len(xs), 'cy': sum(ys) / len(ys),
                      'pixels': len(pts)})
    return blobs


# ============================ 1. 显示条（显示面板）检测 ============================
def _group_rows(blobs, img_h, gap_frac_x=0.70, gap_frac_y=0.20):
    """把红段 blob 聚成「显示条」候选，返回 row 字典列表（不含解码）。

    7 段数码管里同一数字的笔画常常是分离的小 blob（顶部横条、右竖条…），
    不同数字的外接框高度/中心差别很大，所以不能用"中心 cy 接近"。这里用
    **二维包围盒距离聚类（x/y 阈值不同）**：
      - x 方向：数字之间可能有 0.2~0.7 倍字高的空隙（"3"/"5" 左边没有竖段，
        首笔从 ~27% 字宽处开始），阈值取 0.70*字高；
      - y 方向：同一显示条内几乎重叠，而上下两行显示条之间有 ~0.35 倍字高
        间距（A5 实测 31px/88px），阈值取 0.20*字高。
    """
    n = len(blobs)
    parent = list(range(n))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    for i in range(n):
        a = blobs[i]
        ax0, ax1 = a['x'], a['x'] + a['w']
        ay0, ay1 = a['y'], a['y'] + a['h']
        for j in range(i + 1, n):
            b = blobs[j]
            hmax = max(a['h'], b['h'])
            bx0, bx1 = b['x'], b['x'] + b['w']
            by0, by1 = b['y'], b['y'] + b['h']
            gx = max(ax0, bx0) - min(ax1, bx1)
            gy = max(ay0, by0) - min(ay1, by1)
            if gx <= gap_frac_x * hmax and gy <= gap_frac_y * hmax:
                union(i, j)
    groups = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(blobs[i])
    rows = []
    for g in groups.values():
        x0 = min(b['x'] for b in g)
        x1 = max(b['x'] + b['w'] for b in g)
        y0 = min(b['y'] for b in g)
        y1 = max(b['y'] + b['h'] for b in g)
        rows.append({'blobs': g, 'x': x0, 'y': y0, 'x1': x1, 'y1': y1,
                     'w': x1 - x0, 'h': y1 - y0, 'cy': (y0 + y1) / 2.0})
    # 过滤：尺寸/宽高比/红密度
    out = []
    for row in rows:
        if row['h'] < LED_MIN_HEIGHT:
            continue
        if row['h'] > LED_MAX_HEIGHT_FRAC * img_h:
            continue
        if row['w'] < row['h'] * LED_MIN_ASPECT:
            continue
        density = _row_pixels(row) / float(row['w'] * row['h'])
        aspect = row['w'] / float(max(1.0, row['h']))
        if density < LED_DENSITY_MIN:
            continue
        # 很窄的显示条（如只显示 "1"）笔画会占满 bbox，不套用密度的上限
        if aspect >= 0.40 and density > LED_DENSITY_MAX:
            continue
        row['density'] = density
        out.append(row)
    return out


def _row_pixels(row):
    return sum(b['pixels'] for b in row['blobs'])


def _ring_red_frac(mask, row, pad=0.18):
    h, w = mask.shape
    x0 = max(0, int(row['x'] - pad * row['h']))
    x1 = min(w, int(row['x1'] + pad * row['h']))
    y0 = max(0, int(row['y'] - pad * row['h']))
    y1 = min(h, int(row['y1'] + pad * row['h']))
    total = 0
    red = 0
    for yy in range(y0, y1):
        for xx in range(x0, x1):
            if row['x'] <= xx < row['x1'] and row['y'] <= yy < row['y1']:
                continue
            total += 1
            if mask[yy, xx]:
                red += 1
    return red / float(max(1, total))


def _panel_dark_frac(rgb, mask, row):
    """显示条外扩一圈里（排除红段本身）的暗像素比例。

    LED 7 段数码管一般装在黑色/深色面板上；红色按钮/金属接头等红物体周围
    是亮的塑料/金属，靠这一条把假“显示条”筛掉。
    """
    h, w = mask.shape
    lum = (rgb[:, :, 0].astype(np.float32) * 0.299 +
           rgb[:, :, 1].astype(np.float32) * 0.587 +
           rgb[:, :, 2].astype(np.float32) * 0.114)
    pad = PANEL_PAD * row['h']
    x0 = max(0, int(row['x'] - pad))
    x1 = min(w, int(row['x1'] + pad) + 1)
    y0 = max(0, int(row['y'] - pad))
    y1 = min(h, int(row['y1'] + pad) + 1)
    total = 0
    dark = 0
    for yy in range(y0, y1):
        for xx in range(x0, x1):
            if mask[yy, xx]:
                continue
            total += 1
            if lum[yy, xx] <= PANEL_LUM_MAX:
                dark += 1
    if total < 20:
        return 0.0
    return dark / float(total)


# ============================ 2. 7 段解码 ============================
def _win_cover(mask, x0, x1, y0, y1, xa, xb, ya, yb):
    """窗口（相对 cell 的归一化坐标）内红覆盖率（保留作调试/标注用）。"""
    h, w = mask.shape
    px0 = int(round(x0 + (x1 - x0) * xa))
    px1 = int(round(x0 + (x1 - x0) * xb))
    py0 = int(round(y0 + (y1 - y0) * ya))
    py1 = int(round(y0 + (y1 - y0) * yb))
    px0 = max(0, min(w - 1, px0))
    px1 = max(px0 + 1, min(w, px1))
    py0 = max(0, min(h - 1, py0))
    py1 = max(py0 + 1, min(h, py1))
    sub = mask[py0:py1, px0:px1]
    if sub.size == 0:
        return 0.0
    return float(sub.mean())


# 探测点邻域采样偏移：中心 + 上下左右各 1px（抗低分辨率/像素对齐误差；
# QVGA 下 LED 笔画只有 2~3px 宽，单点采样很容易采到笔画边缘）
PROBE_OFFSETS = ((0, 0),)   # 单点采样：实拍对比 6 种采样方案，单点最稳（邻域会把相邻段/光晕扫进来）


def _probe_red_max(red_map, cell_x0, cell_w, y0, cell_h, probes):
    """在一组归一化探测点上取 red 分数最大值（5 点邻域采样，缺测点忽略）。"""
    h, w = red_map.shape
    best = -999.0
    for (u, v) in probes:
        bx = int(round(cell_x0 + u * cell_w))
        by = int(round(y0 + v * cell_h))
        for (ox, oy) in PROBE_OFFSETS:
            x = bx + ox
            y = by + oy
            if 0 <= x < w and 0 <= y < h:
                vv = float(red_map[y, x])
                if vv > best:
                    best = vv
    return 0.0 if best < 0 else best


def _red_to_score(red):
    """red 分数 -> [0,1] 归一化分数。"""
    p = (red - SEG_RED_FLOOR) / float(SEG_RED_SCALE)
    if p < 0.0:
        return 0.0
    if p > 1.0:
        return 1.0
    return p


def decode_cell(mask, cx0, cx1, y0, y1, red_map=None, use_local_y=True,
                seg_score_thr=None, dp_score_thr=None):
    """解一位数字：中心线探测点采样红度分数（对 LED 光晕/粗段更稳）。

    mask 只用于定位该数字位的“局部 y 范围”（容忍相机斜拍导致的基线倾斜）；
    段是否点亮用 red_map（red = R - max(G,B)）的探测点最大分数判定，
    比二值掩膜更能区分“亮段核心”和“空心/光晕”。
    """
    seg_score_thr = SEG_SCORE_THR if seg_score_thr is None else seg_score_thr
    dp_score_thr = DP_SCORE_THR if dp_score_thr is None else dp_score_thr
    pm = mask if red_map is None else red_map
    h, w = mask.shape
    ix0 = max(0, int(math.floor(cx0)))
    ix1 = min(w, int(math.ceil(cx1)))
    if ix1 <= ix0:
        return ' ', False, {}, BLANK_CODE
    row_h = y1 - y0
    lo = max(0, int(y0 - 0.25 * row_h))
    hi = min(h, int(y1 + 0.25 * row_h) + 1)
    sub = mask[lo:hi, ix0:ix1]
    ys = np.nonzero(sub.any(axis=1))[0]
    if len(ys) == 0:
        return ' ', False, {}, BLANK_CODE
    ly0 = lo + int(ys[0])
    ly1 = lo + int(ys[-1]) + 1
    if use_local_y and (ly1 - ly0) >= 0.5 * row_h:
        y0, y1 = ly0, ly1
    cell_w = float(ix1 - ix0)
    cell_h = float(y1 - y0)
    # 窄数字位特判：7 段管里只有 "1" 的字形明显窄（宽 < 0.30 倍字高、高 > 0.5 倍字高），
    # 其余数字的笔画都会把字宽撑到 ~0.6 倍字高。
    sub2 = mask[lo:hi, ix0:ix1]
    cols = np.nonzero(sub2.any(axis=0))[0]
    if len(cols) > 0:
        glyph_w = int(cols[-1] - cols[0] + 1)
        glyph_h = int(ly1 - ly0)
        # "1" 判定：实拍里 '1' 的竖条较宽（eTM-3010 实测宽≈0.31 倍字高），
        # 而且相机斜拍会再放宽 ~0.05，所以用 0.45 倍字高上限（其它数字 ≥0.5）。
        if glyph_w < 0.45 * glyph_h and glyph_h > 0.5 * row_h and row_h > 0:
            return '1', False, dict((n, 0.0) for n in SEG_ORDER), SEG_CODE['1']
    # 水平归一化收缩到“亮像素实际范围”：实拍/缩略图里字符 bbox 可能带 1~3px
    # 暗光晕 padding，直接用 bbox 宽度归一化会让右竖段(b/c)的探测点落到光晕上
    # （QVGA 字高仅 ~20px 时右竖段会偏左 0.1~0.2 字宽，实测 c 段分数掉到 0.2）。
    if len(cols) > 0:
        bx0 = ix0 + int(cols[0])
        bx1 = ix0 + int(cols[-1]) + 1
        if (bx1 - bx0) >= 0.5 * (ix1 - ix0) and bx1 > bx0:
            ix0, ix1 = bx0, bx1
            cell_w = float(ix1 - ix0)
    covers = {}
    code = 0
    for i, name in enumerate(SEG_ORDER):
        red = _probe_red_max(pm, ix0, cell_w, y0, cell_h, SEG_PROBES[name])
        score = _red_to_score(red)
        covers[name] = score
        if score >= seg_score_thr:
            code |= (1 << i)
    digit = CODE_SEG.get(code)
    dp_red = _probe_red_max(pm, ix0, cell_w, y0, cell_h, DP_PROBES)
    dp = _red_to_score(dp_red) >= dp_score_thr
    return digit, dp, covers, code


def _decode_with_digits(mask, row, digit_count, red_map=None,
                        seg_score_thr=None, dp_score_thr=None, anchor='equal'):
    """按给定位数解码一条显示；失败返回 None。

    anchor='equal'：把显示条 bbox 等分成 N 个数字位（普通情况；
                    贴近拍/光晕让相邻数字粘连时也只有这个可用）；
    anchor='right'：从 bbox 右边缘按 0.62 字宽 + 0.16 间隙的节距往左排数字位。
                    用于"首位是 1/3/7 等没有左边笔画的数字"导致 bbox 左边缘
                    比真实网格偏右的情况（如 '170'、'1.8'）。
    """
    h = float(row['h'])
    x0, x1 = row['x'], row['x1']
    y0, y1 = row['y'], row['y1']
    # 先做 x 投影 run：7 段数码管的每个数字位在 x 方向是一段连通的亮区，
    # 数字之间有暗缝；小数点是很窄的 run。若“宽 run 数 == 位数”，直接用
    # run 的位置锚定 cell（比等分 bbox 更准：像 "7"/"3" 首笔内缩时也不会偏）。
    sub_row = mask[y0:y1, x0:x1]
    col_any = sub_row.any(axis=0)
    runs = []
    inr = False
    st = 0
    for i in range(len(col_any)):
        if col_any[i] and not inr:
            st = i
            inr = True
        elif (not col_any[i]) and inr:
            runs.append((x0 + st, x0 + i))
            inr = False
    if inr:
        runs.append((x0 + st, x0 + len(col_any)))
    wide = [r for r in runs if (r[1] - r[0]) >= 0.12 * h]
    narrow = [r for r in runs if (r[1] - r[0]) < 0.12 * h]
    dp_from_runs = [False] * digit_count
    use_runs = (len(wide) == digit_count)
    if use_runs:
        # 数字位 cell：以两个 run 之间的缝隙中点做分界
        cells_x = []
        for k in range(digit_count):
            rx0, rx1 = wide[k]
            if k > 0:
                cx0 = (wide[k - 1][1] + rx0) / 2.0
            else:
                cx0 = rx0 - 0.08 * h
            if k < digit_count - 1:
                cx1 = (rx1 + wide[k + 1][0]) / 2.0
            else:
                cx1 = rx1 + 0.08 * h
            cells_x.append((cx0, cx1))
        # 窄 run 落在两个数字位之间 -> 小数点
        for (nx0, nx1) in narrow:
            for k in range(digit_count - 1):
                if cells_x[k][1] - 0.02 * h <= (nx0 + nx1) / 2.0 <= cells_x[k + 1][0] + 0.02 * h:
                    dp_from_runs[k] = True
    else:
        if anchor == 'right':
            cw = DIGIT_CELL_RATIO * h
            pitch = cw * 1.16
            cells_x = []
            for k in range(digit_count):
                rx1 = x1 - (digit_count - 1 - k) * pitch
                cells_x.append((rx1 - cw, rx1))
        else:
            cell_w = (x1 - x0) / float(digit_count)
            cells_x = [(x0 + k * cell_w, x0 + (k + 1) * cell_w)
                       for k in range(digit_count)]
    digits = []
    dp_after = []
    cells = []
    covers_all = []
    for k in range(digit_count):
        cx0, cx1 = cells_x[k]
        d, dp, cov, code = decode_cell(mask, cx0, cx1, y0, y1,
                                       red_map=red_map,
                                       seg_score_thr=seg_score_thr,
                                       dp_score_thr=dp_score_thr)
        if use_runs:
            dp = dp_from_runs[k]
        if DP_MODE_OVERRIDE is not None:
            dp = (k == DP_MODE_OVERRIDE)
        digits.append(d)
        dp_after.append(bool(dp))
        cells.append((cx0, cx1))
        covers_all.append(cov)
        if d is None:
            return None      # 任一数字位解码失败 -> 本假设作废
    non_blank = [d for d in digits if d != ' ']
    if digit_count > 1 and len(non_blank) < max(2, int(0.5 * digit_count + 0.5)):
        return None
    text = ''
    for k, d in enumerate(digits):
        text += d
        if dp_after[k] and k < digit_count - 1:
            text += '.'
    text = text.strip()
    if not text:
        return None
    try:
        value = float(text)
    except ValueError:
        return None
    return {
        'text': text,
        'value': value,
        'digits': ''.join(digits),
        'dp_after': dp_after,
        'digit_count': digit_count,
        'bbox': (int(x0), int(y0), int(x1 - x0), int(y1 - y0)),
        'cells': cells,
        'seg_covers': covers_all,
        'y_range': (y0, y1),
    }


def estimate_digit_count(mask, row):
    """位数先验：显示条宽度 / (字宽高比 * 字高)。

    7 段管单字宽约 0.62 倍字高。遇到 "1"/"7" 这种窄数字时 bbox 会偏窄，
    先验可能低估 1 位，decode_display 会用多假设重试兜底（见下）。
    """
    h = float(row['h'])
    n = int(round(row['w'] / (DIGIT_CELL_RATIO * h)))
    return max(DIGIT_MIN, min(DIGIT_MAX, n))


def decode_display(mask, row, digit_count=None, red_map=None,
                   seg_score_thr=None, dp_score_thr=None):
    """解一个显示条：返回 dict(text, value, digits, dp_after, cells, ...) 或 None。

    CONFIG DIGIT_COUNT=0 时按宽高比估计位数；如果该假设下有位解码失败，
    再依次试 N±1、N+2（窄数字 "1"/"7" 会让 bbox 偏窄、先验低估位数）。
    """
    if digit_count is None:
        digit_count = DIGIT_COUNT
    if digit_count and digit_count > 0:
        trials = [(digit_count, 'equal'), (digit_count, 'right')]
    else:
        base = estimate_digit_count(mask, row)
        trials = [(base, 'equal'), (base, 'right'),
                  (base + 1, 'equal'), (base + 1, 'right'),
                  (base - 1, 'equal'), (base + 2, 'equal')]
    for (n, anchor) in trials:
        if n < DIGIT_MIN or n > DIGIT_MAX:
            continue
        cand = _decode_with_digits(mask, row, n, red_map=red_map,
                                   seg_score_thr=seg_score_thr,
                                   dp_score_thr=dp_score_thr,
                                   anchor=anchor)
        if cand is not None:
            return cand
    return None



# ============================ 2.5 eTM-3010 实拍标定版（黑窗 → 行 → 字符） ============================
def _lum_map(rgb):
    """RGB -> 亮度图（0-255，整数运算，避免浮点）。"""
    a = rgb.astype(np.int32)
    return (a[:, :, 0] * 299 + a[:, :, 1] * 587 + a[:, :, 2] * 114) // 1000


def _merge_1d_runs(runs, max_gap):
    """合并一维区间（[x0,x1) 列表），相邻间隔 <= max_gap 的并成一段。"""
    out = []
    for (a, b) in runs:
        if out and a - out[-1][1] <= max_gap:
            if b > out[-1][1]:
                out[-1][1] = b
        else:
            out.append([a, b])
    return out


def _mask_runs(prof):
    """一维投影 profile（>0 表示有像素）-> [x0,x1) 连续段列表。"""
    runs = []
    n = len(prof)
    i = 0
    while i < n:
        if prof[i] > 0:
            a = i
            while i < n and prof[i] > 0:
                i += 1
            runs.append([a, i])
        else:
            i += 1
    return runs


def find_display_windows(rgb, red_mask, max_windows=None):
    """找黑色显示窗：大暗矩形，且窗内有红色 LED（排除二维码黑块/阴影）。

    返回 [{'x','y','w','h','x1','y1','red'}, ...]，按窗内红像素数降序。
    """
    if not WINDOW_ENABLE:
        return []
    img_h, img_w = rgb.shape[:2]
    lum = _lum_map(rgb)
    dark = lum < WINDOW_LUM_MAX
    blobs = connected_blobs(dark, min_pixels=max(200, int(0.002 * img_w * img_h)))
    wins = []
    for b in blobs:
        w = b['w']
        h = b['h']
        if w <= 3 or h <= 3:
            continue
        area = w * h
        if area < WINDOW_MIN_AREA_FRAC * img_w * img_h:
            continue
        asp = w / float(h)
        if asp < WINDOW_ASPECT_MIN or asp > WINDOW_ASPECT_MAX:
            continue
        if b['pixels'] < WINDOW_FILL_MIN * area:
            continue
        sub_red = red_mask[b['y']:b['y'] + h, b['x']:b['x'] + w]
        red_cnt = int(sub_red.sum())
        if red_cnt < WINDOW_RED_MIN_PX:
            continue
        wins.append({'x': b['x'], 'y': b['y'], 'w': w, 'h': h,
                     'x1': b['x'] + w, 'y1': b['y'] + h, 'red': red_cnt})
    wins.sort(key=lambda d: -d['red'])
    if max_windows:
        wins = wins[:max_windows]
    return wins


def _row_bands_in_window(red_mask, win):
    """窗内按 y 投影切行，返回 [{'y','y1','h'}, ...]。"""
    x0, y0 = win['x'], win['y']
    x1, y1 = win['x1'], win['y1']
    sub = red_mask[y0:y1, x0:x1]
    if sub.size == 0:
        return []
    prof = sub.sum(axis=1)
    bands = _merge_1d_runs(_mask_runs(prof), 0)
    # 先按“行内 y 有缝”分小段，再按行间距合并（行间缝比行内缝大）
    merged = []
    for (a, b) in bands:
        a += y0
        b += y0
        if merged:
            prev_h = merged[-1][1] - merged[-1][0]
            if a - merged[-1][1] <= ROW_GAP_MERGE_FRAC * prev_h:
                merged[-1][1] = b
                continue
        merged.append([a, b])
    rows = []
    for (a, b) in merged:
        h = b - a
        if h < LED_MIN_HEIGHT:
            continue
        band = red_mask[a:b, x0:x1]
        cols = np.nonzero(band.any(axis=0))[0]
        if len(cols) == 0:
            continue
        rows.append({'y': a, 'y1': b, 'h': h,
                     'x': x0 + int(cols[0]), 'x1': x0 + int(cols[-1]) + 1,
                     'win_x0': x0, 'win_x1': x1})
    return rows


def _row_char_groups(red_mask, row):
    """行内切字符：用“位数先验 K”做最小间隙合并，再按字宽等分粘连组。

    拍照实测（eTM-3010，2026-11-30）：一行只有 2~3 个字符，字符间 x 间隙
    8~20px，而同一字符内部（7 段笔画之间）在 x 投影上也会有 1~10px 小缝，
    所以纯阈值合并不可靠。这里：
      1) 先按“行宽/字宽”先验估字符数 K = round((extent/char_w + gap_ratio) / (1+gap_ratio))；
      2) 原始 x run 里丢掉 1~2px 噪声 run；
      3) run 数 > K 时，反复合并“间隙最小”的两个 run，直到 run 数 == K；
      4) run 数 < K 时（相邻字符被 LED 光晕粘成一片），宽度 > CHAR_SPLIT_RATIO*字宽
         的组按字宽等分成若干字符。
    返回 (chars, dp_cands, char_w_est)；dp_cands 恒为空（小数点改由小 blob 检测）。
    """
    x0, x1 = row['x'], row['x1']
    y0, y1 = row['y'], row['y1']
    sub = red_mask[y0:y1, x0:x1]
    if sub.size == 0:
        return [], [], 0.0
    char_h = float(row['h'])
    char_w_est = CHAR_W_RATIO * char_h
    if char_w_est <= 2:
        return [], [], 0.0
    # 1) 位数先验：eTM-3010 每行固定 3 字符（CHAR_COUNT_KNOWN）；未知时按行宽估
    if CHAR_COUNT_KNOWN > 0:
        k_est = CHAR_COUNT_KNOWN
    else:
        extent = x1 - x0
        k_est = int(round((extent / char_w_est + 0.16) / 1.16))
        if k_est < 1:
            k_est = 1
        if k_est > CHAR_COUNT_MAX:
            k_est = CHAR_COUNT_MAX
    # 2) 原始 run（去掉 1~2px 噪声）
    prof = sub.sum(axis=0)
    runs = _mask_runs(prof)
    min_w = max(2.0, CHAR_MIN_PIXELS * char_h)
    runs = [(a, b) for (a, b) in runs if (b - a) >= min_w]
    if not runs:
        return [], [], char_w_est
    # 3) run 数 > K：合并最小间隙（反复找最小间隔）
    while len(runs) > k_est:
        best_i = -1
        best_gap = None
        for i in range(len(runs) - 1):
            gap = runs[i + 1][0] - runs[i][1]
            if best_gap is None or gap < best_gap:
                best_gap = gap
                best_i = i
        if best_i < 0:
            break
        runs[best_i] = (runs[best_i][0], runs[best_i + 1][1])
        del runs[best_i + 1]
    # 4) 切成字符；粘连组按字宽等分
    chars = []
    for (a, b) in runs:
        a += x0
        b += x0
        gw = b - a
        nsplit = 1
        if gw > CHAR_SPLIT_RATIO * char_w_est:
            nsplit = int(round(gw / char_w_est))
        if nsplit < 1:
            nsplit = 1
        if nsplit > 3:
            nsplit = 3
        step = gw / float(nsplit)
        for kk in range(nsplit):
            sx0 = int(round(a + kk * step))
            sx1 = int(round(a + (kk + 1) * step))
            if sx1 <= sx0:
                continue
            sband = red_mask[y0:y1, sx0:sx1]
            ys = np.nonzero(sband.any(axis=1))[0]
            if len(ys) == 0:
                continue
            chars.append({'x': sx0, 'x1': sx1,
                          'y': y0 + int(ys[0]),
                          'y1': y0 + int(ys[-1]) + 1})
    return chars, [], char_w_est


def _char_y_range(red_mask, row, x0, x1):
    """给一个字符 cell 估 y 范围（返回 (y0,y1)）。

    - 完整 7 段字符：用该 cell 内的红像素 y 范围（容忍斜拍/各行基线不同）；
    - 字母（F/O 等）或局部字符：红像素 y 范围明显小于整行高，改用行 y 范围
      （否则 v 归一化会压缩，f/a 段探测点偏）。
    """
    ry0, ry1 = row['y'], row['y1']
    row_h = float(ry1 - ry0)
    sub = red_mask[ry0:ry1, max(0, x0):x1]
    if sub.size == 0:
        return ry0, ry1
    ys = np.nonzero(sub.any(axis=1))[0]
    if len(ys) == 0:
        return ry0, ry1
    gy0 = ry0 + int(ys[0])
    gy1 = ry0 + int(ys[-1]) + 1
    if (gy1 - gy0) < 0.80 * row_h:
        return ry0, ry1
    # 7 段字符是“基线对齐”的：用字符自己的底边 + 整行高，而不是字符顶部。
    # 否则像 '4'（没有 a 段、顶部从 f 段开始）这种字符的局部 y 会下移，
    # g/d 段探测点整体偏移（合成/实拍都会把 '4' 解成缺 g 的坏码）。
    y1 = gy1
    y0 = y1 - int(round(row_h))
    if y0 < 0:
        y0 = 0
    if y1 - y0 < 0.6 * row_h:
        return ry0, ry1
    return y0, y1


def _reading_plausible(text, row_name):
    """读数是否符合 eTM-3010 的显示约定（量程 + 小数位）。

    eTM-3010：V 量程 0~32V、A 量程 0~10A；显示恒为 3 个数字位，
    数值 <10 显示 x.xx（2 位小数）、>=10 显示 xx.x（1 位小数）。
    这里只做“量程 + 前导零”的软约束，小数位数由“小数点在第几位后”本身决定。
    """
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
    # 前导零：除 "0.xx" 外，整数部分不应以 0 开头（"01.9" 是错的）
    if '.' in text:
        ip = text.split('.')[0]
        if len(ip) > 1 and ip[0] == '0':
            return False
    return True


def _dp_pixel_evidence(red_map, row, chars, char_w_est):
    """给每个“小数点可能位置 k（第 k 位后）”算像素证据（0~1）。

    实拍标定（4 张 eTM-3010）：小数点是一个约 0.2 字宽 x 0.18 字高的小亮点，
    亮段笔画的“底部”会被行底部条带截断（blob 贴条带顶部），而小数点完整落在
    条带内。因此判据：
      1) 行底部条带（0.68h~1.0h）内取连通块；
      2) 块宽 0.06~0.55 字宽、块高 0.06~0.35 行高、填充率 >= 0.45；
      3) 块**不贴条带顶边**（贴顶边说明是竖笔画被截断，不是小数点）；
      4) 证据 = 最大块面积 / 一个点应有的面积。
    """
    row_h = float(row['y1'] - row['y'])
    img_h, img_w = red_map.shape
    ya = int(round(row['y'] + 0.68 * row_h))
    ev = []
    dmask = red_map >= DP_RED_MIN
    expected = max(4.0, (0.20 * char_w_est) * (0.18 * row_h))
    for k in range(len(chars) - 1):
        xa = int(round(chars[k]['x1'] - DP_SEARCH_LEFT * char_w_est))
        xb = int(round(chars[k]['x1'] + DP_SEARCH_RIGHT * char_w_est))
        xa = max(0, min(img_w - 1, xa))
        xb = max(xa + 1, min(img_w, xb))
        ya2 = max(0, min(img_h - 2, ya))
        yb2 = max(ya2 + 2, min(img_h, row['y1']))
        sub = dmask[ya2:yb2, xa:xb]
        if sub.size == 0 or not sub.any():
            ev.append(0.0)
            continue
        best = 0.0
        for b in connected_blobs(sub, min_pixels=DP_BLOB_MIN_PX):
            bw = b['w']
            bh = b['h']
            if bw < 0.06 * char_w_est or bw > 0.44 * char_w_est:
                continue
            if bh < 0.06 * row_h or bh > 0.32 * row_h:
                continue
            # 小数点近似方形；底横段(d)被条带截断后是“扁条”，用长宽比排除
            asp = bw / float(max(1, bh))
            if asp < 0.55 or asp > 1.90:
                continue
            if b['y'] <= 2:          # 贴条带顶边 -> 竖笔画延伸
                continue
            fill = b['pixels'] / float(bw * bh)
            if fill < 0.45:
                continue
            area = float(bw * bh)
            if area > best:
                best = area
        ev.append(min(1.0, best / expected))
    return ev


def _dp_gap_evidence(chars, char_w_est):
    """小数点会在字符之间多占一点空间：间隙越大越像“这一位后带小数点”。"""
    ev = []
    for k in range(len(chars) - 1):
        gap = (chars[k + 1]['x'] - chars[k]['x1']) / max(1.0, char_w_est)
        v = (gap - 0.18) / 0.45
        if v < 0.0:
            v = 0.0
        if v > 1.0:
            v = 1.0
        ev.append(v)
    return ev


def _choose_dp(red_map, row, chars, char_w_est, digits, row_name):
    """选小数点位置：像素证据 + 间隙证据 + 量程合理性 打分。

    返回 (dp_after, text, value)。数字压力表的格式是“3 位自动小数”，
    所以只需在 K-1 个位置里选一个；全部假设都不合理时取分数最高者。
    """
    k = len(digits)
    if k <= 1:
        text = ''.join(digits)
        v = None
        try:
            v = float(text)
        except ValueError:
            pass
        return [False], text, v
    pix = _dp_pixel_evidence(red_map, row, chars, char_w_est)
    gap = _dp_gap_evidence(chars, char_w_est)
    max_ev = 0.0
    for v in pix:
        if v > max_ev:
            max_ev = v
    for v in gap:
        if v > max_ev:
            max_ev = v
    best = None
    # 假设：有小数点（在第 idx 位后）
    for idx in range(k - 1):
        text = ''
        for j in range(k):
            text += digits[j]
            if j == idx:
                text += '.'
        plausible = _reading_plausible(text, row_name)
        score = 2.0 * pix[idx] + 1.5 * gap[idx] + (3.0 if plausible else 0.0)
        if best is None or score > best[0]:
            best = (score, idx, text, plausible)
    # 假设：没有小数点（整数表；eTM V/A 行不会选到，因为量程/格式检查会否掉）
    text_nodp = ''.join(digits)
    plausible_nodp = _reading_plausible(text_nodp, row_name)
    score_nodp = (3.0 if plausible_nodp else 0.0) + 0.5 * (1.0 - max_ev)
    if best is None or score_nodp > best[0]:
        best = (score_nodp, -1, text_nodp, plausible_nodp)
    _score, idx, text, plausible = best
    dp_after = [False] * k
    if idx >= 0:
        dp_after[idx] = True
    value = None
    if plausible:
        try:
            value = float(text)
        except ValueError:
            value = None
    else:
        # 全部假设都超出量程时仍然给文本（便于现场调参看），value 置 None
        value = None
    return dp_after, text, value


def _decode_char_letter(code, row_name=''):
    """7 段码 -> 字母（只对 LETTER_ROWS 里的行启用，避免 V/A 行误判成字母）。"""
    if not LETTER_DECODE:
        return None
    if row_name and row_name not in LETTER_ROWS:
        return None
    return LETTER_CODE.get(code)


def _normalize_letter_text(text):
    """字母读数归一化：eTM-3010 W 行状态 "OFF" 的稳健输出。"""
    if not text:
        return text
    t = text.upper()
    # F 在 7 段上比 P 少 b/c 两条竖段，光晕/角度会把 F 解成 P；
    # 只要“主体是 O + 两个 F/P 类字母”，就归一到 OFF。
    if len(t) >= 2 and t[0] in ('O', '0'):
        tail = t[1:].replace('P', 'F')
        if tail and all(c in ('F', 'O', 'E') for c in tail):
            return 'O' + tail
    return t


def _decode_window_rows(red_mask, red_map, win, read_rows, origin=(0, 0)):
    """在一个显示窗内切行/切字/解码，返回结果列表（坐标为窗内绝对坐标）。

    origin=(ox, oy) 是窗口左上角在“当前图像”里的坐标（放大兜底时为 (0,0)，
    正常时为窗的 (x,y)）。
    """
    ox, oy = origin
    rows = _row_bands_in_window(red_mask, win)
    if not rows:
        return []
    results = []
    for ri, row in enumerate(rows):
        if ri >= len(TARGET_ROWS):
            break
        row_name = TARGET_ROWS[ri]
        if row_name == '' or row_name not in read_rows:
            continue
        chars, _dp_cands, char_w_est = _row_char_groups(red_mask, row)
        if not chars:
            continue
        seg_thr = SEG_SCORE_THR
        row_h = float(row['h'])
        for (min_h, thr) in SEG_SCORE_THR_TABLE:
            if row_h >= min_h:
                seg_thr = thr
                break
        cells = []
        digits = []
        codes = []
        covers = []
        failed = False
        n_letter = 0
        for ci, ch in enumerate(chars):
            cy0, cy1 = _char_y_range(red_mask, row, ch['x'], ch['x1'])
            d, _dp_unused, cov, code = decode_cell(
                red_mask, ch['x'], ch['x1'], cy0, cy1,
                red_map=red_map, use_local_y=False,
                seg_score_thr=seg_thr,
                dp_score_thr=DP_SCORE_THR)
            if d is None or d == ' ':
                letter = _decode_char_letter(code, row_name)
                if letter is None:
                    failed = True
                    break
                d = letter
                n_letter += 1
            cells.append((float(ch['x']), float(ch['x1'])))
            digits.append(d)
            codes.append(code)
            covers.append(cov)
        if failed or not digits:
            continue
        if n_letter > 0:
            dp_after = [False] * len(digits)
            text = ''.join(digits)
            if LETTER_SUBST_ZERO:
                text = text.replace('0', 'O')
            text = _normalize_letter_text(text)
            value = None
        else:
            dp_after, text, value = _choose_dp(
                red_map, row, chars, char_w_est, digits, row_name)
        text = text.strip()
        if not text or len(text) > 6:
            continue
        results.append({
            'row_name': row_name,
            'text': text,
            'value': value,
            'digits': ''.join(digits),
            'codes': codes,
            'dp_after': dp_after,
            'cells': [(c[0] + ox, c[1] + ox) for c in cells],
            'seg_covers': covers,
            'char_h': row['h'],
            'bbox': (int(row['x'] + ox), int(row['y'] + oy),
                     int(row['x1'] - row['x']), int(row['y1'] - row['y'])),
            'y_range': (row['y'] + oy, row['y1'] + oy),
            'window': (int(win['x'] + ox), int(win['y'] + oy),
                       int(win['w']), int(win['h'])),
            'letters': n_letter > 0,
        })
    results.sort(key=lambda d: d['bbox'][1])
    return results


def _upscale_window(rgb, win, factor):
    """把显示窗 ROI 放大 factor 倍（返回裁剪后的 RGB ndarray，窗内坐标原点 0,0）。"""
    if factor <= 1 or not UPSCALE_ENABLE:
        return None
    img_h, img_w = rgb.shape[:2]
    x0 = max(0, int(win['x']))
    y0 = max(0, int(win['y']))
    x1 = min(img_w, int(win['x1']))
    y1 = min(img_h, int(win['y1']))
    if x1 - x0 < 8 or y1 - y0 < 8:
        return None
    uw = (x1 - x0) * factor
    uh = (y1 - y0) * factor
    if uw > UPSCALE_MAX_W or uh > UPSCALE_MAX_H:
        return None
    crop = Image.fromarray(rgb[y0:y1, x0:x1])
    crop = crop.resize((uw, uh), Image.BILINEAR)
    return np.asarray(crop, dtype=np.uint8), (x0, y0)


def decode_rows_v2(rgb, red_mask=None, red_map=None, read_rows=None):
    """eTM-3010 实拍版：黑窗 → 行 → 字符 → 7 段解码（低分辨率自动放大窗口）。

    返回 [{'row_name','text','value','bbox','cells','seg_covers','digits',
           'dp_after','codes','letters','char_h','window'}, ...]
    """
    if red_mask is None:
        red_mask = led_mask(rgb)
    if red_map is None:
        arr = rgb.astype(np.int32)
        red_map = (arr[:, :, 0] - np.maximum(arr[:, :, 1], arr[:, :, 2])).astype(np.float32)
    if read_rows is None:
        read_rows = READ_ROWS
    wins = find_display_windows(rgb, red_mask, max_windows=WINDOW_MAX)
    for win in wins:
        res = _decode_window_rows(red_mask, red_map, win, read_rows,
                                  origin=(0, 0))  # row 坐标已是绝对坐标，不要再加窗原点
        rows = _row_bands_in_window(red_mask, win)
        max_h = 0
        for r in rows:
            if r['h'] > max_h:
                max_h = r['h']
        # 结果不全（行数不够）或窗内字太小 → 放大窗口再解一次，取行数更多的
        need_up = (max_h and max_h < UPSCALE_CHAR_H) or \
                  (len(res) < min(len(read_rows), len(rows)))
        if need_up:
            up = _upscale_window(rgb, win, UPSCALE_FACTOR)
            if up is not None:
                up_rgb, (ox, oy) = up
                up_red = led_mask(up_rgb)
                arr2 = up_rgb.astype(np.int32)
                up_red_map = (arr2[:, :, 0] - np.maximum(arr2[:, :, 1],
                                                         arr2[:, :, 2])).astype(np.float32)
                up_h, up_w = up_rgb.shape[:2]
                win2 = {'x': 0, 'y': 0, 'w': up_w, 'h': up_h,
                        'x1': up_w, 'y1': up_h, 'red': 0}
                res2 = _decode_window_rows(up_red, up_red_map, win2, read_rows,
                                           origin=(0, 0))
                if res2 and len(res2) >= len(res):
                    # 坐标缩回原图
                    for r in res2:
                        bx, by, bw, bh = r['bbox']
                        r['bbox'] = (int(round(bx / float(UPSCALE_FACTOR))) + ox,
                                     int(round(by / float(UPSCALE_FACTOR))) + oy,
                                     int(round(bw / float(UPSCALE_FACTOR))),
                                     int(round(bh / float(UPSCALE_FACTOR))))
                        r['cells'] = [(x / float(UPSCALE_FACTOR) + ox,
                                       y / float(UPSCALE_FACTOR) + oy) for (x, y) in r['cells']]
                        r['char_h'] = r['char_h'] / float(UPSCALE_FACTOR)
                        r['window'] = (int(win['x']), int(win['y']),
                                       int(win['w']), int(win['h']))
                        r['upscaled'] = UPSCALE_FACTOR
                    return res2
        if res:
            return res
    return []


def read_digital_meters_legacy(rgb, digit_count=None, roi=None, mask=None):
    """旧算法：全图红段连通域 → 按 bbox 间隙聚类成显示条 → 等分/右对齐切位。

    实拍数字表（eTM-3010）已改用 decode_rows_v2（黑窗 + 行 + 字符组）；
    本函数保留给合成图/无黑窗场景兜底，也被 decode_rows_v2 失败时回退调用。
    """
    if mask is None:
        mask = led_mask(rgb)
    # 段判定用“红度分数”图（red = R - max(G,B)），见 SEG_SCORE_THR 注释
    arr = rgb.astype(np.int32)
    red_map = (arr[:, :, 0] - np.maximum(arr[:, :, 1], arr[:, :, 2])).astype(np.float32)
    m = mask
    if roi is not None:
        x, y, w, h = [int(v) for v in roi]
        m = np.zeros_like(mask)
        m[y:y + h, x:x + w] = mask[y:y + h, x:x + w]
        m = m
    img_h = m.shape[0]
    blobs = connected_blobs(m, min_pixels=LED_MIN_PIXELS)
    rows = _group_rows(blobs, img_h)
    results = []
    for row in rows:
        cand = decode_display(m, row, digit_count=digit_count, red_map=red_map)
        if cand is None:
            continue
        if _ring_red_frac(m, row) > LED_RING_RED_MAX:
            continue
        if _panel_dark_frac(rgb, m, row) < PANEL_DARK_FRAC_MIN:
            continue
        results.append(cand)
    results.sort(key=lambda d: d['bbox'][1])
    return results


def read_digital_meters(rgb, digit_count=None, roi=None, mask=None, read_rows=None):
    """输入 RGB ndarray，返回数码管读数列表（按从上到下排序）。

    eTM-3010 实拍标定版：先走 decode_rows_v2（黑显示窗 → 行 → 字符组），
    失败再回退旧算法 read_digital_meters_legacy（合成图/无黑窗时）。

    返回 [{'row_name','text','value','bbox','cells','seg_covers',...}, ...]
    row_name 来自 TARGET_ROWS：'V' 电压 / 'A' 电流 / 'W' 功率(OFF)
    """
    if mask is None:
        mask = led_mask(rgb)
    if WINDOW_ENABLE:
        try:
            res = decode_rows_v2(rgb, red_mask=mask, read_rows=read_rows)
        except Exception as e:
            print('decode_rows_v2 error:', e)
            res = []
        if res:
            return res
    return read_digital_meters_legacy(rgb, digit_count=digit_count, roi=roi, mask=mask)


# ============================ 4. 标注 ============================
def annotate(rgb, results, extra_text=''):
    """画显示条框、数字位分隔、探测点（调参用）与读数文字。"""
    im = Image.fromarray(rgb.copy())
    dr = ImageDraw.Draw(im)
    # 黑显示窗（v2 结果才带 window）
    drawn_win = set()
    for r in results:
        win = r.get('window')
        if win and win not in drawn_win:
            drawn_win.add(win)
            dr.rectangle([win[0], win[1], win[0] + win[2], win[1] + win[3]],
                         outline=(255, 200, 0), width=2)
    for r in results:
        x, y, w, h = r['bbox']
        dr.rectangle([x - 2, y - 2, x + w + 1, y + h + 1], outline=(0, 255, 0), width=2)
        for k, (cx0, cx1) in enumerate(r['cells']):
            cw = cx1 - cx0
            dr.line([cx0, y, cx0, y + h], fill=(0, 255, 255), width=1)
            cov = r['seg_covers'][k]
            for name in SEG_ORDER:
                on = cov[name] >= SEG_SCORE_THR
                for (u, v) in SEG_PROBES[name]:
                    px = int(round(cx0 + u * cw))
                    py = int(round(y + v * h))
                    col = (255, 0, 255) if on else (90, 90, 90)
                    dr.point((px, py), fill=col)
            for (u, v) in DP_PROBES:
                px = int(round(cx0 + u * cw))
                py = int(round(y + v * h))
                dr.point((px, py), fill=(255, 255, 0))
            dr.text((int(cx0) + 2, y - 12), '%s' % r['digits'][k],
                    fill=(255, 255, 0))
        name = r.get('row_name') or ''
        if name:
            txt = '%s=%s' % (name, r['text'])
        else:
            txt = 'D=%s' % r['text']
        dr.rectangle([x - 2, y - 26, x + 6 * len(txt), y - 14], fill=(0, 0, 0))
        dr.text((x, y - 25), txt, fill=(0, 255, 0))
    if extra_text:
        dr.text((4, 4), extra_text, fill=(255, 0, 255))
    return im


# ============================ 5. 合成 7 段测试图 ============================
REF_IMG = os.path.join(BASE_DIR, 'photos', 'A5-二维码+电源.jpg')


def render_seven_seg(text, digit_h=40, dp_char='.', face_color=(30, 60, 150),
                     panel_color=(12, 14, 22), seg_on=(255, 40, 40),
                     seg_off=None, margin=18, blur=0.0, brightness=1.0,
                     noise=0.0, shear=0.0, seed=0):
    """生成一张“蓝面 + 黑面板 + 红色 7 段数码管”的合成测试图。

    text：如 "20.2"（'.' 表示小数点，空格表示空白位），位数=字符数（不含小数点）。
    返回 RGB ndarray。
    """
    rng = random.Random(seed)
    chars = [c for c in text]
    ndig = len([c for c in chars if c != '.'])
    cell_w = int(round(DIGIT_CELL_RATIO * digit_h))
    # 数字位之间的间隙（真实 7 段模块有 ~10~20% 字宽的间隔，不能贴在一起）
    gap = max(2, int(round(0.16 * cell_w)))
    disp_w = ndig * cell_w + max(0, ndig - 1) * gap
    # 绘制面板
    pad = max(4, int(0.18 * digit_h))
    canvas_w = disp_w + 2 * pad + 2 * margin
    canvas_h = digit_h + 2 * pad + 2 * margin
    img = Image.new('RGB', (canvas_w, canvas_h), face_color)
    dr = ImageDraw.Draw(img)
    panel = [margin, margin, margin + disp_w + 2 * pad, margin + digit_h + 2 * pad]
    dr.rectangle(panel, fill=panel_color)
    # 段长度/粗细
    t = max(2, int(round(0.13 * digit_h)))       # 段粗
    hl = int(round(0.46 * cell_w))               # 横段长
    vl = int(round(0.38 * digit_h))              # 竖段长
    hx = int(round(0.27 * cell_w))               # 横段左缩进

    def draw_seg(x0, y0, x1, y1):
        dr.rectangle([x0, y0, x1, y1], fill=seg_on)

    def draw_digit(dx, dy, ch):
        code = SEG_CODE.get(ch, 0)
        if code == 0:
            return
        cx = dx + cell_w // 2
        # a: 上横
        if code & 1:
            draw_seg(dx + hx, dy, dx + hx + hl, dy + t)
        # b: 右上竖
        if code & 2:
            draw_seg(dx + cell_w - t, dy + int(0.10 * digit_h),
                     dx + cell_w, dy + int(0.10 * digit_h) + vl)
        # c: 右下竖
        if code & 4:
            draw_seg(dx + cell_w - t, dy + int(0.52 * digit_h),
                     dx + cell_w, dy + int(0.52 * digit_h) + vl)
        # d: 下横
        if code & 8:
            draw_seg(dx + hx, dy + digit_h - t, dx + hx + hl, dy + digit_h)
        # e: 左下竖
        if code & 16:
            draw_seg(dx, dy + int(0.52 * digit_h), dx + t,
                     dy + int(0.52 * digit_h) + vl)
        # f: 左上竖
        if code & 32:
            draw_seg(dx, dy + int(0.10 * digit_h), dx + t,
                     dy + int(0.10 * digit_h) + vl)
        # g: 中横
        if code & 64:
            draw_seg(dx + hx, dy + int(0.44 * digit_h),
                     dx + hx + hl, dy + int(0.44 * digit_h) + t)

    # 逐位绘制 + 小数点
    x = margin + pad
    y = margin + pad
    last_cell_x = x
    for k, ch in enumerate(chars):
        if ch == '.':
            # 小数点画在“上一位数字”的右下角、贴近下边缘（与 A5 eTM-3010
            # 实拍一致：DP 在数字位内部右下、位于 c 段下方）
            dpx = last_cell_x + int(round(0.82 * cell_w))
            dpy = y + int(round(0.92 * digit_h))
            rr = max(2, t)
            dr.rectangle([dpx, dpy, dpx + rr, dpy + rr], fill=seg_on)
            continue
        last_cell_x = x
        draw_digit(x, y, ch)
        x += cell_w + gap
    # 光晕 + 模糊 + 亮度/噪声（模拟真实 LED 拍照）
    if blur > 0:
        img = img.filter(ImageFilter.GaussianBlur(blur))
    arr = np.asarray(img, dtype=np.float32)
    if brightness != 1.0:
        arr = np.clip(arr * brightness, 0, 255)
    if noise > 0:
        rnd = np.random.RandomState(seed + 1)
        arr = np.clip(arr + rnd.normal(0, noise, arr.shape), 0, 255)
    img = Image.fromarray(arr.astype(np.uint8))
    if abs(shear) > 1e-6:
        # 仿射变换模拟侧拍（水平错切）
        s = math.tan(math.radians(shear))
        img = img.transform(img.size, Image.AFFINE,
                            (1, s, -s * img.height * 0.5, 0, 1, 0),
                            resample=Image.BILINEAR, fillcolor=face_color)
    return np.asarray(img, dtype=np.uint8)


# ============================ 6. 验证实验 ============================
def _decode_array(rgb, digit_count=None):
    """解一张图，返回 (第一条读数字符串, 全部结果列表)。

    合成测试集的图位数不固定（1~4 位），所以临时把“每行固定 3 字符”先验关掉，
    让它按行宽自动估位数（实拍 eTM-3010 才用固定 3 字符先验）。
    """
    global CHAR_COUNT_KNOWN, TARGET_ROWS, READ_ROWS
    old_known = CHAR_COUNT_KNOWN
    old_rows = TARGET_ROWS
    old_read = READ_ROWS
    CHAR_COUNT_KNOWN = 0
    TARGET_ROWS = ('W', 'W', 'W', 'W')
    READ_ROWS = ('W',)
    try:
        # 合成测试集是“干净渲染的 7 段图”，用旧版（非黑窗）算法做算法回归；
        # 实拍 eTM-3010（有黑显示窗）走 read_digital_meters 的 v2 链路
        res = read_digital_meters_legacy(rgb, digit_count=digit_count)
    finally:
        CHAR_COUNT_KNOWN = old_known
        TARGET_ROWS = old_rows
        READ_ROWS = old_read
    if not res:
        return None, res
    return res[0]['text'], res


def verify_real_a5():
    """A5 真实照片：eTM-3010 电源红色数码管（20.2 V / 0.0 A）。"""
    path = REF_IMG
    rgb = load_rgb(path)
    results = read_digital_meters(rgb)
    print('A5 真实数码管（%dx%d）检测到 %d 条显示条：'
          % (rgb.shape[1], rgb.shape[0], len(results)))
    for r in results:
        print('  bbox=%s  N=%d  digits=%s  dp_after=%s  ->  text=%r value=%r'
              % (r['bbox'], r['digit_count'], r['digits'],
                 r['dp_after'], r['text'], r['value']))
    # 期望：20.2 与 0.0（第三行功率显示未点亮）
    expected = ['20.2', '0.0']
    got = [r['text'] for r in results]
    ok = (len(got) == len(expected) and all(g in expected for g in got[:2]))
    print('  期望 %s，实际 %s -> %s' % (expected, got, 'PASS' if ok else 'CHECK'))
    out = os.path.join(OUT_DIR, '数码管_A5真实电源_标注.png')
    annotate(rgb, results, 'A5 eTM-3010 real photo').save(out)
    print('  标注图:', out)
    return {'expected': expected, 'got': got, 'ok': ok, 'n': len(results)}


# eTM-3010 实拍照片 + 真值（V/A/W 三行）；用户 2026-11-30 提供
ETM_PHOTOS = [
    ('数字表_eTM3010_4.48V_2.92A_OFF.jpg', ['V=4.48', 'A=2.92', 'W=OFF']),
    ('数字表_eTM3010_32.0V_10.1A_OFF.jpg', ['V=32.0', 'A=10.1', 'W=OFF']),
    ('数字表_eTM3010_32.0V_6.44A_OFF.jpg', ['V=32.0', 'A=6.44', 'W=OFF']),
    ('数字表_eTM3010_3.18V_0.19A_OFF.jpg', ['V=3.18', 'A=0.19', 'W=OFF']),
]
ETM_SCALES = (1.0, 0.5, 0.35, 0.2, 0.1875)   # 188=QVGA


def _rows_to_texts(res):
    """read_digital_meters 结果 -> ['V=4.48', ...]；legacy 结果（无 row_name）用 D=。"""
    out = []
    for r in res:
        name = r.get('row_name')
        if name:
            out.append('%s=%s' % (name, r['text']))
        else:
            out.append('D=%s' % r['text'])
    return out


def verify_real_etm(scales=ETM_SCALES, save=True):
    """4 张 eTM-3010 实拍：全分辨率 + 多尺度（QVGA）逐行核对，输出标注图。

    返回 {'ok': 全分辨率全部正确的照片数, 'n': 总数, 'scale_rows': {...}}
    """
    if save:
        os.makedirs(OUT_DIR, exist_ok=True)
    n_ok = 0
    scale_rows = {}
    print('\n=== eTM-3010 实拍验证（真值：%s）==='
          % '; '.join([' / '.join(e) for _, e in ETM_PHOTOS]))
    for fname, expect in ETM_PHOTOS:
        path = os.path.join(BASE_DIR, 'photos', fname)
        rgb0 = load_rgb(path)
        res = read_digital_meters(rgb0)
        got = _rows_to_texts(res)
        row_info = []
        for r in res:
            row_info.append('%s=%s(h=%s)' % (r.get('row_name'), r['text'],
                                             r.get('char_h')))
        ok = (got == expect)
        if ok:
            n_ok += 1
        print('  %-38s -> %s  %s' % (fname.split('_', 1)[-1], got,
                                     'OK' if ok else 'FAIL'))
        for ri in res:
            print('      row=%s text=%-5s char_h=%-4s value=%s letters=%s'
                  % (ri.get('row_name'), ri['text'], ri.get('char_h'),
                     ri.get('value'), ri.get('letters')))
        if save and ok:
            base = os.path.splitext(fname)[0].replace('数字表_', '')
            im = annotate(rgb0, res, 'truth: ' + ' '.join(expect))
            p = os.path.join(OUT_DIR, '数码管_%s_标注.png' % base)
            im.save(p)
        # 多尺度（模拟实车距离）：记录字高与是否全对
        for sc in scales:
            if sc == 1.0:
                continue
            pil = Image.fromarray(rgb0).resize(
                (int(rgb0.shape[1] * sc), int(rgb0.shape[0] * sc)), Image.BILINEAR)
            rgb = np.asarray(pil, dtype=np.uint8)
            res_s = read_digital_meters(rgb)
            got_s = _rows_to_texts(res_s)
            hs = [r.get('char_h') for r in res_s]
            scale_rows.setdefault(sc, []).append((fname, got_s == expect, hs))
    print('  全分辨率 4 张全部正确: %s (%d/%d)' % (n_ok == len(ETM_PHOTOS),
                                              n_ok, len(ETM_PHOTOS)))
    print('  多尺度（模拟实车距离）：')
    for sc in scales:
        if sc == 1.0:
            continue
        rows = scale_rows.get(sc, [])
        k = len([1 for (f, ok, hs) in rows if ok])
        txt = '    scale=%.4f: %d/%d 全对' % (sc, k, len(rows))
        chs = []
        for (f, ok, hs) in rows:
            for h in hs:
                chs.append(h)
        if chs:
            txt += '  字高≈%d~%d px' % (min(chs), max(chs))
        print(txt)
    return {'ok': n_ok, 'n': len(ETM_PHOTOS), 'scale_rows': scale_rows}


def verify_synthetic(verbose_fail=True):
    """合成 7 段图准确率（按应用格式分组）。

    分组：
      single : 0-9 单字仪表（10 例）
      int    : 2~4 位整数（无小数点，40 例）—— 压力表整数档
      dp     : 3~4 位带小数点（40 例，dp 位置随机）—— 压力表小数档（主要目标）
      aug    : 在 dp 组上叠加亮度/模糊/噪声/错切（25 例）
      size   : 不同字高 18/28/64px（12 例，模拟远近）
    """
    cases = []
    for d in '0123456789':
        cases.append(('single', d, dict(text=d, digit_h=44, seed=10 + int(d))))

    rng = random.Random(2026)
    # 整数（无小数点）
    for i in range(40):
        ndig = rng.choice([2, 3, 3, 4, 4])
        digits = ''.join(rng.choice('0123456789') for _ in range(ndig))
        cases.append(('int', digits, dict(text=digits, digit_h=44, seed=100 + i)))
    # 带小数点（3~4 位，dp 随机位置）—— 数字压力表最可能的格式
    for i in range(40):
        ndig = rng.choice([3, 3, 4, 4])
        digits = ''.join(rng.choice('0123456789') for _ in range(ndig))
        dp_after = rng.randrange(0, ndig - 1)
        text = ''
        for k, d in enumerate(digits):
            text += d
            if k == dp_after:
                text += '.'
        cases.append(('dp', text, dict(text=text, digit_h=44, seed=200 + i)))
    # 增广（在 dp 组前 5 个上叠加）
    aug = [(0.72, 0.0, 0.0, 0.0), (1.30, 0.0, 0.0, 0.0),
           (1.0, 1.2, 0.0, 0.0), (1.0, 0.0, 8.0, 0.0),
           (1.05, 0.8, 5.0, 6.0)]
    for ci, (bright, blur, noise, shear) in enumerate(aug):
        for i in range(5):
            text = cases[50 + i][1] if len(cases) > 50 else '12.3'
            cases.append(('aug', text, dict(text=text, digit_h=44,
                                            seed=300 + ci * 10 + i,
                                            brightness=bright, blur=blur,
                                            noise=noise, shear=shear)))
    # 不同字高
    for dh in (18, 28, 64):
        for text in ('20.2', '0.0', '12.34', '888'):
            cases.append(('size', text, dict(text=text, digit_h=dh, seed=500 + dh)))

    def expected_dp(text):
        """文本里小数点在“第几个数字之后”（0 基）；无小数点返回 -1。"""
        if '.' not in text:
            return -1
        return len(text.split('.')[0]) - 1

    ok_by_cat = {}
    ok_cfg_by_cat = {}
    tot_by_cat = {}
    fails = []
    global DP_MODE_OVERRIDE
    for cat, expect, kwargs in cases:
        rgb = render_seven_seg(**kwargs)
        got, res = _decode_array(rgb)
        # 自动 DP 模式
        tot_by_cat[cat] = tot_by_cat.get(cat, 0) + 1
        if got == expect:
            ok_by_cat[cat] = ok_by_cat.get(cat, 0) + 1
        else:
            fails.append((cat, expect, got, kwargs))
        # 按已知格式配置 DP 模式（实拍标定后实际部署用这种）
        DP_MODE_OVERRIDE = expected_dp(expect)
        got2, res2 = _decode_array(rgb)
        DP_MODE_OVERRIDE = None
        if got2 == expect:
            ok_cfg_by_cat[cat] = ok_cfg_by_cat.get(cat, 0) + 1
    print('\n合成 7 段测试集准确率（自动 DP / 按格式配置 DP）：')
    total_ok = 0
    total_cfg = 0
    total_n = 0
    for cat in ('single', 'int', 'dp', 'aug', 'size'):
        n = tot_by_cat.get(cat, 0)
        k = ok_by_cat.get(cat, 0)
        k2 = ok_cfg_by_cat.get(cat, 0)
        total_ok += k
        total_cfg += k2
        total_n += n
        print('  %-6s %3d/%3d = %5.1f%%   |   %3d/%3d = %5.1f%%'
              % (cat, k, n, 100.0 * k / max(1, n),
                 k2, n, 100.0 * k2 / max(1, n)))
    print('  TOTAL  %3d/%3d = %5.1f%%   |   %3d/%3d = %5.1f%%'
          % (total_ok, total_n, 100.0 * total_ok / max(1, total_n),
             total_cfg, total_n, 100.0 * total_cfg / max(1, total_n)))
    if verbose_fail and fails:
        print('\n失败样例（最多 12 个）：')
        for (cat, expect, got, kwargs) in fails[:12]:
            print('  [%s] expect=%-8r got=%-8r %s' % (cat, expect, got, kwargs))
    # 输出测试面板图（前 36 个 case 的标注缩略图）
    montage = Image.new('RGB', (4 * 260, 9 * 90), (30, 30, 30))
    for i, (cat, expect, kwargs) in enumerate(cases[:36]):
        rgb = render_seven_seg(**kwargs)
        res = read_digital_meters(rgb)
        got = res[0]['text'] if res else None
        im = annotate(rgb, res, '%s exp=%s got=%s' % (cat, expect, got))
        im.thumbnail((255, 85))
        montage.paste(im, ((i % 4) * 260 + 2, (i // 4) * 90 + 2))
    montage.save(os.path.join(OUT_DIR, '数码管_合成测试集_标注.png'))
    return {'ok_by_cat': ok_by_cat, 'tot_by_cat': tot_by_cat,
            'total_ok': total_ok, 'total_n': total_n}


# ============================ 7. 离线仿真场景生成 ============================
def _paste_centered(canvas, patch, box):
    """把 PIL patch 等比缩放后贴进 canvas 的 box（保持比例，居中）。"""
    x, y, w, h = box
    pw, ph = patch.size
    s = min(w / float(pw), h / float(ph))
    nw, nh = max(1, int(pw * s)), max(1, int(ph * s))
    patch = patch.resize((nw, nh), Image.LANCZOS)
    canvas.paste(patch, (x + (w - nw) // 2, y + (h - nh) // 2))


def render_meter_scene(rows, digit_h=44, canvas_size=(320, 240),
                       panel_color=(12, 14, 22), bg_color=(70, 70, 72),
                       seg_on=(255, 40, 40)):
    """画一个“eTM-3010 风格”的多行黑窗数码管场景（QVGA），供离线仿真用。

    rows: 每行一个读数文本（如 ['4.48', '2.92']），行内 '.' 表示小数点。
    返回 RGB ndarray（canvas_size 大小）；面板是黑窗、数字是红色 7 段。
    """
    cw, chh = canvas_size
    row_gap = int(round(0.55 * digit_h))
    pad = int(round(0.30 * digit_h))
    imgs = []
    for i, t in enumerate(rows):
        arr = render_seven_seg(t, digit_h=digit_h, margin=0,
                               face_color=panel_color, panel_color=panel_color,
                               seg_on=seg_on, seed=100 + i)
        imgs.append(Image.fromarray(arr))
    inner_w = max(im.width for im in imgs)
    inner_h = sum(im.height for im in imgs) + row_gap * max(0, len(imgs) - 1)
    panel_w = inner_w + 2 * pad
    panel_h = inner_h + 2 * pad
    if panel_w > cw - 4:
        panel_w = cw - 4
    if panel_h > chh - 4:
        panel_h = chh - 4
    canvas = Image.new('RGB', (cw, chh), bg_color)
    dr = ImageDraw.Draw(canvas)
    px = (cw - panel_w) // 2
    py = (chh - panel_h) // 2
    try:
        dr.rounded_rectangle([px, py, px + panel_w, py + panel_h],
                             radius=max(4, pad // 2), fill=panel_color)
    except Exception:
        dr.rectangle([px, py, px + panel_w, py + panel_h], fill=panel_color)
    y = py + pad
    for im in imgs:
        x = px + (panel_w - im.width) // 2
        canvas.paste(im, (x, y))
        y += im.height + row_gap
    return np.asarray(canvas, dtype=np.uint8)


def make_scenes():
    """生成 sim 用的 QVGA 场景图（eTM-3010 风格黑窗多行数码管）。

    场景内容对齐实物 eTM-3010：黑显示窗内两/三行红色 7 段（V 行、A 行）。
    模拟脚本期望：场景① V=4.48 A=2.92；场景② V=32.0 A=10.1。
    """
    os.makedirs(OUT_DIR, exist_ok=True)
    # ---- 场景 1：只含数字仪表（黑窗两行：V=4.48 / A=2.92）----
    arr = render_meter_scene(['4.48', '2.92'], digit_h=46)
    p1 = os.path.join(OUT_DIR, '数码管_仿真场景_数显表_QVGA.png')
    Image.fromarray(arr).save(p1)
    print('写入', p1, ' size=', arr.shape[1::-1])

    # ---- 场景 2：数字表 + AprilTag + 指针压力表 三合一 ----
    # 三个目标之间留浅色间隙，避免“黑窗”和表盘暗部粘成一个连通块；
    # 数字表按 1:1 渲染（digit_h=38），保证 K210 QVGA 下也能读。
    # 场景 2：数字表 + AprilTag 同屏（指针表另有单独回归场景）
    canvas = Image.new('RGB', (320, 240), (205, 205, 205))
    # AprilTag（左上）：tag 主体约 162px（mock/真机都可解），留白色静区
    a2 = Image.open(os.path.join(BASE_DIR, 'photos', 'A2-二维码（盒子近景）.jpg')).convert('RGB')
    tag = a2.crop((884 - 350, 634 - 350, 884 + 350, 634 + 350))
    _paste_centered(canvas, tag, (0, 0, 170, 170))
    # 数字表（右侧，1:1 渲染 digit_h=34；内容用稳定可解的 4.48/2.92）
    meter = render_meter_scene(['4.48', '2.92'], digit_h=34, canvas_size=(145, 175))
    canvas.paste(Image.fromarray(meter), (175, 2))
    p2 = os.path.join(OUT_DIR, '数码管_仿真场景_三合一_QVGA.png')
    canvas.save(p2)
    print('写入', p2, ' size=', canvas.size)


# ============================ 8. main ============================
def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    if '--make-scenes' in sys.argv:
        make_scenes()
        return
    if '--image' in sys.argv:
        i = sys.argv.index('--image')
        path = sys.argv[i + 1]
        rgb = load_rgb(path)
        res = read_digital_meters(rgb)
        print('图像: %s (%dx%d)  结果:' % (path, rgb.shape[1], rgb.shape[0]))
        for r in res:
            print('  row=%-3s text=%-5s value=%s char_h=%s letters=%s'
                  % (r.get('row_name'), r['text'], r.get('value'),
                     r.get('char_h'), r.get('letters')))
        im = annotate(rgb, res, 'read: ' + ' '.join(_rows_to_texts(res)))
        base = os.path.splitext(os.path.basename(path))[0]
        p = os.path.join(OUT_DIR, '数码管_%s_标注.png' % base)
        im.save(p)
        print('标注图:', p)
        return
    print('=== ① A5 真实数码管测试 ===')
    real = verify_real_a5()
    if '--verify' in sys.argv:
        verify_real_etm()
        print('\n=== ③ 合成 7 段测试集 ===')
        verify_synthetic()
    print('\n结论: A5 真实数码管检测 %d 条，期望 %s，实际 %s'
          % (real['n'], real['expected'], real['got']))


if __name__ == '__main__':
    main()
