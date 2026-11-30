#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""交通灯识别 PC 原型 + 合成场景验证（纯 numpy + Pillow，不依赖 OpenCV，不联网）。

用途（场景 3「交通灯识别机器人」的 20% 项）
=========================================
1. 交通灯（红/黄/绿圆形灯）检测算法原型，算法与 K210 板端一一对应：
   - LAB 颜色阈值（红/黄/绿）→ 连通域找「亮圆斑」；
   - 形状/填充率/面积过滤；
   - 亮度校验（中心像素采样，排除印刷色块/深红路标）；
   - 灯箱校验（暗色灯箱包围灯珠，排除红色路标、绿色植物等干扰）。
2. 自建合成交通灯场景（近/远/黄闪/遮挡/倾斜/暗光/强光/模糊/噪声/干扰物/
   多灯/全灭 等）做准确率验证，报告检测率、颜色准确率、最小可检测灯径；
   标注图输出到 `02-原型验证/输出/交通灯_*.png`。
3. 导出离线仿真用 QVGA 序列帧（红→绿、全绿、黄灯、无灯），供
   `05-离线仿真/` 跑真实 K210 脚本（`run_sign_sequence_sim.py`）。

与 K210 端的关系
================
- 阈值/几何过滤参数全部在这里的 CONFIG 区，与
  `03-K210脚本/recognize_sign_k210.py` 的「交通灯 CONFIG」保持一致（改一边要同步）；
- 板端实现差异：PC 用 numpy 连通域，板端用 `find_blobs`（LAB 阈值）；
  亮度校验板端用 `get_pixel` 采样同 5 个点；灯箱校验板端用 `find_blobs`
  在放大 ROI 里找暗色连通域。判据完全相同。
- LAB 换算：标准 sRGB→CIELAB(D65)，L 0~100、a/b 有符号（同 CanMV imlib 约定）。
  板端 imlib 走 RGB565 查表，数值与 PC 可能差几个单位 → 实车必须现场标定阈值。

用法
====
    python traffic_light_read.py                      # 合成场景验证 + 导出仿真序列
    python traffic_light_read.py --image a.jpg b.jpg  # 对真实照片跑检测（标注+打印）
"""
import os
import sys
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(HERE, '输出')

# ===========================================================================
# CONFIG：必须与 03-K210脚本/recognize_sign_k210.py 的交通灯 CONFIG 一致
# ===========================================================================
LIGHT_ROI = (0, 0, 320, 190)          # 检测 ROI（QVGA 上方，含三灯竖排；不碰底部巡线区）
THRESH_LIGHT_RED = (28, 100, 42, 127, 20, 127)     # LAB (Lmin,Lmax,Amin,Amax,Bmin,Bmax)
THRESH_LIGHT_YELLOW = (52, 100, -25, 20, 30, 127)
THRESH_LIGHT_GREEN = (30, 100, -128, -35, 15, 127)
THRESH_LIGHT_HOUSING = (0, 40, -128, 127, -128, 127)   # 灯箱黑框（L<=40，不含印刷红牌 L~43）
LIGHT_MIN_PIXELS = 25        # 灯珠 blob 最少像素（QVGA 下约 6px 直径圆约 28px）
LIGHT_MIN_AREA = 30          # 灯珠外接框最小面积
LIGHT_ASPECT_MIN = 0.55      # 宽高比范围（圆灯 ≈1，允许透视压扁）
LIGHT_ASPECT_MAX = 1.80
LIGHT_MIN_FILL = 0.38        # 外接框内灯珠像素占比（圆 π/4=0.785；过曝灯心发白时只剩环带~0.43）
LIGHT_BRIGHT_CHECK = True    # 亮度校验（排除印刷色块）
LIGHT_BRIGHT_SAMPLE = 9      # 亮度采样点数（中心 + 环带 8 点；避开过曝发白的灯心）
LIGHT_BRIGHT_PASS = 3        # 至少几个采样点满足颜色亮度条件
LIGHT_REQUIRE_HOUSING = True # 灯箱校验（排除红色路标/绿色植物/黄色路标等干扰）
LIGHT_HOUSING_RING = 1.18    # 灯箱校验：在灯珠周围半径 = 该系数 * 灯珠半宽的环上采样
LIGHT_HOUSING_SAMPLES = 12   # 环上采样点数
LIGHT_HOUSING_DARK_FRAC = 0.60  # 环上「暗」像素比例 >= 该值才算有灯箱
LIGHT_HOUSING_DARK_GRAY = 80 # 暗箱判据（K210）：get_pixel 灰度 <= 该值（与 L=40 近似对应）
LIGHT_SHOW_DEBUG = True      # 标注图上画灯箱搜索框

DEFAULT_SIZE = (320, 240)

# 亮度校验规则（RGB 阈值）：LED 灯亮时很饱和、很亮；印刷色块/深色图案达不到
BRIGHT_RULES = {
    'RED': lambda r, g, b: (r >= 150 and r - max(g, b) >= 65),
    'YELLOW': lambda r, g, b: (r >= 160 and g >= 130 and min(r, g) - b >= 60),
    'GREEN': lambda r, g, b: (g >= 130 and g - max(r, b) >= 45),
}

COLOR_NAMES = ('RED', 'YELLOW', 'GREEN')
COLOR_LAB = {'RED': THRESH_LIGHT_RED,
             'YELLOW': THRESH_LIGHT_YELLOW,
             'GREEN': THRESH_LIGHT_GREEN}


# ===========================================================================
# 一、基础图像工具
# ===========================================================================
def rgb_to_lab(rgb):
    """标准 sRGB→CIELAB(D65)。返回 (L 0~100, a 有符号, b 有符号) float32 数组。

    与 05-离线仿真 mock 的 LAB 修正版、CanMV imlib 的 LAB 约定一致。
    """
    c = np.asarray(rgb, dtype=np.float64) / 255.0
    lin = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
    r = lin[..., 0]
    g = lin[..., 1]
    b = lin[..., 2]
    x = 0.4124564 * r + 0.3575761 * g + 0.1804375 * b
    y = 0.2126729 * r + 0.7151522 * g + 0.0721750 * b
    z = 0.0193339 * r + 0.1191920 * g + 0.9503041 * b
    xn, yn, zn = 0.95047, 1.0, 1.08883

    def f(t):
        return np.where(t > 0.008856, np.cbrt(t), 7.787 * t + 16.0 / 116.0)

    fx, fy, fz = f(x / xn), f(y / yn), f(z / zn)
    L = 116.0 * fy - 16.0
    a = 500.0 * (fx - fy)
    bb = 200.0 * (fy - fz)
    return L.astype(np.float32), a.astype(np.float32), bb.astype(np.float32)


def lab_mask(lab, thresh):
    L, a, b = lab
    return ((L >= thresh[0]) & (L <= thresh[1]) &
            (a >= thresh[2]) & (a <= thresh[3]) &
            (b >= thresh[4]) & (b <= thresh[5]))


def flood_components(mask):
    """4 邻域连通域（纯 Python 栈），返回 (labels, n)。"""
    h, w = mask.shape
    labels = np.zeros((h, w), dtype=np.int32)
    cur = 0
    ys, xs = np.nonzero(mask)
    for sy, sx in zip(ys.tolist(), xs.tolist()):
        if labels[sy, sx]:
            continue
        cur += 1
        stack = [(sy, sx)]
        labels[sy, sx] = cur
        while stack:
            y, x = stack.pop()
            if y > 0 and mask[y - 1, x] and not labels[y - 1, x]:
                labels[y - 1, x] = cur
                stack.append((y - 1, x))
            if y + 1 < h and mask[y + 1, x] and not labels[y + 1, x]:
                labels[y + 1, x] = cur
                stack.append((y + 1, x))
            if x > 0 and mask[y, x - 1] and not labels[y, x - 1]:
                labels[y, x - 1] = cur
                stack.append((y, x - 1))
            if x + 1 < w and mask[y, x + 1] and not labels[y, x + 1]:
                labels[y, x + 1] = cur
                stack.append((y, x + 1))
    return labels, cur


def comps_in(mask, roi):
    """在 ROI 内做连通域，返回 [dict(rect=(x,y,w,h), pixels, mask_roi)]（全局坐标）。"""
    x0, y0, w0, h0 = roi
    H, W = mask.shape
    x0 = max(0, min(int(x0), W - 1))
    y0 = max(0, min(int(y0), H - 1))
    w0 = max(1, min(int(w0), W - x0))
    h0 = max(1, min(int(h0), H - y0))
    sub = mask[y0:y0 + h0, x0:x0 + w0]
    labels, n = flood_components(sub)
    out = []
    for i in range(1, n + 1):
        m = labels == i
        px = int(m.sum())
        if px <= 0:
            continue
        ys, xs = np.nonzero(m)
        out.append(dict(rect=(x0 + int(xs.min()), y0 + int(ys.min()),
                              int(xs.max() - xs.min() + 1),
                              int(ys.max() - ys.min() + 1)),
                        pixels=px, mask=m))
    return out


def clip_roi(rect_like, size):
    """把 (x,y,w,h) 裁到画面内。"""
    w_img, h_img = size
    x, y, w, h = [int(round(v)) for v in rect_like]
    x = max(0, min(x, w_img - 1))
    y = max(0, min(y, h_img - 1))
    w = max(1, min(w, w_img - x))
    h = max(1, min(h, h_img - y))
    return (x, y, w, h)


def bbox_contains(outer, inner, tol=1):
    return (outer[0] - tol <= inner[0] and outer[1] - tol <= inner[1] and
            outer[0] + outer[2] + tol >= inner[0] + inner[2] and
            outer[1] + outer[3] + tol >= inner[1] + inner[3])


# ===========================================================================
# 二、交通灯检测（与 K210 板端判据一致）
# ===========================================================================
def sample_bright_points(rgb, rect):
    """在灯珠框内取 9 个采样点：中心 + 半径 0.72 倍的环带 8 点。

    灯心在过曝时可能发白（三通道都高，不满足颜色规则），所以主要采样环带；
    环带落在彩色灯圈上，亮度/饱和度都高。与 K210 板端 get_pixel 采样点一致。
    """
    H, W = rgb.shape[:2]
    x, y, w, h = rect
    cx = x + w * 0.5
    cy = y + h * 0.5
    rx = max(1.0, w * 0.5 * 0.72)
    ry = max(1.0, h * 0.5 * 0.72)
    pts = [(cx, cy)]
    for i in range(8):
        ang = 2.0 * np.pi * i / 8.0
        pts.append((cx + rx * np.cos(ang), cy + ry * np.sin(ang)))
    out = []
    for px, py in pts:
        px = int(round(max(0.0, min(px, W - 1))))
        py = int(round(max(0.0, min(py, H - 1))))
        out.append(tuple(int(v) for v in rgb[py, px]))
    return out


def check_brightness(rgb, rect, color):
    """亮度校验：至少 LIGHT_BRIGHT_PASS 个采样点满足该颜色的 LED 亮度规则。"""
    rule = BRIGHT_RULES[color]
    pts = sample_bright_points(rgb, rect)
    passed = 0
    for (r, g, b) in pts:
        if rule(r, g, b):
            passed += 1
    return passed >= LIGHT_BRIGHT_PASS, passed


def check_housing(rgb, rect):
    """灯箱校验（环形采样版）：在灯珠周围一圈采样，看是不是黑色灯箱。

    真实/模型交通灯都是「黑灯箱 + 灯珠」，灯珠四周一圈应几乎全黑；
    红色路标周围是白纸/天空，绿色植物周围是天空/建筑 → 环上亮像素多，被排除。
    判据用 RGB 灰度阈值（与 K210 板端 get_pixel 灰度判据完全一致）。
    """
    H, W = rgb.shape[:2]
    x, y, w, h = rect
    cx = x + w * 0.5
    cy = y + h * 0.5
    rx = max(2.0, w * 0.5 * LIGHT_HOUSING_RING)
    ry = max(2.0, h * 0.5 * LIGHT_HOUSING_RING)
    dark = 0
    total = 0
    for i in range(LIGHT_HOUSING_SAMPLES):
        ang = 2.0 * np.pi * i / LIGHT_HOUSING_SAMPLES
        px = int(round(cx + rx * np.cos(ang)))
        py = int(round(cy + ry * np.sin(ang)))
        px = max(0, min(px, W - 1))
        py = max(0, min(py, H - 1))
        r = int(rgb[py, px, 0])
        g = int(rgb[py, px, 1])
        b = int(rgb[py, px, 2])
        gray = (r * 299 + g * 587 + b * 114) // 1000
        total += 1
        if gray <= LIGHT_HOUSING_DARK_GRAY:
            dark += 1
    frac = dark / float(max(total, 1))
    return frac >= LIGHT_HOUSING_DARK_FRAC, frac


def detect_lights(rgb, verbose=False):
    """检测交通灯。返回 (best, cands)：

    best: dict(color, rect, pixels, fill, score) 或 None
    cands: 所有通过过滤的候选（按 score 降序）
    """
    H, W = rgb.shape[:2]
    lab = rgb_to_lab(rgb)
    cands = []
    for color in COLOR_NAMES:
        mask = lab_mask(lab, COLOR_LAB[color])
        for comp in comps_in(mask, LIGHT_ROI):
            x, y, w, h = comp['rect']
            pixels = comp['pixels']
            area = w * h
            if pixels < LIGHT_MIN_PIXELS or area < LIGHT_MIN_AREA:
                continue
            if w <= 0 or h <= 0:
                continue
            aspect = w / float(h)
            if aspect < LIGHT_ASPECT_MIN or aspect > LIGHT_ASPECT_MAX:
                continue
            fill = pixels / float(area)
            if fill < LIGHT_MIN_FILL:
                continue
            # 灯珠不应被 ROI/画面边缘截断（截断的通常是背景色块）
            if x <= 0 or y <= 0 or x + w >= W or y + h >= H:
                continue
            bright_ok, bright_n = True, LIGHT_BRIGHT_SAMPLE
            if LIGHT_BRIGHT_CHECK:
                bright_ok, bright_n = check_brightness(rgb, (x, y, w, h), color)
                if not bright_ok:
                    continue
            house_frac = 1.0
            if LIGHT_REQUIRE_HOUSING:
                house_ok, house_frac = check_housing(rgb, (x, y, w, h))
                if not house_ok:
                    continue
            cands.append(dict(color=color, rect=(x, y, w, h), pixels=pixels,
                              fill=round(fill, 2), bright_n=bright_n,
                              housing=round(house_frac, 2),
                              score=float(pixels) * fill))
    cands.sort(key=lambda c: -c['score'])
    best = cands[0] if cands else None
    if verbose and best is not None:
        pass
    return best, cands


# ===========================================================================
# 三、合成交通灯场景生成
# ===========================================================================
_SKY_DAY = ((128, 158, 198), (212, 224, 236))
_SKY_NIGHT = ((8, 10, 20), (30, 34, 52))
_ROAD_DAY = ((88, 88, 94), (118, 118, 124))
_ROAD_NIGHT = ((34, 34, 40), (52, 52, 58))

LAMP_RGB = {
    'RED': ((255, 30, 30), (255, 125, 115), (170, 20, 20)),
    'YELLOW': ((255, 205, 40), (255, 248, 170), (190, 140, 20)),
    'GREEN': ((40, 230, 90), (150, 255, 185), (20, 160, 60)),
}


def _lerp(c0, c1, t):
    return tuple(int(round(c0[i] + (c1[i] - c0[i]) * t)) for i in range(3))


def make_base_scene(w=320, h=240, day=True):
    """城市道路底图：天空/建筑/车道/底部黑线（黑线供巡线用）。"""
    canvas = np.zeros((h, w, 3), dtype=np.uint8)
    horizon = 104
    sky = _SKY_DAY if day else _SKY_NIGHT
    for y in range(horizon):
        canvas[y, :, :] = _lerp(sky[0], sky[1], y / float(horizon))
    road = _ROAD_DAY if day else _ROAD_NIGHT
    for y in range(horizon, h):
        canvas[y, :, :] = _lerp(road[0], road[1], (y - horizon) / float(h - horizon))
    im = Image.fromarray(canvas)
    dr = ImageDraw.Draw(im)
    # 远处建筑剪影
    build_col = (96, 104, 118) if day else (16, 18, 28)
    for (bx, bw, bh) in ((6, 38, 42), (58, 26, 30), (96, 44, 52), (150, 30, 38),
                         (196, 40, 46), (250, 34, 34), (292, 26, 28)):
        dr.rectangle((bx, horizon - bh, bx + bw, horizon), fill=build_col)
    # 车道：中间虚线 + 两侧实线（近大远小）
    line_col = (225, 225, 225) if day else (120, 120, 125)
    for i in range(6):
        y0 = horizon + 6 + i * 22
        y1 = y0 + 10
        half = int(2 + (y0 - horizon) * 0.10)
        dr.rectangle((w // 2 - half, y0, w // 2 + half, y1), fill=line_col)
    for side in (-1, 1):
        for y in range(horizon, h, 2):
            t = (y - horizon) / float(h - horizon)
            x = int(w // 2 + side * (20 + 150 * t))
            dr.point((x, y), fill=line_col)
    # 底部黑线（巡线用）
    dr.rectangle((0, h - 26, w, h - 14), fill=(20, 20, 20))
    return im


def make_light_sprite(lamp_r, lit):
    """生成交通灯（竖排三灯 + 亮灯发光）RGBA 精灵图。

    绘制顺序模拟真实灯箱：先画灯珠光晕（会被灯箱挡住，只在灯箱边缘外漏出一圈光晕），
    再画黑色灯箱，最后画灯珠（未亮=深灰玻璃、亮灯=发光圆盘）。
    这样灯箱本身仍是暗色（供板端「灯箱校验」用）。

    返回 (sprite, lamp_center_offsets)：lamp_center_offsets 为三个灯珠中心相对
    精灵图左上角的坐标 (dx, dy)。
    """
    r = float(lamp_r)
    pad = int(round(2.6 * r))
    box_w = int(round(5.2 * r))
    box_h = int(round(15.6 * r))
    sw = box_w + 2 * pad
    sh = box_h + 2 * pad
    sprite = Image.new('RGBA', (sw, sh), (0, 0, 0, 0))
    d = ImageDraw.Draw(sprite)
    centers = []
    lit_idx = -1
    for i, color in enumerate(('RED', 'YELLOW', 'GREEN')):
        cx = pad + box_w * 0.5
        cy = pad + 2.6 * r + i * 5.2 * r
        centers.append((cx, cy))
        if color == lit:
            lit_idx = i
    # ① 光晕（在灯箱下层；灯箱会挡住大部分，只在灯箱边缘外漏出一圈）
    if lit_idx >= 0:
        base, core, glow = LAMP_RGB[('RED', 'YELLOW', 'GREEN')[lit_idx]]
        cx, cy = centers[lit_idx]
        for k in range(4, 0, -1):
            rad = 2.0 * r * (1.0 + 0.42 * k)
            alpha = int(58 / (k + 1.5))
            d.ellipse((cx - rad, cy - rad, cx + rad, cy + rad),
                      fill=(glow[0], glow[1], glow[2], alpha))
    # ② 灯箱（黑底 + 深灰边框 + 遮光檐）
    d.rounded_rectangle((pad, pad, pad + box_w, pad + box_h),
                        radius=max(2, int(r * 0.8)), fill=(28, 28, 31),
                        outline=(52, 52, 56), width=max(1, int(r * 0.25)))
    d.rectangle((pad - int(r * 0.4), pad - int(r * 0.3),
                 pad + box_w + int(r * 0.4), pad + int(r * 0.5)),
                fill=(40, 40, 44))
    # ③ 灯珠
    for i, color in enumerate(('RED', 'YELLOW', 'GREEN')):
        cx, cy = centers[i]
        if i == lit_idx:
            base, core, glow = LAMP_RGB[color]
            d.ellipse((cx - 2.0 * r, cy - 2.0 * r, cx + 2.0 * r, cy + 2.0 * r),
                      fill=(base[0], base[1], base[2], 255))
            d.ellipse((cx - 1.35 * r, cy - 1.35 * r, cx + 1.35 * r, cy + 1.35 * r),
                      fill=(core[0], core[1], core[2], 255))
            d.ellipse((cx - 0.55 * r, cy - 0.55 * r, cx + 0.55 * r, cy + 0.55 * r),
                      fill=(255, 255, 255, 220))
        else:
            d.ellipse((cx - 2.0 * r, cy - 2.0 * r, cx + 2.0 * r, cy + 2.0 * r),
                      fill=(52, 52, 56, 255), outline=(38, 38, 42, 255),
                      width=max(1, int(r * 0.2)))
            d.ellipse((cx - 1.55 * r, cy - 1.55 * r, cx + 1.55 * r, cy + 1.55 * r),
                      fill=(44, 44, 48, 255))
    return sprite, centers


def paste_traffic_light(im, lamp_r, lit, cx, cy_housing_center, angle=0.0,
                        occlusion=0.0):
    """把交通灯精灵贴到场景上（angle 为整体旋转角度，occlusion 为灯珠遮挡比例）。

    返回灯珠中心在场景中的坐标 (gx, gy)；lit='' 表示三灯全灭（无 GT）。
    """
    sprite, centers = make_light_sprite(lamp_r, lit)
    if abs(angle) > 0.01:
        rot = sprite.rotate(angle, resample=Image.BICUBIC, expand=True)
    else:
        rot = sprite
    # 精灵图中心对应 housing 中心
    px = int(round(cx - rot.width / 2.0))
    py = int(round(cy_housing_center - rot.height / 2.0))
    im.paste(rot, (px, py), rot)
    # 灯珠中心：以精灵图中心为旋转中心做坐标变换（PIL 的 rotate 是逆时针，屏幕 y 向下）
    sw, sh = sprite.size
    sx_c, sy_c = sw / 2.0, sh / 2.0
    gx, gy = cx, cy_housing_center
    ang = np.deg2rad(angle)
    if lit in ('RED', 'YELLOW', 'GREEN'):
        idx = ('RED', 'YELLOW', 'GREEN').index(lit)
        ox = centers[idx][0] - sx_c
        oy = centers[idx][1] - sy_c
        rx = ox * np.cos(ang) + oy * np.sin(ang)
        ry = -ox * np.sin(ang) + oy * np.cos(ang)
        gx = cx + rx
        gy = cy_housing_center + ry
    return int(round(gx)), int(round(gy))


def draw_pole(im, cx, y_top, y_bottom):
    d = ImageDraw.Draw(im)
    d.rectangle((cx - 2, y_top, cx + 2, y_bottom), fill=(62, 62, 66))


def add_red_sign_distractor(im, cx, cy, size=52):
    """右侧放一块红八边形路标（B1 STOP 样式），用于验证灯箱校验能排除它。"""
    d = ImageDraw.Draw(im)
    # 白纸
    d.rectangle((cx - size // 2 - 6, cy - size // 2 - 6,
                 cx + size // 2 + 6, cy + size // 2 + 6), fill=(240, 240, 238))
    pts = []
    for k in range(8):
        a = np.deg2rad(22.5 + 45 * k)
        pts.append((cx + size * 0.5 * np.cos(a), cy + size * 0.5 * np.sin(a)))
    d.polygon(pts, fill=(205, 40, 45))
    d.polygon([(cx + (x - cx) * 0.82, cy + (y - cy) * 0.82) for (x, y) in pts],
              fill=(240, 240, 238))
    d.polygon([(cx + (x - cx) * 0.72, cy + (y - cy) * 0.72) for (x, y) in pts],
              fill=(205, 40, 45))


def add_green_bush_distractor(im, cx, cy, size=60):
    """左侧放一丛绿色植物（绿色干扰物）。"""
    d = ImageDraw.Draw(im)
    rng = np.random.RandomState(7)
    for _ in range(9):
        dx = int(rng.randint(-size // 2, size // 2))
        dy = int(rng.randint(-size // 2, size // 2))
        rad = int(rng.randint(size // 7, size // 4))
        col = (int(rng.randint(25, 55)), int(rng.randint(120, 160)),
               int(rng.randint(35, 60)))
        d.ellipse((cx + dx - rad, cy + dy - rad, cx + dx + rad, cy + dy + rad),
                  fill=col)


def add_yellow_sign_distractor(im, cx, cy, size=54):
    """黄色菱形路标干扰物。"""
    d = ImageDraw.Draw(im)
    pts = [(cx, cy - size // 2), (cx + size // 2, cy), (cx, cy + size // 2),
           (cx - size // 2, cy)]
    d.polygon(pts, fill=(30, 30, 30))
    pts2 = [(cx, cy - size * 0.42), (cx + size * 0.42, cy),
            (cx, cy + size * 0.42), (cx - size * 0.42, cy)]
    d.polygon(pts2, fill=(240, 205, 40))


def apply_brightness(img, factor):
    arr = np.asarray(img, dtype=np.float32) * factor
    return Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8))


def apply_noise(img, sigma, seed=1):
    arr = np.asarray(img, dtype=np.float32)
    rng = np.random.RandomState(seed)
    arr = arr + rng.normal(0, sigma, arr.shape)
    return Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8))


# 场景规格：name -> dict(kind, lit, lamp_r, day, angle, occlusion, brightness,
#                        blur, noise, distractors, bg_only)
def scene_specs():
    S = []
    base = dict(kind='traffic', lit='RED', lamp_r=8, day=True, angle=0.0,
                occlusion=0.0, brightness=1.0, blur=0.0, noise=0.0,
                distractors=(), cx=150, cy=92)
    def add(name, **kw):
        d = dict(base)
        d.update(kw)
        d['name'] = name
        S.append(d)
    # --- 标准三色 ---
    add('红_near', lit='RED')
    add('绿_near', lit='GREEN')
    add('黄_near', lit='YELLOW')
    # --- 距离 / 灯径 ---
    add('红_mid', lit='RED', lamp_r=6)
    add('红_far', lit='RED', lamp_r=5)
    add('红_veryfar', lit='RED', lamp_r=3.5)
    add('绿_far', lit='GREEN', lamp_r=5)
    add('黄_far', lit='YELLOW', lamp_r=5)
    # --- 姿态 / 遮挡 ---
    add('红_倾斜10度', lit='RED', angle=10.0)
    add('红_倾斜20度', lit='RED', angle=20.0)
    add('红_遮挡30', lit='RED', occlusion=0.3)
    add('红_遮挡50', lit='RED', occlusion=0.5)
    add('红_画面边', lit='RED', cx=300, cy=70)
    # --- 光照 / 画质 ---
    add('红_暗光', lit='RED', brightness=0.62)
    add('红_强光', lit='RED', brightness=1.28)
    add('红_模糊', lit='RED', blur=1.4)
    add('红_噪声', lit='RED', noise=9.0)
    add('绿_暗光', lit='GREEN', brightness=0.7)
    # --- 干扰物 ---
    add('红_带红路标干扰', lit='RED', distractors=('red_sign',))
    add('绿_带绿植干扰', lit='GREEN', distractors=('green_bush',))
    add('黄_带黄路标干扰', lit='YELLOW', distractors=('yellow_sign',))
    add('双灯_近红远绿', lit='RED', distractors=('green_second',))
    # --- 无灯场景（虚警测试） ---
    add('无灯_白天', bg_only=True, day=True)
    add('无灯_夜间', bg_only=True, day=False)
    add('无灯_三灯全灭', lit='', lamp_r=8)
    add('无灯_只有灯箱无灯', lit='', lamp_r=6, cx=40)
    return S


def build_scene(spec):
    """按规格生成一帧场景。返回 (PIL Image, gt)。

    gt: None 或 dict(color='RED', center=(gx,gy), r=lamp_r)
    """
    day = spec['day']
    im = make_base_scene(day=day)
    w, h = im.size
    gt = None
    lit = spec['lit']
    lamp_r = spec['lamp_r']
    cx = spec['cx']
    angle = spec['angle']
    # 灯杆（从灯箱下方到地面远处）
    if not spec.get('bg_only') or spec.get('pole', True):
        housing_center_y = spec['cy']
        box_h = 15.6 * lamp_r
        pole_top = int(housing_center_y + box_h / 2)
        pole_bottom = min(h, max(pole_top + 4, 200))
        if pole_bottom > pole_top:
            draw_pole(im, cx, pole_top, pole_bottom)
    if not spec.get('bg_only'):
        gx, gy = paste_traffic_light(im, lamp_r, lit if lit else '', cx,
                                     spec['cy'], angle=angle)
        if lit:
            gt = dict(color=lit, center=(gx, gy), r=lamp_r)
        # 部分遮挡：在灯珠右侧盖一根竖直深色杆（树枝/灯杆），剩余灯珠仍连通
        if spec['occlusion'] > 0 and lit:
            cover_w = max(2, int(round(4.0 * lamp_r * spec['occlusion'])))
            d = ImageDraw.Draw(im)
            d.rectangle((gx + 2.0 * lamp_r - cover_w, gy - 3.0 * lamp_r,
                         gx + 2.0 * lamp_r, gy + 3.0 * lamp_r),
                        fill=(30, 31, 35))
    # 干扰物
    for dst in spec['distractors']:
        if dst == 'red_sign':
            add_red_sign_distractor(im, 268, 78, size=50)
        elif dst == 'green_bush':
            add_green_bush_distractor(im, 44, 72, size=64)
        elif dst == 'yellow_sign':
            add_yellow_sign_distractor(im, 268, 76, size=52)
        elif dst == 'green_second':
            # 远处（更小）另一个方向的绿灯：期望优先识别近处更大的红灯
            gx2, gy2 = paste_traffic_light(im, 4, 'GREEN', 250, 58)
    # 光照/画质
    if spec['brightness'] != 1.0:
        im = apply_brightness(im, spec['brightness'])
    if spec['blur'] > 0:
        im = im.filter(ImageFilter.GaussianBlur(spec['blur']))
    if spec['noise'] > 0:
        im = apply_noise(im, spec['noise'],
                     seed=sum(ord(ch) for ch in spec['name']) % 10000)
    return im, gt


# ===========================================================================
# 四、验证 + 标注输出
# ===========================================================================
def annotate_scene(im, best, cands, gt, path):
    """在场景图上画检测结果并保存。"""
    out = im.copy()
    d = ImageDraw.Draw(out)
    if gt is not None:
        gx, gy = gt['center']
        rr = max(4, int(gt['r'] * 2.4))
        d.ellipse((gx - rr, gy - rr, gx + rr, gy + rr), outline=(0, 128, 255), width=1)
        d.text((max(2, gx - rr), max(2, gy - rr - 11)), 'GT:' + gt['color'],
               fill=(0, 128, 255))
    if best is not None:
        x, y, w, h = best['rect']
        d.rectangle((x, y, x + w, y + h), outline=(0, 255, 0), width=2)
        d.text((max(2, x - 10), max(2, y - 20)),
               '%s px=%d fill=%.2f' % (best['color'], best['pixels'], best['fill']),
               fill=(0, 255, 0))
    else:
        d.text((4, 4), 'NO LIGHT', fill=(255, 0, 0))
    if LIGHT_SHOW_DEBUG and best is not None:
        x, y, w, h = best['rect']
        cxx = x + w * 0.5
        cyy = y + h * 0.5
        rr = max(w, h) * 0.5 * LIGHT_HOUSING_RING
        d.ellipse((cxx - rr, cyy - rr, cxx + rr, cyy + rr),
                  outline=(255, 180, 0), width=1)
    out.save(path)


def match_gt(best, gt):
    """检测结果与 GT 比较：颜色一致 + 灯珠中心距离 < 1.5*max(r) 才算对。"""
    if best is None:
        return 'OK' if gt is None else 'MISS'
    if gt is None:
        return 'FP'
    if best['color'] != gt['color']:
        return 'WRONG_COLOR'
    x, y, w, h = best['rect']
    cx = x + w * 0.5
    cy = y + h * 0.5
    gx, gy = gt['center']
    dist = float(np.hypot(cx - gx, cy - gy))
    r_det = max(w, h) * 0.5
    if dist <= 1.5 * max(gt['r'], r_det):
        return 'OK'
    return 'WRONG_POS'


def run_synthetic_validation(rep):
    specs = scene_specs()
    rows = []
    t0 = time.time()
    rep('=' * 78)
    rep('一、合成交通灯场景验证（%d 个场景）' % len(specs))
    rep('=' * 78)
    rep('%-16s %-9s %-9s %-6s %-30s' %
        ('scene', 'GT', 'detected', 'result', 'detail'))
    for spec in specs:
        im, gt = build_scene(spec)
        rgb = np.asarray(im, dtype=np.uint8)
        best, cands = detect_lights(rgb)
        res = match_gt(best, gt)
        rows.append(dict(name=spec['name'], gt=(gt['color'] if gt else 'NONE'),
                         pred=(best['color'] if best else 'NONE'),
                         result=res, spec=spec, best=best))
        detail = ''
        if best is not None:
            detail = 'rect=%s px=%d fill=%.2f bright=%d house=%.2f' % (
                str(best['rect']), best['pixels'], best['fill'],
                best['bright_n'], best['housing'])
        rep('%-16s %-9s %-9s %-6s %-30s' %
            (spec['name'], rows[-1]['gt'], rows[-1]['pred'], res, detail))
        annotate_scene(im, best, cands, gt,
                       os.path.join(OUT_DIR, '交通灯_%s.png' % spec['name']))
    dt = time.time() - t0

    lit = [r for r in rows if r['gt'] != 'NONE']
    none = [r for r in rows if r['gt'] == 'NONE']
    ok_lit = [r for r in lit if r['result'] == 'OK']
    miss = [r for r in lit if r['result'] == 'MISS']
    wrong = [r for r in lit if r['result'] in ('WRONG_COLOR', 'WRONG_POS')]
    fp = [r for r in none if r['result'] == 'FP']
    # 最小可检测灯径
    far_rows = [r for r in lit if 'far' in r['name'] or 'mid' in r['name']]
    min_r = None
    for r in far_rows:
        if r['result'] == 'OK':
            if min_r is None or r['spec']['lamp_r'] < min_r:
                min_r = r['spec']['lamp_r']
    rep('')
    rep('汇总：有灯场景 %d 个 → 检出并定位正确 %d（%.1f%%），漏检 %d，错色/错位 %d'
        % (len(lit), len(ok_lit), 100.0 * len(ok_lit) / max(len(lit), 1),
           len(miss), len(wrong)))
    rep('      无灯场景 %d 个 → 误检 %d（%.1f%%）'
        % (len(none), len(fp), 100.0 * len(fp) / max(len(none), 1)))
    rep('      颜色准确率（检出样本中颜色正确比例）：%.1f%%'
        % (100.0 * len(ok_lit) / max(len(ok_lit) + len(wrong), 1)))
    lamp_d_px = int(round(4 * min_r)) if min_r else 0
    rep('      灯径测试：最小可稳定检测的亮灯圆盘直径 %d px'
        '（规格半径 %s，实际灯盘半径=2×规格；QVGA 320 宽，约占画面 %.1f%%）'
        % (lamp_d_px, str(min_r), 100.0 * lamp_d_px / 320))
    rep('      合成场景集检测总用时 %.2f s（含生成场景，PC 侧）' % dt)
    # 按维度统计
    def stat_by(key, value):
        sub = [r for r in lit if r['spec'].get(key) == value]
        return sum(1 for r in sub if r['result'] == 'OK'), len(sub)
    rep('')
    rep('分组统计：')
    rep('  暗光(brightness<=0.7)：%d/%d' % stat_by('brightness', 0.62))
    rep('  倾斜(angle>=10)：%d/%d'
        % (sum(1 for r in lit if r['spec']['angle'] >= 10 and r['result'] == 'OK'),
           sum(1 for r in lit if r['spec']['angle'] >= 10)))
    rep('  带干扰物：%d/%d'
        % (sum(1 for r in lit if r['spec']['distractors'] and r['result'] == 'OK'),
           sum(1 for r in lit if r['spec']['distractors'])))
    rep('')
    rep('失败样例：')
    bad = [r for r in rows if r['result'] not in ('OK',)]
    if not bad:
        rep('  （无）')
    for r in bad:
        rep('  %-16s GT=%-8s pred=%-8s result=%s'
            % (r['name'], r['gt'], r['pred'], r['result']))
    rep('')
    rep('细节说明：')
    rep('  - OK = 颜色一致且灯珠中心偏差 < 1.5×灯半径；MISS=漏检；FP=无灯场景误检；')
    rep('  - 「遮挡50%」失败是预期行为：剩余灯珠填充率低于 LIGHT_MIN_FILL，宁可漏检不误判；')
    rep('    真实路口红灯被树枝/灯杆挡一半时应降速确认或靠连续帧+多帧确认兜底。')
    rep('  - WRONG_COLOR=检到但灯色错；WRONG_POS=颜色对但位置偏；')
    rep('  - 每个场景的标注图在 02-原型验证/输出/交通灯_<场景名>.png。')
    return rows


# ===========================================================================
# 五、导出离线仿真序列帧（QVGA，带底部黑线，供 05-离线仿真 使用）
# ===========================================================================
def _render_sim_frame(lit, lamp_r=8, day=True):
    """生成一帧可跑巡线+红绿灯的 QVGA 仿真画面（无标注）。"""
    spec = dict(kind='traffic', name='sim', lit=lit, lamp_r=lamp_r, day=day,
                angle=0.0, occlusion=0.0, brightness=1.0, blur=0.0, noise=0.0,
                distractors=(), cx=150, cy=92)
    im, gt = build_scene(spec)
    return im


def _write_sequence(dirname, frames, rep):
    os.makedirs(dirname, exist_ok=True)
    for i, im in enumerate(frames):
        im.save(os.path.join(dirname, 'frame_%03d.png' % i))
    rep('  %-28s %2d 帧 -> %s' % (os.path.basename(dirname), len(frames), dirname))


def export_sim_sequences(rep):
    rep('')
    rep('=' * 78)
    rep('二、导出离线仿真序列帧（QVGA 320×240，带底部黑线）')
    rep('=' * 78)
    # 红 12 帧 → 绿 18 帧：验证「红灯停 → 绿灯恢复」
    seq_red_green = ([_render_sim_frame('RED') for _ in range(12)] +
                     [_render_sim_frame('GREEN') for _ in range(18)])
    _write_sequence(os.path.join(OUT_DIR, '交通灯_序列_红转绿'), seq_red_green, rep)
    seq_green = [_render_sim_frame('GREEN') for _ in range(20)]
    _write_sequence(os.path.join(OUT_DIR, '交通灯_序列_全绿'), seq_green, rep)
    seq_yellow = [_render_sim_frame('YELLOW') for _ in range(20)]
    _write_sequence(os.path.join(OUT_DIR, '交通灯_序列_黄灯'), seq_yellow, rep)
    seq_none = [_render_sim_frame('') for _ in range(20)]
    _write_sequence(os.path.join(OUT_DIR, '交通灯_序列_无灯'), seq_none, rep)
    # 远灯（灯径 r=5）：验证远距离可识别
    seq_far = [_render_sim_frame('RED', lamp_r=5) for _ in range(20)]
    _write_sequence(os.path.join(OUT_DIR, '交通灯_序列_远红'), seq_far, rep)
    rep('')
    rep('仿真运行方式（在 05-离线仿真 目录）：')
    rep('  python run_sign_sequence_sim.py --script "..\\03-K210脚本\\recognize_sign_k210.py" \\')
    rep('      --frames-dir "..\\02-原型验证\\输出\\交通灯_序列_红转绿" --out "输出\\traffic_light_red_green"')


# ===========================================================================
# 六、真实照片模式
# ===========================================================================
def export_priority_frames(rep):
    """导出「红灯/绿灯 + 掉头路标同框」两帧：验证交通灯与路标动作的优先级。

    帧内容：城市道路（提亮灰色背景，避免深色路面与黑白路标连成一片）+ 交通灯 +
    右侧白纸上的 B2 掉头路标（老师样例）。对应仿真预期：
      - 红灯 + 掉头路标 → 应停车（start=1），不执行掉头动作码 2；
      - 绿灯 + 掉头路标 → 应绿灯通行，随后按路标执行掉头（start=2）。
    """
    try:
        import sign_classify as sc
    except Exception as e:
        rep('  （跳过优先级测试帧：导入 sign_classify 失败 %s）' % e)
        return
    try:
        sign_rgb = sc.load_rgb('B2')
        box = [t for t in sc.TARGETS if t[0] == 'B2'][0][2]
        x, y, w, h = box
        side = max(w, h)
        x0 = max(0, x + w // 2 - side // 2)
        y0 = max(0, y + h // 2 - side // 2)
        crop = Image.fromarray(sign_rgb).crop((x0, y0, x0 + side, y0 + side))
    except Exception as e:
        rep('  （跳过优先级测试帧：读取 B2 路标失败 %s）' % e)
        return
    for lit, fname in (('RED', '交通灯_优先级_红灯加掉头路标.png'),
                       ('GREEN', '交通灯_优先级_绿灯加掉头路标.png')):
        spec = dict(kind='traffic', name='priority', lit=lit, lamp_r=8, day=True,
                    angle=0.0, occlusion=0.0, brightness=1.0, blur=0.0, noise=0.0,
                    distractors=(), cx=130, cy=92)
        im, gt = build_scene(spec)
        # 提亮灰色背景（路面/建筑），避免深色路面与黑白路标连成一片；
        # 饱和灯色与黑灯箱不受影响（黑灯箱提亮后仍是暗色）。
        arr = np.asarray(im, dtype=np.float32)
        mx = arr.max(axis=2)
        mn = arr.min(axis=2)
        grey = (mx - mn) < 36
        arr[grey] = np.clip(arr[grey] * 1.55 + 20, 0, 255)
        im = Image.fromarray(arr.astype(np.uint8))
        # B2 黑白路标印在白纸上：外面留白边，避免与背景连成一片
        card = Image.new('RGB', (100, 100), (245, 245, 243))
        card.paste(crop.resize((76, 76), Image.BILINEAR), (12, 12))
        im.paste(card, (215, 0))
        im.save(os.path.join(OUT_DIR, fname))
        rep('  %-28s -> %s' % (fname, os.path.join(OUT_DIR, fname)))


def run_on_images(paths, rep):
    rep('=' * 78)
    rep('真实照片检测模式（%d 张）' % len(paths))
    rep('=' * 78)
    for p in paths:
        try:
            im = Image.open(p).convert('RGB')
        except Exception as e:
            rep('%s 打开失败：%s' % (p, e))
            continue
        rgb = np.asarray(im, dtype=np.uint8)
        best, cands = detect_lights(rgb)
        rep('%-40s → %s' % (os.path.basename(p),
                            ('%s px=%d rect=%s' % (best['color'], best['pixels'],
                                                   best['rect'])) if best else 'NO LIGHT'))
        base = os.path.splitext(os.path.basename(p))[0]
        annotate_scene(im, best, cands, None,
                       os.path.join(OUT_DIR, '交通灯_%s.png' % base))


# ===========================================================================
# 主流程
# ===========================================================================
class Reporter(object):
    def __init__(self, path):
        self.lines = []
        self.path = path

    def __call__(self, text=''):
        try:
            print(text)
        except UnicodeEncodeError:
            print(text.encode('gbk', 'replace').decode('gbk'))
        self.lines.append(text)

    def save(self):
        with open(self.path, 'w', encoding='utf-8') as f:
            f.write('\n'.join(self.lines) + '\n')


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    rep = Reporter(os.path.join(OUT_DIR, '交通灯_结果.txt'))
    rep('交通灯识别 PC 原型验证结果（traffic_light_read.py 自动生成）')
    rep('算法：LAB 颜色阈值 + 连通域亮圆斑 + 形状/填充率/面积过滤 + 亮度校验 + 灯箱校验')
    rep('LAB：标准 sRGB→CIELAB(D65)，L 0~100、a/b 有符号（与 CanMV imlib 约定一致）')
    rep('CONFIG：ROI=%s' % (LIGHT_ROI,))
    rep('        RED=%s YELLOW=%s GREEN=%s' % (THRESH_LIGHT_RED, THRESH_LIGHT_YELLOW,
                                              THRESH_LIGHT_GREEN))
    rep('        min_pixels=%d min_area=%d fill>=%.2f aspect=[%.2f,%.2f] 灯箱环采样=%d点暗比例>=%.2f'
        % (LIGHT_MIN_PIXELS, LIGHT_MIN_AREA, LIGHT_MIN_FILL,
           LIGHT_ASPECT_MIN, LIGHT_ASPECT_MAX, LIGHT_HOUSING_SAMPLES,
           LIGHT_HOUSING_DARK_FRAC))
    rep('')
    imgs = [a for a in sys.argv[1:] if not a.startswith('--')]
    if imgs:
        run_on_images(imgs, rep)
    else:
        run_synthetic_validation(rep)
        export_sim_sequences(rep)
        rep('')
        rep('=' * 78)
        rep('三、导出「交通灯优先级」测试帧（红/绿灯 + B2 掉头路标同框）')
        rep('=' * 78)
        export_priority_frames(rep)
    rep('')
    rep('结果文件：%s' % rep.path)
    rep.save()
    print('\n结果已写入: %s' % rep.path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
