# -*- coding: utf-8 -*-
"""压力表读数 PC 原型（numpy + Pillow，不依赖 OpenCV）。

与 K210 板端 recognize_gauge_k210.py 同构的算法链路：
  1. 表盘定位（find_face）：灰度亮区（白色表盘面）连通域粗定位表盘圆 —— 面积大、
     外接框近正方、填充率接近 π/4 的一块；再用“沿射线找白面->黑表圈最大负梯度点 +
     代数圆拟合（迭代剪除离群点）”把圆心/R 精修到 ~1px。
  2. 指针角度（needle_angle）：以精修圆心为中心做极坐标扫描，对每个角度统计
     r∈[0.16R,0.72R] 上的“暗像素比例”—— 指针细长且从轴心伸到约 0.7R，暗比例最高
     （尾部配重只到 ~0.44R，数字/刻度只占一段半径，暗比例明显低）。粗扫 0.5°，
     在最暗方向附近 ±1° 内以 0.05° 细分，最后抛物线插值到亚度精度。
  3. 角度->示值：本表 0 刻度在 225°、满量程 0.6 在 135°（顺时针跨 270°），
     即 value = ((θ - 225) % 360) / (270 / 0.6) = ((θ-225)%360)/450  (MPa)。
     屏幕角度约定 θ = atan2(dx, -dy)，12 点方向为 0°、顺时针增大。
  4. 刻度自校准（tick_calibration，可选）：在 r∈[0.80R,0.88R] 扫暗比例找 31 条
     细刻度，找相邻刻度最大空档（本表 0.6 与 0 之间是 90° 空档，其余 9°）；
     空档起点是 0.6 满量程刻度，故 zero_deg = 空档起点 + 90°。用于不依赖假设常数的
     独立校验（PC 侧对 A1 有效；A3 表盘太小/太暗时自动放弃）。

自检：
  & <python> gauge_read.py            # A1/A3 读数 + 标注图
  & <python> gauge_read.py --verify   # 追加旋转/亮度/缩放稳定性实验并打印结果表
"""
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageEnhance

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from marker_decode import otsu  # 复用 PC 原型工具（纯 numpy Otsu）

# ============================ CONFIG（标定常数） ============================
CAL_ZERO_DEG = 225.0       # 0 MPa 对应的屏幕角度（12 点=0°，顺时针）
CAL_SPAN_DEG = 270.0       # 0 -> 满量程扫过的角度
CAL_FULL_SCALE = 0.6       # 满量程 MPa（表盘丝印 0~0.6 MPa）
DEG_PER_MPA = CAL_SPAN_DEG / CAL_FULL_SCALE   # 450 °/MPa

DARK_REL = 0.85            # 指针暗阈值 = 表盘区 Otsu * DARK_REL
DARK_MIN, DARK_MAX = 45, 150
TICK_DARK_REL = 1.15       # 刻度环扫描用的暗阈值相对 Otsu 的倍数（比指针宽）

NEEDLE_R0, NEEDLE_R1 = 0.18, 0.64   # 指针采样半径范围（单位 R；避开数字环 0.65~0.72）
NEEDLE_NR = 24             # 指针采样半径点数
NEEDLE_COARSE_N = 720      # 粗扫角度数（0.5°/步）
NEEDLE_FINE_STEP = 0.05    # 细扫步长（度）
NEEDLE_VALID_FRAC = 0.45   # 指针方向暗比例低于此值视为本帧指针无效
NEEDLE_PLATEAU_TOL = 0.02  # 暗比例“峰值平台”容差：取平台角度的圆周质心作为指针角

TICK_R0, TICK_R1 = 0.80, 0.88      # 细刻度环（长/短刻度都在这一圈）
TICK_N = 1440              # 刻度扫描角度数（0.25°/步）
TICK_SEG_THR = 0.35        # 刻度峰判定阈值（暗比例）
TICK_GAP_OK = (65.0, 125.0)        # 合法 90° 空档容差（考虑透视/漏检）

FACE_DS = 4                # find_face 降采样倍数
FACE_BRIGHT_REL = 0.98     # find_face 亮阈值 = 全图 Otsu * FACE_BRIGHT_REL
FACE_MIN_FRAC = 0.004      # 候选亮块最小面积占比


# ============================ 基础工具 ============================
def load_gray(path):
    """返回 (灰度 float32 ndarray, RGB PIL.Image)。"""
    im = Image.open(path).convert('L')
    rgb = Image.open(path).convert('RGB')
    return np.asarray(im, dtype=np.float32), rgb


def bilinear(gray, xs, ys):
    """向量化双线性采样；越界点夹到边界（等价于外扩边缘）。"""
    h, w = gray.shape
    xs = np.asarray(xs, dtype=np.float64)
    ys = np.asarray(ys, dtype=np.float64)
    x0 = np.clip(np.floor(xs).astype(np.int32), 0, w - 2)
    y0 = np.clip(np.floor(ys).astype(np.int32), 0, h - 2)
    fx = np.clip(xs - x0, 0.0, 1.0)
    fy = np.clip(ys - y0, 0.0, 1.0)
    g00 = gray[y0, x0]
    g01 = gray[y0, x0 + 1]
    g10 = gray[y0 + 1, x0]
    g11 = gray[y0 + 1, x0 + 1]
    return (g00 * (1 - fx) * (1 - fy) + g01 * fx * (1 - fy) +
            g10 * (1 - fx) * fy + g11 * fx * fy)


def region_otsu(gray, cx, cy, R, frac=0.9):
    """统计表盘圆内像素的 Otsu 阈值（用于自适应暗/亮阈值）。"""
    h, w = gray.shape
    R = float(R)
    x0 = max(0, int(cx - frac * R))
    x1 = min(w, int(cx + frac * R) + 1)
    y0 = max(0, int(cy - frac * R))
    y1 = min(h, int(cy + frac * R) + 1)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return 128.0, 100.0
    sub = gray[y0:y1, x0:x1]
    step = max(1, int(min(sub.shape) / 90))
    vals = sub[::step, ::step]
    return otsu(vals.ravel())


# ============================ 1. 表盘定位 ============================
def _flood_components(mask):
    """4 邻域连通域标记（纯 Python 栈）；调用前务必降采样。"""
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
            for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                ny, nx = y + dy, x + dx
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not labels[ny, nx]:
                    labels[ny, nx] = cur
                    stack.append((ny, nx))
    return labels, cur


def find_face_coarse(gray, ds=FACE_DS, bright_thresh=None):
    """亮区连通域粗定位表盘：返回 (cx, cy, R) 或 None。"""
    if bright_thresh is None:
        h, w = gray.shape
        step = max(1, int(min(h, w) / 120))
        bright_thresh = max(70.0, otsu(gray[::step, ::step].ravel()) * FACE_BRIGHT_REL)
    small = gray[::ds, ::ds]
    mask = small > bright_thresh
    mask[:2, :] = False
    mask[-2:, :] = False
    mask[:, :2] = False
    mask[:, -2:] = False
    labels, n = _flood_components(mask)
    best, best_score = None, -1.0
    min_area = gray.size / float(ds * ds) * FACE_MIN_FRAC
    for i in range(1, n + 1):
        ys, xs = np.nonzero(labels == i)
        area = len(xs)
        if area < min_area:
            continue
        w = xs.max() - xs.min() + 1
        h = ys.max() - ys.min() + 1
        if w <= 0 or h <= 0:
            continue
        aspect = min(w, h) / float(max(w, h))
        fill = area / float(w * h)
        # 圆盘：外接框近正方、填充率接近 π/4≈0.785；白纸/背景矩形填充率明显更高
        circularity = aspect * math.exp(-((fill - math.pi / 4.0) ** 2) / 0.02)
        score = area * circularity
        if score > best_score:
            best_score, best = score, (xs, ys, area, w, h)
    if best is None:
        return None
    xs, ys, area, w, h = best
    cx = (xs.min() + xs.max()) / 2.0 * ds
    cy = (ys.min() + ys.max()) / 2.0 * ds
    R = max(w, h) / 2.0 * ds
    return cx, cy, R


def _fit_circle(pts):
    """代数最小二乘圆拟合（Kasa）。"""
    x = pts[:, 0]
    y = pts[:, 1]
    A = np.stack([x, y, np.ones_like(x)], axis=1)
    b = -(x ** 2 + y ** 2)
    sol, _res, _rank, _sv = np.linalg.lstsq(A, b, rcond=None)
    cx = -sol[0] / 2.0
    cy = -sol[1] / 2.0
    r = math.sqrt(max(cx * cx + cy * cy - sol[2], 1.0))
    return cx, cy, r


def refine_circle(gray, cx, cy, R, n_deg=360, lo=0.88, hi=1.12, iters=4):
    """沿射线找“白表盘面 -> 黑表圈”最大负梯度边界点，圆拟合精修圆心/R。

    黑表圈在表盘外缘一圈，是整幅图里最强的亮->暗径向跳变；数字/刻度只在局部、
    且尺度远小于 R，用“迭代剪除 50% 离群点”即可剔除反光/指针干扰。
    """
    h, w = gray.shape
    fs = np.arange(lo, hi, 0.004)
    for _ in range(iters):
        th = np.linspace(0.0, 2 * math.pi, n_deg, endpoint=False)
        xs = cx + (fs[None, :] * R) * np.sin(th)[:, None]
        ys = cy - (fs[None, :] * R) * np.cos(th)[:, None]
        vals = bilinear(gray, xs, ys)          # (n_deg, len(fs))
        grad = np.diff(vals, axis=1)
        j = np.argmin(grad, axis=1)
        gmin = grad[np.arange(n_deg), j]
        keep = gmin < -18.0
        if keep.sum() < 40:
            return cx, cy, R
        idx = np.nonzero(keep)[0]
        pts = np.stack([xs[idx, j[idx]], ys[idx, j[idx]]], axis=1)
        P = pts
        for _ in range(8):
            a, b, r = _fit_circle(P)
            d = np.abs(np.hypot(P[:, 0] - a, P[:, 1] - b) - r)
            keep2 = d < max(2.0, float(np.percentile(d, 50)))
            if keep2.sum() < 50:
                break
            P = P[keep2]
        cx, cy, R = _fit_circle(P)
    return cx, cy, R


def find_face(gray, ds=FACE_DS, bright_thresh=None, refine=True):
    """表盘定位总入口：返回 (cx, cy, R)。失败抛 ValueError。"""
    face = find_face_coarse(gray, ds=ds, bright_thresh=bright_thresh)
    if face is None:
        raise ValueError('表盘未找到（亮区连通域粗定位失败）')
    if refine:
        face = refine_circle(gray, *face)
    return face


# ============================ 2. 指针角度 ============================
def _plateau_centroid(deg, frac, tol):
    """在暗比例曲线里取“最高平台”的圆周质心角（比 argmax 稳定：指针有一定宽度）。"""
    n = len(frac)
    mx = float(frac.max())
    m = frac >= mx - tol
    k = int(np.argmax(frac))
    i = k
    cnt = 0
    while m[(i - 1) % n] and cnt < n:
        i -= 1
        cnt += 1
    j = k
    cnt = 0
    while m[(j + 1) % n] and (j - i) < n:
        j += 1
        cnt += 1
    idx = np.arange(i, j + 1) % n
    if len(idx) < 1:
        return float(deg[k] % 360.0)
    ang = np.radians(np.asarray(deg)[idx])
    s = float(np.sin(ang).mean())
    c = float(np.cos(ang).mean())
    return math.degrees(math.atan2(s, c)) % 360.0


def needle_angle(gray, cx, cy, R, dark_thr):
    """极坐标扫指针：返回 dict(deg, dark_frac, valid)。"""
    def scan(deg_list, n_r):
        th = np.radians(np.asarray(deg_list, dtype=np.float64))
        rr = np.linspace(NEEDLE_R0, NEEDLE_R1, n_r) * R
        xs = cx + np.sin(th)[:, None] * rr[None, :]
        ys = cy - np.cos(th)[:, None] * rr[None, :]
        v = bilinear(gray, xs, ys)
        dark = (v < dark_thr)
        return dark.mean(axis=1), v.mean(axis=1)

    # 粗扫：0.5°/步，取最高暗比例平台质心（避免指针边缘/单像素噪声偏置）
    coarse_deg = np.arange(0.0, 360.0, 360.0 / NEEDLE_COARSE_N)
    frac, _mg = scan(coarse_deg, NEEDLE_NR)
    deg0 = _plateau_centroid(coarse_deg, frac, NEEDLE_PLATEAU_TOL)
    best_frac0 = float(frac.max())
    # 细扫：平台质心 ±2.5° 内 0.05°/步，再取一次平台质心作为指针角
    fine_deg = deg0 + np.arange(-2.5, 2.5 + 1e-9, NEEDLE_FINE_STEP)
    fine_frac, fine_mg = scan(fine_deg, NEEDLE_NR)
    deg = _plateau_centroid(fine_deg, fine_frac, NEEDLE_PLATEAU_TOL)
    best_frac = float(fine_frac.max())
    j = int(np.argmax(fine_frac))
    return {
        'deg': deg,
        'dark_frac': best_frac,
        'dark_frac_coarse': best_frac0,
        'mean_gray': float(fine_mg[j]),
        'valid': best_frac >= NEEDLE_VALID_FRAC,
    }


# ============================ 3. 刻度自校准（可选独立校验） ============================
def _dark_profile(gray, cx, cy, R, dark_thr, f0, f1, n_r, n_deg):
    th = np.radians(np.arange(n_deg) * 360.0 / n_deg)
    rr = np.linspace(f0, f1, n_r) * R
    xs = cx + np.sin(th)[:, None] * rr[None, :]
    ys = cy - np.cos(th)[:, None] * rr[None, :]
    v = bilinear(gray, xs, ys)
    return (v < dark_thr).mean(axis=1)


def tick_calibration(gray, cx, cy, R, otsu_val):
    """找 31 条刻度里的最大空档（0.6 与 0 之间 90°），返回 (zero_deg, angles) 或 None。

    规则：空档起点(顺时针)是 0.6 满量程刻度，所以 zero = 空档起点 + 90°。
    对 A1 这类表盘占画面大的图有效；表盘太小/太暗时返回 None（调用方回退到常数）。
    """
    n = TICK_N
    tick_thr = int(max(otsu_val * TICK_DARK_REL, 90.0))
    prof = _dark_profile(gray, cx, cy, R, tick_thr, TICK_R0, TICK_R1, 13, n)
    sm = (prof + np.roll(prof, 1) + np.roll(prof, -1)) / 3.0
    mask = sm >= TICK_SEG_THR
    angles = []
    k = 0
    while k < n:
        if mask[k]:
            j = k
            while j < n and mask[j]:
                j += 1
            seg = np.arange(k, j)
            pk = seg[int(np.argmax(sm[seg]))]
            angles.append(pk * 360.0 / n)
            k = j
        else:
            k += 1
    if len(angles) < 12:
        return None
    angles.sort()
    gaps = []
    for i in range(len(angles)):
        a = angles[i]
        b = angles[(i + 1) % len(angles)]
        gaps.append(((b - a) % 360.0, a))
    gaps.sort(reverse=True)
    gap, gap_start = gaps[0]
    if not (TICK_GAP_OK[0] <= gap <= TICK_GAP_OK[1]):
        return None
    return (gap_start + 90.0) % 360.0, angles


# ============================ 4. 读数与标注 ============================
def angle_to_value(deg, zero_deg=CAL_ZERO_DEG):
    """角度 -> MPa（有符号：略微越过 0 刻度时为小负值；不做量程截断）。"""
    d = ((deg - zero_deg + 180.0) % 360.0) - 180.0
    return d / DEG_PER_MPA


def read_gauge(path, save_path=None, extra_zero=None, return_rgb=False):
    """读一张图。返回 dict（ok/reason/center/R/needle_deg/value/...）。

    value      = 有符号读数（MPa），指针略在 0 刻度另一侧时为负；
    value_clip = 截断到 [0, CAL_FULL_SCALE] 的正式汇报值；
    near_zero  = 读数在 0 刻度附近（|value|<0.03 MPa，即 0/360 环绕敏感区）。
    value_raw  = 按题面公式 ((θ-zero)%360)/450 的原始值（会环绕，仅作对照）。
    """
    gray, rgb = load_gray(path)
    res = {'ok': False, 'path': path}
    try:
        face = find_face(gray)
    except ValueError as e:
        res['reason'] = str(e)
        return res
    cx, cy, R = face
    otsu_val = region_otsu(gray, cx, cy, R)
    dark_thr = int(min(max(otsu_val * DARK_REL, DARK_MIN), DARK_MAX))
    nd = needle_angle(gray, cx, cy, R, dark_thr)
    zero = extra_zero if extra_zero is not None else CAL_ZERO_DEG
    value = angle_to_value(nd['deg'], zero)
    value_clip = min(max(value, 0.0), CAL_FULL_SCALE)
    value_raw = ((nd['deg'] - zero) % 360.0) / DEG_PER_MPA
    cal = tick_calibration(gray, cx, cy, R, otsu_val)
    res.update({
        'ok': nd['valid'],
        'reason': '' if nd['valid'] else '指针暗比例不足（可能无指针/过曝）',
        'center': (cx, cy), 'R': R,
        'otsu': otsu_val, 'dark_thr': dark_thr,
        'needle_deg': nd['deg'], 'dark_frac': nd['dark_frac'],
        'mean_gray': nd['mean_gray'],
        'value': value, 'value_clip': value_clip, 'value_raw': value_raw,
        'near_zero': abs(value) < 0.03,
        'zero_used': zero,
        'cal': cal,
    })
    if cal is not None:
        res['cal_zero'] = cal[0]
        res['cal_value'] = angle_to_value(nd['deg'], cal[0])
        res['cal_ticks'] = cal[1]
    if save_path:
        annotate(rgb, res, save_path)
    if return_rgb:
        res['rgb'] = rgb
    return res


def annotate(rgb, res, out_path):
    """标注：表盘圆、圆心、指针线、0 刻度参考线、读数文字。"""
    im = rgb.copy()
    dr = ImageDraw.Draw(im)
    if not res.get('ok'):
        dr.text((15, 15), 'NO GAUGE: %s' % res.get('reason', ''), fill=(255, 0, 0))
        im.save(out_path)
        return
    cx, cy = res['center']
    R = res['R']
    dr.ellipse([cx - R, cy - R, cx + R, cy + R], outline=(0, 255, 0), width=4)
    dr.ellipse([cx - 6, cy - 6, cx + 6, cy + 6], fill=(255, 0, 0))
    th = math.radians(res['needle_deg'])
    dr.line([cx, cy, cx + 0.92 * R * math.sin(th), cy - 0.92 * R * math.cos(th)],
            fill=(255, 0, 0), width=5)
    # 0 刻度参考线（蓝）
    th0 = math.radians(res['zero_used'])
    dr.line([cx, cy, cx + 0.92 * R * math.sin(th0), cy - 0.92 * R * math.cos(th0)],
            fill=(0, 128, 255), width=3)
    txt = 'P=%.3f MPa  needle=%.1f deg  R=%.0f' % (res['value_clip'], res['needle_deg'], R)
    if res.get('near_zero'):
        txt += '  (near zero)'
    dr.text((15, 15), txt, fill=(255, 0, 0))
    if 'cal_value' in res:
        dr.text((15, 35), 'tick-cal zero=%.1f deg -> P=%.3f MPa'
                % (res['cal_zero'], res['cal_value']), fill=(0, 128, 255))
    im.save(out_path)


# ============================ 5. 稳定性实验 ============================
def rotate_about(rgb_img, center, screen_rot_deg):
    """把图片绕 center 旋转 screen_rot_deg 度（屏幕坐标顺时针为正），黑边填充。

    PIL 的 rotate 角度是逆时针为正，所以传 -screen_rot_deg。
    """
    return rgb_img.rotate(-screen_rot_deg, center=center, resample=Image.BICUBIC,
                          fillcolor=(0, 0, 0))


def _save_variant(rgb_img, tag, out_dir):
    p = os.path.join(out_dir, '_variant_%s.png' % tag)
    rgb_img.save(p)
    return p


def run_verify(base_dir, out_dir):
    """旋转不变性 + 亮度/缩放稳健性实验，返回结果列表（供报告引用）。"""
    img_dir = os.path.join(base_dir, 'photos')
    os.makedirs(out_dir, exist_ok=True)
    records = []
    base_names = ['A1-压力表特写.jpg', 'A3-压力表+二维码全景.jpg']

    # ---------- 基准 ----------
    for name in base_names:
        path = os.path.join(img_dir, name)
        res = read_gauge(path, save_path=os.path.join(out_dir, name.replace('.jpg', '_gauge_annot.jpg')))
        if not res['ok']:
            print('[FAIL] %s: %s' % (name, res['reason']))
            continue
        print('%-32s center=(%.1f,%.1f) R=%.1f needle=%.2f deg  P=%.3f MPa  '
              'dark_frac=%.2f%s'
              % (name, res['center'][0], res['center'][1], res['R'],
                 res['needle_deg'], res['value'], res['dark_frac'],
                 ('  [tickcal zero=%.1f -> %.3f]' % (res['cal_zero'], res['cal_value']))
                 if 'cal_zero' in res else ''))
        records.append({'kind': 'base', 'name': name, 'res': res})

    # ---------- 旋转不变性（A1，绕表盘中心） ----------
    a1_path = os.path.join(img_dir, 'A1-压力表特写.jpg')
    base = read_gauge(a1_path)
    cx, cy = base['center']
    rgb0 = Image.open(a1_path).convert('RGB')
    print('\n--- 旋转不变性 (A1 绕表盘中心 (%.1f,%.1f)) ---' % (cx, cy))
    print('  rot_screen | needle_deg | 期望角 | Δ角(deg) | P(固定零点) | P(旋转补偿) | tickcal_zero | P(tick)')
    for rot in (-60, -30, 30, 60):
        img = rotate_about(rgb0, (cx, cy), rot)
        p = _save_variant(img, 'A1_rot%+d' % rot, out_dir)
        r = read_gauge(p)
        # 旋转补偿：相当于把表盘按 rot 重新安装，零点也随之转 rot
        v_comp = angle_to_value(r['needle_deg'], (CAL_ZERO_DEG + rot) % 360.0)
        exp_deg = (base['needle_deg'] + rot) % 360.0
        ddeg = ((r['needle_deg'] - exp_deg + 180.0) % 360.0) - 180.0
        cal_zero = r.get('cal_zero')
        v_tick = r.get('cal_value')
        print('  %+4d deg   | %9.2f | %6.2f | %+7.2f | %11.3f | %11.3f | %12s | %s'
              % (rot, r['needle_deg'], exp_deg, ddeg, r['value'], v_comp,
                 ('%.1f' % cal_zero) if cal_zero is not None else '--',
                 ('%.3f' % v_tick) if v_tick is not None else '--'))
        records.append({'kind': 'rot', 'rot': rot, 'res': r, 'exp_deg': exp_deg,
                        'ddeg': ddeg, 'v_comp': v_comp})

    # ---------- 亮度/缩放稳健性（A1） ----------
    print('\n--- 亮度/缩放稳健性 (A1) ---')
    print('  变体        | R     | needle_deg | P(基准零点) | ΔP(MPa) | 备注')
    for kind, factor in [('bright', 0.7), ('bright', 1.3), ('scale', 0.8), ('scale', 1.2)]:
        if kind == 'bright':
            img = ImageEnhance.Brightness(rgb0).enhance(factor)
            tag = 'A1_bright%.1f' % factor
            label = 'bright x%.1f' % factor
        else:
            img = rgb0.resize((int(rgb0.width * factor), int(rgb0.height * factor)),
                              Image.BICUBIC)
            tag = 'A1_scale%.1f' % factor
            label = 'scale x%.1f' % factor
        p = _save_variant(img, tag, out_dir)
        r = read_gauge(p)
        if r['ok']:
            dv = r['value'] - base['value']
            ddeg = ((r['needle_deg'] - base['needle_deg'] + 180.0) % 360.0) - 180.0
            print('  %-11s | %5.1f | %10.2f | %11.3f | %+7.3f | dneedle=%+.2f deg'
                  % (label, r['R'], r['needle_deg'], r['value'], dv, ddeg))
            records.append({'kind': kind, 'factor': factor, 'res': r,
                            'dv': dv, 'ddeg': ddeg})
        else:
            print('  %-11s | 读取失败: %s' % (label, r['reason']))
            records.append({'kind': kind, 'factor': factor, 'res': r})
    return records


def main():
    base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out_dir = os.path.join(base_dir, 'prototype', '输出')
    os.makedirs(out_dir, exist_ok=True)
    if '--verify' in sys.argv:
        run_verify(base_dir, out_dir)
        return
    img_dir = os.path.join(base_dir, 'photos')
    for name in ['A1-压力表特写.jpg', 'A3-压力表+二维码全景.jpg']:
        path = os.path.join(img_dir, name)
        out = os.path.join(out_dir, name.replace('.jpg', '_gauge_annot.jpg'))
        r = read_gauge(path, save_path=out)
        if r['ok']:
            print('%s\n  表盘 center=(%.1f,%.1f) R=%.1f  needle=%.2f deg  '
                  'P=%.3f MPa  dark_frac=%.2f  otsu=%.0f dark_thr=%d'
                  % (name, r['center'][0], r['center'][1], r['R'], r['needle_deg'],
                     r['value'], r['dark_frac'], r['otsu'], r['dark_thr']))
            if 'cal_zero' in r:
                print('  刻度自校准: zero=%.1f deg (%d 条刻度) -> P=%.3f MPa'
                      % (r['cal_zero'], len(r['cal_ticks']), r['cal_value']))
            else:
                print('  刻度自校准: 失败（回退到常数 CAL_ZERO_DEG=%.0f）' % CAL_ZERO_DEG)
            print('  标注图: %s' % out)
        else:
            print('%s 读取失败: %s' % (name, r['reason']))


if __name__ == '__main__':
    main()
