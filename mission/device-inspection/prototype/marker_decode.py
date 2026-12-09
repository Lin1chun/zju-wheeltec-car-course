"""PC 端 AprilTag36h11 检测/解码原型（不依赖 OpenCV，只依赖 numpy + Pillow）。

用途：
1. 验证老师photos里的“二维码”到底是什么 —— 判断它能否被 K210 的
   image.find_apriltags() 直接识别；
2. 在拿到实车硬件之前，用照片验证解码链路/给出 ID 与姿态角度。

算法（简化版 AprilTag 检测，够用即可）：
  a. 灰度图阈值取暗区 -> 4 倍降采样 -> 洪水填充找最大连通暗块（标签黑框+数据区）；
  b. 用 x+y / x-y 极值点估计黑块四角，按屏幕顺时针排序；
  c. DLT 求单应，把标签坐标 (0..8) 映射到图像；
  d. 采样 6x6 数据格中心，Otsu 阈值二值化成 36bit 码；
  e. 与 587 条 tag36h11 码字做 4 个旋转的汉明距离比对（阈值 4 bit）。

与板端的关系：K210 上直接调用 image.find_apriltags()，本文件只用于 PC 侧
离线验证 / 输出标注图，不作为最终运行代码。
"""
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from apriltag_codes import TAG36H11_CODES, TAG36H11_D, TAG36H11_BORDER, TAG36H11_H

D = TAG36H11_D
BORDER = TAG36H11_BORDER
SPAN = D + 2 * BORDER  # 8


def load_gray(path):
    im = Image.open(path).convert('L')
    return np.asarray(im, dtype=np.float32), im


def _flood_components(mask):
    """在 bool 二值图上做 4 邻域连通域标记，返回每个像素的 label（0 表示背景）。

    纯 Python 迭代栈；调用前先降采样到 <= 30 万像素，避免太慢。
    """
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


def _quad_from_points(pts, ds):
    """由一团像素估计正方形四角（全分辨率坐标，屏幕顺时针顺序）。

    返回 (quad, squareness_score)；score 越接近 1 越像正方形。失败返回 (None, 0)。
    """
    center = pts.mean(axis=0)
    sums = pts[:, 0] + pts[:, 1]
    difs = pts[:, 0] - pts[:, 1]
    cand = np.array([
        pts[np.argmin(sums)],
        pts[np.argmax(difs)],
        pts[np.argmax(sums)],
        pts[np.argmin(difs)],
    ]) * ds
    uniq = []
    for p in cand:
        if all(np.hypot(*(p - q)) > 8 * ds for q in uniq):
            uniq.append(p)
    if len(uniq) < 4:
        return None, 0.0
    cand = np.array(uniq[:4])
    center = center * ds
    ang = np.arctan2(cand[:, 1] - center[1], cand[:, 0] - center[0])
    order = np.argsort(ang)
    cand = cand[order]
    sides = [np.hypot(*(cand[(i + 1) % 4] - cand[i])) for i in range(4)]
    mn, mx = min(sides), max(sides)
    if mx <= 0:
        return None, 0.0
    squareness = mn / mx
    return cand, squareness


def find_tag_quad(gray, dark_thresh=100, ds=4):
    """返回黑块四角（全分辨率坐标，屏幕顺时针顺序）或 None。

    改进点（2026-11-30）：不再简单取最大暗块（A2/A5 里最大的暗块是背景/机箱），
    而是遍历所有不贴边的暗块，按“面积 × 正方形程度”打分，选最像二维码标签的一块。
    """
    small = gray[::ds, ::ds].copy()
    mask = small < dark_thresh
    # 去掉贴边的暗块（盒子边缘/阴影）
    mask[:3, :] = False
    mask[-3:, :] = False
    mask[:, :3] = False
    mask[:, -3:] = False
    labels, n = _flood_components(mask)
    if n == 0:
        return None
    best_quad, best_score = None, 0.0
    for i in range(1, n + 1):
        area = int((labels == i).sum())
        if area < 150:      # ds=4 时约合全分辨率 2400 像素，滤掉噪点
            continue
        ys, xs = np.nonzero(labels == i)
        quad, squareness = _quad_from_points(np.stack([xs, ys], axis=1), ds)
        if quad is None or squareness < 0.55:
            continue
        # 标签黑块应基本占满所估计的四角包围框
        bbox_area = ((xs.max() - xs.min() + 1) * (ys.max() - ys.min() + 1)) * ds * ds
        fill = area * ds * ds / max(bbox_area, 1)
        if fill < 0.35:
            continue
        score = area * squareness
        if score > best_score:
            best_score, best_quad = score, quad
    return best_quad


def solve_homography(src, dst):
    """4 点 DLT：src(标签坐标 0..8) -> dst(图像坐标)。返回 3x3。"""
    A = []
    for (x, y), (u, v) in zip(src, dst):
        A.append([x, y, 1, 0, 0, 0, -u * x, -u * y, -u])
        A.append([0, 0, 0, x, y, 1, -v * x, -v * y, -v])
    A = np.asarray(A, dtype=np.float64)
    _, _, vt = np.linalg.svd(A)
    H = vt[-1].reshape(3, 3)
    return H / H[2, 2]


def apply_h(H, x, y):
    p = H @ np.array([x, y, 1.0])
    return p[0] / p[2], p[1] / p[2]


def bilinear(gray, x, y):
    x0, y0 = int(math.floor(x)), int(math.floor(y))
    x1, y1 = x0 + 1, y0 + 1
    h, w = gray.shape
    if x0 < 0 or y0 < 0 or x1 >= w or y1 >= h:
        return float(gray[min(max(y0, 0), h - 1), min(max(x0, 0), w - 1)])
    fx, fy = x - x0, y - y0
    v = (gray[y0, x0] * (1 - fx) * (1 - fy) + gray[y0, x1] * fx * (1 - fy) +
         gray[y1, x0] * (1 - fx) * fy + gray[y1, x1] * fx * fy)
    return float(v)


def otsu(values):
    v = np.sort(np.asarray(values, dtype=np.float64))
    n = len(v)
    if n == 0:
        return 128.0
    best_t, best_var = v[0], -1.0
    for i in range(1, n):
        t = (v[i - 1] + v[i]) / 2.0
        w0 = i / n
        w1 = 1 - w0
        mu0 = v[:i].mean()
        mu1 = v[i:].mean()
        var = w0 * w1 * (mu0 - mu1) ** 2
        if var > best_var:
            best_var, best_t = var, t
    return float(best_t)


def rotate90(w, d=D):
    """与 Apriltag C 库 rotate90 完全一致（见 SDK apriltag.c）。"""
    wr = 0
    for r in range(d - 1, -1, -1):
        for c in range(d):
            b = r + d * c
            wr <<= 1
            if (w >> b) & 1:
                wr |= 1
    return wr


def sample_bits(gray, H):
    """采样 6x6 数据位，返回 (rcode, values, thresh, border_ok)。"""
    vals = []
    coords = []
    for bitidx in range(D * D):
        bitx = bitidx % D
        bity = bitidx // D
        tx = BORDER + bitx + 0.5
        ty = BORDER + bity + 0.5
        px, py = apply_h(H, tx, ty)
        coords.append((px, py, bitx, bity))
        vals.append(bilinear(gray, px, py))
    vals = np.array(vals)
    t = otsu(vals)
    rcode = 0
    for v in vals:
        rcode = (rcode << 1) | (1 if v > t else 0)
    # 黑边校验：外圈 8x8 中贴边的 cells 应全黑（近似）
    border_vals = []
    for i in range(SPAN):
        for (tx, ty) in ((i + 0.5, 0.5), (i + 0.5, SPAN - 0.5),
                         (0.5, i + 0.5), (SPAN - 0.5, i + 0.5)):
            px, py = apply_h(H, tx, ty)
            border_vals.append(bilinear(gray, px, py))
    border_ok = np.mean(np.array(border_vals) < t) > 0.85
    return rcode, vals, t, border_ok


def decode(gray):
    quad = find_tag_quad(gray)
    if quad is None:
        return None
    src = np.array([[0, 0], [SPAN, 0], [SPAN, SPAN], [0, SPAN]], dtype=np.float64)
    H = solve_homography(src, quad)
    rcode, vals, thresh, border_ok = sample_bits(gray, H)
    # 标签在图像里的平均边长（像素）与黑白对比度（置信度参考）
    sides = [float(np.hypot(*(quad[(i + 1) % 4] - quad[i]))) for i in range(4)]
    tag_size = float(np.mean(sides))
    vals_sorted = np.sort(vals)
    n = len(vals_sorted)
    dark_mean = float(vals_sorted[:max(1, n // 4)].mean())
    light_mean = float(vals_sorted[-max(1, n // 4):].mean())
    bit_contrast = (light_mean - dark_mean) / 255.0

    threshold = max(TAG36H11_H - D - 1, 0)  # = 4
    rot = rcode
    for ridx in range(4):
        for i, code in enumerate(TAG36H11_CODES):
            hamming = bin(code ^ rot).count('1')
            if hamming <= threshold:
                # 计算标签中心与旋转（用于标注）
                cx, cy = apply_h(H, SPAN / 2.0, SPAN / 2.0)
                corners = [apply_h(H, x, y) for x, y in src]
                # 指针方向：tag 坐标系 +x 方向在图像中的角度（屏幕坐标，deg）
                ux0, uy0 = apply_h(H, SPAN / 2.0, SPAN / 2.0)
                ux1, uy1 = apply_h(H, SPAN / 2.0 + 1.0, SPAN / 2.0)
                angle = math.degrees(math.atan2(uy1 - uy0, ux1 - ux0))
                return {
                    'id': i,
                    'rotation': ridx,
                    'hamming': hamming,
                    'quad': np.array(corners),
                    'center': (cx, cy),
                    'angle': angle,
                    'border_ok': border_ok,
                    'thresh': thresh,
                    'tag_size': tag_size,
                    'bit_contrast': bit_contrast,
                }
        rot = rotate90(rot)
    return {'id': None, 'rotation': None, 'hamming': None, 'quad': None,
            'rcode': rcode, 'border_ok': border_ok, 'thresh': thresh,
            'tag_size': tag_size, 'bit_contrast': bit_contrast}


def annotate(path, out_path, result):
    """画 tag 四角框 + 中心 + ID/hamming/边长，文字带黑底便于查看。"""
    im = Image.open(path).convert('RGB')
    dr = ImageDraw.Draw(im)
    if result and result.get('quad') is not None:
        q = result['quad']
        dr.line([tuple(p) for p in q] + [tuple(q[0])], fill=(0, 255, 0), width=6)
        for p in q:
            dr.ellipse([p[0] - 5, p[1] - 5, p[0] + 5, p[1] + 5], fill=(255, 255, 0))
        cx, cy = result['center']
        dr.ellipse([cx - 8, cy - 8, cx + 8, cy + 8], fill=(255, 0, 0))
        if result.get('id') is not None:
            txt = 'TAG36H11 id=%d rot=%d hamming=%d size=%.0fpx contrast=%.2f' % (
                result['id'], result['rotation'], result['hamming'],
                result.get('tag_size', 0), result.get('bit_contrast', 0))
        else:
            txt = 'tag-like quad, decode failed (hamming=%s)' % result.get('hamming')
        tx, ty = 20, 20
        dr.rectangle([tx - 6, ty - 4, tx + 8 * len(txt), ty + 18], fill=(0, 0, 0))
        dr.text((tx, ty), txt, fill=(0, 255, 0))
    im.save(out_path)


if __name__ == '__main__':
    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    img_dir = os.path.join(base, 'photos')
    out_dir = os.path.join(base, 'prototype', '输出')
    os.makedirs(out_dir, exist_ok=True)
    # 清掉旧版标注图（命名不含 _apriltag 且 A1 无标签的那张容易造成误解）
    for old in os.listdir(out_dir):
        if old.endswith('_tag.jpg'):
            os.remove(os.path.join(out_dir, old))
    for name in sorted(os.listdir(img_dir)):
        if name.startswith('A') and name.endswith('.jpg'):
            path = os.path.join(img_dir, name)
            gray, _ = load_gray(path)
            r = decode(gray)
            if r is None:
                print('%-30s 未找到标签（该图无 AprilTag）' % name)
                continue
            if r.get('id') is not None:
                print('%-30s TAG36H11 id=%d rotation=%d hamming=%d border_ok=%s '
                      'size=%.0fpx contrast=%.2f angle=%.1f center=(%.0f,%.0f)' % (
                          name, r['id'], r['rotation'], r['hamming'],
                          r['border_ok'], r['tag_size'], r['bit_contrast'],
                          r['angle'], r['center'][0], r['center'][1]))
            else:
                print('%-30s 解码失败 border_ok=%s' % (name, r.get('border_ok')))
            annotate(path, os.path.join(out_dir, name.replace('.jpg', '_apriltag.jpg')), r)
