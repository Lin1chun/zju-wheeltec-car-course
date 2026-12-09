#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""路标识别 PC 端原型（纯 numpy + Pillow，不依赖 OpenCV，不联网）。

用途
----
在拿到实车之前，用老师给的样例照片验证「识别路标 → 决定动作」这条链路的
检测/归一化/分类/交叉验证，并把验证数字、标注图、K210 模板一起产出。

算法（三层，详细理由见 README-road-sign.md）
------------------------------------------
1) 候选检测（两条路径，合并去重）
   a. 白纸上的深色大形状：灰度 Otsu 阈值 + 腐蚀/膨胀去噪 + 自写连通域；
   b. 彩色候选：RGB 阈值取蓝/红/黄 + 膨胀合并同牌分块 + 自写连通域；
   两路候选按 IoU/包含关系去重，再做面积/宽高比/填充率过滤。
2) 归一化：候选框外扩 10% 取正方形 ROI → 缩放 48×48 → 灰度。
   K210 端做完全相同的处理（copy(roi) → to_grayscale → resize(48,48)），
   所以 PC 与板端看到的是同一种 48×48 输入。
3) 分类（结构规则 + 门控模板 NCC + 方向特征，三层）：
   - 结构分析：48×48 图上取最大非贴边暗连通域 = 「牌面」；
     牌面填充率 > DISC_FILL_MIN 判为「圆盘牌」（暗底白图案），否则判为
     「条形箭头」（白底黑图案）。
   - 圆盘牌（STOP / UTURN / STRAIGHT）：数牌面内部的亮图案连通域个数
     n_glyph。n_glyph == 0（如 B1 实心红八边形）或 n_glyph >= 2（如 B3「停」字，
     4 个笔画部件）→ STOP（结构性规则，不需要模板）；n_glyph == 1（单箭头图案）
     → 与 UTURN/STRAIGHT 模板做 NCC 区分箭头朝下（掉头）/朝上（直行）。
   - 条形箭头（LEFT / RIGHT）：用「图案外侧条带跨度」几何特征判箭头尖端朝向，
     同时与 LEFT/RIGHT 模板做 NCC；两者一致/模板缺位时给出结果。
   模板匹配的表示：圆盘牌用「内圈图案」表示（中心 72% 后再放大到 48×48），
   避免整幅 NCC 被大面积圆盘主导（这是本文件消融实验的核心发现）；
   条形箭头用整幅表示。
   模板 NCC 与 K210 `Image.find_template(tpl, thr, roi=(0,0,48,48), step=1,
   search=SEARCH_EX)` 完全等价：模板与候选同为 48×48，滑窗只有 1 个位置，
   imlib_template_match_ex 算一次 Pearson NCC，负值截断为 0。

模板与类别的约定
----------------
- STOP：八边形（彩色红八边形 / 黑白八边形+「停」）。模板含 0/90/180/270 旋转
  副本，消除拍摄/打印方向歧义（八边形+「停」对旋转不敏感；结构性规则本身也
  对旋转不敏感）。
- UTURN：箭头尖端朝下的圆牌（B2 黑白样例）。
- STRAIGHT：箭头尖端朝上的圆牌（B4 黑白样例）。
- LEFT：水平指向左的实心箭头（B5 样例，两个箭头都朝左）。
- RIGHT：由 LEFT 模板水平镜像生成（右箭头 = 左箭头镜像），不依赖额外样例。
- 箭头类的 180° 旋转按「尖端朝向」语义处理：朝下变朝上即 UTURN↔STRAIGHT、
  朝左变朝右即 LEFT↔RIGHT，所以不需要额外的 180° 旋转模板（对应类模板已覆盖）；
  90°/270° 旋转后的折线箭头没有样例，见 README 已知限制。

输出
----
- 控制台 + `prototype/输出/B-sign_results.txt`：检测/分类/交叉验证数字表；
- `prototype/输出/B*_sign.jpg`：标注图（绿=正确、红=错、橙=非目标、黄=GT）；
- `k210/模板/tpl_*.bmp`：17 个 48×48 灰度模板（K210 直接 image.Image 加载）。

用法
----
    python sign_classify.py            # 全部验证 + 导出 K210 模板
    python sign_classify.py --quick    # 跳过旋转/尺度鲁棒性测试（调试用）
"""
import os
import sys
import time

import numpy as np
from PIL import Image, ImageDraw

# ---------------------------------------------------------------------------
# 路径 / 全局配置
# ---------------------------------------------------------------------------
HERE = os.path.dirname(os.path.abspath(__file__))
TASK_DIR = os.path.dirname(HERE)                       # device-inspection/
IMG_DIR = os.path.join(TASK_DIR, 'photos')
OUT_DIR = os.path.join(HERE, '输出')
TPL_DIR = os.path.join(TASK_DIR, 'k210', '模板')

# ---- 检测参数 ----
DETECT_DS = 2            # 检测时把图缩小几倍（自写连通域是纯 Python，缩小 2 倍够快）
EXPAND = 0.10            # 候选外接框外扩比例（取正方形 ROI）
NORM_SIZE = 48           # 归一化尺寸 = 模板尺寸（K210 find_template 模板=ROI 时只算一次 NCC）
INNER_RATIO = 0.72       # 圆盘牌「内圈图案」表示：中心 72% 再放大回 48×48
MIN_AREA_FRAC = 0.0015   # 候选框面积占全图比例下限（QVGA 下约 23×23 像素）
MAX_AREA_FRAC = 0.80     # 上限（路标贴脸时可能占很大画面）
MIN_ASPECT, MAX_ASPECT = 0.40, 2.60
MIN_FILL = 0.16          # 候选框内真实前景像素占比下限
MERGE_IOU = 0.30         # 两路候选去重：IoU 超过该值视为同一块路标
MERGE_CONTAIN = 0.75     # 小框 75% 以上落在大框内 → 同一块路标的内部图案

# ---- 结构分析 / 分类参数 ----
DISC_FILL_MIN = 0.56     # 「牌面」填充率 > 该值 → 圆盘牌（实测圆盘 0.62~0.84，条形箭头 0.48~0.50）
BODY_MIN_W_FRAC = 0.45   # 牌面宽度至少占 48 的 45%
GLYPH_MARGIN_FRAC = 0.04 # 图案连通域距牌面外框的最小内缩比例（过滤纸角/白边）
RING_BBOX_FRAC = 0.75    # 亮连通域外框 > 牌面 75% → 整圈白边/外框，不算图案
BAR_TPL_MIN = 0.60       # 条形箭头：模板分数 >= 该值才采信模板（否则用方向特征）
DISC_TPL_MIN = 0.45      # 圆盘牌单箭头：模板分数 < 该值则视为未识别
TIP_STRIP_PX = 2         # 方向特征：外侧条带厚度（像素），与 K210 端保持一致

# K210 端「递减阈值」分档（与板端脚本 CONFIG.THRESHOLD_LADDER 保持一致）
K210_LADDER = (0.90, 0.84, 0.78, 0.72, 0.66, 0.60)

# ---- 模板来源：人工核对过的路标外接框（x, y, w, h，原图像素坐标）----
# 来自本文件检测器输出并逐张目视核对；写成常数保证模板生成可复现。
# 字段：(类别, 图片 tag, 变体 id, (x, y, w, h))
TEMPLATE_SOURCES = [
    ('STOP',     'B1', 'b1',  (584,   72,  286,  288)),   # 彩色总表：红色八边形
    ('STOP',     'B3', 'b3',  (74,   312, 1064, 1060)),   # 黑白：八边形 + 「停」
    ('UTURN',    'B1', 'b1',  (246,   64,  304,  300)),   # 彩色总表：蓝色折线箭头（尖朝下）
    ('UTURN',    'B2', 'b2',  (42,   254, 1186, 1184)),   # 黑白：箭头尖朝下
    ('STRAIGHT', 'B1', 'b1',  (592, 1358,  304,  306)),   # 彩色总表：蓝色折线箭头（尖朝上）
    ('STRAIGHT', 'B4', 'b4',  (0,    240, 1248, 1286)),   # 黑白：箭头尖朝上
    ('LEFT',     'B5', 'b5a', (28,   268,  784,  836)),   # 黑白：水平左箭头（深色那份）
    ('LEFT',     'B5', 'b5b', (836,  258,  776,  824)),   # 黑白：水平左箭头（浅色那份）
]
DISC_CLASSES = ('STOP', 'UTURN', 'STRAIGHT')

# 每个类别的基础模板生成哪些变体：(变体名, 旋转角度, 是否水平镜像)
# 镜像时类别按 MIRROR_CLASS_SWAP 互换（LEFT→RIGHT，即右箭头模板由左箭头镜像生成）。
TEMPLATE_VARIANTS = {
    'STOP':     [('r0', 0, False), ('r90', 90, False),
                 ('r180', 180, False), ('r270', 270, False)],
    'UTURN':    [('r0', 0, False), ('m', 0, True)],
    'STRAIGHT': [('r0', 0, False), ('m', 0, True)],
    'LEFT':     [('r0', 0, False), ('m', 0, True)],   # m 变体输出类别为 RIGHT
}
MIRROR_CLASS_SWAP = {'LEFT': 'RIGHT', 'RIGHT': 'LEFT'}
CLASSES = ('STOP', 'UTURN', 'STRAIGHT', 'LEFT', 'RIGHT')
CLASS_CN = {'STOP': '停车', 'UTURN': '掉头', 'STRAIGHT': '直行',
            'LEFT': '左转', 'RIGHT': '右转'}
TIP2CLS = {'UP': 'STRAIGHT', 'DOWN': 'UTURN', 'LEFT': 'LEFT', 'RIGHT': 'RIGHT'}

# ---- 测试集：老师 4 张黑白样例 + 彩色总表对应 3 块路标（共 8 块，含标签）----
TARGETS = [
    ('B1', 'STOP',     (584,   72,  286,  288)),
    ('B1', 'UTURN',    (246,   64,  304,  300)),
    ('B1', 'STRAIGHT', (592, 1358,  304,  306)),
    ('B2', 'UTURN',    (42,   254, 1186, 1184)),
    ('B3', 'STOP',     (74,   312, 1064, 1060)),
    ('B4', 'STRAIGHT', (0,    240, 1248, 1286)),
    ('B5', 'LEFT',     (28,   268,  784,  836)),
    ('B5', 'LEFT',     (836,  258,  776,  824)),
]
IMAGE_TAGS = ('B1', 'B2', 'B3', 'B4', 'B5')

_IMAGE_FILES = {}
for _name in sorted(os.listdir(IMG_DIR)):
    if _name.startswith('B') and _name.endswith('.jpg'):
        _IMAGE_FILES[_name.split('-')[0]] = _name


# ===========================================================================
# 一、基础图像工具（纯 numpy）
# ===========================================================================
def load_rgb(tag):
    im = Image.open(os.path.join(IMG_DIR, _IMAGE_FILES[tag])).convert('RGB')
    return np.asarray(im)


def otsu_threshold(gray8):
    """Otsu 全局阈值（0~255）。"""
    hist, _ = np.histogram(gray8, bins=256, range=(0, 256))
    total = float(gray8.size)
    cum = np.cumsum(hist)
    csum = np.cumsum(hist * np.arange(256))
    best_t, best_var = 128.0, -1.0
    for t in range(1, 256):
        w0 = cum[t - 1] / total
        w1 = 1.0 - w0
        if w0 <= 0 or w1 <= 0:
            continue
        mu0 = csum[t - 1] / cum[t - 1]
        mu1 = (csum[-1] - csum[t - 1]) / (total - cum[t - 1])
        var = w0 * w1 * (mu0 - mu1) ** 2
        if var > best_var:
            best_var, best_t = var, t
    return best_t


def flood_components(mask):
    """4 邻域连通域标记（纯 Python 迭代栈），返回 (labels, n)，label 0 为背景。

    复刻自同目录 marker_decode.py 的 _flood_components（那份由另一位同事维护，
    这里复制一份避免跨文件耦合）。调用前先降采样到 <= 60 万像素。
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


def binary_dilate(mask, r):
    out = mask.copy()
    h, w = mask.shape
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dy == 0 and dx == 0:
                continue
            src = mask[max(0, -dy):h - max(0, dy), max(0, -dx):w - max(0, dx)]
            dst = out[max(0, dy):h - max(0, -dy), max(0, dx):w - max(0, -dx)]
            np.maximum(dst, src, out=dst)
    return out


def binary_erode(mask, r):
    return ~binary_dilate(~mask, r)


def color_masks(rgb):
    """简单 RGB 阈值取蓝/红/黄候选（B1 彩色总表用）。

    K210 端等价实现是 LAB 阈值 find_blobs（见 recognize_sign_k210.py CONFIG）。
    """
    r = rgb[:, :, 0].astype(np.int16)
    g = rgb[:, :, 1].astype(np.int16)
    b = rgb[:, :, 2].astype(np.int16)
    blue = (b > 80) & (b - r > 30) & (b - g > 5)
    red = (r > 100) & (r - g > 40) & (r - b > 35)
    yellow = (r > 120) & (g > 100) & (b < 120) & (r - b > 40) & (g - b > 20)
    return blue, red, yellow


# ===========================================================================
# 二、候选检测：两条路径 + 合并去重
# ===========================================================================
def _components_to_boxes(mask, ds, min_frac=0.0012):
    labels, n = flood_components(mask)
    boxes = []
    total = float(mask.size)
    for i in range(1, n + 1):
        sub = labels == i
        area = int(sub.sum())
        if area / total < min_frac:
            continue
        ys, xs = np.nonzero(sub)
        boxes.append((int(xs.min()) * ds, int(ys.min()) * ds,
                      int(xs.max() - xs.min() + 1) * ds,
                      int(ys.max() - ys.min() + 1) * ds))
    return boxes


def _iou(a, b):
    ix = max(0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = a[2] * a[3] + b[2] * b[3] - inter
    return inter / float(union) if union > 0 else 0.0


def detect_candidates(rgb, ds=DETECT_DS):
    """检测路标候选，返回 (候选列表, Otsu 阈值)。"""
    h, w = rgb.shape[:2]
    small = np.asarray(Image.fromarray(rgb).resize((w // ds, h // ds), Image.BILINEAR))
    gray = np.asarray(Image.fromarray(small).convert('L'), dtype=np.float32)
    t = otsu_threshold(gray.astype(np.uint8))
    blue, red, yellow = color_masks(small)

    # 路径 a：白纸上的深色大形状（灰度阈值 + 形态学清理 + 连通域）
    dark_raw = gray < t
    # 形态学半径随图幅自适应：大图去噪狠一点，缩到 100px 宽的小图必须小，
    # 否则会把 20px 的路标腐蚀没了（尺度鲁棒性测试要用）。
    r_ero = max(1, int(round(min(h, w) / float(ds) * 0.0035)))
    dark_mask = binary_dilate(binary_erode(dark_raw, r_ero), r_ero * 2)
    # 路径 b：彩色候选（膨胀合并同一块路标的分块）
    color_raw = blue | red | yellow
    color_mask = binary_dilate(color_raw, r_ero * 3)

    raw = []
    for kind, mask in (('dark', dark_mask), ('color', color_mask)):
        for box in _components_to_boxes(mask, ds):
            raw.append(dict(kind=kind, rect=box))

    # 合并去重：同一块路标可能被两条路径各检出一次，或被拆成外框 + 内部图案
    groups = list(raw)
    changed = True
    while changed:
        changed = False
        for i in range(len(groups)):
            if changed:
                break
            for j in range(i + 1, len(groups)):
                a, b = groups[i]['rect'], groups[j]['rect']
                aa, ab = a[2] * a[3], b[2] * b[3]
                if aa <= 0 or ab <= 0:
                    continue
                iou = _iou(a, b)
                ix = max(0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
                iy = max(0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
                inter = ix * iy
                contained = (inter / float(min(aa, ab)) > MERGE_CONTAIN and
                             min(aa, ab) < 0.45 * max(aa, ab))
                if iou > MERGE_IOU or contained:
                    if aa >= ab:
                        groups[i] = dict(rect=a, kind=groups[i]['kind'] + '+' + groups[j]['kind'])
                        groups.pop(j)
                    else:
                        groups[j] = dict(rect=b, kind=groups[j]['kind'] + '+' + groups[i]['kind'])
                        groups.pop(i)
                    changed = True
                    break
        if not changed:
            break

    # 形状过滤 + 真实填充率
    fg = dark_raw | color_raw
    keep = []
    for c in groups:
        x, y, bw, bh = c['rect']
        bw, bh = max(1, bw), max(1, bh)
        frac = bw * bh / float(h * w)
        aspect = bw / float(bh)
        if frac < MIN_AREA_FRAC or frac > MAX_AREA_FRAC:
            continue
        if aspect < MIN_ASPECT or aspect > MAX_ASPECT:
            continue
        xs, ys = int(x / ds), int(y / ds)
        xe = min(fg.shape[1], int((x + bw) / ds))
        ye = min(fg.shape[0], int((y + bh) / ds))
        if xe <= xs or ye <= ys:
            continue
        fill = float(fg[ys:ye, xs:xe].sum()) / ((xe - xs) * (ye - ys))
        if fill < MIN_FILL:
            continue
        keep.append(dict(kind=c['kind'], rect=(x, y, bw, bh),
                         aspect=aspect, frac=frac, fill=fill))
    keep.sort(key=lambda c: -c['rect'][2] * c['rect'][3])
    return keep, t


# ===========================================================================
# 三、归一化：外扩 10% 正方形 ROI → 48×48 灰度（与 K210 运行时一致）
# ===========================================================================
def _pad_value(rgb):
    gray = np.asarray(Image.fromarray(rgb).convert('L'), dtype=np.uint8)
    border = np.concatenate([gray[:3, :].ravel(), gray[-3:, :].ravel(),
                             gray[:, :3].ravel(), gray[:, -3:].ravel()])
    return int(np.median(border))


def normalize_candidate(rgb, rect, expand=EXPAND, out=NORM_SIZE):
    """候选框外扩 expand → 正方形 ROI → 缩放 out×out → 灰度（float32）。

    ROI 超出画面时用画面边缘中值色补边（不缩小 ROI），保证路标在 ROI 里的相对
    大小恒为 1/(1+2*expand)，模板与候选尺度一致。K210 端 copy(roi) 不能越界，
    板端改为把 ROI 平移回画面内（必要时缩小边长），所以实车拍摄时路标要完整
    落在画面内并留 >=10% 边距（见 README 已知限制）。
    """
    H, W = rgb.shape[:2]
    x, y, w, h = rect
    cx, cy = x + w * 0.5, y + h * 0.5
    side = max(w, h) * (1.0 + 2.0 * expand)
    side = max(side, 8.0)
    side_i = int(round(side))
    x0 = int(round(cx - side_i * 0.5))
    y0 = int(round(cy - side_i * 0.5))
    gray = np.asarray(Image.fromarray(rgb).convert('L'), dtype=np.uint8)
    canvas = np.full((side_i, side_i), _pad_value(rgb), dtype=np.uint8)
    sx0, sy0 = max(0, x0), max(0, y0)
    sx1, sy1 = min(W, x0 + side_i), min(H, y0 + side_i)
    if sx1 > sx0 and sy1 > sy0:
        canvas[sy0 - y0:sy1 - y0, sx0 - x0:sx1 - x0] = gray[sy0:sy1, sx0:sx1]
    return np.asarray(Image.fromarray(canvas).resize((out, out), Image.BILINEAR),
                      dtype=np.float32)


def _rotate90(g, rot):
    return np.rot90(g, k=(rot // 90) % 4)


def transform_gray(g48, rot=0, mirror=False):
    out = _rotate90(g48, rot)
    if mirror:
        out = out[:, ::-1]
    return np.ascontiguousarray(out)


def resize_gray(g, out):
    im = Image.fromarray(np.clip(g, 0, 255).astype(np.uint8))
    return np.asarray(im.resize((out, out), Image.BILINEAR), dtype=np.float32)


def center_crop_resize(g48, ratio=INNER_RATIO, out=NORM_SIZE):
    """取中心 ratio 比例的正方形再放大回 out×out（圆盘牌的「内圈图案」表示）。"""
    s = int(round(g48.shape[0] * ratio))
    o = (g48.shape[0] - s) // 2
    im = Image.fromarray(np.clip(g48, 0, 255).astype(np.uint8))
    return np.asarray(im.crop((o, o, o + s, o + s)).resize((out, out),
                                                           Image.BILINEAR),
                      dtype=np.float32)


# ===========================================================================
# 四、结构分析（PC/K210 同一套判据，只是实现手段不同）
# ===========================================================================
def comps_of(mask, min_area=10):
    """返回连通域列表：area / bbox / mask。"""
    labels, n = flood_components(mask)
    out = []
    for i in range(1, n + 1):
        sub = labels == i
        area = int(sub.sum())
        if area < min_area:
            continue
        ys, xs = np.nonzero(sub)
        out.append(dict(area=area,
                        bbox=(int(xs.min()), int(ys.min()),
                              int(xs.max() - xs.min() + 1),
                              int(ys.max() - ys.min() + 1)),
                        mask=sub))
    return out


def touches_border(bbox, shape, margin=2):
    x, y, w, h = bbox
    return (x <= margin or y <= margin or
            x + w >= shape[1] - margin or y + h >= shape[0] - margin)


def strip_probe(mask, bbox, side, thickness=TIP_STRIP_PX):
    """方向特征：图案某一侧最外侧条带里的连通块 → (span_norm, center_norm, score)。

    与 K210 端实现一致：板端对同样位置的条带 ROI 调 find_blobs，取最外侧 blob 的
    h()/w() 与 cy()/cx()，算法完全相同。
    span_norm 用图案该方向边长归一化，center_norm 是垂直方向的相对中心位置。
    箭头尖端：跨度小且居中 → 分数高；平头：跨度大；尖角：跨度小但偏一侧 → 被子项压低。
    """
    x, y, w, h = bbox
    if side in ('LEFT', 'RIGHT'):
        x0 = x if side == 'LEFT' else max(x, x + w - thickness)
        roi = mask[y:y + h, x0:x0 + thickness]
        comps = comps_of(roi, min_area=1)
        if not comps:
            return None
        if side == 'LEFT':
            c = min(comps, key=lambda c: c['bbox'][0])
        else:
            c = max(comps, key=lambda c: c['bbox'][0] + c['bbox'][2])
        span = c['bbox'][3] / float(h)
        center = (c['bbox'][1] + c['bbox'][3] / 2.0) / float(h)
    else:
        y0 = y if side == 'UP' else max(y, y + h - thickness)
        roi = mask[y0:y0 + thickness, x:x + w]
        comps = comps_of(roi, min_area=1)
        if not comps:
            return None
        if side == 'UP':
            c = min(comps, key=lambda c: c['bbox'][1])
        else:
            c = max(comps, key=lambda c: c['bbox'][1] + c['bbox'][3])
        span = c['bbox'][2] / float(w)
        center = (c['bbox'][0] + c['bbox'][2] / 2.0) / float(w)
    score = (1.0 - min(span, 1.0)) * max(0.0, 1.0 - 2.0 * abs(center - 0.5))
    return span, center, score


def tip_direction(glyph_mask, bbox):
    """圆盘牌单图案的参考朝向（仅用于报告，判别使用模板 NCC）。"""
    scores = {}
    for s in ('LEFT', 'RIGHT', 'UP', 'DOWN'):
        r = strip_probe(glyph_mask, bbox, s)
        scores[s] = r[2] if r is not None else -1.0
    best = max(scores, key=lambda k: scores[k])
    return best, scores


def bar_tip_direction(glyph_mask, bbox):
    """条形（实心块状）箭头尖端朝向：尖端对侧是箭杆平头（跨度最大），故取
    「条带跨度最大的一侧的反方向」。B5 左箭头实测：RIGHT 跨度 0.45 最大 → LEFT。

    返回 (tip, spans)，spans 为四侧跨度（归一化）。
    """
    spans = {}
    for s in ('LEFT', 'RIGHT', 'UP', 'DOWN'):
        r = strip_probe(glyph_mask, bbox, s)
        spans[s] = r[0] if r is not None else 0.0
    tail = max(spans, key=lambda k: spans[k])
    opposite = {'LEFT': 'RIGHT', 'RIGHT': 'LEFT', 'UP': 'DOWN', 'DOWN': 'UP'}
    return opposite[tail], spans


def analyze_sign(g48):
    """几何/结构分析（输入 48×48 灰度）。返回 dict：

    disc        是否圆盘牌（暗底白图案）
    body_fill   牌面填充率
    body_bbox   牌面外接框
    n_glyph     牌面内部图案连通域个数（0=实心牌，1=单图案，>=2=多笔画）
    tip         非圆盘牌（条形箭头）的尖端朝向，或圆盘单图案时的参考朝向
    tip_scores  四个方向的条带分数
    """
    side = g48.shape[0]
    t = otsu_threshold(np.clip(g48, 0, 255).astype(np.uint8))
    dark = g48 < t
    bright = ~dark
    info = dict(disc=False, body_fill=0.0, body_bbox=(0, 0, 0, 0), n_glyph=0,
                tip=None, tip_scores={}, t=t, glyph_mask=None, glyph_bbox=None)
    dark_comps = [c for c in comps_of(dark) if not touches_border(c['bbox'], g48.shape)]
    if not dark_comps:
        return info
    body = max(dark_comps, key=lambda c: c['area'])
    x, y, w, h = body['bbox']
    info['body_fill'] = body['area'] / float(w * h)
    info['body_bbox'] = body['bbox']
    info['disc'] = (info['body_fill'] > DISC_FILL_MIN and
                    0.6 < w / float(h) < 1.7 and w > BODY_MIN_W_FRAC * side)
    if info['disc']:
        margin = max(1, int(round(min(w, h) * GLYPH_MARGIN_FRAC)))
        glyphs = []
        for c in comps_of(bright):
            gx, gy, gw, gh = c['bbox']
            if not (gx >= x + margin and gy >= y + margin and
                    gx + gw <= x + w - margin and gy + gh <= y + h - margin):
                continue
            if gw > RING_BBOX_FRAC * w and gh > RING_BBOX_FRAC * h:
                continue                      # 整圈白边/外框，不算图案
            glyphs.append(c)
        info['n_glyph'] = len(glyphs)
        if glyphs:
            m = np.zeros_like(bright)
            x0, y0, x1, y1 = 10 ** 6, 10 ** 6, -1, -1
            for c in glyphs:
                m |= c['mask']
                bx, by, bw, bh = c['bbox']
                x0, y0 = min(x0, bx), min(y0, by)
                x1, y1 = max(x1, bx + bw), max(y1, by + bh)
            info['glyph_mask'] = m
            info['glyph_bbox'] = (x0, y0, x1 - x0, y1 - y0)
            tip, scores = tip_direction(m, info['glyph_bbox'])
            info['tip'], info['tip_scores'] = tip, scores
    else:
        # 条形箭头：图案 = 最大深色连通域
        info['n_glyph'] = 1
        info['glyph_mask'] = body['mask']
        info['glyph_bbox'] = body['bbox']
        tip, spans = bar_tip_direction(body['mask'], body['bbox'])
        info['tip'], info['bar_spans'] = tip, spans
    return info


# ===========================================================================
# 五、模板集合
# ===========================================================================
def build_templates(only_images=None):
    """生成模板变体列表。每个模板 dict：

    name / cls / src_cls / image / rot / mirror / rep('inner'|'full') / arr(48×48 float)
    圆盘牌（STOP/UTURN/STRAIGHT）用内圈图案表示，条形箭头（LEFT/RIGHT）用整幅表示。
    """
    cache = {}
    templates = []
    for src_cls, image, vid, box in TEMPLATE_SOURCES:
        if only_images is not None and image not in only_images:
            continue
        if image not in cache:
            cache[image] = load_rgb(image)
        g48 = normalize_candidate(cache[image], box)
        for vname, rot, mirror in TEMPLATE_VARIANTS[src_cls]:
            out_cls = src_cls
            if mirror:
                out_cls = MIRROR_CLASS_SWAP.get(src_cls, src_cls)
            v48 = transform_gray(g48, rot, mirror)
            rep = 'inner' if out_cls in DISC_CLASSES else 'full'
            arr = center_crop_resize(v48) if rep == 'inner' else v48
            name = 'tpl_%s_%s_%s' % (out_cls.lower(), vid, vname)
            templates.append(dict(name=name, cls=out_cls, src_cls=src_cls,
                                  image=image, rot=rot, mirror=mirror,
                                  rep=rep, arr=arr))
    return templates


# ===========================================================================
# 六、分类：结构规则 + 门控模板 NCC + 方向特征
# ===========================================================================
def ncc1(a, b):
    """单点 Pearson NCC（等价 K210 find_template：模板=ROI 时滑窗只有 1 个位置）。"""
    a = a - a.mean()
    b = b - b.mean()
    d = np.sqrt((a * a).sum() * (b * b).sum())
    return 0.0 if d < 1e-9 else float(max(0.0, (a * b).sum() / d))


def _tpl_score(g, templates, cls_filter, rep):
    per_cls = {}
    best_name = {}
    for t in templates:
        if t['rep'] != rep or t['cls'] not in cls_filter:
            continue
        s = ncc1(g, t['arr'])
        if s > per_cls.get(t['cls'], -1.0):
            per_cls[t['cls']] = s
            best_name[t['cls']] = t['name']
    return per_cls, best_name


def classify(g48, templates, info=None):
    """分类。返回 dict：

    cls / score / margin / per_cls / best_tpl / via / info

    via: 'stop-rule'（结构规则判 STOP）/ 'tpl-disc'（圆盘箭头模板）/
         'tpl-bar'（条形箭头模板）/ 'tip'（方向特征）/ None（未识别）
    """
    if info is None:
        info = analyze_sign(g48)
    result = dict(cls=None, score=0.0, margin=0.0, per_cls={}, best_tpl='',
                  via=None, info=info, quantized=0.0)
    inner = center_crop_resize(g48) if info['disc'] else None

    if info['disc']:
        if info['n_glyph'] != 1:
            # 结构性规则：实心牌（0 个图案）或多笔画图案（「停」字）→ STOP
            per_cls, names = _tpl_score(inner, templates, ('STOP',), 'inner')
            result.update(cls='STOP', score=per_cls.get('STOP', 0.0),
                          per_cls=per_cls, best_tpl=names.get('STOP', ''),
                          margin=per_cls.get('STOP', 0.0) - 0.0,
                          via='stop-rule')
            result['quantized'] = quantize_score(result['score'])
            return result
        per_cls, names = _tpl_score(inner, templates, ('UTURN', 'STRAIGHT'), 'inner')
        if not per_cls:
            return result
        cls = max(per_cls, key=per_cls.get)
        score = per_cls[cls]
        others = [v for k, v in per_cls.items() if k != cls]
        result.update(cls=cls, score=score,
                      margin=score - max(others) if others else score,
                      per_cls=per_cls, best_tpl=names.get(cls, ''),
                      via='tpl-disc')
        if score < DISC_TPL_MIN:
            result['cls'] = None
            result['via'] = None
        result['quantized'] = quantize_score(result['score'])
        return result

    # 条形箭头：方向特征 + LEFT/RIGHT 模板
    per_cls, names = _tpl_score(g48, templates, ('LEFT', 'RIGHT'), 'full')
    tip_cls = TIP2CLS.get(info['tip']) if info['tip'] else None
    detail = dict(tip=info['tip'], bar_spans=info.get('bar_spans'),
                  tip_scores=info.get('tip_scores'))
    if per_cls:
        cls_t = max(per_cls, key=per_cls.get)
        score_t = per_cls[cls_t]
        others = [v for k, v in per_cls.items() if k != cls_t]
        margin = score_t - max(others) if others else score_t
        if score_t >= BAR_TPL_MIN:
            cls, via = cls_t, 'tpl-bar'
        elif tip_cls:
            cls, via = tip_cls, 'tip'
        else:
            cls, via = cls_t, 'tpl-bar'
    elif tip_cls:
        cls, score_t, margin, via = tip_cls, 0.0, 0.0, 'tip'
    else:
        return result
    result.update(cls=cls, score=score_t, margin=margin,
                  per_cls=per_cls, best_tpl=names.get(cls, ''), via=via)
    result['quantized'] = quantize_score(result['score'])
    result['detail'] = detail
    return result


def quantize_score(score, ladder=K210_LADDER):
    """连续 NCC 分数 → K210「递减阈值」策略能测出的分档值（低于最低档记 0）。"""
    for th in ladder:
        if score > th:
            return th
    return 0.0


# ---- 消融用：基线 = 整幅灰度模板 NCC、不门控、不用结构规则 ----
def classify_baseline(g48, all_full_templates):
    per_cls = {}
    for t in all_full_templates:
        s = ncc1(g48, t['arr'])
        if s > per_cls.get(t['cls'], -1):
            per_cls[t['cls']] = s
    if not per_cls:
        return None, 0.0, {}
    cls = max(per_cls, key=per_cls.get)
    return cls, per_cls[cls], per_cls


def build_baseline_templates(only_images=None):
    """基线模板：所有类别都用整幅 48×48 灰度表示（不区分盘面/条形），用于消融对照。"""
    cache = {}
    out = []
    for src_cls, image, vid, box in TEMPLATE_SOURCES:
        if only_images is not None and image not in only_images:
            continue
        if image not in cache:
            cache[image] = load_rgb(image)
        g48 = normalize_candidate(cache[image], box)
        for vname, rot, mirror in TEMPLATE_VARIANTS[src_cls]:
            out_cls = src_cls
            if mirror:
                out_cls = MIRROR_CLASS_SWAP.get(src_cls, src_cls)
            out.append(dict(name='base_%s_%s_%s' % (out_cls.lower(), vid, vname),
                            cls=out_cls,
                            arr=transform_gray(g48, rot, mirror)))
    return out


# ===========================================================================
# 七、小工具：报告器、标注、匹配
# ===========================================================================
class Reporter(object):
    def __init__(self, path):
        self.lines = []
        self.path = path

    def __call__(self, text=''):
        # Windows 控制台默认 GBK，个别符号（如 ↔）编不出来时降级替换，不影响 UTF-8 结果文件
        try:
            print(text)
        except UnicodeEncodeError:
            print(text.encode('gbk', 'replace').decode('gbk'))
        self.lines.append(text)

    def save(self):
        with open(self.path, 'w', encoding='utf-8') as f:
            f.write('\n'.join(self.lines) + '\n')


def greedy_match(cands, gt_boxes, iou_th=0.5):
    pairs, used_c, used_g = [], set(), set()
    order = sorted(range(len(cands)), key=lambda i: -cands[i]['rect'][2] * cands[i]['rect'][3])
    for gi, g in enumerate(gt_boxes):
        best_i, best_iou = -1, iou_th
        for ci in order:
            if ci in used_c:
                continue
            iou = _iou(cands[ci]['rect'], g)
            if iou > best_iou:
                best_i, best_iou = ci, iou
        if best_i >= 0:
            pairs.append((best_i, gi, best_iou))
            used_c.add(best_i)
            used_g.add(gi)
    free_c = [i for i in range(len(cands)) if i not in used_c]
    free_g = [j for j in range(len(gt_boxes)) if j not in used_g]
    return pairs, free_c, free_g


def draw_box(draw, rect, color, label='', scale=1):
    x, y, w, h = rect
    draw.rectangle((x, y, x + w, y + h), outline=color, width=max(2, 3 * scale))
    if label:
        draw.text((max(2, x), max(2, y - 13 * scale)), label, fill=color)


RESULTS = {}


# ===========================================================================
# 八、数据集 / 指标
# ===========================================================================
def load_dataset(rep):
    data = {}
    rep('=' * 78)
    rep('一、候选检测（两条路径：白纸深色大形状 + 彩色候选，合并去重）')
    rep('=' * 78)
    t_start = time.time()
    for tag in IMAGE_TAGS:
        rgb = load_rgb(tag)
        t0 = time.time()
        cands, otsu_t = detect_candidates(rgb)
        dt = time.time() - t0
        data[tag] = dict(rgb=rgb, cands=cands, otsu=otsu_t, detect_ms=dt * 1000.0)
        gts = [t for t in TARGETS if t[0] == tag]
        rep('%-3s %-20s %4dx%-4d otsu=%3.0f 候选=%2d 用时=%5.1f ms'
            % (tag, _IMAGE_FILES[tag], rgb.shape[1], rgb.shape[0],
               otsu_t, len(cands), dt * 1000.0))
        for i, c in enumerate(cands):
            rep('    [%02d] kind=%-10s rect=%-26s aspect=%.2f frac=%.3f fill=%.2f'
                % (i, c['kind'], str(c['rect']), c['aspect'], c['frac'], c['fill']))
        if gts:
            pairs, free_c, free_g = greedy_match(cands, [g[2] for g in gts])
            rep('    目标路标 %d 块：匹配 %d 块，召回 %.0f%%，多检 %d 个'
                % (len(gts), len(pairs), 100.0 * len(pairs) / len(gts), len(free_c)))
        else:
            rep('    本图无任务目标类别（彩色总表里的其它路标，未参与识别评估）')
    rep('检测总用时 %.1f ms（纯 Python 连通域，PC 侧不追求实时）'
        % ((time.time() - t_start) * 1000))
    return data


def experiment_detection(rep, data):
    n_gt = len(TARGETS)
    n_hit = 0
    n_fp = 0
    rows = []
    for tag in IMAGE_TAGS:
        gts = [t for t in TARGETS if t[0] == tag]
        if not gts:
            continue
        pairs, free_c, free_g = greedy_match(data[tag]['cands'], [g[2] for g in gts])
        n_hit += len(pairs)
        n_fp += len(free_c)
        for ci, gi, iou in pairs:
            rows.append((tag, gts[gi][1], ci, iou))
    rep('')
    rep('检测汇总：目标路标 %d 块，检出 %d 块，召回率 %.1f%%，多检 %d 个'
        % (n_gt, n_hit, 100.0 * n_hit / n_gt, n_fp))
    for tag, cls, ci, iou in rows:
        rep('    %s %-8s 候选[%02d] IoU=%.2f' % (tag, cls, ci, iou))
    RESULTS['detection'] = dict(n_gt=n_gt, n_hit=n_hit, n_fp=n_fp)
    return rows


def collect_samples(data, rep):
    """把 8 块目标路标归一化并做结构分析，得到测试样本。"""
    samples = []
    for gi, (tag, cls, box) in enumerate(TARGETS):
        cands = data[tag]['cands']
        pairs, _, _ = greedy_match(cands, [box])
        if pairs:
            rect = cands[pairs[0][0]]['rect']
        else:
            rect = box
            rep('  [警告] %s %s 未检出，分类测试改用 GT 框' % (tag, cls))
        g48 = normalize_candidate(data[tag]['rgb'], rect)
        info = analyze_sign(g48)
        samples.append(dict(idx=gi, tag=tag, cls=cls, box=rect, g48=g48, info=info))
    return samples


def run_classifier(rep, samples, templates, title, tag_filter=None, mode='hybrid'):
    """对样本分类并打印明细。mode: hybrid / baseline / tplonly。返回 (rows, ok, n)。"""
    rows = []
    ok = 0
    rep('')
    rep('-' * 78)
    rep(title)
    rep('-' * 78)
    if mode == 'hybrid':
        rep('%-3s %-9s %-9s %-5s %6s %6s %-22s %-11s %s'
            % ('img', 'expected', 'predicted', 'ok?', 'score', 'margin',
               'best_template', 'via', 'k210_bin'))
        for s in samples:
            if tag_filter is not None and s['tag'] not in tag_filter:
                continue
            r = classify(s['g48'], templates, s['info'])
            good = (r['cls'] == s['cls'])
            ok += 1 if good else 0
            rows.append(dict(tag=s['tag'], cls=s['cls'], pred=r['cls'],
                             score=r['score'], margin=r['margin'],
                             per_cls=r['per_cls'], tpl=r['best_tpl'], via=r['via'],
                             bin=r['quantized'], ok=good))
            rep('%-3s %-9s %-9s %-5s %6.3f %6.3f %-22s %-11s %.2f'
                % (s['tag'], s['cls'], str(r['cls']), 'YES' if good else 'no',
                   r['score'], r['margin'], r['best_tpl'], str(r['via']),
                   r['quantized']))
    else:
        builder = build_baseline_templates if mode == 'baseline' else None
        rep('%-3s %-9s %-9s %-5s %8s' % ('img', 'expected', 'predicted', 'ok?', 'score'))
        for s in samples:
            if tag_filter is not None and s['tag'] not in tag_filter:
                continue
            if mode == 'baseline':
                pred, score, per = classify_baseline(s['g48'], templates)
            else:
                inner = center_crop_resize(s['g48']) if s['info']['disc'] else s['g48']
                per, _ = _tpl_score(inner, templates,
                                    ('UTURN', 'STRAIGHT') if s['info']['disc']
                                    else ('LEFT', 'RIGHT'),
                                    'inner' if s['info']['disc'] else 'full')
                # STOP 用结构规则；这里只看模板能给出什么
                pred = max(per, key=per.get) if per else None
                score = per.get(pred, 0.0)
            good = (pred == s['cls'])
            ok += 1 if good else 0
            rows.append(dict(tag=s['tag'], cls=s['cls'], pred=pred, score=score or 0.0,
                             per_cls=per or {}, ok=good))
            rep('%-3s %-9s %-9s %-5s %8.3f'
                % (s['tag'], s['cls'], str(pred), 'YES' if good else 'no', score or 0.0))
    n = len(rows)
    rep('小计：%d/%d 正确，准确率 %.1f%%' % (ok, n, 100.0 * ok / max(n, 1)))
    return rows, ok, n


def score_stats(rep, rows, title='NCC 分数统计（跨域 + 留一图的模板匹配样本）：'):
    """统计「靠模板 NCC 得出类别」的样本分数（结构规则判 STOP 的分数只是参考，不计入）。"""
    ok_scores = [r['score'] for r in rows if r['ok'] and r['score'] > 0 and
                 r.get('via') in ('tpl-disc', 'tpl-bar')]
    bad_scores = [r['score'] for r in rows if not r['ok'] and r['score'] > 0 and
                  r.get('via') in ('tpl-disc', 'tpl-bar')]
    margins = [r['margin'] for r in rows if r['ok'] and r.get('margin') and
               r.get('via') in ('tpl-disc', 'tpl-bar')]
    rep('')
    rep(title)
    if ok_scores:
        rep('  正确样本 NCC: min=%.3f mean=%.3f max=%.3f（n=%d）'
            % (min(ok_scores), float(np.mean(ok_scores)), max(ok_scores),
               len(ok_scores)))
    if margins:
        rep('  正确样本 margin: min=%.3f mean=%.3f' % (min(margins), float(np.mean(margins))))
    if bad_scores:
        rep('  错误样本 NCC: max=%.3f mean=%.3f' % (max(bad_scores), float(np.mean(bad_scores))))
    else:
        rep('  错误样本：无')
    if ok_scores:
        rec = max(0.35, min(ok_scores) - 0.04)
        rep('  建议 PC 接受阈值 NCC >= %.2f（正确样本最低 %.3f）' % (rec, min(ok_scores)))
        good = 0
        for th in K210_LADDER:
            if sum(1 for s in ok_scores if s > th) >= 0.9 * len(ok_scores):
                good = th
                break
        rep('  建议 K210 板端分档阈值 <= %.2f（可覆盖 90%% 正确样本）'
            % (good if good else K210_LADDER[-1]))
        RESULTS['ncc'] = dict(ok_min=min(ok_scores), ok_mean=float(np.mean(ok_scores)),
                              bad_max=max(bad_scores) if bad_scores else None,
                              suggest=rec, k210=good if good else K210_LADDER[-1])


# ===========================================================================
# 九、实验
# ===========================================================================
def experiment_full_set(rep, samples):
    templates = build_templates()
    rep('')
    rep('二、主实验：全部模板（%d 个）分类 8 块目标路标' % len(templates))
    rows, ok, n = run_classifier(rep, samples, templates, '主实验（混合分类器）')
    RESULTS['full'] = dict(rows=rows, ok=ok, n=n, n_tpl=len(templates))
    return templates


def experiment_cross_domain(rep, samples):
    """交叉验证 A/B：彩色总表模板 ↔ 黑白打印件模板。"""
    b1_tpl = build_templates(only_images=('B1',))
    bw_tpl = build_templates(only_images=('B2', 'B3', 'B4', 'B5'))
    b1_base = build_baseline_templates(only_images=('B1',))
    bw_base = build_baseline_templates(only_images=('B2', 'B3', 'B4', 'B5'))
    res = {}
    rep('')
    rep('三、交叉验证（判断模板是否过拟合：模板与测试来自不同图片/不同印刷方式）')
    rep('  A：只用 B1 彩色总表裁的模板（%d 变体）→ 识别 B2-B5 黑白样例'
        % len(b1_tpl))
    rows, ok, n = run_classifier(rep, samples, b1_tpl, 'A. 彩色模板 → 黑白样例',
                                 ('B2', 'B3', 'B4', 'B5'))
    res['A_hybrid'] = (ok, n)
    res['A_rows'] = rows
    _, okb, nb = run_classifier(rep, samples, b1_base, 'A 对照：整幅灰度模板基线',
                                ('B2', 'B3', 'B4', 'B5'), mode='baseline')
    res['A_baseline'] = (okb, nb)
    rep('')
    rep('  B：只用 B2-B5 黑白模板（%d 变体）→ 识别 B1 彩色总表对应 3 块路标'
        % len(bw_tpl))
    rows, ok, n = run_classifier(rep, samples, bw_tpl, 'B. 黑白模板 → 彩色总表路标',
                                 ('B1',))
    res['B_hybrid'] = (ok, n)
    res['B_rows'] = rows
    _, okb, nb = run_classifier(rep, samples, bw_base, 'B 对照：整幅灰度模板基线',
                                ('B1',), mode='baseline')
    res['B_baseline'] = (okb, nb)
    RESULTS['cross'] = res
    return res


def experiment_loo(rep, samples):
    """留一图交叉验证：识别某张图时，剔除来源于该图的模板。"""
    rep('')
    rep('四、留一图交叉验证（识别一张图时剔除该图来源的模板，考察跨图片泛化）')
    rows = []
    ok = 0
    rep('%-3s %-9s %-9s %-5s %6s %-22s %-11s' %
        ('img', 'expected', 'predicted', 'ok?', 'score', 'best_template', 'via'))
    for s in samples:
        tset = build_templates(only_images=tuple(t for t in IMAGE_TAGS if t != s['tag']))
        r = classify(s['g48'], tset, s['info'])
        good = (r['cls'] == s['cls'])
        ok += 1 if good else 0
        rows.append(dict(tag=s['tag'], cls=s['cls'], pred=r['cls'], score=r['score'],
                         margin=r['margin'], per_cls=r['per_cls'], tpl=r['best_tpl'],
                         via=r['via'], ok=good, bin=r['quantized']))
        rep('%-3s %-9s %-9s %-5s %6.3f %-22s %-11s'
            % (s['tag'], s['cls'], str(r['cls']), 'YES' if good else 'no',
               r['score'], r['best_tpl'], str(r['via'])))
    rep('留一图小计：%d/%d 正确，准确率 %.1f%%'
        % (ok, len(rows), 100.0 * ok / max(len(rows), 1)))
    RESULTS['loo'] = dict(rows=rows, ok=ok, n=len(rows))
    # 基线对照
    rowsb = []
    okb = 0
    for s in samples:
        bset = build_baseline_templates(
            only_images=tuple(t for t in IMAGE_TAGS if t != s['tag']))
        pred, score, per = classify_baseline(s['g48'], bset)
        good = (pred == s['cls'])
        okb += 1 if good else 0
        rowsb.append(dict(tag=s['tag'], cls=s['cls'], pred=pred, score=score, ok=good))
    rep('留一图（基线对照，整幅灰度模板）：%d/%d'
        % (okb, len(rowsb)))
    RESULTS['loo']['baseline'] = (okb, len(rowsb))
    return rows


def _rotate_rgb(rgb, rot):
    return np.ascontiguousarray(np.rot90(rgb, k=(rot // 90) % 4))


def rotate_box(box, rot, H, W):
    """把原图坐标框换算到 np.rot90(k=rot/90) 之后的图坐标。"""
    x, y, w, h = box
    k = (rot // 90) % 4
    if k == 0:
        return (x, y, w, h)
    if k == 1:      # 逆时针 90°：src(x,y) -> dst(W-1-y, x)
        return (W - (y + h), x, h, w)
    if k == 2:
        return (W - (x + w), H - (y + h), w, h)
    return (y, H - (x + w), h, w)   # 顺时针 90°


def experiment_rotation(rep, samples):
    """旋转鲁棒性：把 48×48 归一化候选图旋转 0/90/180/270 后再分类。

    期望（按「箭头尖端朝向」语义）：
      STOP：四方向都仍是 STOP（结构规则对旋转不敏感，模板也备了 4 个旋转副本）；
      UTURN 180°→尖端朝上→STRAIGHT；STRAIGHT 180°→UTURN；LEFT 180°→RIGHT。
    （这里只测「归一化之后」的旋转，即打印件被旋转的情况；整张照片旋转后的
      检测问题属于另一层，见 README 已知限制。）
    """
    rep('')
    rep('五、旋转鲁棒性（把 48×48 归一化候选旋转 0/90/180/270 再分类）')
    templates = build_templates()
    plan = [('B1', 'STOP', [0, 90, 180, 270]),
            ('B3', 'STOP', [0, 90, 180, 270]),
            ('B2', 'UTURN', [0, 180]),
            ('B4', 'STRAIGHT', [0, 180]),
            ('B5', 'LEFT', [0, 180])]
    expect = {
        ('STOP', 0): 'STOP', ('STOP', 90): 'STOP', ('STOP', 180): 'STOP',
        ('STOP', 270): 'STOP',
        ('UTURN', 0): 'UTURN', ('UTURN', 180): 'STRAIGHT',
        ('STRAIGHT', 0): 'STRAIGHT', ('STRAIGHT', 180): 'UTURN',
        ('LEFT', 0): 'LEFT', ('LEFT', 180): 'RIGHT',
    }
    rows = []
    for tag, cls, rots in plan:
        s = [x for x in samples if x['tag'] == tag and x['cls'] == cls][0]
        for rot in rots:
            g = _rotate90(s['g48'], rot)
            r = classify(np.ascontiguousarray(g), templates)
            exp = expect[(cls, rot)]
            good = (r['cls'] == exp)
            rows.append(dict(tag=tag, rot=rot, cls=cls, pred=r['cls'],
                             expected=exp, score=r['score'], ok=good,
                             via=r['via']))
    rep('%-3s %-9s %-6s %-10s %-10s %6s %s'
        % ('img', 'source_cls', 'rot', 'expected', 'predicted', 'score', 'ok'))
    for r in rows:
        rep('%-3s %-9s %3d°  %-10s %-10s %6.3f %s'
            % (r['tag'], r['cls'], r['rot'], r['expected'], str(r['pred']),
               r['score'], 'YES' if r['ok'] else 'no'))
    ok = sum(1 for r in rows if r['ok'])
    rep('旋转测试：%d/%d 符合「箭头尖端朝向」语义预期' % (ok, len(rows)))
    rep('说明：箭头类 180° 旋转按「尖端朝向」语义应翻转类别（UTURN↔STRAIGHT、')
    rep('      LEFT↔RIGHT），90°/270° 旋转后不是样例中的路标形状，不在预期内。')
    RESULTS['rotation'] = dict(rows=rows, ok=ok, n=len(rows))
    return rows


def experiment_scale(rep, data, samples):
    """尺度鲁棒性：把整张图缩到「路标框最多边 = N 像素」后再检测+分类。

    回答「路标在画面里至少多少像素才认得出来」，等价于估计可识别距离范围。
    QVGA(320×240) 下 N/320 就是路标占画面宽度的比例。
    """
    rep('')
    rep('六、尺度鲁棒性（整图缩小到「路标框最多边 = N 像素」→ 检测 → 分类）')
    sizes = (24, 32, 40, 48, 64, 96, 160)
    templates = build_templates()
    stat = {s: dict(det=0, cls_ok=0, total=0) for s in sizes}
    detail = []
    for s in samples:
        tag, cls, box = s['tag'], s['cls'], s['box']
        rgb = data[tag]['rgb']
        max_side = max(box[2], box[3])
        for n_px in sizes:
            scale = n_px / float(max_side)
            tw = max(8, int(round(rgb.shape[1] * scale)))
            th = max(8, int(round(rgb.shape[0] * scale)))
            small = np.asarray(Image.fromarray(rgb).resize((tw, th), Image.BILINEAR))
            cands, _ = detect_candidates(small, ds=1)
            gbox = tuple(int(round(v * scale)) for v in box)
            pairs, _, _ = greedy_match(cands, [gbox], iou_th=0.45)
            stat[n_px]['total'] += 1
            if not pairs:
                detail.append((tag, cls, n_px, 'DET-FAIL', 0.0))
                continue
            stat[n_px]['det'] += 1
            g48 = normalize_candidate(small, cands[pairs[0][0]]['rect'])
            r = classify(g48, templates)
            good = (r['cls'] == cls)
            stat[n_px]['cls_ok'] += 1 if good else 0
            detail.append((tag, cls, n_px, 'OK' if good else str(r['cls']), r['score']))
    rep('%-9s %-12s %-14s' % ('sign_px', 'detected', 'classified_ok'))
    for n_px in sizes:
        st = stat[n_px]
        rep('%-9d %2d/%-9d %2d/%-11d'
            % (n_px, st['det'], st['total'], st['cls_ok'], st['total']))
    rep('')
    rep('失败明细（未检出/分类错）：')
    for tag, cls, n_px, res, score in detail:
        if res != 'OK':
            rep('    %s %-8s %3dpx -> %-10s (score %.3f)'
                % (tag, cls, n_px, res, score))
    ok_sizes = [n for n in sizes if stat[n]['cls_ok'] == stat[n]['total']]
    min_ok = min(ok_sizes) if ok_sizes else None
    rep('')
    if min_ok:
        rep('结论：路标最大边 >= %d 像素时 8 块目标路标全部识别正确（本样例集口径），'
            % min_ok)
        rep('      QVGA(320 宽) 下约占画面宽度 %.0f%%。按 15cm 路标边长、' % (100.0 * min_ok / 320))
        rep('      约 60° 水平视场估算，可识别距离约 0.4~1.6 m（需实车复核）。')
    else:
        rep('结论：在测试的最小尺寸 %d 像素下仍不能全部识别。' % sizes[-1])
    RESULTS['scale'] = dict(stat=stat, min_ok_px=min_ok)
    return detail


# ===========================================================================
# 十、标注图 / K210 模板导出
# ===========================================================================
def annotate_all(rep, data, templates):
    rep('')
    rep('=' * 78)
    rep('标注图输出（绿=识别正确，红=识别错误，橙=非目标类别，黄细框=GT）')
    rep('=' * 78)
    for tag in IMAGE_TAGS:
        rgb = data[tag]['rgb']
        im = Image.fromarray(rgb)
        dr = ImageDraw.Draw(im)
        scale = max(1, int(round(im.size[0] / 800.0)))
        gts = [t for t in TARGETS if t[0] == tag]
        for c in data[tag]['cands']:
            g48 = normalize_candidate(rgb, c['rect'])
            r = classify(g48, templates)
            matched = None
            for g in gts:
                if _iou(c['rect'], g[2]) >= 0.5:
                    matched = g
                    break
            if matched is None:
                draw_box(dr, c['rect'], (255, 165, 0),
                         '%s %.2f(other)' % (str(r['cls']), r['score']), scale)
            elif r['cls'] == matched[1]:
                draw_box(dr, c['rect'], (0, 255, 0),
                         '%s %.2f OK' % (r['cls'], r['score']), scale)
            else:
                draw_box(dr, c['rect'], (255, 0, 0),
                         '%s %.2f!=%s' % (str(r['cls']), r['score'], matched[1]), scale)
        for g in gts:
            x, y, w, h = g[2]
            dr.rectangle((x, y, x + w, y + h), outline=(255, 255, 0), width=1)
            dr.text((x + 2, y + h - 12 * scale), 'GT:' + g[1], fill=(255, 255, 0))
        out_path = os.path.join(OUT_DIR, '%s_sign.jpg' % tag)
        im.save(out_path, quality=90)
        rep('  %s' % out_path)


def export_k210_templates(rep):
    os.makedirs(TPL_DIR, exist_ok=True)
    templates = build_templates()
    for name in os.listdir(TPL_DIR):
        if name.startswith('tpl_') and name.lower().endswith('.bmp'):
            try:
                os.remove(os.path.join(TPL_DIR, name))
            except OSError:
                pass
    names = []
    for t in templates:
        im = Image.fromarray(np.clip(t['arr'], 0, 255).astype(np.uint8), mode='L')
        im.save(os.path.join(TPL_DIR, t['name'] + '.bmp'))
        names.append(t['name'] + '.bmp')
    rep('')
    rep('=' * 78)
    rep('K210 模板导出：%d 个 48×48 8bit 灰度 BMP -> %s' % (len(names), TPL_DIR))
    rep('  （圆盘类模板是「内圈图案」表示：中心 72% 裁出放大到 48×48；')
    rep('    条形箭头模板是整幅表示；板端按类别自动选择同样的处理，见 README）')
    rep('=' * 78)
    for t in templates:
        rep('  %-26s class=%-8s source=%s(%s) rot=%3d mirror=%-5s rep=%s'
            % (t['name'] + '.bmp', t['cls'], t['image'], t['src_cls'],
               t['rot'], t['mirror'], t['rep']))
    RESULTS['k210_templates'] = names
    # 模板拼图（B 开头，放在输出目录）
    cols = 6
    cell = NORM_SIZE * 3 + 18
    rows = (len(templates) + cols - 1) // cols
    sheet = Image.new('RGB', (cols * cell, rows * cell), (30, 30, 30))
    dr = ImageDraw.Draw(sheet)
    for i, t in enumerate(templates):
        im = Image.fromarray(np.clip(t['arr'], 0, 255).astype(np.uint8), mode='L')
        im = im.resize((NORM_SIZE * 3, NORM_SIZE * 3), Image.NEAREST).convert('RGB')
        x = (i % cols) * cell + 9
        y = (i // cols) * cell + 18
        sheet.paste(im, (x, y))
        dr.text((x, y - 13), t['name'], fill=(255, 255, 0))
    sheet.save(os.path.join(OUT_DIR, 'B-k210_templates.png'))
    return templates


# ===========================================================================
# 十一、主流程
# ===========================================================================
def main():
    quick = '--quick' in sys.argv
    t_all = time.time()
    os.makedirs(OUT_DIR, exist_ok=True)
    rep = Reporter(os.path.join(OUT_DIR, 'B-sign_results.txt'))
    rep('路标识别 PC 原型验证结果（sign_classify.py 自动生成）')
    rep('样例目录: %s' % IMG_DIR)
    rep('归一化 %dx%d（与 K210 端一致），模板 %dx%d，NCC 为单点 Pearson（等价板端 '
        'find_template 模板=ROI 的情况）' % (NORM_SIZE, NORM_SIZE, NORM_SIZE, NORM_SIZE))
    rep('分类器：结构规则（盘面/图案数）+ 门控模板 NCC + 条形箭头方向特征')
    rep('')

    data = load_dataset(rep)
    experiment_detection(rep, data)
    samples = collect_samples(data, rep)

    rep('')
    rep('=' * 78)
    rep('二、结构分析结果（每块目标路标的 48×48 结构特征）')
    rep('=' * 78)
    rep('%-3s %-9s %-6s %8s %8s %-6s %s'
        % ('img', 'class', 'disc', 'bodyfill', 'n_glyph', 'tip', 'tip_scores/spans'))
    for s in samples:
        info = s['info']
        extra = info.get('tip_scores') or info.get('bar_spans') or {}
        rep('%-3s %-9s %-6s %8.2f %8d %-6s %s'
            % (s['tag'], s['cls'], str(info['disc']), info['body_fill'],
               info['n_glyph'], str(info['tip']),
               {k: round(v, 2) for k, v in extra.items()}))

    templates = experiment_full_set(rep, samples)
    experiment_cross_domain(rep, samples)
    experiment_loo(rep, samples)
    # 用跨域 A/B + 留一图的样本统一给出 NCC 阈值建议（自匹配 1.0 不参与）
    stats_rows = []
    stats_rows.extend(RESULTS['loo']['rows'])
    stats_rows.extend(RESULTS['cross']['A_rows'])
    stats_rows.extend(RESULTS['cross']['B_rows'])
    score_stats(rep, stats_rows)
    if not quick:
        experiment_rotation(rep, samples)
        experiment_scale(rep, data, samples)

    annotate_all(rep, data, templates)
    export_k210_templates(rep)

    # ---- 总结 ----
    rep('')
    rep('=' * 78)
    rep('总结')
    rep('=' * 78)
    det = RESULTS['detection']
    rep('检测：%d/%d 目标路标检出（召回 %.1f%%），多检 %d 个'
        % (det['n_hit'], det['n_gt'], 100.0 * det['n_hit'] / max(det['n_gt'], 1),
           det['n_fp']))
    fu = RESULTS['full']
    rep('分类（全模板集合）：%d/%d 正确（%.1f%%）'
        % (fu['ok'], fu['n'], 100.0 * fu['ok'] / max(fu['n'], 1)))
    cr = RESULTS['cross']
    rep('交叉验证 A（彩色总表模板→黑白样例）：混合分类器 %d/%d，整幅模板基线 %d/%d'
        % (cr['A_hybrid'][0], cr['A_hybrid'][1],
           cr['A_baseline'][0], cr['A_baseline'][1]))
    rep('交叉验证 B（黑白模板→彩色总表路标）：混合分类器 %d/%d，整幅模板基线 %d/%d'
        % (cr['B_hybrid'][0], cr['B_hybrid'][1],
           cr['B_baseline'][0], cr['B_baseline'][1]))
    loo = RESULTS['loo']
    rep('留一图交叉验证：混合分类器 %d/%d（%.1f%%），整幅模板基线 %d/%d'
        % (loo['ok'], loo['n'], 100.0 * loo['ok'] / max(loo['n'], 1),
           loo['baseline'][0], loo['baseline'][1]))
    rot = RESULTS.get('rotation')
    if rot:
        rep('旋转测试：%d/%d 符合「箭头尖端朝向」语义预期' % (rot['ok'], rot['n']))
    sc = RESULTS.get('scale')
    if sc and sc.get('min_ok_px'):
        rep('尺度测试：路标最大边 >= %d 像素时全部识别正确' % sc['min_ok_px'])
    ncc = RESULTS.get('ncc', {})
    if ncc:
        rep('NCC：正确样本最低 %.3f，建议 PC 阈值 >= %.2f，K210 分档阈值 <= %.2f'
            % (ncc['ok_min'], ncc['suggest'], ncc['k210']))
    rep('K210 模板：%d 个 48×48 8bit BMP -> %s'
        % (len(RESULTS.get('k210_templates', [])), TPL_DIR))
    rep('')
    rep('总用时 %.1f 秒' % (time.time() - t_all))
    rep.save()
    print('\n结果已写入: %s' % rep.path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
