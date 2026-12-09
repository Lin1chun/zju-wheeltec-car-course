"""离线仿真：模拟 CanMV(MaixPy) K210 的 `image` 模块。

目的：在没有实车/硬件的情况下，把**真正的 K210 脚本**跑在 PC 上：
  - 用样例照片当摄像头帧（sensor.snapshot() 供给）；
  - 脚本里的识别算法（find_blobs / find_circles / find_apriltags /
    find_template / get_pixel / copy / resize ...）由本模块用 numpy+Pillow 近似实现；
  - LCD 画面最后保存成 PNG，可直接看脚本“在 K210 屏幕上会显示什么”。

⚠️ 定位是**逻辑/接口级仿真**，不是逐像素复刻：
  - find_circles 用「亮区连通域近似」代替 Hough（速度考虑），阈值参数被忽略；
  - find_qrcodes 返回空（真 QR 由板端固件完成，仿真不实现）；
  - find_template 是 numpy 版 NCC，与板端结果接近但不等价；
  - 相机噪声、镜头畸变、真实缩放/曝光不支持。
凡是经过本仿真跑通的，只说明脚本逻辑与接口正确；算法效果仍以 `prototype/`
的 PC 原型与硬件恢复后的实车测试为准。
"""
import math

import numpy as np
from PIL import Image as PILImage, ImageDraw, ImageFont

from . import mock_state

# ---------------------------------------------------------------- 常量
GRAYSCALE = 'GRAYSCALE'
RGB565 = 'RGB565'
SEARCH_EX = 0
SEARCH_DS = 1

# AprilTag 家族常量（数值与固件一致即可，仅脚本里用来比较）
# 用位标志模拟固件里的家族常量，允许脚本 families = TAG36H11 | TAG16H5
TAG16H5 = 1
TAG25H7 = 2
TAG25H9 = 4
TAG36H10 = 8
TAG36H11 = 16
ARTOOLKIT = 32


def _font(scale):
    try:
        size = max(8, int(10 * scale))
        return ImageFont.truetype('C:/Windows/Fonts/msyh.ttc', size)
    except Exception:
        return ImageFont.load_default()


def _to_gray(arr):
    if arr.ndim == 2:
        return arr
    return (0.299 * arr[:, :, 0] + 0.587 * arr[:, :, 1] + 0.114 * arr[:, :, 2]).astype(np.uint8)


def _to_rgb(arr):
    if arr.ndim == 3:
        return arr
    return np.stack([arr, arr, arr], axis=2)


def _lab_f(t):
    """CIELAB 的 f(t) 分段函数。"""
    return np.where(t > 0.008856, np.cbrt(t), 7.787 * t + 16.0 / 116.0)


class Image:
    def __init__(self, *args):
        # image.Image("/sd/xxx.bmp")  或  image.Image(w, h, fmt, buffer)
        if len(args) == 1 and isinstance(args[0], str):
            path = mock_state.resolve_sd_path(args[0])
            pil = PILImage.open(path).convert('RGB' if self._path_is_rgb(path) else 'L')
            self._arr = np.asarray(pil, dtype=np.uint8)
            self._fmt = RGB565 if self._arr.ndim == 3 else GRAYSCALE
        elif len(args) == 4:
            w, h, fmt, buf = args
            self._fmt = fmt
            if fmt == GRAYSCALE:
                self._arr = np.frombuffer(bytes(buf), dtype=np.uint8)[:w * h].reshape(h, w).copy()
            else:
                raw = np.frombuffer(bytes(buf), dtype=np.uint8)[:w * h * 3].reshape(h, w, 3)
                self._arr = raw.copy()
        else:
            raise ValueError('unsupported Image() arguments: %r' % (args,))

    @staticmethod
    def _path_is_rgb(path):
        # K210 脚本从 /sd 加载的一般是灰度模板（bmp/pgm），统一按灰度读
        return False

    # ---------------------------------------------------- 基础属性
    def width(self):
        return self._arr.shape[1]

    def height(self):
        return self._arr.shape[0]

    def format(self):
        return self._fmt

    def to_numpy(self):
        return self._arr

    def get_pixel(self, x, y):
        x = int(x); y = int(y)
        if x < 0 or y < 0 or x >= self.width() or y >= self.height():
            return 0
        v = self._arr[y, x]
        if self._arr.ndim == 2:
            return int(v)
        return (int(v[0]), int(v[1]), int(v[2]))

    def set_pixel(self, x, y, color):
        x = int(x); y = int(y)
        if 0 <= x < self.width() and 0 <= y < self.height():
            self._arr[y, x] = self._color(color)

    # ---------------------------------------------------- 颜色/形态
    def _color(self, color):
        if self._arr.ndim == 2:
            if isinstance(color, (tuple, list, np.ndarray)):
                return int(sum(int(c) for c in color) / len(color))
            return int(color)
        if isinstance(color, (tuple, list, np.ndarray)):
            vals = [int(c) for c in color]
            if len(vals) == 3:
                return tuple(vals)
            return (vals[0], vals[0], vals[0])
        return (int(color), int(color), int(color))

    def _draw_color(self, color):
        c = self._color(color)
        return c

    def copy(self, roi=None, x_scale=1.0, y_scale=1.0):
        if roi is None:
            arr = self._arr.copy()
        else:
            x, y, w, h = [int(v) for v in roi]
            x = max(0, min(x, self.width() - 1)); y = max(0, min(y, self.height() - 1))
            w = max(1, min(w, self.width() - x)); h = max(1, min(h, self.height() - y))
            arr = self._arr[y:y + h, x:x + w].copy()
        out = Image.__new__(Image)
        out._arr = arr
        out._fmt = self._fmt
        if x_scale != 1.0 or y_scale != 1.0:
            nw = max(1, int(out.width() * x_scale))
            nh = max(1, int(out.height() * y_scale))
            out = out.resize(nw, nh)
        return out

    def crop(self, roi=None, x_scale=1.0, y_scale=1.0):
        img = self.copy(roi=roi)
        w = max(1, int(img.width() * x_scale))
        h = max(1, int(img.height() * y_scale))
        return img.resize(w, h)

    def resize(self, w, h):
        w, h = int(w), int(h)
        pil = PILImage.fromarray(self._arr)
        pil = pil.resize((w, h), PILImage.BILINEAR)
        out = Image.__new__(Image)
        out._arr = np.asarray(pil, dtype=np.uint8)
        out._fmt = self._fmt
        return out

    def mean_pool(self, x_size, y_size, roi=None):
        img = self.copy(roi=roi) if roi else self
        w = max(1, img.width() // int(x_size))
        h = max(1, img.height() // int(y_size))
        return img.resize(w, h)

    def to_grayscale(self):
        out = Image.__new__(Image)
        out._arr = _to_gray(self._arr).copy()
        out._fmt = GRAYSCALE
        return out

    def to_rgb565(self):
        if self._arr.ndim == 3:
            return self
        out = Image.__new__(Image)
        out._arr = _to_rgb(self._arr)
        out._fmt = RGB565
        return out

    def binary(self, thresholds, invert=False):
        gray = _to_gray(self._arr)
        mask = np.zeros_like(gray, dtype=bool)
        for t in thresholds:
            lo, hi = int(t[0]), int(t[1])
            mask |= (gray >= lo) & (gray <= hi)
        if invert:
            mask = ~mask
        self._arr = np.where(mask, 255, 0).astype(np.uint8)
        self._fmt = GRAYSCALE

    def dilate(self, size=1):
        kernel = int(size)
        arr = _to_gray(self._arr)
        out = arr.copy()
        for _ in range(kernel):
            out = np.maximum.reduce([np.roll(out, 1, 0), np.roll(out, -1, 0),
                                     np.roll(out, 1, 1), np.roll(out, -1, 1), out])
        self._arr = out
        self._fmt = GRAYSCALE

    def erode(self, size=1):
        kernel = int(size)
        arr = _to_gray(self._arr)
        out = arr.copy()
        for _ in range(kernel):
            out = np.minimum.reduce([np.roll(out, 1, 0), np.roll(out, -1, 0),
                                     np.roll(out, 1, 1), np.roll(out, -1, 1), out])
        self._arr = out
        self._fmt = GRAYSCALE

    def lens_corr(self, strength=1.0):
        return self

    def rotation_corr(self, *args, **kwargs):
        return self

    # ---------------------------------------------------- 阈值 -> 掩膜
    def _lab_arrays(self):
        """标准 sRGB→CIELAB(D65)，返回 (L 0~100, a 有符号, b 有符号)。

        2026-11-30 修正：原先用 PIL `convert('LAB')` 再各通道 -128，实测 Pillow
        的 LAB 输出不是 a*=值+128 的编码（灰度会得到 a=b=0，纯红 a=81/b=70，
        纯绿 a=177/b=81），减 128 后红/绿/中性色的 a/b 全错，导致仿真里所有
        RGB565+LAB 颜色阈值不可信。这里改成标准公式，与 CanMV imlib 的
        find_blobs LAB 阈值约定（L 0~100、a/b 有符号）一致。
        （imlib 走 RGB565 查表，和标准 CIE 数值可能差几个单位，实车仍需标定。）
        """
        rgb = _to_rgb(self._arr).astype(np.float64) / 255.0
        lin = np.where(rgb <= 0.04045, rgb / 12.92,
                       ((rgb + 0.055) / 1.055) ** 2.4)
        r = lin[:, :, 0]
        g = lin[:, :, 1]
        b = lin[:, :, 2]
        x = 0.4124564 * r + 0.3575761 * g + 0.1804375 * b
        y = 0.2126729 * r + 0.7151522 * g + 0.0721750 * b
        z = 0.0193339 * r + 0.1191920 * g + 0.9503041 * b
        xn, yn, zn = 0.95047, 1.0, 1.08883
        fx = _lab_f(x / xn)
        fy = _lab_f(y / yn)
        fz = _lab_f(z / zn)
        L = (116.0 * fy - 16.0).astype(np.float32)
        a = (500.0 * (fx - fy)).astype(np.float32)
        bb = (200.0 * (fy - fz)).astype(np.float32)
        return L, a, bb

    def _threshold_mask(self, thresholds, roi):
        x0, y0, w, h = 0, 0, self.width(), self.height()
        if roi:
            x0, y0, w, h = [int(v) for v in roi]
            x0 = max(0, min(x0, self.width() - 1)); y0 = max(0, min(y0, self.height() - 1))
            w = max(1, min(w, self.width() - x0)); h = max(1, min(h, self.height() - y0))
        if self._arr.ndim == 2:
            gray = self._arr[y0:y0 + h, x0:x0 + w].astype(np.float32)
            mask = np.zeros(gray.shape, dtype=bool)
            for t in thresholds:
                if len(t) == 2:
                    lo, hi = float(t[0]), float(t[1])
                else:  # 给了 LAB 阈值但图是灰度：按 L 通道取
                    lo, hi = float(t[0]), float(t[1])
                mask |= (gray >= lo) & (gray <= hi)
        else:
            L, A, B = self._lab_arrays()
            L = L[y0:y0 + h, x0:x0 + w]; A = A[y0:y0 + h, x0:x0 + w]; B = B[y0:y0 + h, x0:x0 + w]
            mask = np.zeros(L.shape, dtype=bool)
            for t in thresholds:
                if len(t) == 6:
                    mask |= ((L >= t[0]) & (L <= t[1]) & (A >= t[2]) & (A <= t[3]) &
                             (B >= t[4]) & (B <= t[5]))
                elif len(t) == 2:
                    # 对 RGB 图给灰度阈值：用三分量均值近似
                    g = (0.299 * self._arr[y0:y0 + h, x0:x0 + w, 0] +
                         0.587 * self._arr[y0:y0 + h, x0:x0 + w, 1] +
                         0.114 * self._arr[y0:y0 + h, x0:x0 + w, 2]).astype(np.float32)
                    mask |= (g >= t[0]) & (g <= t[1])
        return mask, (x0, y0, w, h)

    # ---------------------------------------------------- 连通域/Blob
    def _components(self, mask, merge=False, margin=0):
        h, w = mask.shape
        labels = np.zeros((h, w), dtype=np.int32)
        comps = []
        cur = 0
        ys, xs = np.nonzero(mask)
        for sy, sx in zip(ys.tolist(), xs.tolist()):
            if labels[sy, sx]:
                continue
            cur += 1
            stack = [(sy, sx)]
            labels[sy, sx] = cur
            pts = []
            while stack:
                y, x = stack.pop()
                pts.append((y, x))
                if y > 0 and mask[y - 1, x] and not labels[y - 1, x]:
                    labels[y - 1, x] = cur; stack.append((y - 1, x))
                if y + 1 < h and mask[y + 1, x] and not labels[y + 1, x]:
                    labels[y + 1, x] = cur; stack.append((y + 1, x))
                if x > 0 and mask[y, x - 1] and not labels[y, x - 1]:
                    labels[y, x - 1] = cur; stack.append((y, x - 1))
                if x + 1 < w and mask[y, x + 1] and not labels[y, x + 1]:
                    labels[y, x + 1] = cur; stack.append((y, x + 1))
            pts = np.array(pts, dtype=np.int32)
            comps.append(pts)
        return comps

    def find_blobs(self, thresholds, roi=None, x_stride=2, y_stride=1, invert=False,
                   area_threshold=10, pixels_threshold=10, merge=False, margin=0, **kw):
        mask, (x0, y0, w, h) = self._threshold_mask(thresholds, roi)
        if invert:
            mask = ~mask
        blobs = []
        for pts in self._components(mask):
            if len(pts) < max(pixels_threshold, 1):
                continue
            ys, xs = pts[:, 0], pts[:, 1]
            bx, by = int(xs.min()), int(ys.min())
            bw, bh = int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)
            if bw * bh < area_threshold:
                continue
            cx = int(round(float(xs.mean()))) + x0
            cy = int(round(float(ys.mean()))) + y0
            blobs.append(Blob((bx + x0, by + y0, bw, bh), len(pts), (cx, cy)))
        # merge：把外接框相交的 blob 合并（近似）
        if merge and len(blobs) > 1:
            merged = []
            used = [False] * len(blobs)
            for i, b in enumerate(blobs):
                if used[i]:
                    continue
                x1, y1, w1, h1 = b.rect()
                px, py = b.pixels(), b.count()
                used[i] = True
                for j in range(i + 1, len(blobs)):
                    if used[j]:
                        continue
                    x2, y2, w2, h2 = blobs[j].rect()
                    if (x1 <= x2 + w2 + margin and x2 <= x1 + w1 + margin and
                            y1 <= y2 + h2 + margin and y2 <= y1 + h1 + margin):
                        nx = min(x1, x2); ny = min(y1, y2)
                        nx2 = max(x1 + w1, x2 + w2); ny2 = max(y1 + h1, y2 + h2)
                        w1, h1 = nx2 - nx, ny2 - ny
                        x1, y1 = nx, ny
                        px += blobs[j].pixels()
                        used[j] = True
                merged.append(Blob((x1, y1, w1, h1), px,
                                   (x1 + w1 // 2, y1 + h1 // 2)))
            blobs = merged
        return blobs

    # ---------------------------------------------------- 圆
    def find_circles(self, roi=None, x_stride=2, y_stride=1, threshold=2000,
                     x_margin=10, y_margin=10, r_margin=10, r_min=2, r_max=100,
                     r_step=2, **kw):
        """简化 Hough 实现（见 mock_state.detect_circles 说明）。"""
        return mock_state.detect_circles(self, r_min=r_min, r_max=r_max,
                                         threshold=threshold)

    # ---------------------------------------------------- 矩形
    def find_rects(self, rects=None, roi=None, threshold=10000, **kw):
        blobs = self.find_blobs([(0, 60), (0, 60, -128, 127, -128, 127)], roi=roi,
                                pixels_threshold=100)
        out = []
        for b in blobs:
            x, y, w, h = b.rect()
            if w < 8 or h < 8:
                continue
            aspect = min(w, h) / float(max(w, h))
            if aspect > 0.66:
                out.append(Rect((x, y, w, h), 8000, 1))
        return out

    # ---------------------------------------------------- 模板匹配
    def find_template(self, template, threshold=0.5, roi=None, step=4,
                      search=SEARCH_EX, **kw):
        return mock_state.template_match(self, template, threshold, roi, step)

    # ---------------------------------------------------- AprilTag / QR / 条码
    def find_apriltags(self, roi=None, families=TAG36H11, **kw):
        return mock_state.detect_apriltags(self, roi=roi, families=families)

    def find_qrcodes(self, roi=None, **kw):
        return []

    def find_datamatrices(self, roi=None, **kw):
        return []

    def find_barcodes(self, roi=None, **kw):
        return []

    def find_lines(self, roi=None, **kw):
        return []

    def find_line_segments(self, roi=None, merge_distance=0, max_theta_diff=15, **kw):
        return []

    def find_edges(self, edge_type=0, roi=None, **kw):
        return self

    # ---------------------------------------------------- 绘制
    def _pil(self):
        if self._arr.ndim == 2:
            return PILImage.fromarray(self._arr, 'L')
        return PILImage.fromarray(self._arr, 'RGB')

    def _commit(self, pil):
        self._arr = np.asarray(pil, dtype=np.uint8)

    def draw_rectangle(self, rect, color=(255, 0, 0), thickness=1, fill=False):
        dr = ImageDraw.Draw(self._pil())
        x, y, w, h = [int(v) for v in rect]
        col = self._draw_color(color)
        if fill:
            dr.rectangle([x, y, x + w - 1, y + h - 1], fill=col)
        else:
            for t in range(max(1, int(thickness))):
                dr.rectangle([x + t, y + t, x + w - 1 - t, y + h - 1 - t], outline=col)
        pil = dr._image
        self._commit(pil)

    def draw_circle(self, x, y, r, color=(255, 0, 0), thickness=1, fill=False):
        dr = ImageDraw.Draw(self._pil())
        col = self._draw_color(color)
        for t in range(max(1, int(thickness))):
            dr.ellipse([x - r + t, y - r + t, x + r - t, y + r - t],
                       outline=None if fill else col, fill=col if fill else None)
        self._commit(dr._image)

    def draw_line(self, x1, y1, x2, y2, color=(255, 0, 0), thickness=1):
        dr = ImageDraw.Draw(self._pil())
        col = self._draw_color(color)
        dr.line([int(x1), int(y1), int(x2), int(y2)], fill=col, width=max(1, int(thickness)))
        self._commit(dr._image)

    def draw_cross(self, x, y, color=(255, 0, 0), size=5, thickness=1):
        self.draw_line(x - size, y, x + size, y, color, thickness)
        self.draw_line(x, y - size, x, y + size, color, thickness)

    def draw_string(self, x, y, text, color=(255, 0, 0), scale=1.0, **kw):
        dr = ImageDraw.Draw(self._pil())
        col = self._draw_color(color)
        try:
            dr.text((int(x), int(y)), str(text), fill=col, font=_font(scale))
        except Exception:
            dr.text((int(x), int(y)), str(text), fill=col)
        self._commit(dr._image)

    def draw_image(self, img, x, y, x_scale=1.0, y_scale=1.0, roi=None, alpha=255):
        src = img.copy(roi=roi) if roi else img
        if x_scale != 1.0 or y_scale != 1.0:
            src = src.resize(max(1, int(src.width() * x_scale)),
                             max(1, int(src.height() * y_scale)))
        base = self._pil()
        over = src._pil()
        base.paste(over, (int(x), int(y)))
        self._commit(base)

    # ---------------------------------------------------- 保存
    def save(self, path, **kw):
        self._pil().save(str(path))


class Blob:
    def __init__(self, rect, pixels, centroid):
        self._rect = tuple(int(v) for v in rect)
        self._pixels = int(pixels)
        self._centroid = (int(centroid[0]), int(centroid[1]))

    def rect(self):
        return self._rect

    def x(self):
        return self._rect[0]

    def y(self):
        return self._rect[1]

    def w(self):
        return self._rect[2]

    def h(self):
        return self._rect[3]

    def cx(self):
        return self._centroid[0]

    def cy(self):
        return self._centroid[1]

    def pixels(self):
        return self._pixels

    def area(self):
        return self._rect[2] * self._rect[3]

    def count(self):
        return 1

    def code(self):
        return 0

    def rotation(self):
        return 0.0

    def elongation(self):
        return 1.0

    def roundness(self):
        return 0.5

    def corners(self):
        x, y, w, h = self._rect
        return [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]

    def min_corners(self):
        return self.corners()

    def max_corners(self):
        return self.corners()

    def __repr__(self):
        return 'Blob(rect=%r, pixels=%d)' % (self._rect, self._pixels)


class Circle:
    def __init__(self, x, y, r, magnitude):
        self._x, self._y, self._r, self._m = int(x), int(y), int(r), int(magnitude)

    def x(self):
        return self._x

    def y(self):
        return self._y

    def r(self):
        return self._r

    def magnitude(self):
        return self._m

    def __repr__(self):
        return 'Circle(x=%d, y=%d, r=%d, mag=%d)' % (self._x, self._y, self._r, self._m)


class Rect:
    def __init__(self, rect, magnitude, theta):
        self._rect = tuple(int(v) for v in rect)
        self._m = magnitude
        self._theta = theta

    def rect(self):
        return self._rect

    def x(self):
        return self._rect[0]

    def y(self):
        return self._rect[1]

    def w(self):
        return self._rect[2]

    def h(self):
        return self._rect[3]

    def magnitude(self):
        return self._m

    def corners(self):
        x, y, w, h = self._rect
        return [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]

    def __repr__(self):
        return 'Rect(rect=%r)' % (self._rect,)


class AprilTag:
    def __init__(self, tag_id, corners, family=TAG36H11, rotation=0.0):
        self._id = int(tag_id)
        self._corners = [(float(x), float(y)) for x, y in corners]
        self._family = family
        self._rotation = float(rotation)
        xs = [p[0] for p in self._corners]
        ys = [p[1] for p in self._corners]
        self._rect = (int(min(xs)), int(min(ys)), int(max(xs) - min(xs)),
                      int(max(ys) - min(ys)))
        self._cx = int(sum(xs) / len(xs))
        self._cy = int(sum(ys) / len(ys))

    def id(self):
        return self._id

    def family(self):
        return self._family

    def rect(self):
        return self._rect

    def cx(self):
        return self._cx

    def cy(self):
        return self._cy

    def corners(self):
        return self._corners

    def rotation(self):
        return self._rotation

    def __repr__(self):
        return 'AprilTag(id=%d, rect=%r)' % (self._id, self._rect)
