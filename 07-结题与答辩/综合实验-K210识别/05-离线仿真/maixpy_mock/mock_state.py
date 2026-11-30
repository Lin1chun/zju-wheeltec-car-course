"""离线仿真共享状态与近似算法实现（供 mock_image 调用）。"""
import math
import os
import sys

import numpy as np

TASK_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PROTO_DIR = os.path.join(TASK_DIR, '02-原型验证')
if PROTO_DIR not in sys.path:
    sys.path.insert(0, PROTO_DIR)

# ---------------------------------------------------------------- 运行状态
STATE = {
    'frames': [],        # list[np.ndarray RGB888] 作为摄像头源
    'frame_size': (320, 240),
    'frame_index': 0,
    'snapshot_count': 0,
    'stop_after': 30,
    'lcd_dir': None,
    'lcd_count': 0,
    'uart_writes': [],   # list[bytes]
    'timers': [],        # list[Timer mock]
    'log': [],
}


class StopScript(BaseException):
    """仿真跑够帧数后用来终止脚本的 while True。

    必须继承 BaseException：真实 K210 脚本主循环里普遍有
    `try: ... except Exception: print(...)` 包裹识别逻辑，若 StopScript 是
    Exception 会被脚本自己吞掉导致 `while True` 永远跑不完。
    """


def reset(frames, frame_size=(320, 240), stop_after=30, lcd_dir=None):
    STATE['frames'] = list(frames)
    STATE['frame_size'] = tuple(frame_size)
    STATE['frame_index'] = 0
    STATE['snapshot_count'] = 0
    STATE['stop_after'] = int(stop_after)
    STATE['lcd_dir'] = lcd_dir
    STATE['lcd_count'] = 0
    STATE['uart_writes'] = []
    STATE['timers'] = []
    STATE['log'] = []


def log(msg):
    STATE['log'].append(str(msg))
    print('[mock] %s' % msg)


def resolve_sd_path(path):
    """把脚本里的 /sd/xxx 映射到本机任务目录，便于离线仿真加载模板文件。"""
    p = str(path)
    if p.startswith('/sd/') or p == '/sd':
        rel = p[4:].lstrip('/')
        for base in (os.path.join(TASK_DIR, '03-K210脚本'),
                     os.path.join(TASK_DIR, '03-K210脚本', '模板'),
                     TASK_DIR):
            cand = os.path.join(base, rel) if rel else base
            if os.path.exists(cand):
                return cand
    return p


# ---------------------------------------------------------------- 传感器帧
def snapshot(mock_image_mod):
    if STATE['stop_after'] and STATE['snapshot_count'] >= STATE['stop_after']:
        raise StopScript('reached %d frames' % STATE['stop_after'])
    if not STATE['frames']:
        raise StopScript('no frames configured')
    idx = STATE['frame_index'] % len(STATE['frames'])
    STATE['frame_index'] += 1
    STATE['snapshot_count'] += 1

    src = STATE['frames'][idx]
    w, h = STATE['frame_size']
    from PIL import Image as PILImage
    pil = PILImage.fromarray(src)
    if (pil.width, pil.height) != (w, h):
        pil = pil.resize((w, h), PILImage.BILINEAR)
    img = mock_image_mod.Image.__new__(mock_image_mod.Image)
    img._arr = np.asarray(pil, dtype=np.uint8).copy()
    img._fmt = mock_image_mod.RGB565 if img._arr.ndim == 3 else mock_image_mod.GRAYSCALE

    # 每个循环迭代触发一次定时器回调（模拟 20Hz 定时器置标志）
    for t in STATE['timers']:
        t._fire()
    return img


# ---------------------------------------------------------------- 圆近似
def detect_circles(img, r_min=2, r_max=100, threshold=2000):
    """离线仿真用的简化 Hough 圆检测（梯度边缘 + 半径投票）。

    说明：不是 OpenMV imlib 的逐像素复刻，但对「表盘黑圈」这类强圆边足够给出
    合理的 (x,y,r)，用于验证脚本的 find_circles → 后续读数逻辑。
    """
    from .mock_image import Circle
    gray = img.to_numpy()
    if gray.ndim == 3:
        gray = (0.299 * gray[:, :, 0] + 0.587 * gray[:, :, 1] +
                0.114 * gray[:, :, 2]).astype(np.float32)
    else:
        gray = gray.astype(np.float32)
    h, w = gray.shape
    gy, gx = np.gradient(gray)
    mag = np.hypot(gx, gy)
    if mag.size == 0:
        return []
    try:
        thr = float(np.percentile(mag, 93))
    except Exception:
        return []
    ys, xs = np.nonzero(mag > max(thr, 20.0))
    if len(xs) < 80:
        return []
    # 限制计算量：均匀抽稀到 <= 900 个边缘点
    stride = max(1, len(xs) // 900)
    xs = xs[::stride].astype(np.float32)
    ys = ys[::stride].astype(np.float32)

    r_min = max(4, int(r_min)); r_max = min(int(r_max), max(w, h) // 2 + 2)
    if r_max <= r_min:
        return []
    r_span = r_max - r_min
    r_step = max(2, r_span // 28)
    radii = list(range(r_min, r_max + 1, r_step))
    n_theta = 60
    thetas = np.deg2rad(np.arange(0, 360, 360.0 / n_theta, dtype=np.float32))
    sin_t = np.sin(thetas); cos_t = np.cos(thetas)

    acc = np.zeros((h, w), dtype=np.float32)
    for r in radii:
        cx = xs[:, None] - r * sin_t[None, :]
        cy = ys[:, None] + r * cos_t[None, :]
        valid = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
        ix = cx[valid].astype(np.int32)
        iy = cy[valid].astype(np.int32)
        if len(ix):
            np.add.at(acc, (iy, ix), 1.0)

    min_votes = max(8.0, float(threshold) / 300.0)
    circles = []
    work = acc.copy()
    for _ in range(6):  # 取前 6 个峰
        idx = int(np.argmax(work))
        votes = float(work.ravel()[idx])
        if votes < min_votes:
            break
        iy, ix = divmod(idx, acc.shape[1])
        c_x, c_y = int(ix), int(iy)
        # 半径回算：对边缘点到圆心的距离做近环统计（取最像圆环的半径）
        d = np.hypot(xs - c_x, ys - c_y)
        best_r, best_v2 = 0, -1.0
        for r in radii:
            band = np.abs(d - r) < max(2.0, r * 0.08)
            v = float(band.sum()) / max(1, int(2 * np.pi * r / max(1, r_step)))
            if v > best_v2:
                best_v2, best_r = v, r
        if best_r > 0:
            circles.append(Circle(c_x, c_y, best_r, int(votes)))
        # 抑制邻域后继续找下一个峰
        y0, y1 = max(0, iy - max(8, best_r)), min(acc.shape[0], iy + max(8, best_r))
        x0, x1 = max(0, ix - max(8, best_r)), min(acc.shape[1], ix + max(8, best_r))
        work[y0:y1, x0:x1] = 0
    circles.sort(key=lambda c: c.magnitude(), reverse=True)
    return circles


# ---------------------------------------------------------------- 模板匹配
def template_match(img, template, threshold=0.5, roi=None, step=4):
    """numpy 版 NCC，返回 (x, y, w, h) 或 None。"""
    I = img.to_numpy()
    if I.ndim == 3:
        I = (0.299 * I[:, :, 0] + 0.587 * I[:, :, 1] + 0.114 * I[:, :, 2])
    I = I.astype(np.float32)
    T = template.to_numpy()
    if T.ndim == 3:
        T = (0.299 * T[:, :, 0] + 0.587 * T[:, :, 1] + 0.114 * T[:, :, 2])
    T = T.astype(np.float32)

    x0, y0, W, H = 0, 0, I.shape[1], I.shape[0]
    if roi:
        x0, y0, W, H = [int(v) for v in roi]
        x0 = max(0, min(x0, I.shape[1] - 1)); y0 = max(0, min(y0, I.shape[0] - 1))
        W = max(1, min(W, I.shape[1] - x0)); H = max(1, min(H, I.shape[0] - y0))
    if T.shape[0] > H or T.shape[1] > W:
        return None
    region = I[y0:y0 + H, x0:x0 + W]
    th, tw = T.shape
    step = max(1, int(step))
    pos_y = list(range(0, H - th + 1, step))
    pos_x = list(range(0, W - tw + 1, step))
    if not pos_y or not pos_x:
        return None
    # 限制计算量
    if len(pos_y) * len(pos_x) * th * tw > 60_000_000:
        step *= 2
        pos_y = list(range(0, H - th + 1, step))
        pos_x = list(range(0, W - tw + 1, step))
    Tn = T - T.mean()
    Tn_norm = math.sqrt(float((Tn * Tn).sum()))
    if Tn_norm < 1e-6:
        return None
    best = (-2.0, None)
    for py in pos_y:
        for px in pos_x:
            win = region[py:py + th, px:px + tw]
            wm = win - win.mean()
            denom = math.sqrt(float((wm * wm).sum())) * Tn_norm
            if denom < 1e-6:
                continue
            score = float((wm * Tn).sum()) / denom
            if score > best[0]:
                best = (score, (x0 + px, y0 + py, tw, th))
    if best[1] is not None and best[0] >= threshold:
        return best[1]
    return None


# ---------------------------------------------------------------- AprilTag
def detect_apriltags(img, roi=None, families=None):
    """用 02-原型验证/marker_decode.py 的检测器近似 find_apriltags()。"""
    try:
        import marker_decode
    except Exception as exc:
        log('marker_decode import failed: %r' % (exc,))
        return []
    fam = families
    if fam is not None:
        # 脚本可能传 image.TAG36H11 或组合位标志；只拒绝显式的 0
        try:
            if int(fam) == 0:
                return []
        except Exception:
            pass
    arr = img.to_numpy()
    if arr.ndim == 3:
        gray = (0.299 * arr[:, :, 0] + 0.587 * arr[:, :, 1] +
                0.114 * arr[:, :, 2]).astype(np.float32)
    else:
        gray = arr.astype(np.float32)
    try:
        res = marker_decode.decode(gray)
    except Exception as exc:
        log('apriltag detect error: %r' % (exc,))
        return []
    if not res or res.get('id') is None:
        return []
    from .mock_image import AprilTag
    quad = res['quad']
    return [AprilTag(res['id'], [(float(p[0]), float(p[1])) for p in quad],
                     rotation=math.radians(res.get('angle', 0.0)))]


# ---------------------------------------------------------------- LCD/UART 捕获
def display_lcd(pil_img):
    dirname = STATE['lcd_dir']
    if dirname:
        os.makedirs(dirname, exist_ok=True)
        path = os.path.join(dirname, 'lcd_%03d.png' % STATE['lcd_count'])
        pil_img.save(path)
    STATE['lcd_count'] += 1


def record_uart(data):
    try:
        STATE['uart_writes'].append(bytes(data))
    except Exception:
        pass


def parse_uart_frames():
    """把捕获到的串口字节流拼起来，按 0xCC..0xDD 解析 14 字节帧。"""
    data = b''.join(STATE['uart_writes'])
    frames = []
    i = 0
    while i + 14 <= len(data):
        if data[i] == 0xCC and data[i + 13] == 0xDD:
            frame = data[i:i + 14]
            bcc = 0
            for b in frame[:12]:
                bcc ^= b
            if bcc == frame[12]:
                import struct
                _, cam_w, cam_h, cx, cy, size, start = struct.unpack('<B5H3B', frame)[:7]
                frames.append({'cam_w': cam_w, 'cam_h': cam_h, 'cx': cx, 'cy': cy,
                               'size': size, 'start': start})
                i += 14
                continue
        i += 1
    return frames
