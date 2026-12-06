"""K210 脚本离线仿真运行器。

示例：
  # 压力表模式：用 A1 近景照片连续喂 20 帧
  python run_offline.py --script "..\\03-K210脚本\\recognize_gauge_k210.py" ^
      --image "..\\示例图片\\A1-压力表特写.jpg" --frames 20

  # 路标模式：把黑白路标合成到带黑线的场景里
  python run_offline.py --script "..\\03-K210脚本\\recognize_sign_k210.py" ^
      --compose-sign "..\\示例图片\\B3-路标-停.jpg" --frames 20

产出：
  - 控制台打印串口帧统计（start 动作码序列、BCC 是否合法、帧数）；
  - 05-离线仿真/输出/<脚本名>/lcd_*.png（即脚本画在 K210 LCD 上的画面）；
  - report.json（运行摘要）。
"""
import argparse
import json
import os
import sys
import traceback

import numpy as np
from PIL import Image as PILImage

HERE = os.path.dirname(os.path.abspath(__file__))
TASK_DIR = os.path.dirname(HERE)
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import maixpy_mock  # noqa: E402
from maixpy_mock import mock_state  # noqa: E402


def load_rgb(path):
    return np.asarray(PILImage.open(path).convert('RGB'), dtype=np.uint8)


def compose_sign_scene(sign_path, size=(320, 240), sign_size=110, offset=(0, 0),
                       line=True):
    """把路标照片合成到「灰色地面 + 底部黑线」的仿真场景。"""
    w, h = size
    canvas = np.full((h, w, 3), 190, dtype=np.uint8)
    # 地面渐变/噪声，避免过于理想
    yy = np.linspace(0, 15, h, dtype=np.float32)[:, None, None]
    canvas = np.clip(canvas.astype(np.float32) + yy, 0, 255).astype(np.uint8)
    if line:
        y0 = h - 26
        canvas[y0:y0 + 12, :, :] = 20

    sign = PILImage.open(sign_path).convert('RGB')
    # 裁成正方形（取中间区域）
    sw, sh = sign.size
    side = min(sw, sh)
    sign = sign.crop(((sw - side) // 2, (sh - side) // 2,
                      (sw + side) // 2, (sh + side) // 2))
    sign = sign.resize((sign_size, sign_size), PILImage.BILINEAR)
    x = max(0, min(w - sign_size, (w - sign_size) // 2 + offset[0]))
    y = max(0, min(h - sign_size, 24 + offset[1]))
    canvas[y:y + sign_size, x:x + sign_size] = np.asarray(sign)
    return canvas


def compose_gauge_scene(gauge_path, size=(320, 240), gauge_size=200,
                        center_frac=(0.5, 0.42)):
    """把压力表照片裁成表盘方形后缩到画面中央（模拟车停在表前 30~40cm）。

    A1 这类竖幅照片若直接缩放成正方形会把表盘压扁；这里先按表盘位置裁正方形
    （默认横向居中、纵向 42% 处），保证表盘仍是圆。
    """
    w, h = size
    canvas = np.full((h, w, 3), 200, dtype=np.uint8)
    g = PILImage.open(gauge_path).convert('RGB')
    gw, gh = g.size
    side = min(gw, gh)
    cx = int(gw * center_frac[0])
    cy = int(gh * center_frac[1])
    x0 = max(0, min(gw - side, cx - side // 2))
    y0 = max(0, min(gh - side, cy - side // 2))
    g = g.crop((x0, y0, x0 + side, y0 + side))
    g = g.resize((gauge_size, gauge_size), PILImage.BILINEAR)
    x = (w - gauge_size) // 2
    y = (h - gauge_size) // 2
    canvas[y:y + gauge_size, x:x + gauge_size] = np.asarray(g)
    return canvas


def build_frames(args):
    frames = []
    if args.compose_sign:
        for p in args.compose_sign:
            frames.append(compose_sign_scene(p, sign_size=args.sign_size,
                                             line=not args.no_line))
    if args.compose_gauge:
        for p in args.compose_gauge:
            frames.append(compose_gauge_scene(p, gauge_size=args.gauge_size))
    for p in args.image:
        frames.append(load_rgb(p))
    if not frames:
        raise SystemExit('至少给一个 --image / --compose-sign / --compose-gauge')
    return frames


def _rle(seq):
    if not seq:
        return []
    out = []
    cur, n = seq[0], 0
    for v in seq:
        if v == cur:
            n += 1
        else:
            out.append((cur, n))
            cur, n = v, 1
    out.append((cur, n))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--script', required=True)
    ap.add_argument('--image', action='append', default=[])
    ap.add_argument('--compose-sign', action='append', default=[])
    ap.add_argument('--compose-gauge', action='append', default=[])
    ap.add_argument('--frames', type=int, default=20)
    ap.add_argument('--out', default=os.path.join(HERE, '输出'))
    ap.add_argument('--sign-size', type=int, default=110)
    ap.add_argument('--gauge-size', type=int, default=200)
    ap.add_argument('--no-line', action='store_true')
    ap.add_argument('--vga', action='store_true')
    ap.add_argument('--no-lcd', action='store_true')
    ap.add_argument('--force-digital', action='store_true',
                    help='把脚本里 DIGITAL_ONLY_AT_STATION 置 False（单图调数字表用）')
    ap.add_argument('--force-gauge', action='store_true',
                    help='把脚本里 MISSION_GAUGE_ONLY_AT_STATION 置 False')
    ap.add_argument('--force-gray-copy', action='store_true',
                    help='把 GAUGE_GRAY_COPY 置 True（对比 RGB565 直检与灰度副本）')
    args = ap.parse_args()

    script_path = os.path.abspath(args.script)
    frames = build_frames(args)
    name = os.path.splitext(os.path.basename(script_path))[0]
    out_dir = os.path.join(os.path.abspath(args.out), name)
    lcd_dir = None if args.no_lcd else os.path.join(out_dir, 'lcd')
    os.makedirs(out_dir, exist_ok=True)

    maixpy_mock.install()
    mock_state.reset(frames, frame_size=(640, 480) if args.vga else (320, 240),
                     stop_after=args.frames, lcd_dir=lcd_dir)

    src = open(script_path, encoding='utf-8', errors='replace').read()
    # 调试开关：任务状态门控默认只在 STOP_READ 扫描，单图跑的仿真里状态机停在 SEARCH，
    # 数字表/指针表永远不会被调用 → 这里允许把门控关掉，只用于单独调识别。
    # 只改本进程内编译的那份源码，不落盘。
    edits = ((args.force_digital, 'DIGITAL_ONLY_AT_STATION', 'True', 'False'),
             (args.force_gauge, 'MISSION_GAUGE_ONLY_AT_STATION', 'True', 'False'),
             (args.force_gray_copy, 'GAUGE_GRAY_COPY', 'False', 'True'))
    for flag, macro, old_v, new_v in edits:
        if not flag:
            continue
        old = '%s = %s' % (macro, old_v)
        cnt = src.count(old)
        if cnt < 1:
            print('[run] 警告：脚本里没有 %s = %s，未改动' % (macro, old_v))
            continue
        # 只改第一处（CONFIG 段在文件靠前；函数体里的同名赋值不动）
        src = src.replace(old, '%s = %s' % (macro, new_v), 1)
        print('[run] 已把 %s 置 %s（仅本仿真进程，原有 %d 处）' % (macro, new_v, cnt))
    code = compile(src, script_path, 'exec')
    g = {'__name__': '__main__', '__file__': script_path}
    error = None
    try:
        exec(code, g)
    except mock_state.StopScript as exc:
        print('[run] 正常结束：%s' % exc)
    except SystemExit as exc:
        print('[run] 脚本 SystemExit：%r' % (exc,))
    except Exception:
        error = traceback.format_exc()
        print('[run] 脚本异常：\n%s' % error)

    frames_out = mock_state.parse_uart_frames()
    starts = [f['start'] for f in frames_out]
    report = {
        'script': script_path,
        'snapshots': mock_state.STATE['snapshot_count'],
        'uart_bytes': sum(len(b) for b in mock_state.STATE['uart_writes']),
        'uart_frames': len(frames_out),
        'start_rle': _rle(starts),
        'start_counts': {str(k): starts.count(k) for k in sorted(set(starts))},
        'start_tail': starts[-20:],
        'last_frame': frames_out[-1] if frames_out else None,
        'lcd_images': (len(os.listdir(lcd_dir)) if lcd_dir and os.path.isdir(lcd_dir) else 0),
        'logs_tail': mock_state.STATE['log'][-40:],
        'error': error,
    }
    with open(os.path.join(out_dir, 'report.json'), 'w', encoding='utf-8') as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    print('[run] 快照帧数=%d  串口帧数=%d  LCD 画面数=%d' % (
        report['snapshots'], report['uart_frames'], report['lcd_images']))
    print('[run] start 动作码序列(RLE) = %s' % (report['start_rle'],))
    if report['last_frame']:
        print('[run] 最后一帧 = %s' % (report['last_frame'],))
    print('[run] 输出目录 = %s' % out_dir)
    return 1 if error else 0


if __name__ == '__main__':
    sys.exit(main())
