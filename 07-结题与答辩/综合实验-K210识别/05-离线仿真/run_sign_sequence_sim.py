# -*- coding: utf-8 -*-
"""用「一串序列帧」跑 K210 脚本的离线仿真（run_offline.py 的补充入口）。

为什么需要它：`run_offline.py` 的 --image 每给一张图就是**一帧**，帧源按列表循环。
交通灯要验证「红灯停 → 绿灯行」必须先红后绿，所以这里把
`02-原型验证/输出/交通灯_序列_*/frame_*.png` 按文件名顺序全部喂给仿真器。

用法（在 05-离线仿真 目录）：
    python run_sign_sequence_sim.py --script "..\\03-K210脚本\\recognize_sign_k210.py" `
        --frames-dir "..\\02-原型验证\\输出\\交通灯_序列_红转绿" --out "输出\\traffic_light_red_green"

输出口径与 run_offline.py 完全一致：控制台打印 start 动作码 RLE、report.json、lcd/*.png。
"""
import argparse
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import run_offline  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--script', required=True, help='要仿真的 K210 脚本')
    ap.add_argument('--frames-dir', required=True, help='序列帧目录（frame_*.png）')
    ap.add_argument('--frames', type=int, default=0, help='跑多少帧（0=全部）')
    ap.add_argument('--out', default=os.path.join(HERE, '输出'))
    ap.add_argument('--no-lcd', action='store_true')
    args = ap.parse_args()

    patterns = ('frame_*.png', '*.png')
    frames = []
    for pat in patterns:
        frames = sorted(glob.glob(os.path.join(args.frames_dir, pat)))
        if frames:
            break
    if not frames:
        raise SystemExit('目录里没有图片帧: %s' % args.frames_dir)
    n = args.frames if args.frames > 0 else len(frames)
    n = min(n, len(frames))
    argv = [sys.argv[0], '--script', args.script, '--frames', str(n),
            '--out', args.out]
    for f in frames[:n]:
        argv += ['--image', f]
    if args.no_lcd:
        argv.append('--no-lcd')
    print('[sequence] %d 帧：%s' % (n, args.frames_dir))
    sys.argv = argv
    return run_offline.main()


if __name__ == '__main__':
    sys.exit(main())
