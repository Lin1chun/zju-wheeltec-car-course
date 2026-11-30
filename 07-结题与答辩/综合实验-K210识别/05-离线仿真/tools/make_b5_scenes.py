# -*- coding: utf-8 -*-
"""生成 B5 单箭头离线仿真场景（可复现「验证证据/输入场景」里的两张 PNG）。

背景：B5 原图一张纸上印了两个水平箭头，`run_offline.py --compose-sign` 取照片中心
正方形会把两个箭头都带进画面、被 find_blobs 合并成一个候选，不适合直接当仿真帧。
本脚本从 B5 原图裁出「单个左箭头」合成 QVGA 场景，再水平镜像得到「右箭头」场景。

用法（在 05-离线仿真 目录下）：
    python tools/make_b5_scenes.py
输出：
    验证证据/输入场景/b5_left_arrow_scene.png
    验证证据/输入场景/b5_right_arrow_scene.png
"""
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
OFFLINE = os.path.dirname(HERE)
TASK = os.path.dirname(OFFLINE)
OUT = os.path.join(OFFLINE, '验证证据', '输入场景')

# B5 原图里左箭头的 GT 框（sign_classify.py 检测结果）
BOX = (28, 268, 784, 836)
MARGIN = 40


def make_scene(arrow_rgb, path):
    w, h = 320, 240
    canvas = np.full((h, w, 3), 190, dtype=np.uint8)
    yy = np.linspace(0, 15, h, dtype=np.float32)[:, None, None]
    canvas = np.clip(canvas.astype(np.float32) + yy, 0, 255).astype(np.uint8)
    canvas[h - 26:h - 14, :, :] = 20          # 底部黑线（巡线用）
    sign = Image.fromarray(arrow_rgb).resize((100, 100), Image.BILINEAR)
    arr = np.asarray(sign)
    x0, y0 = (w - 100) // 2, 24
    canvas[y0:y0 + 100, x0:x0 + 100] = arr
    os.makedirs(os.path.dirname(path), exist_ok=True)
    Image.fromarray(canvas).save(path)
    print('saved', path)


def main():
    src = os.path.join(TASK, '示例图片', 'B5-路标-左右箭头.jpg')
    rgb = np.asarray(Image.open(src).convert('RGB'))
    x, y, w, h = BOX
    crop = rgb[max(0, y - MARGIN):y + h + MARGIN,
               max(0, x - MARGIN):x + w + MARGIN]
    make_scene(crop, os.path.join(OUT, 'b5_left_arrow_scene.png'))
    make_scene(crop[:, ::-1].copy(), os.path.join(OUT, 'b5_right_arrow_scene.png'))


if __name__ == '__main__':
    main()
