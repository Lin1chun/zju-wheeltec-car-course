# -*- coding: utf-8 -*-
"""数字表尺寸扫描：把 eTM-3010 实拍按不同占比放进 320x240，看“字高 vs 读对率”。

目的：给“车要停多近”和 DIGITAL_CONFIRM_MIN_CHAR_H 一个实测依据，而不是拍脑袋。
做法：直接调 K210 脚本自己的 digital_scan()（不是 02-原型验证 的 PC 实现），
      照片等比缩到占画面宽 frac，居中贴在 320x240 灰底上。

用法：python run_digital_size_sweep.py
输出：05-离线仿真/验证证据/数字表_尺寸扫描_report.json
"""
import json
import os
import runpy
import sys

import numpy as np
from PIL import Image as PILImage

HERE = os.path.dirname(os.path.abspath(__file__))
TASK_DIR = os.path.dirname(HERE)
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import maixpy_mock  # noqa: E402
from maixpy_mock import mock_image  # noqa: E402

maixpy_mock.install()

SCRIPT = os.path.join(TASK_DIR, '03-K210脚本', 'recognize_gauge_k210.py')
IMG_DIR = os.path.join(TASK_DIR, '示例图片')
EVID_DIR = os.path.join(HERE, '验证证据')

FRACS = (0.95, 0.8, 0.7, 0.6, 0.5, 0.45, 0.4)

# 文件名 -> (真值行, 是否计入通过率, 备注)
CASES = (
    ('数字表_eTM3010_4.48V_2.92A_OFF.jpg',
     ('V=4.48', 'A=2.92', 'W=OFF'), True, ''),
    ('数字表_eTM3010_32.0V_10.1A_OFF.jpg',
     ('V=32.0', 'A=10.1', 'W=OFF'), True, ''),
    ('数字表_eTM3010_32.0V_6.44A_OFF.jpg',
     ('V=32.0', 'A=6.44', 'W=OFF'), True, ''),
    ('数字表_eTM3010_3.18V_0.19A_OFF.jpg',
     ('V=31.8', 'A=0.19', 'W=OFF'), False,
     '清单写 3.18，像素/目视读 31.8（小数点紧贴 1 的右下）；真值待用户现场确认'),
)


def to_img(arr):
    img = mock_image.Image.__new__(mock_image.Image)
    img._arr = np.asarray(arr, dtype=np.uint8).copy()
    img._fmt = mock_image.RGB565
    return img


def fit(path, frac):
    src = PILImage.open(path).convert('RGB')
    w = max(8, int(320 * frac))
    h = int(src.size[1] * w / float(src.size[0]))
    small = src.resize((w, h), PILImage.BILINEAR)
    canvas = PILImage.new('RGB', (320, 240), (60, 60, 60))
    canvas.paste(small, ((320 - w) // 2, (240 - h) // 2))
    return np.asarray(canvas, dtype=np.uint8)


def main():
    mod = runpy.run_path(SCRIPT, run_name='digital_size_sweep')
    g = mod['digital_scan'].__globals__
    g['W'], g['H'] = 320, 240
    scan = mod['digital_scan']
    usable = mod['digital_result_is_usable']

    rows = []
    wrong_accepted = []
    right_rejected = []
    for fn, truth, scored, note in CASES:
        path = os.path.join(IMG_DIR, fn)
        if not os.path.exists(path):
            rows.append({'file': fn, 'missing': True})
            continue
        for frac in FRACS:
            res = scan(to_img(fit(path, frac)))
            got = tuple(r['row_name'] + '=' + r['text'] for r in res)
            hh = [r.get('char_h') for r in res]
            ok = sorted(got) == sorted(truth)
            use = usable(res)
            rows.append({'file': fn, 'frac': frac, 'got': list(got),
                         'char_h': hh, 'char_h_mean': (sum(hh) / len(hh)) if hh else 0,
                         'usable': use, 'truth_ok': ok, 'scored': scored,
                         'note': note})
            if scored:
                if use and not ok:
                    wrong_accepted.append((fn, frac, got))
                if ok and not use and frac >= 0.8:
                    right_rejected.append((fn, frac, hh))

    # 操作包线：usable 且读对的最小字高均值
    good = [r for r in rows if r.get('scored') and r.get('usable') and r.get('truth_ok')]
    bad = [r for r in rows if r.get('scored') and r.get('usable') and not r.get('truth_ok')]
    min_h_good = min([r['char_h_mean'] for r in good]) if good else None
    max_h_bad = max([r['char_h_mean'] for r in bad]) if bad else None

    report = {
        'generated_by': '05-离线仿真/run_digital_size_sweep.py',
        'scope': 'PC 离线：K210 脚本 digital_scan() 直接跑实拍缩图；不是实车结果',
        'fracs': list(FRACS),
        'frames': rows,
        'wrong_but_accepted': wrong_accepted,
        'right_but_rejected_at_frac_ge_0.8': right_rejected,
        'operating_envelope': {
            'min_char_h_mean_of_correct_usable': min_h_good,
            'max_char_h_mean_of_wrong_usable': max_h_bad,
            'gate': {'DIGITAL_CONFIRM_MIN_CHAR_H': g['DIGITAL_CONFIRM_MIN_CHAR_H'],
                     'DIGITAL_CONFIRM_MIN_CHAR_H_ANY': g['DIGITAL_CONFIRM_MIN_CHAR_H_ANY']},
            'reading': '画面里数字表显示窗越宽字高越大；frac>=0.8（表盘占画面 4/5）稳定读对',
        },
        'passed': not wrong_accepted,
    }
    os.makedirs(EVID_DIR, exist_ok=True)
    out = os.path.join(EVID_DIR, '数字表_尺寸扫描_report.json')
    with open(out, 'w', encoding='utf-8') as fh:
        json.dump(report, fh, ensure_ascii=False, indent=2)

    for r in rows:
        if r.get('missing'):
            print('MISSING', r['file'])
            continue
        flag = 'OK ' if r['truth_ok'] else 'BAD'
        print('%-42s frac=%.2f h=%-14s usable=%-5s %s %s'
              % (r['file'][:42], r['frac'], r['char_h'], r['usable'], flag,
                 '' if r['scored'] else '(真值待确认)'))
    print('读对且可用的最小字高均值: %s' % min_h_good)
    print('读错但被接受: %s' % (wrong_accepted or '无'))
    print('report ->', out)
    return 0 if not wrong_accepted else 1


if __name__ == '__main__':
    sys.exit(main())
