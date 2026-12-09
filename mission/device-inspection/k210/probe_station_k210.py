# -*- coding: utf-8 -*-
"""probe_station_k210.py —— 到站几何标定探针（K210 板端 / CanMV IDE 直接运行）

用途：车停到读表位后，把这个脚本跑 10 秒，把屏幕上的数字抄回来，用来填
      recognize_gauge_k210.py 里的占位参数：
        MISSION_TAG_STOP_SIZE       ← 这里打印的 tag 外接框边长
        MISSION_ORIGIN_TAG_STOP_SIZE← 同上（原点那张 tag）
        DIGITAL_CONFIRM_MIN_CHAR_H  ← 这里打印的每行字高

它做三件事，不做任何控制（不发串口、不动底盘）：
  1. 连续采样 N 帧：打印 AprilTag id / 外接框边长 / 中心，数字表每行 text+char_h；
  2. 存 3 张 QVGA 原始帧和 1 张 VGA 原始帧到 SD 卡（有卡时 /sd/probe_station/，
     **没插卡就自动存 /flash/probe_station/**，2026-12-07 确认手上这块板无卡）；
  3. 结束时打印汇总（边长中位数/最小最大值、字高、窗口宽度），可以直接照抄。

依赖：同目录的 recognize_gauge_k210.py（只 import 函数，不触发它的 main）。
      两个文件放在同一目录（SD 卡根目录，或本板无卡时的 /flash 根目录），
      本脚本改名为 main.py 或者 IDE 里直接运行。

注意：不写死任何测量值；表还没摆好、tag 还没贴就只说"未检测到"。
"""

import os
import time

import sensor
import lcd

try:
    import recognize_gauge_k210 as rg
except ImportError:
    # 板子上主脚本通常就叫 main.py，直接复用它的函数
    import main as rg

SAMPLES = 20            # 采多少帧
SAVE_DIR = '/sd/probe_station'
try:
    os.listdir('/sd')
except Exception:
    SAVE_DIR = '/flash/probe_station'   # 本板无 SD 卡，退回 flash
SAVE_QVGA = 3           # 存几张 QVGA
SAVE_VGA = True         # 额外存一张 VGA（看 tag 远景细节）

TAG_MIN = 20            # 小于这个边长的 tag 只打印不统计（噪点/远距离）


def _median(vals):
    if not vals:
        return 0
    s = sorted(vals)
    n = len(s)
    return s[n // 2] if n % 2 else (s[n // 2 - 1] + s[n // 2]) // 2


def init_cam(framesize):
    sensor.reset(freq=24000000, dual_buff=True)
    sensor.set_pixformat(sensor.RGB565)   # 数字表必须 RGB565
    sensor.set_framesize(framesize)
    sensor.skip_frames(time=800)
    rg.W = sensor.width()
    rg.H = sensor.height()


def scan_once(tag_sizes, tag_ids, row_h, row_texts):
    img = sensor.snapshot()
    tags = rg.detect_tags(img)
    for t in tags:
        size = rg.tag_box_size(t)
        tag_ids.append(int(t[0]))
        if size >= TAG_MIN:
            tag_sizes.append(size)
        print('  TAG id=%d 边长=%dpx 中心=(%d,%d)'
              % (int(t[0]), size, int(t[1]), int(t[2])))
    res = rg.digital_scan(img)
    for r in res:
        row_h.setdefault(r['row_name'], []).append(r.get('char_h') or 0)
        row_texts.setdefault(r['row_name'], []).append(r['text'])
        print('  DIG %s=%s 字高=%s 窗宽=%d' %
              (r['row_name'], r['text'], r.get('char_h'),
               r['bbox'][2] if r.get('bbox') else 0))
    if not tags:
        print('  TAG 未检测到')
    if not res:
        print('  DIG 未找到数字表窗口')
    return img


def main():
    global SAVE_DIR
    lcd.init()
    try:
        os.makedirs(SAVE_DIR)
    except Exception:
        # /sd 没挂载（本板无卡）时退回 /flash
        SAVE_DIR = '/flash/probe_station'
        try:
            os.makedirs(SAVE_DIR)
        except Exception:
            pass

    print('=' * 50)
    print('probe_station_k210.py  到站几何标定')
    print('把车停在读表位（tag 正对相机、表在画面中间），再运行本脚本')
    print('=' * 50)

    init_cam(sensor.QVGA)
    print('[QVGA] %dx%d' % (rg.W, rg.H))

    tag_sizes = []
    tag_ids = []
    row_h = {}
    row_texts = {}
    saved = 0
    for i in range(SAMPLES):
        print('[%d]' % (i + 1))
        img = scan_once(tag_sizes, tag_ids, row_h, row_texts)
        if saved < SAVE_QVGA:
            path = '%s/qvga_%02d.jpg' % (SAVE_DIR, saved)
            try:
                img.save(path)
                print('  saved %s' % path)
                saved += 1
            except Exception as e:
                print('  save failed: %r' % (e,))
        time.sleep_ms(150)

    if SAVE_VGA:
        try:
            init_cam(sensor.VGA)
            print('[VGA] %dx%d' % (rg.W, rg.H))
            img = sensor.snapshot()
            path = '%s/vga_00.jpg' % SAVE_DIR
            img.save(path)
            print('saved %s' % path)
            for t in rg.detect_tags(img):
                print('  VGA TAG id=%d 边长=%dpx'
                      % (int(t[0]), rg.tag_box_size(t)))
        except Exception as e:
            print('VGA 取样失败: %r' % (e,))

    print('=' * 50)
    print('汇总（照抄到 CONFIG）')
    if tag_sizes:
        print('tag 边长: 中位=%d 最小=%d 最大=%d  (样本 %d)'
              % (_median(tag_sizes), min(tag_sizes), max(tag_sizes),
                 len(tag_sizes)))
        print('  -> MISSION_TAG_STOP_SIZE 建议取中位数')
    else:
        print('tag 边长: 无有效样本（把 tag 对准相机再跑一次）')
    if tag_ids:
        print('tag id: %s' % sorted(set(tag_ids)))
        print('  -> MISSION_TAG_IDS / MISSION_ORIGIN_TAG_IDS')
    for name in sorted(row_h):
        hs = [h for h in row_h[name] if h]
        texts = row_texts.get(name, [])
        print('行 %s: 字高中位=%d 最小=%d 读数=%s'
              % (name, _median(hs), min(hs) if hs else 0,
                 sorted(set(texts))))
    print('  -> 字高 >= 16 才算稳（离线尺寸扫描结论：均值 15.3 以上才可靠）')
    print('=' * 50)


if __name__ == '__main__':
    main()
