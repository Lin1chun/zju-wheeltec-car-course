# -*- coding: utf-8 -*-
"""场景2 帧级闭环仿真：逐帧驱动 K210 脚本的 step_frame()，检查时序/动作码/门控。

和 test_task_logic.py 的区别：
  test_task_logic.py      只测 mission_transition 纯逻辑（人为造事件）
  本脚本                   驱动真实 step_frame（识别→状态机→串口组包），
                          世界模型按“车当前动作”给下一帧画面，属于闭环。

“世界模型”里被替换的部分（脚本内 stub，不是实车数据）：
  - detect_tags：按场景给一个固定 id、边长可调的 tag（真机由 find_apriltags 出）
  - gauge_step ：按调用次数在 N 次后置 STATE_LOCK，模拟指针表锁定（指针表
                 读数本身另有离线用例，这里只验证“到站必须两表都就绪”）
数字表不 stub：直接用 示例图片/数字表_eTM3010_32.0V_6.44A_OFF.jpg 原图，
走完整 digital_scan → 质量闸 → 3 帧确认链路。

输出：05-离线仿真/验证证据/场景2帧级闭环_report.json
用法：python run_full_mission_sim.py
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
from maixpy_mock import mock_image, mock_time  # noqa: E402

maixpy_mock.install()

SCRIPT = os.path.join(TASK_DIR, '03-K210脚本', 'recognize_gauge_k210.py')
METER = os.path.join(TASK_DIR, '示例图片', '数字表_eTM3010_32.0V_6.44A_OFF.jpg')
EVID_DIR = os.path.join(HERE, '验证证据')

STATION_TRUTH = 'V=32.0 A=6.44 W=OFF'


def load_module():
    m = runpy.run_path(SCRIPT, run_name='mission_sim')
    g = m['step_frame'].__globals__
    g['W'], g['H'] = 320, 240
    return m, g


def to_img(arr):
    img = mock_image.Image.__new__(mock_image.Image)
    img._arr = np.asarray(arr, dtype=np.uint8).copy()
    img._fmt = mock_image.RGB565
    return img


def line_frame():
    """底部一条黑胶带（宽 0.45 屏、贴底），其余浅灰地面。"""
    arr = np.full((240, 320, 3), 170, dtype=np.uint8)
    arr[212:230, 60:260] = 25
    arr[228:240, 0:320] = 120
    return arr


def station_frame():
    """把真实 eTM 照片贴到 QVGA 灰底上（模拟车停在表前）。"""
    src = PILImage.open(METER).convert('RGB')
    w = 300
    h = int(src.size[1] * w / float(src.size[0]))
    small = src.resize((w, h), PILImage.BILINEAR)
    canvas = PILImage.new('RGB', (320, 240), (110, 110, 110))
    canvas.paste(small, ((320 - w) // 2, (240 - h) // 2))
    return np.asarray(canvas, dtype=np.uint8)


def plain_frame():
    arr = np.full((240, 320, 3), 150, dtype=np.uint8)
    arr[236:240, 0:320] = 130
    return arr


def install_stubs(g, meter_lock_calls):
    """替换感知边界。meter_lock_calls=0 表示指针表永不锁定。"""
    box = {'size': 0, 'id': 6}
    gauge_calls = {'n': 0, 'states': []}

    def fake_detect_tags(img):
        if box['size'] <= 0:
            return []
        s = box['size']
        cx, cy = 160, 120
        corners = [(cx - s // 2, cy - s // 2), (cx + s // 2, cy - s // 2),
                   (cx + s // 2, cy + s // 2), (cx - s // 2, cy + s // 2)]
        return [(box['id'], cx, cy, corners)]

    real_gauge = g['gauge_step']
    LOCK = g['STATE_LOCK']

    def fake_gauge(img):
        gauge_calls['n'] += 1
        gauge_calls['states'].append(g['g_mission_state'])
        if meter_lock_calls and gauge_calls['n'] >= meter_lock_calls:
            g['g_state'] = LOCK
            g['g_lock_value'] = 0.045
        res = {'ok': g['g_state'] == LOCK, 'cx': 160, 'cy': 120, 'r': 40,
               'deg': 225.0, 'peak': 6.0, 'prom': 1.0,
               'value': 0.045, 'value_clip': 0.045, 'cands': 3}
        return res

    g['detect_tags'] = fake_detect_tags
    g['_real_gauge_for_sim'] = real_gauge
    g['gauge_step'] = fake_gauge
    return box, gauge_calls


def run_once(period_ms, meter_lock_calls, max_frames=400, origin_ids=(6,)):
    m, g = load_module()
    mock_time.use_virtual(period_ms)
    mock_time.advance(0)
    box, gauge_calls = install_stubs(g, meter_lock_calls)
    g['setup_uart']()

    M = {k: g[k] for k in ('MISSION_SEARCH', 'MISSION_STOP_READ', 'MISSION_RESUME',
                           'MISSION_TURN', 'MISSION_TURN_SETTLE',
                           'MISSION_RETURN', 'MISSION_DONE')}
    NAMES = {M['MISSION_SEARCH']: 'SEARCH', M['MISSION_STOP_READ']: 'STOP_READ',
             M['MISSION_RESUME']: 'RESUME', M['MISSION_TURN']: 'TURN',
             M['MISSION_TURN_SETTLE']: 'TURN_SETTLE',
             M['MISSION_RETURN']: 'RETURN', M['MISSION_DONE']: 'DONE'}
    # 让脚本自己的时间基准也从 0 起算
    g['g_mission_t0'] = mock_time.ticks_ms()
    if origin_ids:
        g['MISSION_ORIGIN_TAG_IDS'] = tuple(origin_ids)

    trace = []
    transitions = []
    sent_frames = []
    digital_calls = []
    prev = g['g_mission_state']
    approach_frames = 8
    station_frames = 0

    real_digital_update = g['digital_update']
    digital_calls_rec = digital_calls

    def counting_digital_update(img):
        digital_calls_rec.append((g['g_frame_count'], NAMES.get(g['g_mission_state'], '?')))
        return real_digital_update(img)

    g['digital_update'] = counting_digital_update

    for i in range(max_frames):
        mock_time.advance(period_ms)   # 主循环里由 clock.tick() 推进，这里显式推进
        state = g['g_mission_state']
        ret_frames = sum(1 for t in trace if t['state'] == 'RETURN')
        if state == M['MISSION_SEARCH']:
            img, box['size'] = (line_frame(), 0)
            if i >= approach_frames:
                box['size'] = 110          # 接近到站：tag 外接框 110px > 72
        elif state in (M['MISSION_STOP_READ'], M['MISSION_RESUME']):
            img, box['size'] = (station_frame(), 110)
            station_frames += 1
        elif state == M['MISSION_TURN']:
            img, box['size'] = (plain_frame(), 0)
        elif state == M['MISSION_TURN_SETTLE']:
            img, box['size'] = (plain_frame(), 0)
        elif state == M['MISSION_RETURN']:
            img, box['size'] = (line_frame(), 0)
            if ret_frames >= 20:
                box['size'] = 110          # 回程 20 帧后看到原点 tag
        else:
            img, box['size'] = (plain_frame(), 0)

        g['g_send_tick'] = 1   # 20Hz 定时器由 sensor.snapshot() 触发；这里逐帧置标志
        info = g['step_frame'](to_img(img))
        if info['sent']:
            sent_frames.append(bytes(info['sent']))
        now = g['g_mission_state']
        trace.append({'frame': g['g_frame_count'], 't_ms': mock_time.ticks_ms(),
                      'state': NAMES.get(now, '?'),
                      'sent_start': (info['sent'][11] if info['sent'] else None),
                      'line': list(info['line'])})
        if now != prev:
            transitions.append({'t_ms': mock_time.ticks_ms(),
                                'from': NAMES.get(prev, '?'),
                                'to': NAMES.get(now, '?')})
            prev = now
        if now == M['MISSION_DONE']:
            break

    mock_time.use_real()
    return {
        'period_ms': period_ms,
        'frames': len(trace),
        'transitions': transitions,
        'sent_frames': sent_frames,
        'trace': trace,
        'digital_calls': digital_calls,
        'gauge_calls': gauge_calls['n'],
        'gauge_call_states': sorted(set(gauge_calls['states'])),
        'digital_confirmed': g['g_digital_confirmed'],
        'read_failed': g['g_mission_read_failed'],
        'station_frames': station_frames,
        'example_frame_hex': g['build_frame'](0, 0, 0, 0).hex(),
    }


def check_frames(frames):
    ok = 0
    for f in frames:
        if len(f) != 14:
            continue
        if f[0] != 0xCC or f[13] != 0xDD:
            continue
        bcc = 0
        for b in f[:12]:
            bcc ^= b
        if bcc != f[12]:
            continue
        ok += 1
    return ok


def rle(values):
    out = []
    for v in values:
        if out and out[-1][0] == v:
            out[-1][1] += 1
        else:
            out.append([v, 1])
    return [tuple(x) for x in out]


def main():
    results = []
    problems = []

    # 场景 A：正常流程（指针表 8 次调用后锁定）
    a = run_once(period_ms=100, meter_lock_calls=8)
    # 场景 B：同一流程 25fps（每帧 40ms），检验计时是否与帧率无关
    b = run_once(period_ms=40, meter_lock_calls=8)
    # 场景 C：指针表永不锁定 → 读表必须超时后才走（5% 项没读到不能当完成）
    c = run_once(period_ms=100, meter_lock_calls=0, max_frames=400)

    for tag, r in (('A_10fps', a), ('B_25fps', b), ('C_gauge_never_lock', c)):
        expect = ['SEARCH', 'STOP_READ', 'RESUME', 'TURN', 'TURN_SETTLE',
                  'RETURN', 'DONE']
        got = ['SEARCH'] + [t['to'] for t in r['transitions']]
        r['state_sequence'] = got
        r['sent_total'] = len(r['sent_frames'])
        r['frames_valid'] = check_frames(r['sent_frames'])
        r['start_rle'] = rle([f[11] for f in r['sent_frames']])
        if got != expect:
            problems.append('%s 状态序列 = %s（期望 %s）' % (tag, got, expect))
        if r['frames_valid'] != len(r['sent_frames']):
            problems.append('%s 有 %d/%d 帧非法（长度/BCC/帧头帧尾）'
                            % (tag, len(r['sent_frames']) - r['frames_valid'],
                               len(r['sent_frames'])))
        results.append({'case': tag, 'summary': {k: v for k, v in r.items()
                                                if k not in ('sent_frames', 'trace')}})

    # 计时与帧率无关
    def state_durations(r):
        t = r['transitions']
        out = {}
        for k in range(1, len(t)):
            dur = t[k]['t_ms'] - t[k - 1]['t_ms']
            out[t[k]['from']] = dur
        return out

    dur_a, dur_b = state_durations(a), state_durations(b)
    turn_a, turn_b = dur_a.get('TURN'), dur_b.get('TURN')
    tol = max(a['period_ms'], b['period_ms'])
    for key in ('RESUME', 'TURN', 'TURN_SETTLE'):
        if dur_a.get(key) is None or dur_b.get(key) is None:
            problems.append('缺少 %s 状态时长' % key)
        elif abs(dur_a[key] - dur_b[key]) > tol:
            problems.append('%s 时长随帧率变化：10fps=%dms 25fps=%dms'
                            % (key, dur_a[key], dur_b[key]))
    # 掉头时长要贴近配置的 MISSION_TURN_MS
    turn_target = 10500
    if turn_a is None or abs(turn_a - turn_target) > tol:
        problems.append('掉头时长 %s 与配置 %dms 不符' % (turn_a, turn_target))

    # 门控：指针表只在 STOP_READ 调用；数字表只在 STOP_READ 扫
    if a['gauge_call_states'] not in ([1], [1, 0]):
        problems.append('指针表在非停车状态被调用：%s' % (a['gauge_call_states'],))
    bad_digital = [x for x in a['digital_calls']
                   if x[1] != 'STOP_READ']
    if bad_digital:
        problems.append('数字表在非停车状态被扫：%s' % (bad_digital[:5],))

    # 读数：真实照片走完整解码链路，必须确认成 32.0/6.44/OFF
    if a['digital_confirmed'] != STATION_TRUTH:
        problems.append('数字表确认值 = %r（期望 %r）'
                        % (a['digital_confirmed'], STATION_TRUTH))
    if a['read_failed']:
        problems.append('场景A 读表被标记失败')

    # 场景C：指针表始终不锁 → 必须等超时，且标记 read_failed
    if not c['read_failed']:
        problems.append('指针表没锁定时未标记 read_failed（5%%项会被误判完成）')
    c_stop = [x for x in c['transitions'] if x['to'] == 'RESUME'][0]['t_ms']
    c_station = [x for x in c['transitions'] if x['to'] == 'STOP_READ'][0]['t_ms']
    c_wait = c_stop - c_station
    if c_wait < 5000:
        problems.append('指针表未锁定时的停车等待只有 %dms（应 >= 读表超时）' % c_wait)

    report = {
        'generated_by': '05-离线仿真/run_full_mission_sim.py',
        'scope': 'PC 离线闭环仿真；不是实车结果',
        'stubbed': ['detect_tags（按场景给固定 tag）', 'gauge_step（按调用次数模拟锁定）'],
        'not_stubbed': ['digital_scan/digital_update 全链路（真实 eTM 照片）',
                        'line_step（合成黑线）', 'mission_update 计时与门控',
                        'build_frame 组包与 BCC'],
        'station_truth': STATION_TRUTH,
        'state_ms': {'10fps': dur_a, '25fps': dur_b},
        'cases': results,
        'problems': problems,
        'passed': not problems,
    }
    os.makedirs(EVID_DIR, exist_ok=True)
    out = os.path.join(EVID_DIR, '场景2帧级闭环_report.json')
    with open(out, 'w', encoding='utf-8') as fh:
        json.dump(report, fh, ensure_ascii=False, indent=2)

    print('=' * 74)
    for r in results:
        s = r['summary']
        print('%-20s frames=%-4d states=%s' % (r['case'], s['frames'],
                                               '→'.join(s['state_sequence'])))
        print('%-20s start RLE=%s' % ('', s['start_rle']))
        print('%-20s 数字表=%r  指针表调用=%d 帧合法=%d/%d'
              % ('', s['digital_confirmed'], s['gauge_calls'],
                 s['frames_valid'], s['sent_total']))
    print('掉头时长: 10fps=%dms  25fps=%dms' % (turn_a, turn_b))
    print('指针表未锁定等待: %dms' % c_wait)
    print('problems:', problems if problems else '无')
    print('report ->', out)
    return 0 if not problems else 1


if __name__ == '__main__':
    sys.exit(main())
