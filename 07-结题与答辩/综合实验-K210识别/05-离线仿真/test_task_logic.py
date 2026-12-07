"""场景2 任务逻辑回归测试。运行：python test_task_logic.py"""
import os
import runpy
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TASK_DIR = os.path.dirname(HERE)
SCRIPT = os.path.join(TASK_DIR, '03-K210脚本', 'recognize_gauge_k210.py')
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import maixpy_mock
maixpy_mock.install()
mod = runpy.run_path(SCRIPT, run_name='recognize_gauge_k210_test')


def test_frame_preserves_line_observation():
    frame = mod['build_frame'](123, 205, 960, 0)
    assert len(frame) == 14
    _, width, height, cx, cy, size, start, bcc, tail = struct.unpack(
        '<B5H3B', frame)
    assert (width, height, cx, cy, size, start, tail) == (320, 240, 123, 205, 960, 0, 0xDD)
    expected = 0
    for value in frame[:12]:
        expected ^= value
    assert bcc == expected


def test_line_observation_is_used_for_search_command():
    command = mod['mission_command'](mod['MISSION_SEARCH'], (123, 205, 960))
    assert command == (0, 123, 205, 960)
    assert mod['mission_command'](mod['MISSION_STOP_READ'], (123, 205, 960)) == (1, 0, 0, 0)
    assert mod['mission_command'](mod['MISSION_TURN'], (123, 205, 960)) == (2, 0, 0, 0)


def test_mission_arrival_read_resume_and_return():
    transition = mod['mission_transition']
    s = mod['MISSION_SEARCH']
    s = transition(s, {'station_ready': True})
    assert s == mod['MISSION_STOP_READ']
    s = transition(s, {'read_confirmed': False, 'read_timeout': False})
    assert s == mod['MISSION_STOP_READ']
    s = transition(s, {'read_confirmed': True})
    assert s == mod['MISSION_RESUME']
    s = transition(s, {'resume_done': True, 'return_requested': True})
    assert s == mod['MISSION_TURN']
    s = transition(s, {'turn_done': True})
    assert s == mod['MISSION_TURN_SETTLE']
    s = transition(s, {'settled': True})
    assert s == mod['MISSION_RETURN']
    s = transition(s, {'origin_seen': True})
    assert s == mod['MISSION_DONE']


def test_low_quality_digital_read_is_not_confirmed():
    accept = mod['digital_result_is_usable']
    complete = [
        {'row_name': 'V', 'text': '32.0', 'value': 32.0, 'char_h': 28},
        {'row_name': 'A', 'text': '6.44', 'value': 6.44, 'char_h': 27},
        {'row_name': 'W', 'text': 'OFF', 'value': None, 'char_h': 26, 'status': True},
    ]
    assert accept(complete)
    assert not accept([complete[0]])
    assert not accept([{'row_name': 'V', 'text': '11111', 'value': None, 'char_h': 18}])
    assert not accept([])


def test_w_row_is_status_only():
    """W 行在 eTM-3010 上是 OFF/0.00，读到数字也必须当状态看，不能污染 V/A 确认。"""
    accept = mod['digital_result_is_usable']
    rows = [
        {'row_name': 'V', 'text': '31.8', 'value': 31.8, 'char_h': 23},
        {'row_name': 'A', 'text': '0.19', 'value': 0.19, 'char_h': 21},
    ]
    assert accept(rows), '只有 V/A 两行也应可确认（W 是状态行，可以缺）'
    with_w_zero = rows + [{'row_name': 'W', 'text': '0.00', 'value': 0.0,
                           'char_h': 20, 'status': True}]
    assert accept(with_w_zero), 'W=0.00 不该把结果判成无效'
    no_w = rows + [{'row_name': 'W', 'text': '8.88', 'value': 8.88,
                    'char_h': 20, 'status': True, 'ghost': True}]
    assert accept(no_w), 'W 行的鬼影读数不该拖垮 V/A'


def test_small_char_height_is_rejected_but_qvga_band_is_accepted():
    """字高闸：QVGA 实拍 16~23px 是能读对的区间，不能被“每行>=20”一刀切掉。"""
    accept = mod['digital_result_is_usable']
    qvga = [
        {'row_name': 'V', 'text': '32.0', 'value': 32.0, 'char_h': 17},
        {'row_name': 'A', 'text': '6.44', 'value': 6.44, 'char_h': 15},
        {'row_name': 'W', 'text': 'OFF', 'value': None, 'char_h': 14, 'status': True},
    ]
    assert accept(qvga), 'QVGA 中等距离（字高 14~17）应可确认'
    tiny = [dict(r, char_h=10) for r in qvga]
    assert not accept(tiny), '字高 10px 不应确认'
    one_bad = [dict(qvga[0]), dict(qvga[1], char_h=8), qvga[2]]
    assert not one_bad[1] or not accept(one_bad), '单行字高过小应拒收'


def test_ghost_multiplex_row_is_rejected():
    accept = mod['digital_result_is_usable']
    ghost = [
        {'row_name': 'V', 'text': '8.88', 'value': 8.88, 'char_h': 30, 'ghost': True},
        {'row_name': 'A', 'text': '8.88', 'value': 8.88, 'char_h': 30, 'ghost': True},
        {'row_name': 'W', 'text': '8.88', 'value': 8.88, 'char_h': 30, 'ghost': True},
    ]
    assert not accept(ghost), '多路复用鬼影帧不能进确认历史'


def test_tag_stable_requires_fresh_detection():
    """tag 列表 hold 期间重复计数会让“连续 N 次确认”退化成 1 次检测。"""
    g = mod['mission_update'].__globals__
    tag = (6, 160, 120, [(100, 60), (220, 60), (220, 180), (100, 180)])  # 120px 边长
    g['g_mission_state'] = mod['MISSION_SEARCH']
    g['g_mission_tag_stable'] = 0
    g['g_mission_tag_latched'] = False
    g['g_mission_tag_missing'] = 0
    g['g_mission_station_count'] = 0
    g['g_mission_t0'] = g['_now_ms']()
    for _ in range(5):
        mod['mission_update']([tag], False)     # 不是检测帧：不应计数
    assert g['g_mission_state'] == mod['MISSION_SEARCH']
    mod['mission_update']([tag], True)
    assert g['g_mission_state'] == mod['MISSION_SEARCH'], '第 1 次检测不应直接到站'
    mod['mission_update']([tag], True)
    assert g['g_mission_state'] == mod['MISSION_STOP_READ'], '第 2 次检测应到站'


def test_read_requires_gauge_lock_too():
    """5% 的指针表没锁定时，不能因为数字表读到就判定读表完成。"""
    g = mod['mission_update'].__globals__
    tag = (6, 160, 120, [(100, 60), (220, 60), (220, 180), (100, 180)])
    g['g_mission_state'] = mod['MISSION_SEARCH']
    g['g_mission_tag_stable'] = 0
    g['g_mission_tag_latched'] = False
    g['g_mission_tag_missing'] = 0
    g['g_mission_station_count'] = 0
    g['g_mission_t0'] = g['_now_ms']()
    mod['mission_update']([tag], True)
    mod['mission_update']([tag], True)
    assert g['g_mission_state'] == mod['MISSION_STOP_READ']

    g['g_digital_confirmed'] = 'V=32.0 A=6.44 W=OFF'
    g['g_state'] = g['STATE_SEARCH']
    g['g_mission_t0'] = g['_now_ms']()
    mod['mission_update']([tag], False)
    assert g['g_mission_state'] == mod['MISSION_STOP_READ'], '指针表没锁不该结束读表'

    g['g_state'] = g['STATE_LOCK']
    g['g_mission_t0'] = g['_now_ms']()
    mod['mission_update']([tag], False)
    assert g['g_mission_state'] == mod['MISSION_RESUME']


if __name__ == '__main__':
    tests = [value for name, value in globals().items()
             if name.startswith('test_') and callable(value)]
    for test in tests:
        test()
        print('PASS', test.__name__)
