"""场景2 任务状态机离线仿真（历史脚本，2026-12-07 起不再是验收依据）。

该脚本只验证 K210 侧状态转移、start 动作码和线跟踪载荷，
不模拟电机实际角度、AprilTag 真实像素尺寸或实车返回距离。

⚠ 已废弃的“帧数”口径：脚本里的 220/24/20 帧是 2026-12 之前按“帧计时”写死的，
而 recognize_gauge_k210.py 自 2026-12-07 起改用毫秒计时（帧率一变这些帧数就对不上）。
现在请用 `run_full_mission_sim.py`：它逐帧驱动真实 step_frame()、带虚拟时钟，
输出 `验证证据/场景2帧级闭环_report.json`。本脚本保留只为对照历史报告。
"""
import json
import os
import runpy
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TASK_DIR = os.path.dirname(HERE)
SCRIPT = os.path.join(TASK_DIR, '03-K210脚本', 'recognize_gauge_k210.py')
DEFAULT_OUT = os.path.join(HERE, '验证证据', '场景2任务状态机_report.json')
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import maixpy_mock
maixpy_mock.install()
mod = runpy.run_path(SCRIPT, run_name='recognize_gauge_k210_mission_sim')


def rle(values):
    if not values:
        return []
    out = []
    current = values[0]
    count = 0
    for value in values:
        if value == current:
            count += 1
        else:
            out.append([current, count])
            current = value
            count = 1
    out.append([current, count])
    return out


def run():
    m = mod
    state = m['MISSION_SEARCH']
    starts = []
    states = []
    line_payloads = []
    line = (160, 220, 1200)

    events = []
    events.extend({'station_ready': False} for _ in range(3))
    events.append({'station_ready': True})
    events.extend({'read_confirmed': False, 'read_timeout': False} for _ in range(2))
    events.append({'read_confirmed': True})
    events.extend({'resume_done': False, 'return_requested': True} for _ in range(23))
    events.append({'resume_done': True, 'return_requested': True})
    events.extend({'turn_done': False} for _ in range(219))
    events.append({'turn_done': True})
    events.extend({'settled': False} for _ in range(19))
    events.append({'settled': True})
    events.extend({'origin_seen': False, 'return_timeout': False} for _ in range(6))
    events.append({'origin_seen': True, 'return_timeout': False})

    for event in events:
        state = m['mission_transition'](state, event)
        if state == m['MISSION_TURN']:
            line_now = (0, 0, 0)
        elif state in (m['MISSION_STOP_READ'], m['MISSION_TURN_SETTLE'],
                       m['MISSION_DONE']):
            line_now = (0, 0, 0)
        else:
            line_now = line
        command = m['mission_command'](state, line_now)
        starts.append(command[0])
        states.append(state)
        line_payloads.append(list(command[1:]))

    report = {
        'script': SCRIPT,
        'frames': len(events),
        'state_rle': rle(states),
        'start_rle': rle(starts),
        'start_counts': {str(k): starts.count(k) for k in sorted(set(starts))},
        'first_line_payload': line_payloads[0],
        'return_line_payload': line_payloads[-2],
        'last_state': states[-1],
        'last_start': starts[-1],
        'physical_validation': '未实车验证',
        'deprecated': ('帧数口径已废弃（2026-12-07 起 K210 脚本改为毫秒计时）；'
                       '本报告只作历史对照，请以 场景2帧级闭环_report.json 为准'),
    }
    return report


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_OUT
    print('[!] 本脚本的帧数口径已废弃，验收请用 run_full_mission_sim.py')
    report = run()
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print('写入', out)


if __name__ == '__main__':
    main()
