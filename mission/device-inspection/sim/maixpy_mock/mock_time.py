"""模拟 CanMV/MaixPy 的 `time` 模块（保留 CPython time 的常用函数）。

虚拟时钟：帧级闭环仿真里 real time 没意义（几十帧毫秒级跑完），
`use_virtual(step_ms)` 后 ticks_ms 由 `advance()` 推进，`clock.tick()`
每次推进一帧，状态机里所有“按毫秒计时”的逻辑就能被确定性验证。
"""
import time as _real

_VIRTUAL = {'on': False, 'now': 0, 'step_ms': 100}


def use_virtual(step_ms=100, start_ms=0):
    """打开虚拟时钟：每帧 clock.tick() 推进 step_ms 毫秒。"""
    _VIRTUAL['on'] = True
    _VIRTUAL['step_ms'] = int(step_ms)
    _VIRTUAL['now'] = int(start_ms)
    return _VIRTUAL['now']


def use_real():
    _VIRTUAL['on'] = False


def is_virtual():
    return bool(_VIRTUAL['on'])


def advance(ms):
    _VIRTUAL['now'] += int(ms)
    return _VIRTUAL['now']


class clock:
    def __init__(self):
        self._start = _real.perf_counter()
        self._frames = 0

    def tick(self):
        self._frames += 1
        if _VIRTUAL['on']:
            _VIRTUAL['now'] += _VIRTUAL['step_ms']
        else:
            self._start = _real.perf_counter()

    def fps(self):
        if _VIRTUAL['on']:
            step = _VIRTUAL['step_ms']
            return 1000.0 / step if step > 0 else 0.0
        elapsed = _real.perf_counter() - self._start
        if elapsed <= 0:
            return 0.0
        return self._frames / elapsed

    def avg_fps(self):
        return self.fps()


def sleep(sec):
    pass


def sleep_ms(ms):
    pass


def sleep_us(us):
    pass


def ticks_ms():
    if _VIRTUAL['on']:
        return _VIRTUAL['now']
    return int(_real.perf_counter() * 1000)


def ticks_us():
    return int(_real.perf_counter() * 1000000)


def ticks_cpu():
    return ticks_us()


def ticks_diff(a, b):
    return a - b


def localtime(sec=None):
    return _real.localtime(sec)


def mktime(t):
    return _real.mktime(t)


def __getattr__(name):
    return getattr(_real, name)
