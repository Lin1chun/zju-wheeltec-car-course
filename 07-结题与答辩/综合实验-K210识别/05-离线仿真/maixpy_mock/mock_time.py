"""模拟 CanMV/MaixPy 的 `time` 模块（保留 CPython time 的常用函数）。"""
import time as _real


class clock:
    def __init__(self):
        self._start = _real.perf_counter()
        self._frames = 0

    def tick(self):
        self._frames += 1
        self._start = _real.perf_counter()

    def fps(self):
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
