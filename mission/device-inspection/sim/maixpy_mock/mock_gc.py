"""模拟 MicroPython 的 `gc` 模块（保留 CPython gc 的行为，补充 mem_free 等）。"""
import gc as _real

THRESHOLD = 0


def collect():
    return _real.collect()


def enable():
    _real.enable()


def disable():
    _real.disable()


def isenabled():
    return _real.isenabled()


def mem_free():
    return 1024 * 1024


def mem_alloc():
    return 1024 * 1024


def threshold(v=None):
    global THRESHOLD
    if v is None:
        return THRESHOLD
    THRESHOLD = v


def __getattr__(name):
    return getattr(_real, name)
