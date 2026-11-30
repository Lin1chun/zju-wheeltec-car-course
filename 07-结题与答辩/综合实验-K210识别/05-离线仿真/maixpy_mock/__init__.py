"""离线仿真环境：把 K210 CanMV(MaixPy) 脚本跑在 PC 上。

用法见 05-离线仿真/README.md 与 run_offline.py。

原理：把脚本里 `import sensor, image, lcd`、`from machine import UART, Timer`、
`from fpioa_manager import fm`、`from board import board_info`、`from maix import GPIO`
等导入替换成本包里的模拟实现，然后 exec 真正的 K210 脚本。
"""
import sys
import types

from . import mock_state
from . import mock_image
from . import mock_sensor
from . import mock_lcd
from . import mock_machine
from . import mock_peripherals
from . import mock_time
from . import mock_gc


def install():
    sys.modules['sensor'] = mock_sensor
    sys.modules['image'] = mock_image
    sys.modules['lcd'] = mock_lcd
    sys.modules['machine'] = mock_machine
    sys.modules['time'] = mock_time
    sys.modules['gc'] = mock_gc

    fm_mod = types.ModuleType('fpioa_manager')
    fm_mod.fm = mock_peripherals.fm
    sys.modules['fpioa_manager'] = fm_mod

    board_mod = types.ModuleType('board')
    board_mod.board_info = mock_peripherals.board_info
    sys.modules['board'] = board_mod

    maix_mod = types.ModuleType('maix')
    maix_mod.GPIO = mock_peripherals.GPIO
    utils_mod = types.ModuleType('maix.utils')
    utils_mod.heap_free = lambda: 1024 * 1024
    utils_mod.gc_heap_size = lambda *a: 1024 * 1024
    utils_mod.heap_size = lambda: 1024 * 1024
    maix_mod.utils = utils_mod
    maix_mod.KPU = object
    sys.modules['maix'] = maix_mod
    sys.modules['maix.utils'] = utils_mod

    # 一些例程会用 utime
    sys.modules['utime'] = mock_time
