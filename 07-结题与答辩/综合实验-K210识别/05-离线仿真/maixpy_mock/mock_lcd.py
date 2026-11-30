"""模拟 CanMV `lcd` 模块：display() 时把画面保存成 PNG（即“K210 屏幕上会看到什么”）。"""
from PIL import Image as PILImage

from . import mock_state


def init(type=1, freq=15000000, color=None, **kw):
    pass


def display(img):
    if hasattr(img, '_pil'):
        mock_state.display_lcd(img._pil())


def clear(color=None):
    pass


def deinit():
    pass


def rotation(rot):
    pass


def width():
    return 320


def height():
    return 240
