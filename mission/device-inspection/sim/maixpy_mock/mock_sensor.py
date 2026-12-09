"""模拟 CanMV `sensor` 模块。"""
import numpy as np
from PIL import Image as PILImage

from . import mock_state
from . import mock_image as _img

RGB565 = 'RGB565'
GRAYSCALE = 'GRAYSCALE'
BAYER = 'BAYER'

QQVGA = 1
QVGA = 2
VGA = 3
HD = 4
FHD = 5
SVGA = 6
XGA = 7
UXGA = 8

FRAME_SIZES = {
    QQVGA: (160, 120),
    QVGA: (320, 240),
    VGA: (640, 480),
    SVGA: (800, 600),
    XGA: (1024, 768),
    HD: (1280, 720),
    FHD: (1920, 1080),
    UXGA: (1600, 1200),
}

_state = {'pixformat': RGB565, 'framesize': QVGA, 'windowing': None, 'skipped': False}


def reset(freq=24000000, dual_buff=False, **kw):
    pass


def run(enable=1):
    pass


def set_pixformat(fmt):
    _state['pixformat'] = fmt


def set_framesize(size):
    _state['framesize'] = size


def set_windowing(roi):
    _state['windowing'] = roi


def set_auto_gain(enable=False, **kw):
    pass


def set_auto_whitebal(enable=False, **kw):
    pass


def set_auto_exposure(enable=False, **kw):
    pass


def set_brightness(v):
    pass


def set_contrast(v):
    pass


def set_saturation(v):
    pass


def set_gainceiling(v):
    pass


def set_quality(v):
    pass


def set_hmirror(v):
    pass


def set_vflip(v):
    pass


def set_vsync(v):
    pass


def skip_frames(time=300, **kw):
    pass


def width():
    return _state['windowing'][2] if _state['windowing'] else FRAME_SIZES.get(
        _state['framesize'], (320, 240))[0]


def height():
    return _state['windowing'][3] if _state['windowing'] else FRAME_SIZES.get(
        _state['framesize'], (320, 240))[1]


def snapshot():
    w, h = FRAME_SIZES.get(_state['framesize'], (320, 240))
    mock_state.STATE['frame_size'] = (w, h)
    img = mock_state.snapshot(_img)
    if _state['pixformat'] == GRAYSCALE:
        img = img.to_grayscale()
    if _state['windowing']:
        x, y, ww, hh = _state['windowing']
        img = img.copy(roi=(x, y, ww, hh))
    return img
