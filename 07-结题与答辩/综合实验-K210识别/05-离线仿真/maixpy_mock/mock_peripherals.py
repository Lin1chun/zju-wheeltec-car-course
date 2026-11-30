"""模拟 `fpioa_manager` / `board` / `maix` 等 K210 专用模块。"""


class _Fpioa:
    UART1_RX = 1
    UART1_TX = 2
    UART2_RX = 3
    UART2_TX = 4
    UART3_RX = 5
    UART3_TX = 6
    GPIO0 = 10
    GPIO1 = 11


class _FM:
    fpioa = _Fpioa()

    def register(self, pin, func, force=False):
        return func


class _BoardInfo:
    def __getattr__(self, name):
        return name


class _GPIO:
    def __init__(self, pin, mode=1, pull=None, value=0):
        self.pin = pin
        self._value = value

    def value(self, v=None):
        if v is None:
            return self._value
        self._value = int(v)
        return self._value

    def on(self):
        self._value = 1

    def off(self):
        self._value = 0


class _Maix:
    GPIO = _GPIO


fm = _FM()
board_info = _BoardInfo()
GPIO = _GPIO
