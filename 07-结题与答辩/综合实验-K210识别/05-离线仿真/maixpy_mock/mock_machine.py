"""模拟 CanMV `machine` 模块（UART / Timer / GPIO 子集）。"""
from . import mock_state

UART1 = 1
UART2 = 2
UART3 = 3

TIMER0 = 0
TIMER1 = 1
TIMER2 = 2
CHANNEL0 = 0
CHANNEL1 = 1
MODE_ONE_SHOT = 1
MODE_PERIODIC = 2


class UART:
    UART1 = UART1
    UART2 = UART2
    UART3 = UART3

    def __init__(self, uart_num, baudrate=115200, **kw):
        self.uart_num = uart_num
        self.baudrate = baudrate
        self._rx = b''

    def write(self, data):
        mock_state.record_uart(data)
        return len(data)

    def read(self, n=None):
        if n is None:
            data, self._rx = self._rx, b''
            return data
        data, self._rx = self._rx[:n], self._rx[n:]
        return data

    def any(self):
        return len(self._rx)

    def deinit(self):
        pass


class Timer:
    TIMER0 = TIMER0
    TIMER1 = TIMER1
    TIMER2 = TIMER2
    CHANNEL0 = CHANNEL0
    CHANNEL1 = CHANNEL1
    MODE_ONE_SHOT = MODE_ONE_SHOT
    MODE_PERIODIC = MODE_PERIODIC

    def __init__(self, timer_id, channel, mode=MODE_PERIODIC, period=50,
                 callback=None, **kw):
        self.timer_id = timer_id
        self.channel = channel
        self.mode = mode
        self.period = period
        self.callback = callback
        self.running = False
        mock_state.STATE['timers'].append(self)

    def start(self):
        self.running = True

    def stop(self):
        self.running = False

    def _fire(self):
        if self.running and self.callback:
            try:
                self.callback(self)
            except Exception as exc:
                mock_state.log('timer callback error: %r' % (exc,))


class GPIO:
    IN = 0
    OUT = 1
    PULL_UP = 1
    PULL_DOWN = 2

    def __init__(self, pin, mode=OUT, pull=None, value=0):
        self.pin = pin
        self.mode = mode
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

    def mode(self, m):
        self.mode = m

    def irq(self, *args, **kw):
        pass
