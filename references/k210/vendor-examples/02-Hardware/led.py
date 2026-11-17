import time
from maix import GPIO
from fpioa_manager import fm
from board import board_info

fm.register(board_info.USER_LED, fm.fpioa.GPIOHS1, force=True)
led = GPIO(GPIO.GPIOHS1, GPIO.OUT)

status = 0
for i in range(0, 20):
    led.value(status)
    time.sleep_ms(300)
    status = 0 if (status == 1) else 1

fm.unregister(board_info.USER_LED)
