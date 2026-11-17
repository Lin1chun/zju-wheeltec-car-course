from board import board_info
from fpioa_manager import fm
from maix import GPIO
import time

fm.register(board_info.USER_LED, fm.fpioa.GPIOHS1, force=True)
led = GPIO(GPIO.GPIOHS1, GPIO.OUT)

def test_irq(pin_num):
    led.value(key.value())

fm.register(board_info.BOOT_KEY, fm.fpioa.GPIOHS0, force=True)
key=GPIO(GPIO.GPIOHS0, GPIO.IN, GPIO.PULL_NONE)
key.irq(test_irq, GPIO.IRQ_BOTH, GPIO.WAKEUP_NOT_SUPPORT, 7)


while True:
    time.sleep_ms(500)

key.disirq()
fm.unregister(board_info.BOOT_KEY)
