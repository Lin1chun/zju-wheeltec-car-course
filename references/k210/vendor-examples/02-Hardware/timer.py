import time
import sensor
import lcd
from machine import Timer
from board import board_info
from fpioa_manager import fm
from maix import GPIO

status = 0
fm.register(board_info.USER_LED, fm.fpioa.GPIOHS1, force=True)
led = GPIO(GPIO.GPIOHS1, GPIO.OUT)

def on_timer(timer):
    global status
    status = 0 if (status == 1) else 1
    led.value(status)

timer = Timer(Timer.TIMER0, Timer.CHANNEL0,
            mode=Timer.MODE_PERIODIC, period=200,
            unit=Timer.UNIT_MS, callback=on_timer, arg=None)

lcd.init()
sensor.reset(dual_buff=True)
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time = 1000)

try:
    while True:
        img = sensor.snapshot()
        lcd.display(img)

except:
    timer.deinit()
    del timer
