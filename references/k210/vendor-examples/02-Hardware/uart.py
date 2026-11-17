from board import board_info
from fpioa_manager import fm
from maix import GPIO
import time
from machine import UART
import _thread

fm.register(1, fm.fpioa.UART1_TX)
fm.register(0, fm.fpioa.UART1_RX)

# 构造UART对象
uart1 = UART(UART.UART1, 115200)

def uart_rev_func(name):
    while 1:
        if uart1.any() != 0:
            rev = uart1.read()
            print("UART get rev:", rev.decode())

_thread.start_new_thread(uart_rev_func,("uart_rev",))
while True:
    uart1.write("Send from UART!")
    time.sleep(1)
