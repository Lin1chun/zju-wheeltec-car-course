import lcd
import time

lcd.init()
a=0
while a<4 :
    lcd.clear()
    lcd.rotation(a)
    lcd.draw_string(30, 30, "Embedfire", lcd.WHITE, lcd.BLACK)
    time.sleep(1)
    a=a+1

lcd.clear()
lcd.rotation(0)
lcd.draw_string(140, 100, "Embedfire", lcd.WHITE, lcd.BLACK)
time.sleep(1)

lcd.clear(lcd.WHITE)
lcd.draw_string(140, 100, "Embedfire", lcd.BLACK, lcd.WHITE)
