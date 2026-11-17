import sensor
import lcd

lcd.init()

sensor.reset(dual_buff=True)
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time = 1000)

while True:
    img = sensor.snapshot()
    lcd.display(img)
