import sensor, image, time, lcd

lcd.init()
lcd.clear()

sensor.reset(dual_buff=True)
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time = 2000)
clock = time.clock()
fps=0

while(True):
    clock.tick()
    img = sensor.snapshot()
    img.draw_string(0, 0, "%2.1ffps" %(fps), color=(0, 0, 255), scale=2.0)
    lcd.display(img)
    fps=clock.fps()
    print("fps =",fps)
