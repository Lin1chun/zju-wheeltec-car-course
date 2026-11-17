import sensor
import lcd
import image

lcd.init()
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time = 1000)
print("cam init ok")

img_path = "/sd/image-1.jpg"

print("cam capture")
lcd.clear(lcd.WHITE)
img = sensor.snapshot()
lcd.clear()
img.save(img_path)

print("read image")
img_read = image.Image(img_path)
lcd.display(img_read)
print("exit")

