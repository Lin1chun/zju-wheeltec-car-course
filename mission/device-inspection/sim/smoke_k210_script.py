"""离线仿真冒烟测试脚本：验证 mock 的 find_blobs / find_circles /
find_apriltags / find_template / get_pixel / UART / Timer / LCD 都能工作。

这不是 K210 交付脚本，只是 mock 环境的自检。
运行：
  python run_offline.py --script smoke_k210_script.py --image "..\\photos\\A3-压力表+二维码全景.jpg" --frames 3
"""
import sensor, image, time, lcd
from fpioa_manager import fm
from machine import UART, Timer
import struct

lcd.init()
sensor.reset(freq=24000000, dual_buff=1)
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.skip_frames(time=1000)

fm.register(0, fm.fpioa.UART1_RX)
fm.register(1, fm.fpioa.UART1_TX)
uart1 = UART(UART.UART1, 115200)

g_send = 0


def timer_callback(timer):
    global g_send
    g_send = 1


timer = Timer(Timer.TIMER0, Timer.CHANNEL0, mode=Timer.MODE_PERIODIC,
              period=50, callback=timer_callback)
timer.start()

clock = time.clock()


def check_uart(x, size, start):
    global g_send
    if not g_send:
        return
    g_send = 0
    payload = bytes([0xCC])
    payload += struct.pack('<3H', 320, 240, x)
    payload += struct.pack('<2H', 0, size)
    payload += bytes([start])
    bcc = 0
    for b in payload:
        bcc ^= b
    payload += bytes([bcc & 0xFF, 0xDD])
    uart1.write(payload)


while True:
    clock.tick()
    img = sensor.snapshot()
    line = None
    blobs = img.find_blobs([(0, 30, -128, 127, -128, 127)],
                           roi=(40, 200, 240, 40), pixels_threshold=100,
                           area_threshold=100, merge=True, margin=10)
    if blobs:
        line = max(blobs, key=lambda b: b.pixels())
        img.draw_rectangle(line.rect(), color=(255, 0, 0), thickness=2)
        img.draw_string(0, 20, 'line size %d' % line.pixels(), color=(255, 0, 255))

    circles = img.find_circles(threshold=2000, r_min=20, r_max=120, r_step=2)
    for c in circles[:2]:
        img.draw_circle(c.x(), c.y(), c.r(), color=(0, 255, 0), thickness=2)

    tags = img.find_apriltags(families=image.TAG36H11)
    for t in tags:
        img.draw_rectangle(t.rect(), color=(255, 255, 0), thickness=2)
        img.draw_string(t.rect()[0], t.rect()[1], 'TAG id=%d' % t.id(),
                        color=(255, 255, 0))

    # 极坐标扫描 get_pixel 自检
    if circles:
        c = circles[0]
        dark = 0
        total = 0
        for deg in range(0, 360, 30):
            import math
            th = math.radians(deg)
            v = img.get_pixel(int(c.x() + 0.5 * c.r() * math.sin(th)),
                              int(c.y() - 0.5 * c.r() * math.cos(th)))
            total += 1
            if isinstance(v, tuple):
                v = (v[0] + v[1] + v[2]) // 3
            if v < 100:
                dark += 1
        img.draw_string(0, 40, 'polar dark %d/%d' % (dark, total), color=(0, 255, 255))

    # 模板匹配自检（用小图造一个模板）
    tpl = img.copy(roi=(10, 10, 24, 24)).to_grayscale()
    hit = img.find_template(tpl, 0.55, step=4)
    if hit:
        img.draw_rectangle(hit, color=(0, 128, 255), thickness=1)

    img.draw_string(0, 0, '%.1f fps' % clock.fps(), color=(0, 60, 255), scale=2.0)
    lcd.display(img)

    cx = line.cx() if line else 0
    size = line.rect()[2] * line.rect()[3] if line else 0
    check_uart(cx, size, 0)
