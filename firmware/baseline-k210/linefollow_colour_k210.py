import sensor , image , time , lcd
from fpioa_manager import fm
from machine import UART

from board import board_info
from maix import GPIO

# 导入数据打包和解析类方法
import struct
from collections import OrderedDict # 用于创建有序字典

# 定时器模块
from machine import Timer



"""
将需要发送的数据打包 类
"""
class Uart_RecvPack():
    def __init__(self,packmsg,dataformat):

        # 传输的数据包
        self.msg = packmsg

        # 传输的数据格式
        self.recvformat = dataformat

        # 要传输的数据长度
        self.data_len = struct.calcsize(self.recvformat)

    # BCC校验函数
    def calculate_BCC(self,datalist,datalen):
        ref = 0
        for i in range(datalen):
            ref = (ref^datalist[i])
        return ref&0xff

    # 接收读取到的数据列表并解包
    def unpack_value(self,datalist):
        try:
            bccref = self.calculate_BCC( datalist , self.data_len-2 )
            if bccref == datalist[self.data_len-2]:
                tmpmsg = bytes(datalist)
                tmpmsg = struct.unpack(self.recvformat,tmpmsg)
                self.msg.update( zip(self.msg.keys(),tmpmsg ) )
            else:
                return False
        except Exception as e:
            return False

        return True

"""
将需要接收的数据解包 类
"""
class Uart_SendPack():
    def __init__(self,packmsg,dataformat):

        # 传输的数据包
        self.msg = packmsg

        # 传输的数据格式
        self.sendformat = dataformat

        # 要传输的数据长度
        self.data_len = struct.calcsize(self.sendformat)


    # BCC校验函数
    def calculate_BCC(self,datalist,datalen):
        ref = 0
        for i in range(datalen):
            ref = (ref^datalist[i])
        return ref&0xff

    # 将要打包的数据进行BCC校验,并返回最终BCC校验的值
    def pack_BCC_Value(self):
        tmp_list = list( self.msg.values() ) # 将字典的值取出转换成列表

        tmp_packed = struct.pack(self.sendformat,*tmp_list) # 根据指定的数据类型对列表值进行自动打包

        # 自动打包后的数值，进行BCC校验，获得最终需要发送的BCC校验值
        return self.calculate_BCC(tmp_packed,len(tmp_packed)-2)

    # 获取最终要发送的数据列表
    def get_Pack_List(self):
        tmplist = list(self.msg.values())# 将字典的值取出,转换成列表
        return struct.pack(self.sendformat,*tmplist)

""" 创建需要往stm32端发送数据的数据包 """
# 需要发送的数据(如果需要增删数据,则修改此处以及修改数据格式,同时在32端也对应增删即可)
send_pack1_msg = OrderedDict([
        ('Head',0xCC),  # 帧头           uint8_t类型
        ('Cam_W', 320), # 相机的像素宽度  uint16_t 类型
        ('Cam_H', 240), # 相机的像素长度  uint16_t 类型
        ('follow_x',0),  # 需要跟踪的点x   uint16_t 类型
        ('follow_y',0),  # 需要跟踪的点y   uint16_t 类型
        ('size',0),     # 面积           uint16_t 类型
        ('start',0),    # 启动颜色       uint8_t类型
        ('BccCheck',0), # 数据BCC校验位   uint8_t类型
        ('End',0xDD)    # 帧尾            uint8_t类型
])

# 数据格式 <代表小端模式, B代表uint8_t类型,4H代表4个uint16_t类型,2B代表2个uint8_t类型
send_pack1_format = "<B5H3B"

#实例化数据打包对象
send_pack1 = Uart_SendPack(send_pack1_msg,send_pack1_format)

# 更新需要发送的数据并返回打包结果,将结果直接发送到stm32端即可
def update_sendpack1_data(follow_x,follow_y,size,start_color=0):
    global send_pack1
    send_pack1.msg['follow_x'] = follow_x
    send_pack1.msg['follow_y'] = follow_y
    send_pack1.msg['size'] = size
    send_pack1.msg['start'] = start_color
    send_pack1.msg['BccCheck'] = send_pack1.pack_BCC_Value()
    return send_pack1.get_Pack_List()
""" 创建需要往stm32端发送数据的数据包 END """


# 各传感器初始化
lcd.init()
sensor.reset(freq=24000000, dual_buff=1)
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)

sensor.set_auto_gain(False)      # 颜色跟踪必须关闭自动增益
sensor.set_auto_whitebal(False)  # 颜色跟踪必须关闭白平衡

sensor.skip_frames(time = 1000)

#帧率时钟
clock = time.clock()

# 指定串口引脚并构造UART对象
fm.register(0, fm.fpioa.UART1_RX)
fm.register(1, fm.fpioa.UART1_TX)
uart1 = UART(UART.UART1, 115200)

# 追踪的颜色选择
cmd_color = 0

# 辅组接收数据的变量
Last_recv32 = None

color_threshold_black = [
    (0, 15, -128, 127, -128, 127) # 黑色标准阈值
]

# LAB阈值 L A B
# 定义红、绿、蓝的LAB颜色阈值 (需要根据实际光照调整)
# 格式: (L Min, L Max, A Min, A Max, B Min, B Max)
color_thresholds_three = [
    (5, 63, 42, 127, 0, 127),		# Red 红色
    #(14, 61, -57, -11, 49, -20),    # Green 绿色
    (37, 80, -38, -16, 38, -9),    # Green 绿色
    (2, 23, 40, -1, -69, -16),		# Blue 蓝色
]

color_strings = ['Red', 'Green', 'Blue']#, 'Yellow']
draw_colors = [(255,0,0), (0,255,0), (0,0,255)]#, (255,255,0)]

# 下面检查黑线像素区间
# 感兴趣的区域设置:x,y,w,h
# 像素共有：320x240
roi_black = (40, 200, 240, 40)
# 中心参考框
#roi_three = [(320//2)-(50//2), (50//2)-(50//2), 50, 50]
roi_three = [(80//2)-(50//2), (240//2)-(50//2), 50, 50]


g_follow_blob = None
g_last_blob = None
g_errortime = 0
g_follow_blob_three = None
g_pick_color = 0
g_color_candidate = 0
g_color_confirm_count = 0

# 单帧颜色噪声不能触发停车/转向，连续确认后再发送动作。
COLOR_CONFIRM_FRAMES = 3


# 定时器中断回调函数
# 【2026-11-23 修复数据冻结】硬件定时器回调运行在中断上下文，原来在这里做
# struct.pack 组包 + uart1.write，会每 50ms 分配一次内存。运行一段时间后
# 堆碎片/中断内分配失败会让回调静默抛异常，串口发送停止，C10B 便一直保持
# 最后一帧数据不动。现在中断里只置一个标志，组包与发送放到主循环执行。
g_send_tick = 0

def timer_callback(timer):
    global g_send_tick
    g_send_tick = 1


# 创建一个定时器,period为定时时间,单位ms.
timer = Timer(Timer.TIMER0, Timer.CHANNEL0, mode=Timer.MODE_PERIODIC, period=50, callback=timer_callback)

# 启动定时器
timer.start()



while True:
    #用于计算帧率的函数，这里表示开始计时
    clock.tick()

    # ① 串口发送：放在主循环上下文，与图像识别解耦。
    # 即使下面的图像识别抛异常，链路也持续发帧，C10B 不会冻结。
    if g_send_tick:
        g_send_tick = 0
        try:
            sendcx = 0
            sendcy = 0
            sendarea = 0
            if g_follow_blob is not None:
                sendarea = g_follow_blob.rect()[2]*g_follow_blob.rect()[3]
                sendcx = g_follow_blob.cx()
                sendcy = g_follow_blob.cy()
            if g_follow_blob_three is None:
                g_pick_color = 0
            uart1.write(update_sendpack1_data(sendcx, sendcy, sendarea, g_pick_color))
        except Exception as e:
            print('uart send error:', e)

    # ② 图像识别与显示
    try:
        #从传感器捕获一张图像
        img = sensor.snapshot()
        # 框选感兴趣的区域用于提示
        img.draw_rectangle(roi_black, color=(255,255,255), thickness=3)
        # 根据色块阈值找出感兴趣区域的色块
        g_follow_blob = None
        blobs_black = img.find_blobs([color_threshold_black[cmd_color]], pixels_threshold=100, area_threshold=100, merge=True, margin=10, roi=roi_black)
        #max_box_size = 0
        max_blob_black = None
        if blobs_black:
            max_blob_black = blobs_black[0]
            for blob in blobs_black:
                # 面积计算：blob.rect()[2]*blob.rect()[3]
                if blob.rect()[2]*blob.rect()[3] > max_blob_black.rect()[2]*max_blob_black.rect()[3]:
                    max_blob_black = blob

            # 框选出识别到的色块
            g_follow_blob = max_blob_black
            img.draw_rectangle(g_follow_blob.rect(), color=(255,0,0), thickness = 3)        # 红色方框
            img.draw_cross(g_follow_blob.cx(), g_follow_blob.cy(), color=(255,0,0))         # 红色十字架
        else:
            g_follow_blob = None

        # 框选感兴趣的区域用于提示
        img.draw_rectangle(roi_three, color=(255,255,255), thickness=1) # 绘制中心白色参考框
        """
        在图像中检测红/绿/蓝三种颜色。按优先级顺序检测：红 -> 绿 -> 蓝，返回第一个匹配的颜色。
        """
        max_blob_three = None
        detected_color = 0
        for color_idx, threshold in enumerate(color_thresholds_three):
            ## 根据色块阈值找出感兴趣区域的色块
            blobs_three = img.find_blobs([threshold],
            pixels_threshold=100,       # 过滤小噪点
            area_threshold=100,         # 过滤小面积色块
            merge=True,                 # 合并相邻色块
            margin=10,
            roi=roi_three)

            if blobs_three:
                # 取最大色块（面积优先）
                max_blob_three = max(blobs_three, key=lambda b: b.pixels())
                # 在图像上标注
                img.draw_rectangle(max_blob_three.rect(), color=draw_colors[color_idx], thickness=3)
                img.draw_cross(max_blob_three.cx(), max_blob_three.cy(), color=draw_colors[color_idx])
                img.draw_string(max_blob_three.cx() + 10, max_blob_three.cy() - 10, color_strings[color_idx], color=draw_colors[color_idx])
                detected_color = color_idx + 1
                break

        if detected_color == 0:
            g_color_candidate = 0
            g_color_confirm_count = 0
            g_follow_blob_three = None
            g_pick_color = 0
        else:
            if detected_color == g_color_candidate:
                g_color_confirm_count += 1
            else:
                g_color_candidate = detected_color
                g_color_confirm_count = 1

            if g_color_confirm_count >= COLOR_CONFIRM_FRAMES:
                g_follow_blob_three = max_blob_three
                g_pick_color = g_color_candidate
            else:
                g_follow_blob_three = None
                g_pick_color = 0

        # 显示帧率
        fps = clock.fps()
        img.draw_string(0, 0, "%2.1fps" %(fps), color=(0, 60, 255), scale=2.0)

        if max_blob_black!=None:
            img.draw_string(0, 20, "cx:%d" %(g_follow_blob.cx()), color=(255, 60, 255), scale=2.0)
            img.draw_string(100, 20, "size:%d" %(g_follow_blob.rect()[2]*g_follow_blob.rect()[3]), color=(255, 60, 255), scale=2.0)
        #显示在LCD上
        lcd.display(img)

    except Exception as e:
        print(e)

