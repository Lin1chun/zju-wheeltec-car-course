# -*- coding: utf-8 -*-
r"""
K210 自用人脸识别（野火 K210 AI 视觉相机 / CanMV IDE）
=========================================================================
基于《[野火] 快速使用手册》第 31 章 face_recog.py 改写，改动集中在：
  1. 已注册的人脸特征**存到 TF 卡**（/sd/face_db.json），掉电不丢；
     原例程只存在内存 list 里，重启就没了。
  2. 注册逻辑改成"按一下 BOOT 键，把当前最大的一张脸存成下一个人"，
     第一张自动叫 me（改成你的名字见 MY_NAME）。
  3. 加了屏幕提示、重复注册保护、最多 MAX_FACES 张、阈值可调。

放哪儿：TF 卡根目录建 KPU 文件夹，把 K210课程资料包\6-AI模型\KPU.zip
解压进去，保证有下面三个模型：
    /sd/KPU/yolo_face_detect/face_detect_320x240.kmodel
    /sd/KPU/face_recognization/ld5.kmodel
    /sd/KPU/face_recognization/feature_extraction.kmodel

怎么跑：CanMV IDE 连板 → 打开本文件 → 运行。
    第一次跑建议先在串口终端确认 gc heap 已升到 1M（脚本会提示），
    提示"重启后生效"就断电重开一次再跑。
=========================================================================
"""

import sensor, image, time, lcd, gc
from maix import KPU, GPIO, utils
from board import board_info
from fpioa_manager import fm

try:
    import ujson as json
except ImportError:
    import json

# ------------------------- 可调参数 -------------------------
MODEL_DIR   = "/sd/KPU"
DB_PATH     = "/sd/face_db.json"   # 人脸库文件（删掉它 = 清空所有人脸）
MY_NAME     = "me"                 # 第一个注册的人叫什么
THRESHOLD   = 80.5                 # 判为同一人的分数下限，误认就调高、认不出就调低（70~90）
DET_THRESH  = 0.5                  # 人脸检测置信度门槛
MAX_FACES   = 5                    # 最多存几张人脸
CLEAR_DB    = False                # 改成 True 跑一次可清库（跑完记得改回 False）
# -----------------------------------------------------------

FACE_SIZE = 64                     # 特征提取输入尺寸，改了模型就废了，别动
LM_SIZE   = 128                    # 5 点关键点模型输入尺寸

# 5 点标准人脸位置（把检测到的脸仿射对齐到这个姿态再提特征）
dst_point = [(int(38.2946 * FACE_SIZE / 112), int(51.6963 * FACE_SIZE / 112)),
             (int(73.5318 * FACE_SIZE / 112), int(51.5014 * FACE_SIZE / 112)),
             (int(56.0252 * FACE_SIZE / 112), int(71.7366 * FACE_SIZE / 112)),
             (int(41.5493 * FACE_SIZE / 112), int(92.3655 * FACE_SIZE / 112)),
             (int(70.7299 * FACE_SIZE / 112), int(92.2041 * FACE_SIZE / 112))]

# face_detect_320x240 的 9 组锚点（YOLOv2 结构，换模型必须同步改）
anchor = (0.1075, 0.126875, 0.126875, 0.175, 0.1465625, 0.2246875, 0.1953125,
          0.25375, 0.2440625, 0.351875, 0.341875, 0.4721875, 0.5078125,
          0.6696875, 0.8984375, 1.099687, 2.129062, 2.425937)

names = []     # 人名
feats = []     # 对应特征向量（list of float）

reg_flag = False
last_key_ms = 0


# ------------------------- 人脸库读写 -------------------------
def load_db():
    if CLEAR_DB:
        try:
            import uos
            uos.remove(DB_PATH)
            print("[db] 已按要求清空", DB_PATH)
        except Exception:
            pass
    try:
        with open(DB_PATH) as f:
            data = json.load(f)
        for item in data:
            feats.append([float(v) for v in item["f"]])
            names.append(item["n"])
        print("[db] 载入 %d 张人脸: %s" % (len(names), names))
    except Exception as e:
        print("[db] 没有可用人脸库（%s），按 BOOT 键开始注册" % e)


def save_db():
    try:
        data = []
        for i in range(len(feats)):
            data.append({"n": names[i], "f": feats[i]})
        with open(DB_PATH, "w") as f:
            json.dump(data, f)
        print("[db] 已保存 %d 张人脸到 %s" % (len(feats), DB_PATH))
    except Exception as e:
        print("[db] 保存失败（卡没插好？）:", e)


# ------------------------- 按键：BOOT 注册 -------------------------
def on_key(pin):
    global reg_flag, last_key_ms
    now = time.ticks_ms()
    if time.ticks_diff(now, last_key_ms) > 300:   # 300ms 消抖
        reg_flag = True
        last_key_ms = now


fm.register(board_info.BOOT_KEY, fm.fpioa.GPIOHS0)
key = GPIO(GPIO.GPIOHS0, GPIO.IN, GPIO.PULL_UP)
key.irq(on_key, GPIO.IRQ_BOTH, GPIO.WAKEUP_NOT_SUPPORT)


# ------------------------- 初始化 -------------------------
# 三个模型一起加载对堆要求高，1M 是手册给的推荐值
try:
    heap = utils.gc_heap_size()
    print("[gc] heap =", heap)
    if heap < 1024 * 1024:
        utils.gc_heap_size(1024 * 1024)
        print("[gc] 已调大到 1M，需要断电重启一次才生效（脚本先跑，可能报内存不足）")
except Exception as e:
    print("[gc] 无法查询/设置 heap:", e)

lcd.init()
sensor.reset(freq=24000000, dual_buff=True)
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)    # 320x240，模型就是按这个尺寸训练的
# 装在小车上图像上下颠倒时，取消下面两行的注释：
# sensor.set_vflip(1)
# sensor.set_hmirror(1)
sensor.skip_frames(time=1000)

print("[kpu] 加载人脸检测模型")
kpu = KPU()
kpu.load_model(MODEL_DIR + "/yolo_face_detect/face_detect_320x240.kmodel")
kpu.init_yolo2(anchor, anchor_num=9, img_w=320, img_h=240, net_w=320, net_h=240,
               layer_w=10, layer_h=8, threshold=DET_THRESH, nms_value=0.2, classes=1)

print("[kpu] 加载 5 点关键点模型")
ld5_kpu = KPU()
ld5_kpu.load_model(MODEL_DIR + "/face_recognization/ld5.kmodel")

print("[kpu] 加载特征提取模型")
fea_kpu = KPU()
fea_kpu.load_model(MODEL_DIR + "/face_recognization/feature_extraction.kmodel")

feature_img = image.Image(size=(FACE_SIZE, FACE_SIZE), copy_to_fb=False)
feature_img.pix_to_ai()

clock = time.clock()
load_db()
print("[run] 对准人脸按 BOOT 注册；画面绿色框 = 已认识")


# ------------------------- 工具函数 -------------------------
def extend_box(x, y, w, h, scale):
    """把检测框外扩一点，多留一点下巴和额头，裁出来的脸更完整"""
    x1 = int(x - scale * w)
    x2 = int(x + w + scale * w)
    y1 = int(y - scale * h)
    y2 = int(y + h + scale * h)
    x1 = x1 if x1 > 1 else 1
    y1 = y1 if y1 > 1 else 1
    x2 = x2 if x2 < 319 else 319
    y2 = y2 if y2 < 239 else 239
    return x1, y1, x2 - x1 + 1, y2 - y1 + 1


def extract_feature(img, box):
    """检测框 -> 摆正 -> 64x64 -> 特征向量；失败返回 None"""
    try:
        x1, y1, w, h = extend_box(box[0], box[1], box[2], box[3], 0)
        face_cut = img.cut(x1, y1, w, h)
        if face_cut is None:
            return None
        face_big = face_cut.resize(LM_SIZE, LM_SIZE)
        face_big.pix_to_ai()
        out = ld5_kpu.run_with_output(face_big, getlist=True)

        kp = []
        for j in range(5):
            kp.append((int(KPU.sigmoid(out[2 * j]) * w + x1),
                       int(KPU.sigmoid(out[2 * j + 1]) * h + y1)))

        T = image.get_affine_transform(kp, dst_point)
        image.warp_affine_ai(img, feature_img, T)
        feat = [round(float(v), 6) for v in
                fea_kpu.run_with_output(feature_img, get_feature=True)]
        del face_cut
        del face_big
        del kp
        return feat
    except Exception as e:
        print("[kpu] 特征提取失败:", e)
        return None


def match(feat):
    """返回 (最像的序号, 分数)；库空则 (-1, 0)"""
    best_i, best_s = -1, 0.0
    for i in range(len(feats)):
        s = kpu.feature_compare(feats[i], feat)
        if s > best_s:
            best_i, best_s = i, s
    return best_i, best_s


# ------------------------- 主循环 -------------------------
while True:
    gc.collect()
    clock.tick()
    img = sensor.snapshot()

    kpu.run_with_output(img)
    dect = kpu.regionlayer_yolo2()

    # 一帧里可能有多张脸，只拿面积最大（离得最近）的那张做识别和注册
    biggest = None
    for d in dect:
        area = d[2] * d[3]
        if biggest is None or area > biggest[0]:
            biggest = (area, d)

    label = ""
    color = (255, 0, 0)

    if biggest is not None:
        d = biggest[1]
        img.draw_rectangle(d[0], d[1], d[2], d[3], color=(0, 0, 255))
        feat = extract_feature(img, d)

        if feat is not None:
            idx, score = match(feat)

            if score > THRESHOLD and idx >= 0:
                label = "%s %0.1f" % (names[idx], score)
                color = (0, 255, 0)
            else:
                label = "unknown %0.1f" % score
                color = (255, 0, 0)

            if reg_flag:
                reg_flag = False
                if score > THRESHOLD:
                    print("[reg] 这张脸已经注册过：%s（%0.1f）" % (names[idx], score))
                elif len(feats) >= MAX_FACES:
                    print("[reg] 人脸库已满（%d 张），先删 /sd/face_db.json" % MAX_FACES)
                else:
                    names.append(MY_NAME if len(feats) == 0 else "person%d" % len(feats))
                    feats.append(feat)
                    save_db()
                    print("[reg] 注册成功：%s（共 %d 张）" % (names[-1], len(feats)))
                    label = "%s registered" % names[-1]
                    color = (0, 255, 0)

        img.draw_rectangle(d[0], d[1], d[2], d[3], color=color)
        if label:
            img.draw_string(d[0] + 2, d[1] + d[3] + 2, label, color=color, scale=1.6)

    img.draw_string(2, 2, "%d faces  %0.1ffps" % (len(feats), clock.fps()),
                    color=(0, 60, 255), scale=1.4)
    if len(feats) == 0:
        img.draw_string(2, 218, "press BOOT to register", color=(255, 128, 0), scale=1.4)

    lcd.display(img)

# 正常跑不到这里；退出前释放 KPU，不然再运行时容易加载失败
kpu.deinit()
ld5_kpu.deinit()
fea_kpu.deinit()