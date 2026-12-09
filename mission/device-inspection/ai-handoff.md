# K210 场景2 · AI 交接单（2026-12-07）

给接手的 AI：读这一份就够，其余文档是背景。仓库 `E:\ZJU_Projects\Coding\zju-wheeltec-car-course`，
任务目录 `mission\device-inspection`。用户是浙大自动化大一，要求"只告诉我手要往哪放"。

## 1. 一句话现状

脚本已能在真机上跑到 6~8 fps、零报错；场景2 的"到站停车读表"流程代码齐全，但**标定常量还是占位值**，
今天做了一半：tag 边长测到了，压力表读数也通了，eTM-3010 一直不在画面，数字表字高没标到。

## 2. 硬件与连接

K210 通过 USB 串口接在用户笔记本上，**当前是 COM7**（以前是 COM5，换过 USB 口；
COM3/COM4 是蓝牙串口，别碰）。115200 8N1，CH340，RTS 接复位。
固件 MicroPython 1.0.5 CanMV，ov2640，gc heap 768432B。**板上无 SD 卡**，只有 `/flash`（21 块 × 128KB）。

## 3. 板上文件（2026-12-07 最后一次核对）

`main.py` 112867B（标定版，`CALIB_MODE=True`，开机自动刷 `[CAL]`）、`main_cal.py` 92160B（旧的半截文件，可删）、
`main_old.py` 50166B（早期脚本，回滚用）、`tag_a6.jpg`、`dig_320.jpg`、`dig_448_320.jpg`、`cal_view.jpg`、`now.jpg`、`freq.conf`、`config.json`。

正式跑之前把 `main.py` 换成正式版（`CALIB_MODE=False`）：本地 `k210\recognize_gauge_k210.py`
原样就是正式版，只需上传覆盖。

## 4. 今天就位完成的事

1. 修掉"开机画面卡死"：`to_grayscale(copy=True)` / `to_rgb565(copy=True)` 在这版固件必抛 MemoryError，
   改成 `img.copy()` + 原地转灰，RGB565 帧不再做 rgb565 副本。
2. 帧率 3.3 → 6~8 fps：tag 横带 192→136（留 32px 重叠防跨接缝劈裂）、tag 只在 SEARCH/RESUME/RETURN 扫。
3. 板端实测过 1410 帧零 error、零 fb_alloc（断电重上电后），确认之前的"卡死"是反复 Ctrl-C 打断攒出的中间态。
4. 加了标定模式：`CALIB_MODE=True` 时冻结任务状态机、按"停车读表"口径读指针表/数字表、每 10 帧打一行
   `[CAL] tag=… box=… center=… D=… | 行名=text win=… char_h=…`，还能每 60 帧存一张 `/flash/cal_view.jpg`。
5. 今天现场新修三处真 bug（未提交前请勿回退）：
   - `_draw_core` 里 find_circles / tag 角点返回 float，RGB565 直绘抛 `can't convert float to int`
     → 整帧不叠加。现在统一 `int()`。
   - `find_blobs(roi=DIGITAL_ROI)` 而 `DIGITAL_ROI=None`，固件不接受 None（`object 'NoneType' isn't a tuple or list`），
     数字表识别从来没在真机上跑通过。现在 `_digital_roi()` 把 None 换成全幅。
   - 新增 `DIGITAL_WINDOW_MIN_W=55`，挡掉 20x25 级别的假窗（表盘/贴纸会被误读成 V=11.1）。

## 5. 标定数据

已测（2026-12-07，读表位，QVGA）：tag id=1，边长 **83~86 px**（多次稳定 83x82 / 84x84 / 86x84）；
指针压力表圆径 R=45，读数 **0.300 MPa**（prom=0.52，说明指针检测可用；早先近零压时 prom=0.00 是正常的）；
eTM-3010 **不在画面**，`D=-`、`digit=none`，字高没测到。

结论：`MISSION_TAG_STOP_SIZE` 用 72 偏小（tag 一进画面就判到站），现场实测值 83~86，建议先填 78~80，
`MISSION_ORIGIN_TAG_STOP_SIZE` 同值；`DIGITAL_CONFIRM_MIN_CHAR_H` 仍待 eTM 上场后再标。

参考图：`photos\定标_读表位取景_20261207.jpg`（tag 左、压力表右，eTM 缺席）。

## 6. 接手后要做的（按顺序）

1. 确认串口：`[System.IO.Ports.SerialPort]::GetPortNames()`，K210 是出现 CanMV 横幅的那个。
2. 把 eTM-3010、贴 tag 的纸箱、指针压力表摆在车停下的位置同框，摄像头高度不动。
3. 上传标定版（`CALIB_MODE=True`）跑起来，读 `[CAL]` 行，记下 tag 边长和三行 `char_h`。
4. 填 `MISSION_TAG_STOP_SIZE` / `MISSION_ORIGIN_TAG_STOP_SIZE` / `DIGITAL_CONFIRM_MIN_CHAR_H`，
   `CALIB_MODE` 改回 False，上传，跑 `test_task_logic.py`（8 条全 PASS）后收工。
5. 实车三件事：到站停车、断链停车（拔 K210→C10B 的一根线）、3m 往返。

## 7. 工具（都在 agent workspace，不进仓库）

`k210_upload.ps1 -Port COM7 -File <本地> -Dest /flash/main.py`（raw REPL + base64 分块 + 字节数校验；
`-Binary` 传图片）。`k210_fetch.ps1 -Port COM7 -Remote /flash/x.jpg -Local <本地>`（按 1024 分块取回并解码）。
`k210_send.ps1 -Mode cmd|run -Text/-File`（注意：这个脚本端口写死 COM5，用之前改 `$port`）。

## 8. 已知坑（都实测过，别重复踩）

- 上传被打断会把 `/flash/main.py` 留成 0 字节或半截（今天出现过 76800B 和 0B），开机直接 SyntaxError 或空白；
  重新上传即可，`os.stat` 对字节数。
- SPIFFS 连续整文件覆盖后会进入只读态（`OSError: 24` / `[Errno 2] ENOENT`），REPL 里 `import machine;machine.reset()`
  能恢复写入，不必拔电。
- boot 卡在 `[CANMV]: find ov sensor`：连发约 45 次 `\x03`（每次 100ms）抢进 `>>>`，或拔插 USB 真断电。
- 卡死无响应时只有 RTS 拉高 250ms 再拉低能救。
- 单次分配 >16KB 基本必失败（`bytearray(16384)` 可以、`19456` 不行），大缓冲要拆。
- 标定模式下 gauge 每帧扫 + digital 每 2 帧扫，fps 会掉到 1.5 左右，属正常；正式跑时这些都被门控掉。

## 9. 红线

不改 `firmware/` 下 C10B/C50C 工程（GBK，只能字节级补丁）；不改 14 字节帧格式 / BCC / start 语义；
K210 串口定时器回调里只置 `g_send_tick`；数字表必须 RGB565；文档只写"待实测"的东西。
