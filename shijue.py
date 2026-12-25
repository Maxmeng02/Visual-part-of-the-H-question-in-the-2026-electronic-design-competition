# ============================================================
# K230 钢球识别 + LCD显示 + RTSP推流
#
# 架构：
#   摄像头 CH0 → 1280x720 YUV420SP → H.264硬件编码 → RTSP (VLC)
#   摄像头 CH1 → 360x120 GRAYSCALE  → 钢球检测 → UART
#   摄像头 CH2 → 800x480 RGB565     → CPU画框 → LCD屏幕显示
#
# 脱机运行：
#   1. 重命名为 main.py，复制到 K230 SD 卡根目录
#   2. 修改 WIFI_PASSWORD
#   3. 上电自动运行
#
# VLC: rtsp://板子IP:8554/live
# LCD: 板子屏幕直接显示识别画面
# ============================================================
import time
# 上电等待电源、硬件稳定，脱机必备
time.sleep_ms(1500)

import gc
import os
import time
import network
import uctypes
import multimedia as mm

from machine import UART, FPIOA
try:
    from machine import TOUCH
except Exception:
    TOUCH = None

from media.sensor import *
from media.vencoder import *
from media.media import *
from media.display import *


# ============================================================
# 一、WiFi 配置
# ============================================================
WIFI_SSID = "mjs123"
WIFI_PASSWORD = "12345678"

# ============================================================
# 二、RTSP 推流配置
# ============================================================
RTSP_PORT = 8554
RTSP_SESSION = "live"

VIDEO_WIDTH = 1280
VIDEO_HEIGHT = 720

SENSOR_INPUT_WIDTH = 1920
SENSOR_INPUT_HEIGHT = 1080
SENSOR_INPUT_FPS = 60

VIDEO_BITRATE_KBPS = 4000
VIDEO_GOP = 30
VIDEO_OUTPUT_FPS = 30

VENC_CHANNEL = VENC_CHN_ID_0
VENC_BUFFER_NUM = 8
RTSP_TIMESTAMP = 1000

STATS_PERIOD_MS = 2000

# ============================================================
# 三、LCD 显示配置
# ============================================================
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480

# ============================================================
# 四、钢球检测配置
# ============================================================
SENSOR_ID = 2

RTSP_CHN = CAM_CHN_ID_0     # RTSP 推流
DETECT_CHN = CAM_CHN_ID_1   # 钢球检测
LCD_CHN = CAM_CHN_ID_2      # LCD 显示

DETECT_WIDTH = 360
DETECT_HEIGHT = 120

# 检测 ROI（在 360×120 灰度图中的坐标）
BALL_ROI = (28, 48, 277, 14)

GRAY_THRESHOLD = (0, 132)
BINARY_WHITE_THRESHOLD = (200, 255)

MIN_PIXELS = 10
MIN_SIZE = 6
MAX_SIZE = 80
MIN_ROUND_PERCENT = 10
MIN_FILL_PERCENT = 1

DETECT_EVERY_N_FRAMES = 1
GC_INTERVAL_FRAMES = 60

# 绘制偏移
DISPLAY_X_OFFSET = -5
DISPLAY_Y_OFFSET = 0

# UART2
UART_TX_PIN = 11
UART_RX_PIN = 12
UART_BAUDRATE = 115200

THRESHOLD_CONFIG_PATH = "/sdcard/steel_ball_threshold.cfg"
TARGET_X_CONFIG_PATH = "/sdcard/target_x.cfg"

# 触摸调参
LONG_PRESS_MS = 3000
TOUCH_RELEASE_GRACE_MS = 500
THRESHOLD_STEP = 1

TUNE_BINARY_X = 20
TUNE_BINARY_Y = 150
LOW_MINUS_BTN = (440, 85, 72, 64)
LOW_PLUS_BTN = (688, 85, 72, 64)
HIGH_MINUS_BTN = (440, 215, 72, 64)
HIGH_PLUS_BTN = (688, 215, 72, 64)
TARGET_MENU_BTN = (380, 350, 210, 90)
EXIT_BTN = (610, 350, 170, 90)

TARGET_BACK_BTN = (20, 390, 160, 70)
TARGET_EXIT_BTN = (620, 390, 160, 70)
TARGET_TOUCH_MAX_Y = 360

# TARGET_X 存储检测图坐标，draw_target_cursor 中会 scale 到 LCD 坐标
TARGET_X = DETECT_WIDTH // 2


# ============================================================
# 五、坐标缩放（检测图 360×120 → LCD 800×480）
# ============================================================

def scale_x(x):
    return x * DISPLAY_WIDTH // DETECT_WIDTH + DISPLAY_X_OFFSET


def scale_y(y):
    return y * DISPLAY_HEIGHT // DETECT_HEIGHT + DISPLAY_Y_OFFSET


# 预计算 LCD 上的 ROI 坐标
ROI_DX = scale_x(BALL_ROI[0])
ROI_DY = scale_y(BALL_ROI[1])
ROI_DW = scale_x(BALL_ROI[2])
ROI_DH = scale_y(BALL_ROI[3])


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def point_in_rect(px, py, rect):
    x, y, w, h = rect
    return x <= px < x + w and y <= py < y + h


def read_touch_event(touch_device):
    if touch_device is None:
        return None

    try:
        points = touch_device.read(1)
    except Exception:
        try:
            points = touch_device.read()
        except Exception:
            return None

    if not points:
        return None

    point = points[0]
    event = None
    x = None
    y = None

    try:
        event = int(point.event)
    except Exception:
        try:
            event = int(point.event())
        except Exception:
            event = None

    try:
        x = int(point.x)
        y = int(point.y)
    except Exception:
        try:
            x = int(point.x())
            y = int(point.y())
        except Exception:
            try:
                x = int(point[0])
                y = int(point[1])
            except Exception:
                x = None
                y = None

    if event is None:
        event = 2

    return event, x, y


def fill_rectangle(img, rect, color):
    x, y, w, h = rect
    try:
        img.draw_rectangle(x, y, w, h, color=color, fill=True)
    except Exception:
        img.draw_rectangle(x, y, w, h, color=color, thickness=3)


def draw_button(img, rect, text, color):
    x, y, w, h = rect
    fill_rectangle(img, rect, (35, 35, 35))
    img.draw_rectangle(x, y, w, h, color=color, thickness=3)

    font_size = 30
    text_width = len(text) * font_size // 2
    text_x = x + (w - text_width) // 2
    text_y = y + (h - font_size) // 2
    img.draw_string_advanced(
        text_x, text_y, font_size, text, color=color
    )


def draw_target_cursor(img):
    """在图像上绘制紫色目标十字线（使用 LCD 坐标）"""
    roi_y = scale_y(BALL_ROI[1])
    roi_bottom = scale_y(BALL_ROI[1] + BALL_ROI[3])
    target_dx = scale_x(TARGET_X)
    target_dcy = scale_y(BALL_ROI[1] + BALL_ROI[3] // 2)

    img.draw_line(
        target_dx, roi_y, target_dx, roi_bottom,
        color=(255, 0, 255), thickness=3
    )
    img.draw_cross(
        target_dx, target_dcy,
        color=(255, 0, 255), size=16, thickness=3
    )


def draw_tuning_ui(display_img, binary_img, save_ok):
    fill_rectangle(
        display_img,
        (0, 0, DISPLAY_WIDTH, DISPLAY_HEIGHT),
        (0, 0, 0)
    )

    display_img.draw_string_advanced(
        20, 20, 34,
        "GRAY THRESHOLD TUNING",
        color=(0, 255, 255)
    )
    display_img.draw_string_advanced(
        20, 105, 24,
        "DETECTION BINARY IMAGE",
        color=(255, 255, 255)
    )

    if binary_img is None:
        display_img.draw_string_advanced(
            TUNE_BINARY_X, TUNE_BINARY_Y, 24,
            "WAITING FOR IMAGE",
            color=(255, 0, 0)
        )
    else:
        display_img.draw_image(binary_img, TUNE_BINARY_X, TUNE_BINARY_Y)
        display_img.draw_rectangle(
            TUNE_BINARY_X, TUNE_BINARY_Y,
            DETECT_WIDTH, DETECT_HEIGHT,
            color=(255, 255, 255), thickness=2
        )
        display_img.draw_rectangle(
            TUNE_BINARY_X + BALL_ROI[0],
            TUNE_BINARY_Y + BALL_ROI[1],
            BALL_ROI[2], BALL_ROI[3],
            color=(0, 0, 255), thickness=2
        )

    display_img.draw_string_advanced(
        545, 45, 26, "LOW", color=(255, 255, 255)
    )
    display_img.draw_string_advanced(
        535, 175, 26, "HIGH", color=(255, 255, 255)
    )

    draw_button(display_img, LOW_MINUS_BTN, "-", (255, 220, 0))
    draw_button(display_img, LOW_PLUS_BTN, "+", (0, 255, 0))
    draw_button(display_img, HIGH_MINUS_BTN, "-", (255, 220, 0))
    draw_button(display_img, HIGH_PLUS_BTN, "+", (0, 255, 0))

    display_img.draw_rectangle(
        530, 85, 140, 64, color=(255, 255, 255), thickness=2
    )
    display_img.draw_rectangle(
        530, 215, 140, 64, color=(255, 255, 255), thickness=2
    )
    display_img.draw_string_advanced(
        570, 99, 32, "%3d" % GRAY_THRESHOLD[0], color=(255, 255, 255)
    )
    display_img.draw_string_advanced(
        570, 229, 32, "%3d" % GRAY_THRESHOLD[1], color=(255, 255, 255)
    )

    current_text = "CURRENT: [%d,%d]" % GRAY_THRESHOLD
    display_img.draw_string_advanced(
        440, 305, 24, current_text, color=(0, 255, 255)
    )

    draw_button(display_img, TARGET_MENU_BTN, "SET TARGET", (0, 180, 255))
    draw_button(display_img, EXIT_BTN, "EXIT", (255, 80, 80))
    if save_ok:
        save_text = "SAVED TO SD"
        save_color = (0, 255, 0)
    else:
        save_text = "SD SAVE ERROR"
        save_color = (255, 0, 0)
    display_img.draw_string_advanced(
        20, 300, 24, save_text, color=save_color
    )


def draw_target_ui(display_img, save_ok):
    roi_x = scale_x(BALL_ROI[0])
    roi_y = scale_y(BALL_ROI[1])
    roi_right = scale_x(BALL_ROI[0] + BALL_ROI[2])
    roi_bottom = scale_y(BALL_ROI[1] + BALL_ROI[3])

    display_img.draw_rectangle(
        roi_x, roi_y, roi_right - roi_x, roi_bottom - roi_y,
        color=(0, 0, 255), thickness=3
    )
    draw_target_cursor(display_img)

    fill_rectangle(
        display_img, (0, 360, DISPLAY_WIDTH, 120), (0, 0, 0)
    )
    display_img.draw_string_advanced(
        270, 365, 24,
        "TARGET X:%d" % TARGET_X, color=(255, 0, 255)
    )

    draw_button(display_img, TARGET_BACK_BTN, "BACK", (0, 180, 255))
    draw_button(display_img, TARGET_EXIT_BTN, "EXIT", (255, 80, 80))

    if save_ok:
        save_text = "SAVED"
        save_color = (0, 255, 0)
    else:
        save_text = "SAVE ERROR"
        save_color = (255, 0, 0)
    display_img.draw_string_advanced(
        335, 430, 20, save_text, color=save_color
    )


def draw_long_press_progress(img, held_ms):
    seconds = held_ms // 1000
    if seconds > LONG_PRESS_MS // 1000:
        seconds = LONG_PRESS_MS // 1000
    text = "HOLD: %d/%dS" % (seconds, LONG_PRESS_MS // 1000)
    img.draw_string_advanced(
        610, 440, 22, text, color=(255, 255, 0)
    )


def change_threshold(button_rect):
    global GRAY_THRESHOLD

    low = GRAY_THRESHOLD[0]
    high = GRAY_THRESHOLD[1]

    if button_rect == LOW_MINUS_BTN:
        low = clamp(low - THRESHOLD_STEP, 0, high)
    elif button_rect == LOW_PLUS_BTN:
        low = clamp(low + THRESHOLD_STEP, 0, high)
    elif button_rect == HIGH_MINUS_BTN:
        high = clamp(high - THRESHOLD_STEP, low, 255)
    elif button_rect == HIGH_PLUS_BTN:
        high = clamp(high + THRESHOLD_STEP, low, 255)

    changed = low != GRAY_THRESHOLD[0] or high != GRAY_THRESHOLD[1]
    GRAY_THRESHOLD = (low, high)
    return changed


def save_threshold():
    config_file = None
    try:
        config_file = open(THRESHOLD_CONFIG_PATH, "w")
        config_file.write("%d,%d\n" % (GRAY_THRESHOLD[0], GRAY_THRESHOLD[1]))
        config_file.flush()
        config_file.close()
        config_file = None

        try:
            os.sync()
        except Exception:
            pass

        print("[Config] 阈值已保存: [%d,%d]" % (GRAY_THRESHOLD[0], GRAY_THRESHOLD[1]))
        return True
    except Exception as e:
        print("[Config] 阈值保存失败:", e)
        return False
    finally:
        if config_file is not None:
            config_file.close()


# ============================================================
# 六、LCD 绘制函数
# ============================================================

def draw_display(img, ball, fps):
    """在 LCD 显示图像上绘制识别结果。"""

    # 1. 检测 ROI 区域 (蓝)
    img.draw_rectangle(
        ROI_DX, ROI_DY, ROI_DW, ROI_DH,
        color=(0, 0, 255), thickness=2
    )

    # 1b. ±5cm 刻度竖线（以紫色十字为中心对称，间距 121px = 5cm）
    target_dx = scale_x(TARGET_X)
    mark_minus_5 = target_dx - 128
    mark_plus_5 = target_dx + 128
    mark_y_top = ROI_DY - 6
    mark_y_bot = ROI_DY + ROI_DH + 6
    img.draw_line(mark_minus_5, mark_y_top, mark_minus_5, mark_y_bot,
                  color=(255, 255, 255), thickness=2)
    img.draw_line(mark_plus_5, mark_y_top, mark_plus_5, mark_y_bot,
                  color=(255, 255, 255), thickness=2)

    # 2. 目标十字线 (紫)
    draw_target_cursor(img)

    # 3. 钢球标注
    if ball is not None:
        bx = scale_x(ball[0])
        by = scale_y(ball[1])
        bw = scale_x(ball[2])
        bh = scale_y(ball[3])
        bcx = scale_x(ball[4])
        bcy = scale_y(ball[5])
        radius = scale_x(ball[2] + ball[3]) // 4

        img.draw_rectangle(bx, by, bw, bh, color=(0, 255, 0), thickness=3)
        img.draw_circle(bcx, bcy, radius, color=(255, 255, 0), thickness=3)
        img.draw_cross(bcx, bcy, color=(255, 0, 0), size=12, thickness=2)

        text = "BALL X:%d Y:%d D:%d FPS:%d" % (
            bcx, bcy, radius * 2, int(fps)
        )
    else:
        text = "NO BALL  FPS:%d" % int(fps)

    img.draw_string_advanced(10, 10, 28, text, color=(255, 0, 0))


# ============================================================
# 七、检测 + UART
# ============================================================

def load_threshold():
    global GRAY_THRESHOLD
    config_file = None
    try:
        config_file = open(THRESHOLD_CONFIG_PATH, "r")
        value = config_file.read().strip()
        parts = value.split(",")
        if len(parts) != 2:
            raise ValueError("invalid threshold format")
        low = int(parts[0])
        high = int(parts[1])
        if low < 0 or high > 255 or low > high:
            raise ValueError("threshold out of range")
        GRAY_THRESHOLD = (low, high)
        print("[Ball] 阈值加载成功: [%d,%d]" % (low, high))
        return True
    except Exception as e:
        print("[Ball] 使用默认阈值 [%d,%d]: %s" % (
            GRAY_THRESHOLD[0], GRAY_THRESHOLD[1], e
        ))
        return False
    finally:
        if config_file is not None:
            config_file.close()


def load_target_x():
    global TARGET_X
    config_file = None
    try:
        config_file = open(TARGET_X_CONFIG_PATH, "r")
        value = config_file.read().strip()
        new_x = int(value)
        if new_x < BALL_ROI[0] or new_x > BALL_ROI[0] + BALL_ROI[2]:
            raise ValueError("target X out of ROI range")
        TARGET_X = new_x
        print("[Config] 目标X已加载: %d" % TARGET_X)
        return True
    except Exception as e:
        print("[Config] 使用默认目标X=%d: %s" % (TARGET_X, e))
        return False
    finally:
        if config_file is not None:
            config_file.close()


def format_uart_value(value):
    value = int(value)
    if value > 999:
        value = 999
    elif value < -999:
        value = -999
    if value >= 0:
        return "+%03d" % value
    return "-%03d" % (-value)


def find_steel_ball(binary_img):
    blobs = binary_img.find_blobs(
        [BINARY_WHITE_THRESHOLD],
        False,
        BALL_ROI,
        x_stride=2,
        y_stride=2,
        pixels_threshold=MIN_PIXELS,
        merge=False,
        margin=4
    )

    best = None
    best_score = 0

    for blob in blobs:
        w = blob.w()
        h = blob.h()
        pixels = blob.pixels()

        if w < MIN_SIZE or h < MIN_SIZE:
            continue
        if w > MAX_SIZE or h > MAX_SIZE:
            continue

        long_side = max(w, h)
        short_side = min(w, h)
        round_percent = short_side * 100 // long_side
        fill_percent = pixels * 100 // (w * h)

        if round_percent < MIN_ROUND_PERCENT:
            continue
        if fill_percent < MIN_FILL_PERCENT:
            continue

        score = pixels * round_percent
        if score > best_score:
            best_score = score
            best = (
                blob.x(), blob.y(), w, h,
                blob.cx(), blob.cy(), pixels
            )

    return best


def send_detection_packet(uart, ball):
    if ball is None:
        packet = "[0,+000,000,0000]"
    else:
        cx = ball[4]
        cy = ball[5]
        pixels = ball[6]
        x_error = cx - TARGET_X
        packet = "[1,%s,%s,%s]" % (
            format_uart_value(x_error),
            format_uart_value(cy),
            "%04d" % min(pixels, 9999)
        )
    uart.write(packet)


# ============================================================
# 八、Wi-Fi
# ============================================================

def connect_wifi(ssid, password, timeout_s=30):
    wlan = network.WLAN(network.STA_IF)
    if not wlan.active():
        wlan.active(True)
    print("[WiFi] 模块激活状态:", wlan.active())

    if wlan.isconnected():
        ip_info = wlan.ifconfig()
        print("[WiFi] 已经连接, IP:", ip_info[0])
        return wlan

    print("[WiFi] 正在连接:", ssid)
    wlan.connect(ssid, password)

    start_ms = time.ticks_ms()
    last_print_ms = start_ms

    while not wlan.isconnected():
        os.exitpoint()
        now_ms = time.ticks_ms()
        if time.ticks_diff(now_ms, last_print_ms) >= 1000:
            waited_s = time.ticks_diff(now_ms, start_ms) // 1000
            print("[WiFi] 等待连接，已等待", waited_s, "秒")
            last_print_ms = now_ms
        if time.ticks_diff(now_ms, start_ms) >= timeout_s * 1000:
            try:
                wlan.disconnect()
            except BaseException:
                pass
            raise OSError("Wi-Fi连接超时")
        time.sleep_ms(100)

    dhcp_start_ms = time.ticks_ms()
    while wlan.ifconfig()[0] == "0.0.0.0":
        os.exitpoint()
        if time.ticks_diff(time.ticks_ms(), dhcp_start_ms) >= 10000:
            raise OSError("DHCP获取IP地址超时")
        time.sleep_ms(100)

    ip_info = wlan.ifconfig()
    print("[WiFi] 连接成功, IP:", ip_info[0])
    return wlan


# ============================================================
# 九、H.264 编码通道
# ============================================================

def create_h264_channel_attr(encoder, width, height):
    try:
        attr = ChnAttrStr(
            encoder.PAYLOAD_TYPE_H264,
            encoder.H264_PROFILE_MAIN,
            width,
            height,
            VIDEO_BITRATE_KBPS,
            VIDEO_GOP,
            SENSOR_INPUT_FPS,
            VIDEO_OUTPUT_FPS
        )
        print("[Video] 码率:", VIDEO_BITRATE_KBPS, "kbps GOP:", VIDEO_GOP)
        return attr
    except TypeError as exc:
        print("[Video] 扩展ChnAttrStr不支持:", repr(exc))
        return ChnAttrStr(
            encoder.PAYLOAD_TYPE_H264,
            encoder.H264_PROFILE_MAIN,
            width,
            height
        )


# ============================================================
# 十、主程序
# ============================================================

def main():
    wifi = None
    sensor = None
    encoder = None
    media_link = None
    rtsp_server = None
    uart = None

    media_initialized = False
    encoder_created = False
    encoder_started = False
    sensor_started = False
    rtsp_initialized = False
    rtsp_started = False
    rtsp_session_created = False
    display_initialized = False

    width = ALIGN_UP(VIDEO_WIDTH, 16)
    height = VIDEO_HEIGHT

    os.exitpoint(os.EXITPOINT_ENABLE)

    try:
        # ----------------------------------------------------
        # 1. 加载阈值和目标位置
        # ----------------------------------------------------
        load_threshold()
        load_target_x()

        # ----------------------------------------------------
        # 2. UART1
        # ----------------------------------------------------
        fpioa = FPIOA()
        fpioa.set_function(UART_TX_PIN, FPIOA.UART2_TXD)
        fpioa.set_function(UART_RX_PIN, FPIOA.UART2_RXD)
        uart = UART(
            UART.UART2,
            baudrate=UART_BAUDRATE,
            bits=UART.EIGHTBITS,
            parity=UART.PARITY_NONE,
            stop=UART.STOPBITS_ONE
        )
        print("[UART] UART2 OK, 波特率:", UART_BAUDRATE)

        # ----------------------------------------------------
        # 3. Wi-Fi
        # ----------------------------------------------------
        wifi = connect_wifi(WIFI_SSID, WIFI_PASSWORD, timeout_s=30)
        ip_info = wifi.ifconfig()
        board_ip = ip_info[0]

        # ----------------------------------------------------
        # 4. 摄像头（三通道）
        # ----------------------------------------------------
        print("")
        print("=" * 50)
        print("[Sensor] 初始化三通道摄像头")
        print("=" * 50)

        sensor = Sensor(
            id=SENSOR_ID,
            width=SENSOR_INPUT_WIDTH,
            height=SENSOR_INPUT_HEIGHT,
            fps=SENSOR_INPUT_FPS
        )
        sensor.reset()

        # CH0: RTSP 推流 — YUV420SP 硬件直通编码器
        sensor.set_framesize(
            width=width, height=height,
            chn=RTSP_CHN, alignment=12
        )
        sensor.set_pixformat(Sensor.YUV420SP, chn=RTSP_CHN)
        print("[Sensor] CH0: %dx%d YUV420SP → RTSP" % (width, height))

        # CH1: 检测 — GRAYSCALE
        sensor.set_framesize(
            width=DETECT_WIDTH, height=DETECT_HEIGHT,
            chn=DETECT_CHN
        )
        sensor.set_pixformat(Sensor.GRAYSCALE, chn=DETECT_CHN)
        print("[Sensor] CH1: %dx%d GRAYSCALE → 检测" % (
            DETECT_WIDTH, DETECT_HEIGHT
        ))

        # CH2: LCD 显示 — RGB565
        sensor.set_framesize(
            width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT,
            chn=LCD_CHN
        )
        sensor.set_pixformat(Sensor.RGB565, chn=LCD_CHN)
        print("[Sensor] CH2: %dx%d RGB565 → LCD" % (
            DISPLAY_WIDTH, DISPLAY_HEIGHT
        ))

        # ----------------------------------------------------
        # 5. H.264 编码器 + 硬件绑定 CH0
        # ----------------------------------------------------
        print("")
        print("=" * 50)
        print("[Video] 初始化 H.264 编码器 (硬件直通)")
        print("=" * 50)

        encoder = Encoder()
        encoder.SetOutBufs(VENC_CHANNEL, VENC_BUFFER_NUM, width, height)
        print("[Video] Encoder 创建成功")

        sensor_source = sensor.bind_info(chn=RTSP_CHN)["src"]
        encoder_destination = (
            VIDEO_ENCODE_MOD_ID, VENC_DEV_ID, VENC_CHANNEL
        )
        media_link = MediaManager.link(sensor_source, encoder_destination)
        print("[Video] CH0 绑定 VENC 成功")

        # ----------------------------------------------------
        # 6. LCD 显示初始化
        # ----------------------------------------------------
        print("")
        print("[Display] 初始化 LCD (ST7701)")
        Display.init(
            Display.ST7701,
            width=DISPLAY_WIDTH,
            height=DISPLAY_HEIGHT,
            to_ide=False
        )
        display_initialized = True
        print("[Display] LCD 初始化成功")

        # 触摸屏
        touch = None
        if TOUCH is not None:
            try:
                touch = TOUCH(0)
                print("[Touch] 触摸屏就绪, 长按 %d 秒进入调参" % (LONG_PRESS_MS // 1000))
            except Exception as e:
                touch = None
                print("[Touch] 触摸屏不可用:", e)
        else:
            print("[Touch] 触摸模块不可用")

        # ----------------------------------------------------
        # 7. MediaManager
        # ----------------------------------------------------
        MediaManager.init()
        media_initialized = True
        print("[Media] MediaManager 初始化成功")

        # ----------------------------------------------------
        # 8. 创建编码通道
        # ----------------------------------------------------
        channel_attr = create_h264_channel_attr(encoder, width, height)
        encoder.Create(VENC_CHANNEL, channel_attr)
        encoder_created = True
        print("[Video] H.264 编码通道创建成功")

        # ----------------------------------------------------
        # 9. RTSP
        # ----------------------------------------------------
        print("")
        print("[RTSP] 初始化 RTSP 服务器")
        rtsp_server = mm.rtsp_server()
        rtsp_server.rtspserver_init(RTSP_PORT)
        rtsp_initialized = True
        rtsp_server.rtspserver_createsession(
            RTSP_SESSION,
            mm.multi_media_type.media_h264,
            False
        )
        rtsp_session_created = True
        rtsp_server.rtspserver_start()
        rtsp_started = True
        print("[RTSP] 端口:", RTSP_PORT)

        # ----------------------------------------------------
        # 10. 启动编码器和摄像头
        # ----------------------------------------------------
        encoder.Start(VENC_CHANNEL)
        encoder_started = True
        sensor.run()
        sensor_started = True

        rtsp_url = rtsp_server.rtspserver_getrtspurl(RTSP_SESSION)

        print("")
        print("=" * 60)
        print("  钢球识别 + LCD显示 + RTSP推流 已启动")
        print("  RTSP:  %s" % rtsp_url)
        print("  LCD:   板子屏幕显示识别画面")
        print("  UART:  波特率 %d" % UART_BAUDRATE)
        print("  检测:  %dx%d 阈值[%d,%d]" % (
            DETECT_WIDTH, DETECT_HEIGHT,
            GRAY_THRESHOLD[0], GRAY_THRESHOLD[1]
        ))
        print("=" * 60)
        print("")

        # ----------------------------------------------------
        # 11. 主循环
        # ----------------------------------------------------
        stream_data = StreamData()

        total_frames = 0
        period_frames = 0
        period_bytes = 0
        stats_start_ms = time.ticks_ms()

        last_ball = None
        last_binary_img = None
        miss_count = 0
        clock = time.clock()

        # 触摸调参状态
        tuning_mode = False
        tuning_page = 1
        touch_down_ms = None
        wait_touch_release = False
        last_tune_pressed = False
        threshold_save_ok = True
        target_dragging = False
        touch_pressed = False
        touch_x = 0
        touch_y = 0
        last_touch_sample_ms = None
        last_touch_event = 0

        # 启动时保存一次阈值（SD 卡无配置则写入默认值）
        threshold_save_ok = save_threshold()

        frame_id = 0

        while True:
            os.exitpoint()
            clock.tick()

            # --- 11a. RTSP: 取编码数据并发送（所有模式下持续推流）---
            result = encoder.GetStream(VENC_CHANNEL, stream_data)

            if result not in (0, None):
                print("[Video] GetStream 异常:", result)
                time.sleep_ms(2)
                continue

            try:
                frame_bytes = 0
                for pack_index in range(stream_data.pack_cnt):
                    packet_size = stream_data.data_size[pack_index]
                    if packet_size <= 0:
                        continue
                    packet_data = bytes(
                        uctypes.bytearray_at(
                            stream_data.data[pack_index],
                            packet_size
                        )
                    )
                    rtsp_server.rtspserver_sendvideodata(
                        RTSP_SESSION,
                        packet_data,
                        packet_size,
                        RTSP_TIMESTAMP
                    )
                    frame_bytes += packet_size

                total_frames += 1
                period_frames += 1
                period_bytes += frame_bytes
            finally:
                encoder.ReleaseStream(VENC_CHANNEL, stream_data)

            # --- 11b. 触摸事件 ---
            display_img = sensor.snapshot(chn=LCD_CHN)
            touch_event = read_touch_event(touch)
            now_ms = time.ticks_ms()

            if touch_event is not None:
                event = touch_event[0]
                last_touch_event = event

                if touch_event[1] is not None:
                    touch_x = touch_event[1]
                    touch_y = touch_event[2]

                touch_pressed = True
                last_touch_sample_ms = now_ms
            elif touch_pressed and last_touch_sample_ms is not None:
                no_touch_ms = time.ticks_diff(now_ms, last_touch_sample_ms)
                if no_touch_ms >= TOUCH_RELEASE_GRACE_MS:
                    touch_pressed = False
                    last_touch_sample_ms = None

            if touch_pressed:
                touch_xy = (touch_x, touch_y)
            else:
                touch_xy = None

            # --- 11c. 检测：抓二值图 + 钢球检测 + UART（所有模式）---
            if frame_id % DETECT_EVERY_N_FRAMES == 0:
                try:
                    detect_img = sensor.snapshot(chn=DETECT_CHN)
                    binary_img = detect_img.copy()
                    binary_img = binary_img.binary([GRAY_THRESHOLD])
                    last_binary_img = binary_img

                    # 钢球检测（调参和正常模式都执行）
                    ball = find_steel_ball(last_binary_img)
                    prev_has_ball = last_ball is not None

                    if ball is not None:
                        last_ball = ball
                        miss_count = 0
                    else:
                        miss_count += 1
                        if miss_count >= 3:
                            last_ball = None

                    curr_has_ball = last_ball is not None

                    if curr_has_ball and not prev_has_ball:
                        print(
                            "[Ball] ★ 检测到钢球! cx=%d cy=%d sz=%d"
                            % (last_ball[4], last_ball[5], last_ball[6])
                        )
                    elif not curr_has_ball and prev_has_ball:
                        print("[Ball] ✗ 钢球丢失 (%d帧)" % miss_count)

                    send_detection_packet(uart, last_ball)
                except Exception as e:
                    print("[Ball] 检测异常:", e)

            # --- 11d. 调参模式 / 正常检测 ---
            if tuning_mode:
                tune_pressed = touch_xy is not None

                if wait_touch_release:
                    if not tune_pressed:
                        wait_touch_release = False
                    last_tune_pressed = tune_pressed
                else:
                    if tuning_page == 1:
                        # 阈值调参页
                        if tune_pressed and not last_tune_pressed:
                            tx = touch_xy[0]
                            ty = touch_xy[1]
                            hit_button = None

                            if point_in_rect(tx, ty, LOW_MINUS_BTN):
                                hit_button = LOW_MINUS_BTN
                            elif point_in_rect(tx, ty, LOW_PLUS_BTN):
                                hit_button = LOW_PLUS_BTN
                            elif point_in_rect(tx, ty, HIGH_MINUS_BTN):
                                hit_button = HIGH_MINUS_BTN
                            elif point_in_rect(tx, ty, HIGH_PLUS_BTN):
                                hit_button = HIGH_PLUS_BTN

                            if hit_button is not None:
                                if change_threshold(hit_button):
                                    threshold_save_ok = save_threshold()
                            elif point_in_rect(tx, ty, TARGET_MENU_BTN):
                                tuning_page = 2
                                wait_touch_release = True
                                target_dragging = False
                            elif point_in_rect(tx, ty, EXIT_BTN):
                                threshold_save_ok = save_threshold()
                                tuning_mode = False
                                wait_touch_release = True
                                touch_down_ms = None
                                last_ball = None
                                miss_count = 0
                    else:
                        # 目标线调参页 (tuning_page == 2)
                        if tune_pressed:
                            tx = touch_xy[0]
                            ty = touch_xy[1]

                            if ty < TARGET_TOUCH_MAX_Y:
                                # 手指在上半区 → 拖动目标线
                                # 触摸 LCD X → 检测图 X
                                detect_x = (
                                    (tx - DISPLAY_X_OFFSET) * DETECT_WIDTH // DISPLAY_WIDTH
                                )
                                detect_x = clamp(
                                    detect_x,
                                    BALL_ROI[0],
                                    BALL_ROI[0] + BALL_ROI[2]
                                )
                                global TARGET_X
                                TARGET_X = detect_x
                                target_dragging = True
                            elif not last_tune_pressed:
                                if point_in_rect(tx, ty, TARGET_BACK_BTN):
                                    tuning_page = 1
                                    wait_touch_release = True
                                    target_dragging = False
                                elif point_in_rect(tx, ty, TARGET_EXIT_BTN):
                                    tuning_mode = False
                                    tuning_page = 1
                                    wait_touch_release = True
                                    touch_down_ms = None
                                    target_dragging = False
                                    last_ball = None
                                    miss_count = 0
                        elif target_dragging:
                            # 松手，保存目标位置
                            target_dragging = False
                            threshold_save_ok = save_threshold()
                            # 同时把 TARGET_X 写入独立配置文件
                            try:
                                with open(
                                    "/sdcard/target_x.cfg", "w"
                                ) as f:
                                    f.write(str(TARGET_X))
                                print(
                                    "[Config] 目标X已保存: %d" % TARGET_X
                                )
                            except Exception as e:
                                print(
                                    "[Config] 目标X保存失败:", e
                                )

                    last_tune_pressed = tune_pressed

                # 绘制调参 UI
                if tuning_page == 1:
                    draw_tuning_ui(display_img, last_binary_img, threshold_save_ok)
                else:
                    draw_target_ui(display_img, threshold_save_ok)

            else:
                # --- 正常检测模式 ---
                if wait_touch_release:
                    if touch_xy is None:
                        wait_touch_release = False
                    touch_down_ms = None
                elif touch_xy is None:
                    touch_down_ms = None
                else:
                    if touch_down_ms is None:
                        touch_down_ms = now_ms

                    held_ms = time.ticks_diff(now_ms, touch_down_ms)
                    if held_ms >= LONG_PRESS_MS:
                        tuning_mode = True
                        tuning_page = 1
                        wait_touch_release = True
                        last_tune_pressed = True
                        touch_down_ms = None
                        last_ball = None
                        miss_count = 0

                # 绘制正常界面
                draw_display(display_img, last_ball, clock.fps())

                if touch_down_ms is not None:
                    held_ms = time.ticks_diff(now_ms, touch_down_ms)
                    draw_long_press_progress(display_img, held_ms)

            # --- 11e. 显示 ---
            Display.show_image(display_img)

            frame_id += 1

            # --- 11f. 统计 ---
            now_ms = time.ticks_ms()
            elapsed_ms = time.ticks_diff(now_ms, stats_start_ms)
            if elapsed_ms >= STATS_PERIOD_MS:
                elapsed_s = elapsed_ms / 1000.0
                actual_fps = period_frames / elapsed_s
                bitrate_mbps = (
                    period_bytes * 8.0 / elapsed_s / 1000000.0
                )

                if last_ball is not None:
                    ball_info = " Ball@(cx=%d,cy=%d,sz=%d)" % (
                        last_ball[4], last_ball[5], last_ball[6]
                    )
                else:
                    ball_info = " 未检测到"

                print("[Stats] FPS:%.1f BR:%.2fMbps 帧:%d%s" % (
                    actual_fps, bitrate_mbps, total_frames, ball_info
                ))

                period_frames = 0
                period_bytes = 0
                stats_start_ms = now_ms

            # --- 11g. GC ---
            if frame_id % GC_INTERVAL_FRAMES == 0:
                gc.collect()

    except KeyboardInterrupt as exc:
        print("")
        print("[Main] 用户停止:", repr(exc))

    except BaseException as exc:
        error_text = repr(exc)
        if "IDE interrupt" in error_text:
            print("")
            print("[Main] IDE 停止程序")
        else:
            print("")
            print("=" * 50)
            print("[Main] 异常:", type(exc), error_text)
            print("=" * 50)

    finally:
        print("")
        print("=" * 50)
        print("[Stop] 释放资源")
        print("=" * 50)

        # 摄像头
        if sensor_started and sensor is not None:
            try:
                sensor.stop()
                print("[Stop] 摄像头已停止")
            except BaseException as exc:
                print("[Stop] sensor.stop:", repr(exc))

        # 绑定
        if media_link is not None:
            try:
                media_link.destroy()
                print("[Stop] 媒体绑定已解除")
            except BaseException as exc:
                print("[Stop] media_link:", repr(exc))

        # 编码器
        if encoder_started and encoder is not None:
            try:
                encoder.Stop(VENC_CHANNEL)
                print("[Stop] 编码器已停止")
            except BaseException as exc:
                print("[Stop] encoder.Stop:", repr(exc))

        if encoder_created and encoder is not None:
            try:
                encoder.Destroy(VENC_CHANNEL)
                print("[Stop] 编码通道已销毁")
            except BaseException as exc:
                print("[Stop] encoder.Destroy:", repr(exc))

        # RTSP
        if rtsp_started and rtsp_server is not None:
            try:
                rtsp_server.rtspserver_stop()
                print("[Stop] RTSP 已停止")
            except BaseException as exc:
                print("[Stop] rtspserver_stop:", repr(exc))

        if rtsp_session_created and rtsp_server is not None:
            try:
                rtsp_server.rtspserver_destroysession(RTSP_SESSION)
            except BaseException:
                pass

        if rtsp_initialized and rtsp_server is not None:
            try:
                rtsp_server.rtspserver_deinit()
                print("[Stop] RTSP 已反初始化")
            except BaseException as exc:
                print("[Stop] rtspserver_deinit:", repr(exc))

        # 显示
        if display_initialized:
            try:
                Display.deinit()
                print("[Stop] LCD 已释放")
            except BaseException as exc:
                print("[Stop] Display.deinit:", repr(exc))

        # MediaManager
        if media_initialized:
            try:
                time.sleep_ms(100)
                MediaManager.deinit()
                print("[Stop] MediaManager 已释放")
            except BaseException as exc:
                print("[Stop] MediaManager.deinit:", repr(exc))

        # UART
        if uart is not None:
            try:
                uart.deinit()
                print("[Stop] UART 已释放")
            except BaseException:
                pass

        # Wi-Fi
        if wifi is not None:
            try:
                if wifi.isconnected():
                    wifi.disconnect()
                    print("[WiFi] 已断开")
            except BaseException as exc:
                print("[WiFi] 断开异常:", repr(exc))

        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        print("[Main] 程序结束")


if __name__ == "__main__":
    main()
