import sensor
import time
from pyb import UART
import mjpeg
import os


# =========================
# 全局配置
# =========================

# 串口参数
UART_ID = 3
UART_BAUDRATE = 115200
uart = UART(UART_ID, UART_BAUDRATE)

DEBUG = False
RECORD_ENABLE = False

CAPTURE_TIME = 800

if DEBUG:
    RECORD_TIME = 75000
else:
    RECORD_TIME = 2000

DATA_TARGET_SIZE = 40 * 1024
DATA_READ_CHUNK = 64
DATA_IDLE_TIMEOUT_MS = 1000

mode = "yaw"

if DEBUG is False:
    while True:
        if uart.any():
            data_buf = uart.read(1)
            data = ord(data_buf)
            if data == 0x11:
                mode = "yaw"
                break
            if data == 0x22:
                mode = "pitch"
                break

# 图像与ROI设置
READOUT_ROI = (640, 480) # 只传宽、高，传感器自动居中取景

BLOB_ROI = (0, 0, 320, 240) # 裁切ROI

INIT_ROI = (0, 0, 320, 240)

FOUND_RANGE_X = 40
FOUND_RANGE_Y = 40

THRESHOLDS1 = [(9, 100, -102, -25, 0, 127)] # 联调
#THRESHOLDS1 = [(31, 100, -102, -7, -16, 127)]

T_START = 80

# 传感器参数
FRAME_SIZE = sensor.QVGA
PIXFORMAT = sensor.RGB565
EXPOSURE_US = 800 # 联调

SKIP_FRAMES_MS = 1500

COMPETITION_MODE = False


# =========================
# 数据结构
# =========================
class BlobData:
    def __init__(self, x=0, y=0, w=0, h=0):
        self.x = x
        self.y = y
        self.w = w
        self.h = h

    def area(self):
        return self.w * self.h


def wait_for_uart_trigger(uart):
    """发射后开始录制：DEBUG=False 时等待串口有数据"""
    global COMPETITION_MODE
    if DEBUG is False:
        while True:
            if uart.any():
                data_buf = uart.read(1)
                data = ord(data_buf)
                if data == 0xAB:
                    break
        sensor.sleep(False)
        print("sensor awake")
        while True:
            sensor.snapshot()
            if uart.any():
                data_buf = uart.read(1)
                data = ord(data_buf)
                if data == 0x55:
                    COMPETITION_MODE = False
                    break
                if data == 0xFF:
                    COMPETITION_MODE = True
                    break
    else:
        sensor.sleep(False)

# =========================
# 工具函数
# =========================


def get_next_file(base_name, ext):
    max_num = 0
    max_file = None
    reuse_file = None

    # bytes 路径让文件名以原始字节返回，避免无关文件名的编码导致 UnicodeError。
    base_bytes = base_name.encode("ASCII")
    ext_bytes = ext.encode("ASCII")
    for entry in os.ilistdir(b"."):
        file = entry[0]
        if entry[1] & 0x4000:  # 跳过目录
            continue
        if not (file.startswith(base_bytes) and file.endswith(ext_bytes)):
            continue
        num_str = file[len(base_bytes):-len(ext_bytes)]
        if not num_str or any(digit < 48 or digit > 57 for digit in num_str):
            continue
        file_num = int(num_str)
        if file_num > max_num:
            max_num = file_num
            # 已确认名称只包含 ASCII 前缀、数字和扩展名，才进行解码。
            max_file = file.decode("ASCII")

    if max_file and os.stat(max_file)[6] == 0:
        print("Found zero-size file:", max_file)
        reuse_file = max_file

    if reuse_file:
        return reuse_file
    else:
        return "%s%02d%s" % (base_name, max_num + 1, ext)


def init_sensor():
    sensor.reset()
    sensor.set_framesize(FRAME_SIZE)
    sensor.set_pixformat(PIXFORMAT)
    sensor.ioctl(sensor.IOCTL_SET_READOUT_WINDOW, READOUT_ROI)
    sensor.set_windowing(BLOB_ROI)

    sensor.set_auto_gain(False, gain_db=20)
    sensor.set_auto_whitebal(False)
    sensor.set_auto_exposure(False, exposure_us=EXPOSURE_US)

    sensor.skip_frames(time=SKIP_FRAMES_MS)


def find_max_blob(img, roi):
    max_blob = BlobData()
    cnt = 0
    found_flag = 0

    blobs = img.find_blobs([THRESHOLDS1[0]], roi=roi)

    for blob in blobs:
        rect = blob.rect

        if cnt == 0:
            max_blob.x, max_blob.y, max_blob.w, max_blob.h = rect
            cnt += 1

        if cnt > 0:
            c_blob = BlobData(*rect)
            if c_blob.area() > max_blob.area():
                max_blob = c_blob

        found_flag = 1

    return found_flag, max_blob


def build_found_roi(blob):
    return (
        blob.x - FOUND_RANGE_X,
        blob.y - FOUND_RANGE_Y,
        2 * FOUND_RANGE_X + blob.w,
        2 * FOUND_RANGE_Y + blob.h
    )


def send_blob_uart(uart, blob):
    data = bytearray([
        0xff,
        (blob.x >> 8) & 0xff, blob.x & 0xff,
        (blob.y >> 8) & 0xff, blob.y & 0xff,
        blob.w, blob.h
    ])
    uart.write(data)


def rename_record_file(uart, filename):
    while not uart.any():
        pass

    timedate = uart.read(15).decode("ASCII")
    print(timedate)
    if timedate[0] == "2":
        os.rename(filename, "record_%s.avi" % timedate)


def receive_flight_data_csv(uart):
    print("Start receiving flight data...")

    #filename = get_next_file("data", ".csv")
    filename = "data.csv"
    print("Saving to:", filename)

    buf = ""
    started = False
    last_rx = time.ticks_ms()

    with open(filename, "w") as f:
        while True:
            if uart.any():
                started = True
                last_rx = time.ticks_ms()

                raw = uart.read(DATA_READ_CHUNK)
                if raw:
                    buf += raw.decode("ASCII", "ignore")

                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)

                        if line.strip():   # 去空行
                            f.write(line + "\n")

            if started and time.ticks_diff(time.ticks_ms(), last_rx) > DATA_IDLE_TIMEOUT_MS:
                break

            time.sleep_ms(5)

        if buf.strip():
            f.write(buf + "\n")

    print("Flight data saved:", filename)


def draw_overlay(img, blob, found_flag, cur_roi, fps, t_ms):
    if found_flag == 1:
        img.draw_rectangle((blob.x, blob.y, blob.w, blob.h), color=(255, 0, 0))
        img.draw_string(
            (2, 18),
            "Found! X=%d Y=%d" % (blob.x + blob.w / 2, blob.y + blob.h / 2),
            color=(0, 255, 0)
        )

    img.draw_string((2, 2), "FPS:%.1f" % fps, color=(255, 0, 0))
    img.draw_string((2, 10), "t=%d ms" % t_ms, color=(255, 255, 0))
    img.draw_rectangle(cur_roi, color=(0, 0, 255))


# =========================
# 主程序
# =========================

# os.chdir("record")

init_sensor()

uart.write(bytearray([0xff, ord("R"), ord("P"), ord("D"), ord("A"), ord("R"), ord("T")]))
print("init successful - single readout window")
clock = time.clock()


# 录像初始化
if RECORD_ENABLE:
    filename = get_next_file("record", ".avi")
    m = mjpeg.Mjpeg(filename)

img = sensor.snapshot()
if RECORD_ENABLE:
    m.write(img)

sensor.sleep(True)

wait_for_uart_trigger(uart)

start = time.ticks_ms()
frame_cnt = 0

# 0: idle 1: search 2: found
find_status = 0
cur_roi = INIT_ROI
is_captured = False

while time.ticks_diff(time.ticks_ms(), start) < RECORD_TIME:
    clock.tick()
    t_ms = time.ticks_ms() - start
    img = sensor.snapshot()

    img_width = img.width()
    img_height = img.height()

    max_blob = BlobData()
    found_flag = 0

    if t_ms > T_START:
        found_flag, max_blob = find_max_blob(img, cur_roi)

        if found_flag == 1:
            cur_roi = build_found_roi(max_blob)
        elif cur_roi != INIT_ROI:
            cur_roi = INIT_ROI

    if found_flag == 1:
        send_blob_uart(uart, max_blob)
        draw_found_flag = 1
        found_flag = 0
    else:
        draw_found_flag = 0

    fps = clock.fps()
    draw_overlay(img, max_blob, draw_found_flag, cur_roi, fps, t_ms)

    if frame_cnt % 5 == 0:
        if RECORD_ENABLE:
            m.write(img)
            print("write img")

    frame_cnt += 1

    if RECORD_ENABLE:
        print(clock.fps())

if RECORD_ENABLE:
    m.close()

if RECORD_ENABLE and (not COMPETITION_MODE):
    rename_record_file(uart, filename)

if COMPETITION_MODE:
    receive_flight_data_csv(uart)
