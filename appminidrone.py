import argparse
import math
import re
import socket
import struct
import sys
import threading
import time
from collections import deque

import pygame
from pygame import gfxdraw

try:
    import serial
    from serial.tools import list_ports
except ImportError:          # vẫn chạy WiFi được khi chưa cài pyserial
    serial = None
    list_ports = None

# =============================== CẤU HÌNH ===============================
DEFAULT_IP = "192.168.4.1"     # IP mặc định của ESP32-S3 ở chế độ Access Point
DEFAULT_PORT = 4210
BAUDS = [115200, 230400, 460800, 921600]   # phải giống CTRL_UART_BAUD trong firmware (mode 2)
SEND_HZ = 50                   # tần số gửi lệnh (đồng thời là heartbeat chống failsafe)

STICK_MAX = 300                # biên độ roll/pitch/yaw khi giữ phím (giao thức cho phép ±500)
STICK_RISE = 1500              # tốc độ tăng khi giữ phím  (đơn vị/giây)
STICK_FALL = 2500              # tốc độ tự về 0 khi nhả phím (đơn vị/giây)
THR_RATE = 300                 # tốc độ đổi ga khi giữ W/S (đơn vị/giây, thang 0..1000)
ARM_THR_LIMIT = 50             # chỉ cho ARM khi ga <= 5 %
LINK_TIMEOUT = 0.5             # s không nhận ACK -> báo mất kết nối

# Bộ trộn xem trước trên màn hình — PHẢI GIỐNG HỆT firmware
ESC_MIN_US, ESC_MAX_US, MOTOR_IDLE_US = 1000, 2000, 1080
THR_MIX_MIN = 30
MIX_GAIN_RP = 0.30
MIX_GAIN_YAW = 0.30

# Động cơ theo firmware (nhìn từ trên xuống, đầu drone hướng lên trên màn hình)
#          tên  GPIO  chiều  (x: -1 trái / +1 phải,  y: -1 trước / +1 sau)
MOTORS = [("M1", 4, "CW",  (-1, -1)),   # Trên - Trái
          ("M2", 5, "CCW", (-1, +1)),   # Dưới - Trái
          ("M3", 7, "CW",  (+1, +1)),   # Dưới - Phải
          ("M4", 6, "CCW", (+1, -1))]   # Trên - Phải

# =============================== GIAO THỨC ===============================
# Khung giống nhau trên WiFi và UART.
# PC -> ESP (14 byte, little-endian):
#   0xA5 0x5A | seq u16 | flags u8 | throttle u16 (0..1000)
#   flags: bit0 ARM, bit1 mặt phẳng, bit2 la bàn, bit3 gyro, bit4 dò hướng gắn IMU,
#          bit5 TEST ĐỘNG CƠ (khi đó throttle/roll/pitch/yaw = M1/M2/M3/M4, thang 0..1000 ‰)
#   | roll i16 | pitch i16 | yaw i16 (-500..500) | xor8 của 13 byte trước
#   roll + = nghiêng phải (+X) | pitch + = ngóc đầu lên (+Y) | yaw + = xoay phải (+Z)
# ESP -> PC (6 byte): 0xB5 0x5B | seq u16 | status u8 | xor8
#   status: bit0 ARMED, bit1 FAILSAFE, bit2..3 kênh đang giữ quyền (1 WiFi, 2 UART), bit4 BẬN,
#           bit5 ESP đang ở chế độ TEST ĐỘNG CƠ
# ESP -> PC telemetry (26 byte, 50 Hz): 0xB6 0x6B | seq u16 | flags u8 | info u8 | calProgress u8
#   | roll i16 | pitch i16 (0.01°) | yaw u16 | magHdg u16 (0.01°, 0xFFFF = không có)
#   | p q r i16 (0.1 °/s) | |a| u16 (mg) | nhiệt độ i16 (0.01 °C) | xor8
TX_FMT = "<BBHBHhhh"
RX_FMT = "<BBHB"
TELEM_FMT = "<BBHBBBhhHHhhhHh"
TELEM_LEN = 26
ACK_MAGIC = b"\xB5\x5B"
TELEM_MAGIC = b"\xB6\x6B"
FRAME_LEN = {ACK_MAGIC: 6, TELEM_MAGIC: TELEM_LEN}
FLAG_ARMED, FLAG_CAL_LEVEL, FLAG_CAL_MAG, FLAG_CAL_GYRO, FLAG_CAL_ORIENT = 0x01, 0x02, 0x04, 0x08, 0x10
ST_ARMED, ST_FAILSAFE, ST_BUSY = 0x01, 0x02, 0x10
FLAG_MOTOR_TEST, ST_MOTOR_TEST = 0x20, 0x20
TEST_MAX_PCT = 80                 # giống MOTOR_TEST_MAX (800 ‰) trong firmware
SEQ_LEVEL = 10                    # % khi chạy lần lượt M1 -> M4
BUMP_STEP = 10                    # nút −10 % / +10 %: cộng thẳng vào PWM của động cơ đang chọn
SEQ_ON_S, SEQ_GAP_S = 2.0, 0.6    # chạy lần lượt: mỗi động cơ quay 2 s, nghỉ 0.6 s
BOOT_RE = re.compile(r"BOOT: reset=(\w+) code=(-?\d+) up=(\d+)s")
ESC_LOG_RE = re.compile(r"M1=\s*(\d+) M2=\s*(\d+) M3=\s*(\d+) M4=\s*(\d+)")
BOOT_DESC = {"POWERON": "cấp nguồn / cắm USB",
             "EXT": "nút RESET / chân EN (hoặc DTR/RTS của cổng COM)",
             "SW": "firmware tự khởi động lại (ESP.restart)",
             "PANIC": "LỖI FIRMWARE (crash) — xem log ESP",
             "INT_WDT": "watchdog ngắt — firmware bị treo",
             "TASK_WDT": "watchdog task — firmware bị treo",
             "WDT": "watchdog — firmware bị treo",
             "DEEPSLEEP": "thức dậy từ deep sleep",
             "BROWNOUT": "SỤT ÁP nguồn 3.3 V (cáp USB yếu / ESC-motor kéo sụt áp)"}
TF_IMU_OK, TF_MAG_OK, TF_MAG_CAL, TF_LEVEL_CAL, TF_HDG_MAG = 0x01, 0x02, 0x04, 0x08, 0x10
TF_IMU_MAP, TF_MAG_MAP = 0x20, 0x40
SRC_NAMES = {0: "-", 1: "WiFi", 2: "UART", 3: "?"}
MAG_NAMES = {0: "", 1: "QMC5883L", 2: "HMC5883L", 3: "IST8310", 4: "QMC5883P"}
CAL_NAMES = {0: "", 1: "gyro", 2: "mặt phẳng", 3: "la bàn", 4: "hướng gắn IMU"}


def xor8(data):
    c = 0
    for b in data:
        c ^= b
    return c


def _clamp(v, lo, hi):
    return max(lo, min(hi, int(round(v))))


def build_packet(seq, armed, thr, roll, pitch, yaw, extra=0):
    body = struct.pack(TX_FMT, 0xA5, 0x5A, seq & 0xFFFF,
                       (FLAG_ARMED if armed else 0) | (extra & 0x1E),
                       _clamp(thr, 0, 1000), _clamp(roll, -500, 500),
                       _clamp(pitch, -500, 500), _clamp(yaw, -500, 500))
    return body + bytes([xor8(body)])


def build_test_packet(seq, pct):
    """Gói TEST ĐỘNG CƠ: pct = [M1..M4] theo % (0..TEST_MAX_PCT), không bao giờ kèm ARM."""
    v = [_clamp(p * 10, 0, TEST_MAX_PCT * 10) for p in pct]
    body = struct.pack(TX_FMT, 0xA5, 0x5A, seq & 0xFFFF, FLAG_MOTOR_TEST, v[0], v[1], v[2], v[3])
    return body + bytes([xor8(body)])


def boot_desc(reason, code):
    return BOOT_DESC.get(reason) or (f"khác (mã {code}" + ("; 11 = reset qua USB" if code == 11 else "") + ")")


def parse_ack(data):
    if len(data) != 6 or xor8(data[:5]) != data[5]:
        return None
    m0, m1, seq, status = struct.unpack(RX_FMT, data[:5])
    if (m0, m1) != (0xB5, 0x5B):
        return None
    return seq, status


def parse_telem(data):
    """Giải gói telemetry 26 byte -> dict (đơn vị độ, °/s, g, °C) hoặc None."""
    if len(data) != TELEM_LEN or data[:2] != TELEM_MAGIC or xor8(data[:-1]) != data[-1]:
        return None
    (_, _, seq, flags, info, prog, r, p, y, mh, gp, gq, gr, an, tc) = struct.unpack(TELEM_FMT, data[:-1])
    return {"seq": seq, "imu_ok": bool(flags & TF_IMU_OK), "mag_ok": bool(flags & TF_MAG_OK),
            "mag_cal": bool(flags & TF_MAG_CAL), "level_cal": bool(flags & TF_LEVEL_CAL),
            "hdg_mag": bool(flags & TF_HDG_MAG), "mag_type": info & 0x0F,
            "imu_map": bool(flags & TF_IMU_MAP), "mag_map": bool(flags & TF_MAG_MAP),
            "cal_state": (info >> 4) & 0x07, "cal_failed": bool(info & 0x80), "cal_progress": prog,
            "roll": r / 100.0, "pitch": p / 100.0, "yaw": y / 100.0,
            "mag_hdg": None if mh == 0xFFFF else mh / 100.0,
            "p": gp / 10.0, "q": gq / 10.0, "r": gr / 10.0, "acc": an / 1000.0, "temp": tc / 100.0}


def mix_preview(armed, thr, roll, pitch, yaw):
    """Giống mixAndWrite() trong firmware: trả về độ rộng xung (µs) cho M1..M4."""
    if not armed:
        return [ESC_MIN_US] * 4
    if thr < THR_MIX_MIN:
        return [MOTOR_IDLE_US] * 4
    base = MOTOR_IDLE_US + thr * (ESC_MAX_US - MOTOR_IDLE_US) / 1000.0
    r, p, y = roll * MIX_GAIN_RP, pitch * MIX_GAIN_RP, yaw * MIX_GAIN_YAW
    m = [base + r + p - y,   # M1 Trên-Trái  CW
         base + r - p + y,   # M2 Dưới-Trái  CCW
         base - r - p - y,   # M3 Dưới-Phải  CW
         base - r + p + y]   # M4 Trên-Phải  CCW
    return [min(max(v, MOTOR_IDLE_US), ESC_MAX_US) for v in m]


def approach(cur, target, dt):
    """Đưa giá trị tiến dần tới target (mượt, không giật)."""
    step = (STICK_RISE if target != 0 else STICK_FALL) * dt
    if abs(target - cur) <= step:
        return float(target)
    return cur + step if target > cur else cur - step


# =============================== KÊNH TRUYỀN ===============================
class LinkLost(Exception):
    """Kênh hỏng hẳn (rút cáp, cổng COM biến mất) -> phải đóng."""


def route_local_ip(ip, port=DEFAULT_PORT):
    """IP của card mạng mà máy tính sẽ dùng để đi tới 'ip' (None nếu không có đường)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((ip, port))                # UDP connect: chỉ tra bảng định tuyến, không gửi gì
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


def same_subnet(a, b):
    return bool(a and b) and a.split(".")[:3] == b.split(".")[:3]


class UdpTransport:
    kind = "WiFi"

    def __init__(self, ip, port):
        self.addr = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            # connect() thay cho bind("") : gắn socket vào đúng card mạng đi tới drone và chỉ nhận
            # gói từ drone -> không mở cổng "nghe" trên mọi mạng, tránh bị Windows Firewall chặn ACK.
            self.sock.connect(self.addr)
        except OSError as e:
            self.sock.close()
            raise LinkLost(f"Không có đường mạng tới {ip} ({e.strerror or e}) — "
                           f"máy tính chưa vào WiFi DRONE_S3?") from None
        self.sock.setblocking(False)
        self.local_ip = self.sock.getsockname()[0]

    @property
    def label(self):
        return f"{self.addr[0]}:{self.addr[1]}"

    def write(self, data):
        self.sock.send(data)                 # OSError (vd. mất mạng) -> chỉ báo lỗi

    def read(self):
        frames = []
        for _ in range(64):
            try:
                data = self.sock.recv(64)
            except BlockingIOError:
                break
            except OSError:      # Windows: ICMP port unreachable -> ConnectionResetError
                continue
            frames.append(data)
        return frames, []

    def close(self):
        self.sock.close()


class SerialTransport:
    """UART: dòng byte liên tục. Tách khung ACK (bắt đầu 0xB5 0x5B); phần còn lại là log ASCII."""
    kind = "UART"

    def __init__(self, device, baud):
        if serial is None:
            raise LinkLost("Chưa cài pyserial: pip install pyserial")
        s = serial.Serial()
        s.port, s.baudrate = device, baud
        s.timeout, s.write_timeout = 0, 0.05
        # Giữ DTR/RTS = 0 để không reset ESP32 (mạch auto-reset của USB-TTL / USB-CDC của S3)
        s.dtr, s.rts = False, False
        try:
            s.open()
        except (serial.SerialException, OSError) as e:
            raise LinkLost(f"Không mở được {device}: {e}") from None
        s.reset_input_buffer()
        self.ser, self.device, self.baud = s, device, baud
        self.rx = bytearray()
        self.txt = bytearray()

    @property
    def label(self):
        return f"{self.device} @ {self.baud}"

    def write(self, data):
        try:
            self.ser.write(data)
        except serial.SerialTimeoutException:
            pass                               # bộ đệm đầy: bỏ gói này, gói sau gửi tiếp
        except (serial.SerialException, OSError) as e:
            raise LinkLost(f"UART lỗi khi gửi: {e}") from None

    def read(self):
        try:
            n = self.ser.in_waiting
            if n:
                self.rx += self.ser.read(n)
        except (serial.SerialException, OSError) as e:
            raise LinkLost(f"UART mất kết nối: {e}") from None

        frames = []
        while self.rx:
            hits = [(self.rx.find(m), m) for m in FRAME_LEN]
            hits = [(i, m) for i, m in hits if i >= 0]
            if not hits:                                 # không có khung: tất cả là log
                keep = 1 if self.rx[-1] in (0xB5, 0xB6) else 0
                cut = len(self.rx) - keep
                self.txt += self.rx[:cut]
                del self.rx[:cut]
                break
            i, magic = min(hits)
            self.txt += self.rx[:i]
            del self.rx[:i]
            n = FRAME_LEN[magic]
            if len(self.rx) < n:
                break
            if xor8(self.rx[:n - 1]) == self.rx[n - 1]:
                frames.append(bytes(self.rx[:n]))
                del self.rx[:n]
            else:
                del self.rx[:1]                          # đầu khung giả -> bỏ 1 byte, tìm tiếp

        lines = []
        while b"\n" in self.txt:
            line, _, rest = self.txt.partition(b"\n")
            self.txt = bytearray(rest)
            s = line.decode("utf-8", "ignore").strip("\r").strip()
            if s:
                lines.append(s)
        if len(self.txt) > 400:                          # log không có xuống dòng
            lines.append(self.txt.decode("utf-8", "ignore"))
            self.txt.clear()
        return frames, lines

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


class Link:
    """Một kết nối tới drone (WiFi hoặc UART): gửi lệnh, nhận ACK, đo RTT, gom log."""

    def __init__(self):
        self.t = None
        self.log = deque(maxlen=60)
        self.error = ""
        self._reset()

    def _reset(self):
        self.seq = 0
        self.pending = {}
        self.last_ack = 0.0
        self.rtt_ms = None
        self.status = 0
        self.tx_count = 0
        self.ack_count = 0
        self.busy_count = 0
        self.telem = None
        self.telem_t = 0.0
        self.telem_count = 0
        self.boot = None              # (lý do, mã, giây từ lúc khởi động, thời điểm nhận) từ log "BOOT:"
        self._boot_up = 0
        self.esc_us, self.esc_t = None, 0.0   # độ rộng xung ESP đang xuất (đọc từ log UART)

    @property
    def is_open(self):
        return self.t is not None

    @property
    def kind(self):
        return self.t.kind if self.t else ""

    @property
    def label(self):
        return self.t.label if self.t else ""

    def open(self, transport):
        self.close()
        self.t = transport
        self.error = ""
        self._reset()
        self.log.clear()

    def close(self, send_disarm=True):
        if not self.t:
            return
        if send_disarm:
            for _ in range(3):
                try:
                    self.t.write(build_packet(self.seq + 1, False, 0, 0, 0, 0))
                except (OSError, LinkLost):
                    break
                self.seq += 1
                time.sleep(0.01)
        self.t.close()
        self.t = None
        self.last_ack = 0.0

    def _lost(self, msg):
        self.error = msg
        if self.t:
            self.t.close()
        self.t = None
        self.last_ack = 0.0
        return msg

    def send(self, armed, thr, roll, pitch, yaw, extra=0):
        """Trả về chuỗi lỗi nếu kênh vừa bị mất, ngược lại None."""
        if not self.t:
            return None
        self.seq = (self.seq + 1) & 0xFFFF
        return self._write(build_packet(self.seq, armed, thr, roll, pitch, yaw, extra))

    def send_test(self, pct):
        """Gói test động cơ (M1..M4 theo %). Trả về chuỗi lỗi nếu kênh vừa bị mất."""
        if not self.t:
            return None
        self.seq = (self.seq + 1) & 0xFFFF
        return self._write(build_test_packet(self.seq, pct))

    def _write(self, pkt):
        try:
            self.t.write(pkt)
            self.error = ""
            self.tx_count += 1
        except LinkLost as e:
            return self._lost(str(e))
        except OSError as e:
            self.error = e.strerror or str(e)
        self.pending[self.seq] = time.monotonic()
        if len(self.pending) > 200:
            for k in list(self.pending)[:100]:
                del self.pending[k]
        return None

    def poll(self):
        if not self.t:
            return None
        try:
            frames, lines = self.t.read()
        except LinkLost as e:
            return self._lost(str(e))
        now = time.monotonic()
        for ln in lines:
            self.log.append(ln)
            m = BOOT_RE.search(ln)
            if m:
                up = int(m.group(3))
                if self.boot is None or up < self._boot_up:     # lần khởi động mới (đồng hồ ESP chạy lại)
                    self.boot = (m.group(1), int(m.group(2)), up, now)
                self._boot_up = up
                continue
            m = ESC_LOG_RE.search(ln)
            if m:
                self.esc_us, self.esc_t = [int(v) for v in m.groups()], now
        for data in frames:
            if data[:2] == TELEM_MAGIC:
                tm = parse_telem(data)
                if tm is not None:
                    self.telem, self.telem_t = tm, time.monotonic()
                    self.telem_count += 1
                continue
            ack = parse_ack(data)
            if ack is None:
                continue
            seq, status = ack
            now = time.monotonic()
            t0 = self.pending.pop(seq, None)
            if t0 is not None:
                rtt = (now - t0) * 1000.0
                self.rtt_ms = rtt if self.rtt_ms is None else 0.8 * self.rtt_ms + 0.2 * rtt
            self.status = status
            self.last_ack = now
            self.ack_count += 1
            if status & ST_BUSY:
                self.busy_count += 1
        return None

    @property
    def connected(self):
        return self.is_open and time.monotonic() - self.last_ack < LINK_TIMEOUT

    @property
    def imu(self):
        """Telemetry còn mới (< 0.5 s) và IMU hoạt động -> dict, ngược lại None."""
        if self.telem and self.is_open and time.monotonic() - self.telem_t < LINK_TIMEOUT:
            return self.telem
        return None

    @property
    def esc_live(self):
        """Xung ESC mà ESP báo trong log (chỉ có qua UART), None nếu cũ hơn 1 s."""
        if self.esc_us and self.is_open and time.monotonic() - self.esc_t < 1.0:
            return self.esc_us
        return None

    @property
    def busy(self):
        return bool(self.status & ST_BUSY)

    @property
    def drone_src(self):
        return SRC_NAMES[(self.status >> 2) & 0x03]


def scan_ports(extra=None):
    """Danh sách (device, mô tả) các cổng COM; thêm 'extra' nếu người dùng gõ tay."""
    ports = []
    if list_ports is not None:
        for p in sorted(list_ports.comports(), key=lambda p: p.device):
            desc = p.description if p.description and p.description != "n/a" else ""
            ports.append((p.device, desc))
    if extra and extra not in [d for d, _ in ports]:
        ports.insert(0, (extra, "nhập từ --serial"))
    return ports


# =============================== BÀN PHÍM ===============================
# Bộ gõ tiếng Việt kiểu Telex (Unikey/EVKey/bộ gõ Windows) "nuốt" phím: gõ d d -> đ, a a -> â,
# w -> ư, s/r = dấu... nên app không thấy lần bấm D/A/W/S/R thứ hai -> phím bị khựng, R có thể
# không DISARM được. Trên Windows app đọc PHÍM VẬT LÝ bằng hook bàn phím mức thấp, cài SAU bộ gõ
# nên được gọi TRƯỚC bộ gõ; bỏ qua phím do phần mềm khác bơm vào (cờ INJECTED).
class PhysicalKeys:
    HOLD = {0x57: "w", 0x41: "a", 0x53: "s", 0x44: "d",
            0x25: "left", 0x26: "up", 0x27: "right", 0x28: "down"}     # phím giữ
    EDGE = {0x52: "r", 0x48: "h", 0x56: "v", 0x4B: "k", 0x54: "t", 0x4C: "l",
            0x31: "1", 0x32: "2", 0x33: "3", 0x34: "4"}                # phím bấm 1 lần (VNI không nuốt số)

    def __init__(self):
        self.down = set()
        self.events = deque()
        self.lock = threading.Lock()

    def on_key(self, vk, is_down, injected, focused):
        if injected:
            return
        name = self.HOLD.get(vk) or self.EDGE.get(vk)
        if not name:
            return
        with self.lock:
            if is_down:
                if not focused:
                    return
                if vk in self.EDGE and name not in self.down:   # bỏ qua lặp phím khi giữ
                    self.events.append(name)
                self.down.add(name)
            else:
                self.down.discard(name)

    def held(self):
        with self.lock:
            return set(self.down)

    def pop_events(self):
        with self.lock:
            ev = list(self.events)
            self.events.clear()
            return ev

    def clear(self):
        with self.lock:
            self.down.clear()


class WinKeyHook(PhysicalKeys):
    """Hook WH_KEYBOARD_LL chạy trên luồng riêng có vòng nhận message."""
    WM_REINSTALL = 0x8001

    def __init__(self):
        super().__init__()
        self.hwnd = None
        self.ok = False
        self._tid = None
        self._ready = threading.Event()
        threading.Thread(target=self._run, name="keyhook", daemon=True).start()
        self._ready.wait(1.0)

    def reinstall(self):
        """Cài lại hook để đứng trước bộ gõ (gọi khi cửa sổ app được focus)."""
        if self._tid:
            import ctypes
            ctypes.windll.user32.PostThreadMessageW(self._tid, self.WM_REINSTALL, 0, 0)

    def _run(self):
        try:
            import ctypes
            from ctypes import wintypes
            user32 = ctypes.WinDLL("user32", use_last_error=True)
            kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)

            class KBDLLHOOKSTRUCT(ctypes.Structure):
                _fields_ = [("vkCode", wintypes.DWORD), ("scanCode", wintypes.DWORD),
                            ("flags", wintypes.DWORD), ("time", wintypes.DWORD),
                            ("dwExtraInfo", ctypes.c_size_t)]

            HOOKPROC = ctypes.WINFUNCTYPE(wintypes.LPARAM, ctypes.c_int, wintypes.WPARAM, wintypes.LPARAM)
            user32.SetWindowsHookExW.argtypes = (ctypes.c_int, HOOKPROC, wintypes.HINSTANCE, wintypes.DWORD)
            user32.SetWindowsHookExW.restype = wintypes.HHOOK
            user32.CallNextHookEx.argtypes = (wintypes.HHOOK, ctypes.c_int, wintypes.WPARAM, wintypes.LPARAM)
            user32.CallNextHookEx.restype = wintypes.LPARAM
            user32.UnhookWindowsHookEx.argtypes = (wintypes.HHOOK,)
            user32.GetForegroundWindow.restype = wintypes.HWND
            user32.GetMessageW.argtypes = (ctypes.POINTER(wintypes.MSG), wintypes.HWND, wintypes.UINT, wintypes.UINT)
            user32.GetMessageW.restype = wintypes.BOOL
            kernel32.GetModuleHandleW.argtypes = (wintypes.LPCWSTR,)
            kernel32.GetModuleHandleW.restype = wintypes.HMODULE

            def proc(n, wp, lp):
                try:
                    if n == 0:
                        kb = ctypes.cast(lp, ctypes.POINTER(KBDLLHOOKSTRUCT)).contents
                        fg = user32.GetForegroundWindow()
                        self.on_key(kb.vkCode, wp in (0x100, 0x104), bool(kb.flags & 0x10),
                                    self.hwnd is not None and fg == self.hwnd)
                except Exception:
                    pass
                return user32.CallNextHookEx(None, n, wp, lp)   # luôn chuyển tiếp: không chặn phím

            self._proc = HOOKPROC(proc)                          # giữ tham chiếu, tránh bị thu hồi
            hmod = kernel32.GetModuleHandleW(None)
            self._tid = kernel32.GetCurrentThreadId()
            hook = user32.SetWindowsHookExW(13, self._proc, hmod, 0)   # 13 = WH_KEYBOARD_LL
            self.ok = bool(hook)
        except Exception:
            self.ok = False
        finally:
            self._ready.set()
        if not self.ok:
            return
        msg = wintypes.MSG()
        while user32.GetMessageW(ctypes.byref(msg), None, 0, 0) > 0:
            if msg.message == self.WM_REINSTALL:
                user32.UnhookWindowsHookEx(hook)
                hook = user32.SetWindowsHookExW(13, self._proc, hmod, 0)
            else:
                user32.TranslateMessage(ctypes.byref(msg))
                user32.DispatchMessageW(ctypes.byref(msg))


def start_key_hook():
    if sys.platform != "win32":
        return None
    try:
        hk = WinKeyHook()
        return hk if hk.ok else None
    except Exception:
        return None


# =============================== GIAO DIỆN ===============================
# Mọi thứ được vẽ theo toạ độ "logic" 1200 x 720 rồi nhân hệ số phóng to khi vẽ,
# nên chữ và hình luôn nét ở mọi kích thước cửa sổ (không phải phóng ảnh).
# Bố cục: [Tư thế IMU] [Mô hình drone ở giữa] [Lệnh điều khiển]
W, H = 1200, 720
CARD_Y, CARD_H = 112, 600          # 3 cột kéo hết chiều cao (đã bỏ hàng phím, log, zoom)
LEFT_X, LEFT_W = 8, 292
MID_X, MID_W = 308, 584
RIGHT_X, RIGHT_W = 900, 292

# Giao diện tối, cùng tông xanh đêm với khung nhìn 3D
BG, PANEL, PANEL2, FRAME = (11, 15, 25), (18, 25, 40), (30, 41, 64), (40, 54, 82)
LETTERBOX, SHADOW = (5, 7, 12), (10, 13, 20)
FG, DIM = (226, 233, 244), (132, 148, 176)
ACCENT, OK, WARN, BAD = (64, 156, 255), (40, 190, 105), (242, 160, 32), (230, 72, 72)
CW_COL, CCW_COL = (255, 138, 60), (56, 200, 230)
WHITE, SUNK = (255, 255, 255), (12, 17, 29)
HEADER, HEADER_DIM = (14, 20, 34), (124, 142, 174)
APP_TOP, APP_BOTTOM = (15, 22, 38), (6, 9, 16)            # nền app: gradient dọc
HEADER_GRAD = ((24, 78, 178), (13, 19, 34))                  # thanh tiêu đề: xanh dương -> xanh đêm
BAR_BG = (14, 20, 33)                                        # thanh chọn kênh
DISABLED_BG, DISABLED_FG = (16, 22, 35), (66, 80, 106)
MUTED_CHIP, PROGRESS = (60, 74, 102), (34, 84, 158)
OK_ZONE = (20, 56, 40)

ZOOM_STEPS = [0.5, 0.67, 0.75, 0.8, 0.9, 1.0, 1.1, 1.25, 1.5, 1.75, 2.0, 2.5, 3.0]

# Mô hình khi chưa có IMU (mô phỏng theo lệnh)
MODEL_TILT_DEG = 35            # (mô phỏng) lệnh ±500 -> nghiêng ±35° trên mô hình
MODEL_YAW_DPS = 150            # (mô phỏng) lệnh yaw ±500 -> xoay ±150°/s trên mô hình

# Ngưỡng đánh giá cân bằng
BAL_OK_DEG, BAL_WARN_DEG = 2.0, 5.0      # nghiêng tổng: < 2° cân bằng, < 5° lệch nhẹ
HDG_OK_DEG, HDG_WARN_DEG = 3.0, 10.0     # lệch hướng so với hướng gốc
BUBBLE_RANGE_DEG = 10.0                  # mép thước thủy = 10°
LEAN_NAMES = ["trước", "trước-phải", "phải", "sau-phải", "sau", "sau-trái", "trái", "trước-trái"]

CAPS = [("↑", "Tiến", "up"), ("↓", "Lùi", "down"),
        ("←", "Nghiêng T", "left"), ("→", "Nghiêng P", "right"),
        ("W", "Lên cao", "w"), ("S", "Hạ thấp", "s"),
        ("A", "Xoay trái", "a"), ("D", "Xoay phải", "d"),
        ("R", "Arm/Disarm", "r"), ("Space", "Dừng gấp", "space")]

FONT_SPECS = {"s": (14, False, False), "m": (18, False, False), "mb": (18, True, False),
              "l": (22, False, False), "lb": (22, True, False), "xxl": (40, True, False),
              "b": (24, True, False), "xl": (30, True, False), "mono": (13, False, True)}
FONT_NAMES = "segoeui,arial,dejavusans,notosans,liberationsans"
MONO_NAMES = "consolas,dejavusansmono,liberationmono,couriernew,monospace"


def windows_dpi_scale():
    """Báo cho Windows là app tự lo DPI (tránh mờ ở 125 %/150 %) và trả về hệ số DPI."""
    if sys.platform != "win32":
        return 1.0
    try:
        import ctypes
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(2)
        except Exception:
            ctypes.windll.user32.SetProcessDPIAware()
        return ctypes.windll.user32.GetDpiForSystem() / 96.0
    except Exception:
        return 1.0


class Gfx:
    """Vẽ theo toạ độ logic; tự nhân hệ số phóng to + dời gốc (letterbox)."""

    def __init__(self):
        self.surf = None
        self.s, self.ox, self.oy = 1.0, 0.0, 0.0
        self.dx, self.dy = 0.0, 0.0          # dời gốc logic (phần thân)
        self._fonts = {}

    def begin(self, surf):
        self.surf = surf
        ww, wh = surf.get_size()
        self.s = max(0.2, min(ww / W, wh / H))
        self.ox, self.oy = (ww - W * self.s) / 2, (wh - H * self.s) / 2
        self.dx = self.dy = 0.0

    def to_logical(self, pos):
        return ((pos[0] - self.ox) / self.s, (pos[1] - self.oy) / self.s)

    # ---- chuyển toạ độ ----
    def P(self, p):
        return (int(round(self.ox + (p[0] + self.dx) * self.s)),
                int(round(self.oy + (p[1] + self.dy) * self.s)))

    def L(self, v):
        return max(1, int(round(v * self.s)))

    def R(self, r):
        r = pygame.Rect(r)
        x1, y1 = self.P((r.x, r.y))
        x2, y2 = self.P((r.right, r.bottom))
        return pygame.Rect(x1, y1, x2 - x1, y2 - y1)

    def logical_rect(self, r):
        r = pygame.Rect(r)
        return pygame.Rect(r.x + self.dx, r.y + self.dy, r.w, r.h)

    # ---- hình cơ bản ----
    def fill(self, col, r=None):
        self.surf.fill(col, self.R(r) if r else None)

    def rect(self, col, r, width=0, radius=0):
        pygame.draw.rect(self.surf, col, self.R(r), self.L(width) if width else 0,
                         border_radius=self.L(radius) if radius else 0)

    def line(self, col, a, b, w=1):
        pygame.draw.line(self.surf, col, self.P(a), self.P(b), self.L(w))

    def circle(self, col, c, r, w=0):
        pygame.draw.circle(self.surf, col, self.P(c), self.L(r), self.L(w) if w else 0)

    def disc(self, col, c, r):
        x, y = self.P(c)
        rr = self.L(r)
        gfxdraw.filled_circle(self.surf, x, y, rr, col)
        gfxdraw.aacircle(self.surf, x, y, rr, col)

    def poly(self, col, pts):
        if len(pts) < 3:
            return
        sp = [self.P(p) for p in pts]
        gfxdraw.filled_polygon(self.surf, sp, col)
        gfxdraw.aapolygon(self.surf, sp, col)

    def outline(self, col, pts, w=1):
        if len(pts) >= 2:
            pygame.draw.lines(self.surf, col, True, [self.P(p) for p in pts], self.L(w))

    def thick_line(self, col, a, b, w):
        """Đoạn thẳng dày có khử răng cưa (vẽ bằng đa giác)."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / n * w / 2, dx / n * w / 2
        self.poly(col, [(a[0] + nx, a[1] + ny), (b[0] + nx, b[1] + ny),
                        (b[0] - nx, b[1] - ny), (a[0] - nx, a[1] - ny)])

    # ---- chữ ----
    def font(self, key):
        base, bold, mono = FONT_SPECS[key]
        size = max(6, int(round(base * self.s)))
        f = self._fonts.get((key, size))
        if f is None:
            f = pygame.font.SysFont(MONO_NAMES if mono else FONT_NAMES, size, bold=bold)
            self._fonts[(key, size)] = f
        return f

    def text_w(self, key, s):
        return self.font(key).size(s)[0] / self.s

    def text(self, key, s, pos, color=FG, center=False):
        img = self.font(key).render(s, True, color)
        r = img.get_rect()
        if center:
            r.center = self.P(pos)
        else:
            r.topleft = self.P(pos)
        self.surf.blit(img, r)


def elide(g, key, s, maxw):
    """Cắt chuỗi cho vừa maxw (pixel logic), thêm '…'."""
    if g.text_w(key, s) <= maxw:
        return s
    lo, hi = 0, len(s)
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if g.text_w(key, s[:mid] + "…") <= maxw:
            lo = mid
        else:
            hi = mid - 1
    return s[:lo] + "…"


def button(g, key, rect, label, hits, action, active=False, enabled=True, color=None):
    rect = pygame.Rect(rect)
    if not enabled:
        bg, fg = DISABLED_BG, DISABLED_FG
    elif active:
        bg, fg = (color or ACCENT), WHITE
    else:
        bg, fg = PANEL2, FG
    g.rect(bg, rect, radius=7)
    g.rect(FRAME if not active else bg, rect, 1, radius=7)
    g.text(key, elide(g, key, label, rect.w - 10), rect.center, fg, center=True)
    if enabled and action is not None:
        hits.append((g.logical_rect(rect), action))


# --------------------------- mô hình drone 3D ---------------------------
def _band(cx, cy, r_in, r_out, t0, t1, n=40):
    """Dải cung trên mặt phẳng màn hình; góc t tính theo chiều kim đồng hồ từ hướng lên."""
    ts = [t0 + (t1 - t0) * i / n for i in range(n + 1)]
    outer = [(cx + r_out * math.sin(t), cy - r_out * math.cos(t)) for t in ts]
    inner = [(cx + r_in * math.sin(t), cy - r_in * math.cos(t)) for t in reversed(ts)]
    return outer + inner


def wrap_text(g, key, s, maxw, max_lines=3):
    """Ngắt dòng theo độ rộng (pixel logic)."""
    lines, cur = [], ""
    for w in s.split(" "):
        t = (cur + " " + w).strip()
        if g.text_w(key, t) <= maxw:
            cur = t
        else:
            if cur:
                lines.append(cur)
            cur = w
    if cur:
        lines.append(cur)
    if len(lines) > max_lines:
        lines = lines[:max_lines]
        lines[-1] = elide(g, key, lines[-1] + " …", maxw)
    return lines


def chip(g, key, text_s, right_x, y, col, h=24):
    """Nhãn màu căn phải tại right_x."""
    w = g.text_w(key, text_s) + 16
    r = pygame.Rect(0, y, int(w), h)
    r.right = right_x
    g.rect(col, r, radius=h // 2)
    g.text(key, text_s, r.center, WHITE, center=True)


_APP_BG_CACHE = {}


def draw_app_bg(g):
    """Nền app (gradient dọc + quầng sáng mờ), thanh tiêu đề gradient, thanh chọn kênh. Có cache theo cỡ cửa sổ."""
    sw, sh = g.surf.get_size()
    key = (sw, sh, round(g.s, 4))
    bg = _APP_BG_CACHE.get(key)
    if bg is None:
        _APP_BG_CACHE.clear()
        bg = pygame.Surface((sw, sh)).convert()
        bg.fill(LETTERBOX)
        r = g.R((0, 0, W, H))
        col = pygame.Surface((1, max(1, r.h)))
        for y in range(r.h):
            t = y / max(1, r.h - 1)
            col.set_at((0, y), tuple(int(APP_TOP[i] + (APP_BOTTOM[i] - APP_TOP[i]) * t) for i in range(3)))
        bg.blit(pygame.transform.scale(col, r.size), r.topleft)
        glow = pygame.Surface((32, 32), pygame.SRCALPHA)           # quầng sáng xanh rất nhẹ sau khung 3D
        for yy in range(32):
            for xx in range(32):
                d = math.hypot((xx - 15.5) / 15.5, (yy - 15.5) / 15.5)
                glow.set_at((xx, yy), (40, 110, 220, int(38 * max(0.0, 1 - d) ** 2)))
        gr = g.R((MID_X - 200, CARD_Y - 60, MID_W + 400, CARD_H + 120))
        bg.blit(pygame.transform.smoothscale(glow, gr.size), gr.topleft)
        hr = g.R((0, 0, W, 52))                                    # thanh tiêu đề gradient ngang
        hcol = pygame.Surface((max(1, hr.w), 1))
        a, b = HEADER_GRAD
        for x in range(hr.w):
            t = min(1.0, x / max(1, hr.w * 0.62)) ** 0.8
            hcol.set_at((x, 0), tuple(int(a[i] + (b[i] - a[i]) * t) for i in range(3)))
        bg.blit(pygame.transform.scale(hcol, hr.size), hr.topleft)
        line = pygame.Surface((max(1, hr.w), 1))                   # vạch sáng dưới thanh tiêu đề
        for x in range(hr.w):
            t = x / max(1, hr.w - 1)
            k = max(0.0, 1 - abs(t - 0.25) / 0.75)
            line.set_at((x, 0), tuple(int(BG[i] + (ACCENT[i] - BG[i]) * k) for i in range(3)))
        bg.blit(pygame.transform.scale(line, (hr.w, max(1, int(2 * g.s)))), (hr.x, hr.bottom - max(1, int(2 * g.s))))
        cb = g.R((0, 52, W, 52))
        bg.fill(BAR_BG, cb)
        bg.fill(FRAME, (cb.x, cb.bottom - 1, cb.w, 1))
        _APP_BG_CACHE[key] = bg
    g.surf.blit(bg, (0, 0))


def card(g, x, w, title):
    g.rect(PANEL, (x, CARD_Y, w, CARD_H), radius=12)
    g.rect(FRAME, (x, CARD_Y, w, CARD_H), 1, radius=12)
    if title:
        g.rect(ACCENT, (x + 14, CARD_Y + 13, 4, 18), radius=2)
        g.text("mb", title, (x + 24, CARD_Y + 10), FG)


def balance_of(roll, pitch):
    """-> (độ nghiêng tổng, phía bị chúc xuống, màu, nhãn)."""
    tilt = math.hypot(roll, pitch)
    side = ""
    if tilt >= 0.1:
        ang = math.degrees(math.atan2(roll, -pitch)) % 360      # 0 = chúc mũi, 90 = nghiêng phải
        side = LEAN_NAMES[int((ang + 22.5) // 45) % 8]
    if tilt < BAL_OK_DEG:
        return tilt, side, OK, "CÂN BẰNG"
    if tilt < BAL_WARN_DEG:
        return tilt, side, WARN, "LỆCH NHẸ"
    return tilt, side, BAD, "LỆCH NHIỀU"


def ang_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def dev_color(d, ok, warn):
    d = abs(d)
    return OK if d < ok else WARN if d < warn else BAD


# --------------------------- khung nhìn 3D (kiểu Betaflight/INAV) ---------------------------
VIEW_BG = (18, 22, 32)
SKY_TOP, SKY_HZ = (8, 12, 24), (40, 58, 92)                # trời: xanh đêm -> sáng dần về chân trời
FLOOR_HZ, FLOOR_NEAR = (30, 40, 60), (11, 14, 22)          # sàn: sáng ở xa (sương) -> tối ở gần
HZ_GLOW = (110, 160, 220)                                  # vệt sáng chân trời
GRID_NEAR, GRID_AXIS = (68, 86, 118), (58, 140, 196)       # lưới gần + 2 trục chính
GRID_FADE_NEAR, GRID_FADE_FAR = 450.0, 1750.0              # lưới mờ dần trong khoảng này
SPOT_COL = (60, 150, 215)                                  # vệt sáng chiếu dưới drone
V_TXT, V_DIM = (228, 232, 240), (150, 158, 174)
SHADOW_ALPHA = 120                                         # độ đậm bóng đổ (0-255)
MOTOR_COL, FRAME_COL, BATT_COL = (0, 128, 152), (92, 96, 108), (50, 54, 64)
PROP_FRONT, PROP_REAR = (226, 56, 56), (60, 186, 88)      # cánh trước (M1, M4) đỏ, cánh sau xanh lá
GAUGE_ORANGE, SKY, GROUND = (255, 150, 30), (64, 146, 222), (138, 92, 52)
VIEW_C = (MID_X + MID_W // 2, CARD_Y + 280)                # tâm hình chiếu (pixel logic)
CAM_F = 760                                                # tiêu cự
CAM_DEFAULT = (-32.0, 15.0, 760.0)                         # phương vị (sau-trái), góc ngẩng (độ), khoảng cách
GROUND_Z = -70                                             # mặt sàn lưới nằm dưới drone
MOTOR_A = 110                                              # động cơ ở (±110, ±110)
PROP_LEN = 64
GAUGE_R = 60
GAUGE_Y = CARD_Y + CARD_H - 78


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit(a):
    n = math.sqrt(_dot(a, a)) or 1.0
    return (a[0] / n, a[1] / n, a[2] / n)


LIGHT = _unit((-0.35, -0.45, 0.82))


def _orient(faces):
    """Đảo thứ tự đỉnh để pháp tuyến mọi mặt quay ra ngoài khối."""
    pts = [p for f in faces for p in f]
    ctr = tuple(sum(p[i] for p in pts) / len(pts) for i in range(3))
    out = []
    for f in faces:
        n = _cross(_sub(f[1], f[0]), _sub(f[2], f[0]))
        fc = tuple(sum(p[i] for p in f) / len(f) for i in range(3))
        out.append(f if _dot(n, _sub(fc, ctr)) >= 0 else f[::-1])
    return out


def _box(cx, cy, z0, w, l, h, yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(cx + x * c - y * s, cy + x * s + y * c)
           for x, y in ((-w / 2, -l / 2), (w / 2, -l / 2), (w / 2, l / 2), (-w / 2, l / 2))]
    b = [(x, y, z0) for x, y in pts]
    t = [(x, y, z0 + h) for x, y in pts]
    return _orient([t, b[::-1], [b[0], b[1], t[1], t[0]], [b[1], b[2], t[2], t[1]],
                    [b[2], b[3], t[3], t[2]], [b[3], b[0], t[0], t[3]]])


def _cyl(cx, cy, z0, z1, r, n=14):
    ring = [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    b = [(x, y, z0) for x, y in ring]
    t = [(x, y, z1) for x, y in ring]
    faces = [t, b[::-1]] + [[b[i], b[(i + 1) % n], t[(i + 1) % n], t[i]] for i in range(n)]
    return _orient(faces)


def _motor_xy():
    return [(sx * MOTOR_A, -sy * MOTOR_A) for _, _, _, (sx, sy) in MOTORS]   # y dương = phía trước


def _build_mesh():
    """Các mặt tĩnh của quad: (đỉnh, màu, loại bỏ mặt sau)."""
    mesh = []
    for f in _box(0, 0, 0, 92, 132, 6):                                   # tấm khung dưới
        mesh.append((f, FRAME_COL, True))
    for mx, my in _motor_xy():                                            # tay đòn
        for f in _box(mx / 2, my / 2, 1, math.hypot(mx, my), 18, 6, math.atan2(my, mx)):
            mesh.append((f, FRAME_COL, True))
        for f in _cyl(mx, my, 6, 28, 17):                                 # motor
            mesh.append((f, MOTOR_COL, True))
        for f in _cyl(mx, my, 28, 33, 6, 8):                              # trục cánh
            mesh.append((f, (180, 186, 196), True))
    for f in _box(0, -4, 6, 48, 96, 20):                                  # pin / FC
        mesh.append((f, BATT_COL, True))
    mesh.append(([(-9, 30, 26.5), (9, 30, 26.5), (0, 48, 26.5)], ACCENT, False))   # mũi tên phía trước
    return mesh


QUAD_MESH = _build_mesh()


def _prop_faces(mx, my, ang, col, spinning):
    faces = []
    if spinning:                                                          # đĩa mờ khi quay nhanh
        disk = [(mx + PROP_LEN * math.cos(2 * math.pi * i / 24), my + PROP_LEN * math.sin(2 * math.pi * i / 24), 31)
                for i in range(24)]
        faces.append((disk, col + (70,), False))
    for k in (0, math.pi):
        a = ang + k
        d, nrm = (math.cos(a), math.sin(a)), (-math.sin(a), math.cos(a))
        root, tip = 7, PROP_LEN
        faces.append(([(mx + d[0] * root + nrm[0] * 6, my + d[1] * root + nrm[1] * 6, 32),
                       (mx + d[0] * tip + nrm[0] * 4, my + d[1] * tip + nrm[1] * 4, 32),
                       (mx + d[0] * tip - nrm[0] * 3, my + d[1] * tip - nrm[1] * 3, 32),
                       (mx + d[0] * root - nrm[0] * 4, my + d[1] * root - nrm[1] * 4, 32)], col, False))
    return faces


def _camera(cam):
    az, el, dist = math.radians(cam[0]), math.radians(cam[1]), cam[2]
    target = (0.0, 0.0, -5.0)
    eye = (target[0] + dist * math.cos(el) * math.sin(az), target[1] - dist * math.cos(el) * math.cos(az),
           target[2] + dist * math.sin(el))
    fw = _unit(_sub(target, eye))
    rt = _unit(_cross(fw, (0, 0, 1)))
    return eye, fw, rt, _cross(rt, fw)


def _lerp(a, b, t):
    t = max(0.0, min(1.0, t))
    return tuple(int(a[i] + (b[i] - a[i]) * t) for i in range(3))


_BG_CACHE = {}


def draw_view_bg(g, vp, cam):
    """Nền khung 3D: trời gradient, chân trời phát sáng, sàn gradient, tối dần ở góc, bo góc. Có cache."""
    _, fw, _, up = _camera(cam)
    d = _unit((fw[0], fw[1], 0.0))
    den = _dot(d, fw)
    hz = VIEW_C[1] - CAM_F * _dot(d, up) / den if den > 1e-3 else vp.y - 10000
    r = g.R(vp)
    wpx, hpx = r.size
    hz_px = int((hz - vp.y) * g.s)
    key = (wpx, hpx, hz_px, round(g.s, 4), tuple(round(v, 2) for v in cam))
    surf = _BG_CACHE.get(key)
    if surf is None:
        if len(_BG_CACHE) > 12:
            _BG_CACHE.clear()
        col = pygame.Surface((1, hpx))
        glow_w = 26 * g.s
        for y in range(hpx):
            if y < hz_px:
                c = _lerp(SKY_TOP, SKY_HZ, (y / max(1, hz_px)) ** 1.5)
            else:
                c = _lerp(FLOOR_HZ, FLOOR_NEAR, ((y - hz_px) / max(1, hpx - hz_px)) ** 0.7)
            k = 0.55 * math.exp(-((y - hz_px) / glow_w) ** 2)          # vệt sáng chân trời
            col.set_at((0, y), _lerp(c, HZ_GLOW, k))
        surf = pygame.transform.scale(col, (wpx, hpx)).convert()        # bề mặt đục: màu trong suốt trộn đúng
        # vẽ sàn lưới + vệt sáng thẳng vào nền (đổi gốc toạ độ của g sang bề mặt này)
        saved = (g.surf, g.ox, g.oy)
        g.surf, g.ox, g.oy = surf, g.ox - r.x, g.oy - r.y
        try:
            _draw_floor(g, cam)
        finally:
            g.surf, g.ox, g.oy = saved
        vig = pygame.Surface((48, 48), pygame.SRCALPHA)                 # tối dần ở 4 góc
        for yy in range(48):
            for xx in range(48):
                rr = math.hypot((xx - 23.5) / 23.5, (yy - 23.5) / 23.5)
                vig.set_at((xx, yy), (0, 0, 0, int(170 * max(0.0, min(1.0, (rr - 0.6) / 0.85)) ** 1.6)))
        surf.blit(pygame.transform.smoothscale(vig, (wpx, hpx)), (0, 0))
        surf = surf.convert_alpha()
        mask = pygame.Surface((wpx, hpx), pygame.SRCALPHA)               # bo góc
        pygame.draw.rect(mask, (255, 255, 255, 255), mask.get_rect(), border_radius=int(12 * g.s))
        surf.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MIN)
        _BG_CACHE[key] = surf
    g.surf.blit(surf, r.topleft)


def glass(g, rect, rgba=(0, 0, 0, 110), radius=10):
    """Tấm kính mờ (hình chữ nhật bo góc bán trong suốt)."""
    r = g.R(rect)
    s = pygame.Surface(r.size, pygame.SRCALPHA)
    pygame.draw.rect(s, rgba, s.get_rect(), border_radius=int(radius * g.s))
    g.surf.blit(s, r.topleft)


def _draw_floor(g, cam):
    """Vệt sáng dưới drone + sàn lưới mờ dần (chỉ phụ thuộc góc nhìn -> được vẽ sẵn vào nền)."""
    cx, cy = VIEW_C
    eye, fw, rt, up = _camera(cam)

    def to_cam(p):
        v = _sub(p, eye)
        return (_dot(v, rt), _dot(v, up), _dot(v, fw))

    def proj(c):
        k = CAM_F / c[2]
        return (cx + c[0] * k, cy - c[1] * k)

    near = 30.0

    # ---- vệt sáng chiếu xuống sàn dưới drone ----
    for rad, a in ((330, 10), (250, 12), (180, 14), (115, 16), (60, 18)):
        ring = [to_cam((rad * math.cos(2 * math.pi * i / 40), rad * math.sin(2 * math.pi * i / 40), GROUND_Z))
                for i in range(40)]
        if min(c[2] for c in ring) > near:
            g.poly(SPOT_COL + (a,), [proj(c) for c in ring])

    # ---- sàn lưới: chia đoạn, mờ dần theo khoảng cách ----
    ext, step, nseg = 1560, 60, 16
    floor_mid = _lerp(FLOOR_HZ, FLOOR_NEAR, 0.4)
    for i in range(-ext // step, ext // step + 1):
        base = GRID_AXIS if i == 0 else GRID_NEAR
        for a, b in (((i * step, -ext, GROUND_Z), (i * step, ext, GROUND_Z)),
                     ((-ext, i * step, GROUND_Z), (ext, i * step, GROUND_Z))):
            pa, pb = to_cam(a), to_cam(b)
            for k in range(nseg):
                c0 = tuple(pa[j] + (pb[j] - pa[j]) * k / nseg for j in range(3))
                c1 = tuple(pa[j] + (pb[j] - pa[j]) * (k + 1) / nseg for j in range(3))
                if c0[2] < near and c1[2] < near:
                    continue
                if c0[2] < near or c1[2] < near:          # cắt đoạn ở mặt phẳng gần
                    t = (near - c0[2]) / (c1[2] - c0[2])
                    cut = tuple(c0[j] + (c1[j] - c0[j]) * t for j in range(3))
                    c0, c1 = (cut, c1) if c0[2] < near else (c0, cut)
                depth = (c0[2] + c1[2]) / 2
                fade = 1.0 - (depth - GRID_FADE_NEAR) / (GRID_FADE_FAR - GRID_FADE_NEAR)
                if fade <= 0.03:
                    continue
                g.line(_lerp(floor_mid, base, fade ** 1.3), proj(c0), proj(c1), 2 if i == 0 else 1)



def draw_quad3d(g, roll, pitch, yaw, motors, prop_ang, cam, spin_min=0.12, labels=None, before=None):
    """Vẽ quad 3D nghiêng/xoay theo (roll, pitch, yaw) độ, camera quỹ đạo cam = (phương vị, ngẩng, khoảng cách).
    spin_min: mức ga (0..1) từ đó cánh vẽ dạng đĩa quay; labels: nhãn + màu riêng cho từng động cơ;
    before(g): vẽ thêm sau bóng đổ, trước thân drone (vd. quầng sáng dưới động cơ)."""
    cx, cy = VIEW_C
    rol, pit, psi = math.radians(roll), math.radians(pitch), math.radians(yaw)
    ca, sa, cr, sr, cyw, syw = math.cos(pit), math.sin(pit), math.cos(rol), math.sin(rol), math.cos(psi), math.sin(psi)

    def mrot(p):
        x, y, z = p
        y, z = y * ca - z * sa, y * sa + z * ca                 # ngóc đầu: phía trước lên cao
        x, z = x * cr + z * sr, -x * sr + z * cr                 # nghiêng phải: bên phải hạ xuống
        x, y = x * cyw + y * syw, -x * syw + y * cyw             # xoay phải (cùng chiều kim đồng hồ)
        return x, y, z

    eye, fw, rt, up = _camera(cam)

    def to_cam(p):
        v = _sub(p, eye)
        return (_dot(v, rt), _dot(v, up), _dot(v, fw))

    def proj(c):
        k = CAM_F / c[2]
        return (cx + c[0] * k, cy - c[1] * k)

    # ---- các mặt của quad (tĩnh + cánh quay) ----
    faces = list(QUAD_MESH)
    for idx, ((mx, my), us) in enumerate(zip(_motor_xy(), motors)):
        spin = (us - ESC_MIN_US) / (ESC_MAX_US - ESC_MIN_US) > spin_min
        faces += _prop_faces(mx, my, prop_ang[idx], PROP_FRONT if my > 0 else PROP_REAR, spin)

    shadows, draw = [], []
    for verts, col, cull in faces:
        w = [mrot(v) for v in verts]
        n = _unit(_cross(_sub(w[1], w[0]), _sub(w[2], w[0])))
        fc = tuple(sum(p[i] for p in w) / len(w) for i in range(3))
        if len(col) == 3 and abs(n[2]) > 0.3:                    # bóng đổ xuống sàn
            shadows.append([proj(to_cam((p[0], p[1], GROUND_Z))) for p in w])
        facing = _dot(n, _sub(eye, fc))
        if cull and facing <= 0:
            continue
        if facing < 0:
            n = (-n[0], -n[1], -n[2])
        k = 0.36 + 0.64 * max(0.0, _dot(n, LIGHT))
        shade = tuple(min(255, int(c * k)) for c in col[:3]) + tuple(col[3:])
        cam_pts = [to_cam(p) for p in w]
        draw.append((sum(c[2] for c in cam_pts) / len(cam_pts), [proj(c) for c in cam_pts], shade))
    if shadows:
        sw, sh = g.surf.get_size()
        layer = pygame.Surface((sw, sh))
        layer.fill((255, 0, 255))
        layer.set_colorkey((255, 0, 255))
        for s_ in shadows:
            pygame.draw.polygon(layer, (0, 0, 0), [g.P(p) for p in s_])
        layer.set_alpha(SHADOW_ALPHA)
        g.surf.blit(layer, (0, 0))
    if before:
        before(g)
    for _, pts, col in sorted(draw, key=lambda t: -t[0]):
        g.poly(col, pts)

    # ---- nhãn động cơ ----
    placed = []
    custom, labels = labels, []
    for i, ((name, _, spin, _), (mx, my), us) in enumerate(zip(MOTORS, _motor_xy(), motors)):
        c = to_cam(mrot((mx, my, 34)))
        txt, col, key = custom[i] if custom else (f"{name} · {us:.0f}", V_TXT, "s")
        labels.append((c[2], proj(c), txt, col, key))
    for _, p, txt, col, key in sorted(labels, key=lambda t: t[0]):   # nhãn gần camera đặt trước
        w = g.text_w(key, txt) + 6
        x, y = p[0], p[1] - 22
        for _ in range(4):                                         # đẩy lên nếu chồng nhãn khác
            if not any(abs(x - px) < (w + pw) / 2 and abs(y - py) < 16 for px, py, pw in placed):
                break
            y -= 17
        placed.append((x, y, w))
        if key != "s":
            glass(g, (x - w / 2 - 4, y - 13, w + 8, 26), (0, 0, 0, 150), 8)
        g.text(key, txt, (x, y), col, center=True)


def _level_color(lvl):
    """Màu theo mức ga: xanh lá -> cam -> đỏ."""
    if lvl < 0.35:
        return OK
    if lvl < 0.65:
        return WARN
    return BAD


def draw_motor_rings(g, roll, pitch, yaw, levels, cam, part="ring"):
    """Tab test động cơ. part="glow": quầng sáng dưới động cơ đang chạy (vẽ trước thân drone);
    part="ring": cung + mũi tên chiều quay quanh từng động cơ (mờ khi động cơ đứng yên)."""
    cx, cy = VIEW_C
    rol, pit, psi = math.radians(roll), math.radians(pitch), math.radians(yaw)
    ca, sa, cr, sr, cyw, syw = math.cos(pit), math.sin(pit), math.cos(rol), math.sin(rol), math.cos(psi), math.sin(psi)

    def mrot(p):
        x, y, z = p
        y, z = y * ca - z * sa, y * sa + z * ca
        x, z = x * cr + z * sr, -x * sr + z * cr
        x, y = x * cyw + y * syw, -x * syw + y * cyw
        return x, y, z

    eye, fw, rt, up = _camera(cam)

    def P(p):
        v = _sub(mrot(p), eye)
        c = (_dot(v, rt), _dot(v, up), _dot(v, fw))
        k = CAM_F / c[2]
        return (cx + c[0] * k, cy - c[1] * k)

    for (name, _, spin, _), (mx, my), lvl in zip(MOTORS, _motor_xy(), levels):
        on = lvl > 0.005
        col = _level_color(lvl) if on else (88, 102, 130)
        if part == "glow":
            if on:                                                # quầng sáng dưới động cơ
                for rr, a in ((PROP_LEN + 26, 50), (PROP_LEN, 90)):
                    glow = [P((mx + rr * math.cos(2 * math.pi * i / 32), my + rr * math.sin(2 * math.pi * i / 32), 0))
                            for i in range(32)]
                    g.poly(col + (int(a + 90 * lvl),), glow)
            continue
        r = PROP_LEN + 12
        sign = -1 if spin == "CW" else 1                          # CW nhìn từ trên = góc giảm
        a0 = math.pi / 2 + sign * 0.35
        n = 30
        pts = [P((mx + r * math.cos(a0 + sign * 2 * math.pi * 0.78 * i / n),
                  my + r * math.sin(a0 + sign * 2 * math.pi * 0.78 * i / n), 36)) for i in range(n + 1)]
        w = 4 if on else 2
        for i in range(n):
            g.line(col, pts[i], pts[i + 1], w)
        a1 = a0 + sign * 2 * math.pi * 0.78                       # đầu mũi tên tại cuối cung
        tip = P((mx + r * math.cos(a1 + sign * 0.22), my + r * math.sin(a1 + sign * 0.22), 36))
        b1 = P((mx + (r - 11) * math.cos(a1), my + (r - 11) * math.sin(a1), 36))
        b2 = P((mx + (r + 11) * math.cos(a1), my + (r + 11) * math.sin(a1), 36))
        g.poly(col, [tip, b1, b2])


def draw_vslider(g, rect, pct, maxpct, label, label_col, enabled, hits, idx, selected=False):
    """Thanh trượt dọc: tô từ dưới lên theo %, có tay nắm; đăng ký vùng kéo vào hits."""
    rect = pygame.Rect(rect)
    lvl = pct / 100.0
    if selected:
        g.rect(ACCENT, rect.inflate(10, 10), 2, radius=12)
    g.text("mb", label, (rect.centerx, rect.top - 36), label_col if enabled else DISABLED_FG, center=True)
    g.rect(SUNK, rect, radius=9)
    g.rect(FRAME, rect, 1, radius=9)
    for q in (0.25, 0.5, 0.75):                                   # vạch 25/50/75 % của dải cho phép
        y = rect.bottom - rect.h * q
        g.line(FRAME, (rect.x + 4, y), (rect.right - 4, y))
    fh = rect.h * min(1.0, pct / maxpct) if maxpct else 0
    if fh > 1:
        g.rect(_level_color(lvl) if enabled else DISABLED_FG,
               (rect.x + 3, rect.bottom - fh, rect.w - 6, fh), radius=7)
    hy = rect.bottom - fh
    g.rect(WHITE if enabled else DISABLED_FG, (rect.x - 3, hy - 6, rect.w + 6, 12), radius=6)
    g.text("mb", f"{pct:.0f}%", (rect.centerx, rect.bottom + 18), FG if enabled else DISABLED_FG, center=True)
    g.text("s", f"{ESC_MIN_US + pct * 10:.0f}µs", (rect.centerx, rect.bottom + 38), DIM, center=True)
    hits.append((g.logical_rect(rect.inflate(18, 30)), idx, rect))


# --------------------------- đồng hồ bay ---------------------------
def _bezel(g, c, r):
    g.disc((70, 76, 88), c, r + 6)
    g.disc((12, 13, 16), c, r + 2)


def draw_attitude(g, c, r, roll, pitch):
    """Chân trời nhân tạo: trời xanh / đất nâu xoay theo roll, dịch theo pitch."""
    _bezel(g, c, r)
    R = r * g.s
    D = int(2 * R) + 2
    surf = pygame.Surface((D, D), pygame.SRCALPHA)
    o = (D / 2, D / 2)
    ppd = R * 0.8 / 30                                            # pixel / độ (±30° gần mép)
    phi = math.radians(roll)
    d, n = (math.cos(phi), -math.sin(phi)), (math.sin(phi), math.cos(phi))
    hc = (o[0] + n[0] * pitch * ppd, o[1] + n[1] * pitch * ppd)
    L = 3 * R

    def at(base, u, k):
        return (base[0] + u[0] * k, base[1] + u[1] * k)
    p0, p1 = at(hc, d, -L), at(hc, d, L)
    pygame.draw.polygon(surf, SKY, [p0, p1, at(p1, n, -L), at(p0, n, -L)])
    pygame.draw.polygon(surf, GROUND, [p0, p1, at(p1, n, L), at(p0, n, L)])
    pygame.draw.line(surf, WHITE, p0, p1, max(1, int(2 * g.s)))
    font = g.font("s")
    for deg in (-20, -15, -10, -5, 5, 10, 15, 20):
        ctr = at(hc, n, -deg * ppd)
        half = R * (0.26 if deg % 10 == 0 else 0.12)
        pygame.draw.line(surf, WHITE, at(ctr, d, -half), at(ctr, d, half), max(1, int(g.s)))
        if deg % 10 == 0:
            img = font.render(str(abs(deg)), True, WHITE)
            surf.blit(img, img.get_rect(center=at(ctr, d, half + 10 * g.s)))
    tip = at(o, n, -R * 0.80)                                     # kim roll (xoay theo trời)
    pygame.draw.polygon(surf, WHITE, [tip, at(at(tip, n, 9 * g.s), d, -6 * g.s), at(at(tip, n, 9 * g.s), d, 6 * g.s)])
    mask = pygame.Surface((D, D), pygame.SRCALPHA)
    pygame.draw.circle(mask, (255, 255, 255, 255), (D // 2, D // 2), int(R))
    surf.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MIN)
    px, py = g.P(c)
    g.surf.blit(surf, (px - D // 2, py - D // 2))
    for a in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):    # thang roll cố định
        t = math.radians(a)
        r0 = r * (0.86 if a % 30 == 0 else 0.91)
        g.line(WHITE, (c[0] + r0 * math.sin(t), c[1] - r0 * math.cos(t)),
               (c[0] + r * math.sin(t), c[1] - r * math.cos(t)), 2 if a % 30 == 0 else 1)
    g.thick_line(GAUGE_ORANGE, (c[0] - r * 0.6, c[1]), (c[0] - r * 0.2, c[1]), 4)   # ký hiệu máy bay
    g.thick_line(GAUGE_ORANGE, (c[0] + r * 0.2, c[1]), (c[0] + r * 0.6, c[1]), 4)
    g.disc(GAUGE_ORANGE, c, 4)


CARD8 = ["B", "ĐB", "Đ", "ĐN", "N", "TN", "T", "TB"]


def draw_heading_ind(g, c, r, hdg, cardinal):
    """La bàn hướng: mặt số xoay, máy bay cố định chỉ lên."""
    _bezel(g, c, r)
    g.disc((26, 28, 34), c, r)
    for a in range(0, 360, 5):
        t = math.radians(a - hdg)
        big, mid = a % 30 == 0, a % 10 == 0
        r0 = r * (0.80 if big else 0.86 if mid else 0.90)
        g.line(WHITE if mid else V_DIM, (c[0] + r0 * math.sin(t), c[1] - r0 * math.cos(t)),
               (c[0] + r * 0.97 * math.sin(t), c[1] - r * 0.97 * math.cos(t)), 2 if big else 1)
        if big:
            lab = {0: "B", 90: "Đ", 180: "N", 270: "T"}.get(a) if cardinal else None
            lab = lab or str(a // 10)
            col = GAUGE_ORANGE if (cardinal and a == 0) else WHITE
            g.text("mb" if a % 90 == 0 else "s", lab, (c[0] + r * 0.62 * math.sin(t), c[1] - r * 0.62 * math.cos(t)),
                   col, center=True)
    s = r / 60
    g.poly(GAUGE_ORANGE, [(c[0], c[1] - 24 * s), (c[0] + 4 * s, c[1] - 8 * s), (c[0] + 22 * s, c[1] + 2 * s),
                          (c[0] + 22 * s, c[1] + 6 * s), (c[0] + 4 * s, c[1] + 2 * s), (c[0] + 3 * s, c[1] + 16 * s),
                          (c[0] + 9 * s, c[1] + 21 * s), (c[0] - 9 * s, c[1] + 21 * s), (c[0] - 3 * s, c[1] + 16 * s),
                          (c[0] - 4 * s, c[1] + 2 * s), (c[0] - 22 * s, c[1] + 6 * s), (c[0] - 22 * s, c[1] + 2 * s),
                          (c[0] - 4 * s, c[1] - 8 * s)])
    g.poly(GAUGE_ORANGE, [(c[0], c[1] - r + 2), (c[0] - 6, c[1] - r - 7), (c[0] + 6, c[1] - r - 7)])


def draw_rate_gauge(g, c, r, rate, rmax=120.0):
    """Đồng hồ tốc độ xoay (°/s): kim lệch phải = xoay phải."""
    _bezel(g, c, r)
    g.disc((26, 28, 34), c, r)
    for v in range(-120, 121, 30):
        t = math.radians(135 * v / rmax)
        r0 = r * (0.78 if v % 60 == 0 else 0.86)
        g.line(WHITE, (c[0] + r0 * math.sin(t), c[1] - r0 * math.cos(t)),
               (c[0] + r * 0.96 * math.sin(t), c[1] - r * 0.96 * math.cos(t)), 2 if v % 60 == 0 else 1)
        if v in (-60, 0, 60):
            g.text("s", f"{v:+d}" if v else "0", (c[0] + r * 0.56 * math.sin(t), c[1] - r * 0.56 * math.cos(t)),
                   V_TXT, center=True)
    t = math.radians(135 * max(-rmax, min(rmax, rate)) / rmax)
    g.thick_line(GAUGE_ORANGE, c, (c[0] + r * 0.82 * math.sin(t), c[1] - r * 0.82 * math.cos(t)), 4)
    g.disc(GAUGE_ORANGE, c, 6)
    g.text("s", "XOAY °/s", (c[0], c[1] + r * 0.34), V_DIM, center=True)
    g.text("mb", f"{rate:+.0f}", (c[0], c[1] + r * 0.64), WHITE, center=True)


def draw_stick(g, rect, x, y, title, foot):
    rect = pygame.Rect(rect)
    g.rect(SUNK, rect, radius=10)
    g.rect(FRAME, rect, 1, radius=10)
    g.line(FRAME, (rect.centerx, rect.top + 8), (rect.centerx, rect.bottom - 8))
    g.line(FRAME, (rect.left + 8, rect.centery), (rect.right - 8, rect.centery))
    px = rect.centerx + max(-1, min(1, x)) * (rect.w / 2 - 12)
    py = rect.centery + max(-1, min(1, y)) * (rect.h / 2 - 12)
    g.disc(ACCENT, (px, py), 12)
    g.text("l", title, (rect.centerx, rect.top - 16), FG, center=True)
    g.text("m", foot, (rect.centerx, rect.bottom + 14), DIM, center=True)


def draw_bubble(g, c, r, imu):
    """Thước thủy: chấm = phía bị chúc xuống; vòng 2°, 5°, 10°."""
    g.disc(SUNK, c, r)
    g.disc(OK_ZONE, c, r * BAL_OK_DEG / BUBBLE_RANGE_DEG)
    for d in (BAL_OK_DEG, BAL_WARN_DEG, BUBBLE_RANGE_DEG):
        rr = r * d / BUBBLE_RANGE_DEG
        g.circle(FRAME, c, rr, 1)
        g.text("s", f"{d:.0f}°", (c[0] + rr * 0.72 + 4, c[1] + rr * 0.72 + 2), DIM)
    g.line(FRAME, (c[0] - r, c[1]), (c[0] + r, c[1]))
    g.line(FRAME, (c[0], c[1] - r), (c[0], c[1] + r))
    g.text("mb", "TRƯỚC", (c[0], c[1] - r - 13), ACCENT, center=True)
    if imu is None:
        g.text("s", "chưa có dữ liệu", (c[0], c[1] - r * 0.45), DIM, center=True)
        return
    k = r / BUBBLE_RANGE_DEG
    dx, dy = imu["roll"] * k, imu["pitch"] * k                 # phải -> sang phải; chúc mũi -> lên
    d = math.hypot(dx, dy)
    if d > r:
        dx, dy = dx * r / d, dy * r / d
    _, _, col, _ = balance_of(imu["roll"], imu["pitch"])
    if d > 2:
        g.thick_line(col, c, (c[0] + dx, c[1] + dy), 4)
    g.disc(col, (c[0] + dx, c[1] + dy), 12)
    g.circle(WHITE, (c[0] + dx, c[1] + dy), 12, 2)


class App:
    def __init__(self, args):
        self.args = args
        self.link = Link()
        self.mode = args.link
        self.ip, self.udp_port = args.ip, args.port
        self.ports = scan_ports(args.serial)
        self.port_idx = 0
        if args.serial:
            self.port_idx = [d for d, _ in self.ports].index(args.serial)
        self.baud_idx = BAUDS.index(args.baud) if args.baud in BAUDS else 0
        self.st = {"armed": False, "thr": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        self.sim_heading = 0.0
        self.ref_heading = None
        self.cal_flags, self.cal_until = 0, 0.0
        self.wifi_auto = True            # WiFi: tự kết nối lại cho tới khi người dùng bấm Ngắt
        self.net_hint = ""
        self._diag_t = 0.0
        self.link_open_t = 0.0
        self.prev_cal = 0
        self.telem_hz, self._tc_prev, self._tc_t = 0.0, 0, time.monotonic()
        self.msg_text, self.msg_until = "", 0.0
        self.hits = []
        self.g = Gfx()
        self.zoom0 = 1.0
        self.fullscreen = False
        self.win_size = (W, H)
        self.z_offset = 0.0                 # "Đặt lại trục Z": hướng này coi là mũi chĩa vào màn hình
        self.cam = list(CAM_DEFAULT)        # góc nhìn 3D: phương vị, ngẩng, khoảng cách
        self.prop_ang = [0.0] * 4
        self._drag = None
        self.keys = None                    # hook phím vật lý (Windows)
        # ---- tab ----
        self.tab = "fly"                    # "fly" = bay | "motor" = test động cơ
        self.mt = [0.0] * 4                 # % ga test của M1..M4
        self.mt_locked = True               # nút KHOÁ: khi khoá cả 4 động cơ luôn = 0
        self.mt_sel = [0, 1, 2, 3]          # động cơ đang chọn (nút −10 % / +10 % tác động lên đây)
        self.mt_seq = None                  # thời điểm bắt đầu "chạy lần lượt"
        self.mt_seq_k = -1
        self.slider_hits = []
        self._sdrag = None
        self._mt_conn = False
        # ---- UART tự kết nối lại + lý do ESP khởi động ----
        self.uart_auto = False              # đang kết nối UART -> mất cổng thì tự mở lại
        self.uart_lost, self.uart_lost_t = None, 0.0
        self.uart_hint = ""
        self._uart_t = 0.0
        self._boot_seen = None
        self.boot_text = ""

    # ---------- tiện ích ----------
    def say(self, s, secs=3.0):
        self.msg_text, self.msg_until = s, time.monotonic() + secs

    def disarm(self, reason=None):
        was = self.st["armed"]
        self.st["armed"], self.st["thr"] = False, 0.0
        if reason and was:
            self.say(reason)

    @property
    def port_dev(self):
        return self.ports[self.port_idx][0] if self.ports else None

    def heading(self):
        """Hướng đang hiển thị: IMU thật nếu có, không thì hướng mô phỏng."""
        imu = self.link.imu
        if imu and imu["imu_ok"] or (imu and imu["mag_ok"]):
            return imu["yaw"]
        return self.sim_heading

    # ---------- hiệu chuẩn ----------
    def request_cal(self, flag):
        imu = self.link.imu
        if not self.link.connected or imu is None:
            self.say("Chưa có telemetry từ ESP (cần firmware v3 và đang kết nối)")
            return
        if self.st["armed"]:
            self.say("DISARM trước khi hiệu chuẩn")
            return
        if imu["cal_state"]:
            self.say("ESP đang hiệu chuẩn, chờ xong đã")
            return
        if flag == FLAG_CAL_MAG and not imu["mag_ok"]:
            self.say("Không thấy la bàn HMC5883L (I2C: SDA GP8, SCL GP9)")
            return
        if flag in (FLAG_CAL_LEVEL, FLAG_CAL_GYRO, FLAG_CAL_ORIENT) and not imu["imu_ok"]:
            self.say("Không thấy ICM-20602 (SPI: CS GP10, MOSI GP11, CLK GP12, MISO GP13)")
            return
        self.cal_flags, self.cal_until = flag, time.monotonic() + 0.3
        self.say({FLAG_CAL_LEVEL: "Đặt drone trên mặt phẳng ngang, giữ yên 1.5 s…",
                  FLAG_CAL_GYRO: "Giữ drone đứng yên 1.5 s…",
                  FLAG_CAL_MAG: "Xoay drone đủ 1 vòng, vừa xoay vừa nghiêng/lật các phía trong 20 s "
                                "(tránh xa sắt thép, motor)…",
                  FLAG_CAL_ORIENT: "Bước 1: để drone PHẲNG, đứng yên 1.5 s…"}[flag], 8)

    def set_ref_heading(self):
        if self.link.imu and (self.link.imu["imu_ok"] or self.link.imu["mag_ok"]):
            self.ref_heading = self.heading()
            self.z_offset = self.ref_heading
            self.say(f"Đã đặt lại trục Z: hướng gốc = {self.ref_heading:.1f}°")
        else:
            self.sim_heading = 0.0
            self.ref_heading = 0.0
            self.z_offset = 0.0
            self.say("Mô phỏng: đã đặt hướng về 0°")

    # ---------- phóng to ----------
    @staticmethod
    def _desktop():
        try:
            return pygame.display.get_desktop_sizes()[0]
        except Exception:
            info = pygame.display.Info()
            return info.current_w or W, info.current_h or H

    def max_zoom(self):
        dw, dh = self._desktop()
        return max(0.5, min(dw * 0.96 / W, dh * 0.90 / H))

    def set_zoom(self, z):
        if self.fullscreen:
            self.toggle_fullscreen()
        z = max(ZOOM_STEPS[0], min(z, self.max_zoom()))
        pygame.display.set_mode((int(round(W * z)), int(round(H * z))), pygame.RESIZABLE)

    def zoom_step(self, k):
        cur = self.g.s
        if k > 0:
            z = next((v for v in ZOOM_STEPS if v > cur + 0.01), ZOOM_STEPS[-1])
        else:
            z = next((v for v in reversed(ZOOM_STEPS) if v < cur - 0.01), ZOOM_STEPS[0])
        self.set_zoom(z)

    def toggle_fullscreen(self):
        if not self.fullscreen:
            self.win_size = pygame.display.get_surface().get_size()
            pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
            self.fullscreen = True
        else:
            pygame.display.set_mode(self.win_size, pygame.RESIZABLE)
            self.fullscreen = False

    # ---------- hành động kết nối ----------
    def set_mode(self, mode):
        if mode == self.mode:
            return
        if mode == "uart" and serial is None:
            self.say("Chưa cài pyserial:  pip install pyserial")
            return
        self.disarm()
        self.mt_stop()
        self.link.close()
        self.uart_auto, self.uart_lost, self.uart_hint = False, None, ""
        self.mode = mode
        if mode == "wifi":
            self.connect()
        else:
            self.rescan()
            self.say("Chọn cổng COM rồi bấm Kết nối")

    def connect(self, quiet=False):
        self.disarm()
        self.link.close()
        if self.mode == "wifi":
            self.wifi_auto = True
        try:
            if self.mode == "wifi":
                self.link.open(UdpTransport(self.ip, self.udp_port))
            else:
                if not self.port_dev:
                    self.say("Không thấy cổng COM nào. Cắm ESP rồi bấm Quét")
                    return
                self.link.open(SerialTransport(self.port_dev, BAUDS[self.baud_idx]))
                self.uart_auto, self.uart_lost, self.uart_hint = True, None, ""
            self.link_open_t = time.monotonic()
            if not quiet:
                self.say(f"Đã mở kênh {self.link.kind}: {self.link.label}")
        except LinkLost as e:
            self.link.error = str(e)
            if not quiet:
                self.say(str(e), 5)

    def disconnect(self):
        self.disarm()
        self.mt_stop()
        self.link.close()
        self.wifi_auto = False
        self.uart_auto, self.uart_lost, self.uart_hint = False, None, ""
        self.net_hint = ""
        self.say("Đã ngắt kết nối (đã gửi DISARM)")

    def diagnose_wifi(self):
        """Mỗi giây: tự kết nối lại khi máy tính đổi mạng và giải thích vì sao ESP chưa trả lời."""
        now = time.monotonic()
        if self.mode != "wifi":
            self.net_hint = ""
            return
        if now - self._diag_t < 1.0:
            return
        self._diag_t = now
        link = self.link
        if link.connected:
            self.net_hint = ""
            return
        local = route_local_ip(self.ip, self.udp_port)
        if not link.is_open:
            if self.wifi_auto:
                self.connect(quiet=True)                 # tự thử lại mỗi giây
        elif isinstance(link.t, UdpTransport) and local and local != link.t.local_ip:
            self.connect(quiet=True)                     # máy tính vừa đổi mạng -> mở lại trên card mới
            self.say(f"Máy tính đã đổi mạng (IP {local}) — đã kết nối lại", 3)
        if not self.wifi_auto:
            self.net_hint = ""
        elif local is None:
            self.net_hint = ("Không có đường mạng tới drone: máy tính chưa vào WiFi “DRONE_S3” "
                             "(mật khẩu 12345678). Vào xong app tự kết nối.")
        elif not same_subnet(local, self.ip):
            self.net_hint = (f"Máy tính đang ở mạng khác (IP {local}), chưa vào WiFi “DRONE_S3”. "
                             "Vào WiFi đó (mật khẩu 12345678) — app tự kết nối lại.")
        elif now - self.link_open_t > 2.0:
            self.net_hint = (f"Đã vào mạng drone (IP máy {local}) nhưng ESP không trả lời. Kiểm tra: "
                             "ESP đã nạp firmware và đang chạy (xem log qua UART); "
                             "Windows Firewall cho phép Python; tắt VPN.")
        else:
            self.net_hint = ""

    def on_link_lost(self, err):
        """Kênh vừa mất (rút cáp, ESP reset làm cổng USB biến mất…)."""
        self.disarm()
        self.mt_stop()
        if self.mode == "uart" and self.uart_auto:
            self.uart_lost, self.uart_lost_t = self.port_dev, time.monotonic()
            self.say(f"Mất cổng {self.uart_lost} — app sẽ tự kết nối lại khi cổng xuất hiện lại", 6)
        else:
            self.say(f"Mất kênh {err}", 6)

    def diagnose_uart(self):
        """Mỗi giây: nếu cổng COM vừa mất thì quét lại và tự mở khi nó xuất hiện lại."""
        now = time.monotonic()
        if self.mode != "uart" or not self.uart_lost:
            self.uart_hint = ""
            return
        if self.link.is_open:
            self.uart_lost, self.uart_hint = None, ""
            return
        if now - self._uart_t < 1.0:
            return
        self._uart_t = now
        dev = self.uart_lost
        self.ports = scan_ports(self.args.serial)
        devs = [d for d, _ in self.ports]
        if dev in devs:
            self.port_idx = devs.index(dev)
            self.connect(quiet=True)
            if self.link.is_open:
                self.say(f"Đã kết nối lại {dev} ✓ (mất {now - self.uart_lost_t:.0f} s)", 5)
                self.uart_lost, self.uart_hint = None, ""
                return
        self.uart_hint = (f"Mất cổng {dev} {now - self.uart_lost_t:.0f} s — đang chờ cổng xuất hiện lại "
                          "(ESP đang khởi động lại hoặc cáp USB lỏng). Bấm Ngắt để thôi chờ.")

    def check_boot(self):
        """Log "BOOT:" của firmware -> báo ESP vừa khởi động lại và vì sao."""
        b = self.link.boot
        if b is None or b is self._boot_seen:
            return
        self._boot_seen = b
        reason, code, up, _ = b
        desc = boot_desc(reason, code)
        self.boot_text = f"{reason} — {desc}"
        if reason == "POWERON":
            self.say(f"ESP vừa khởi động ({up} s trước): {desc}", 6)
        else:
            self.say(f"ESP vừa KHỞI ĐỘNG LẠI ({up} s trước) — lý do: {reason}: {desc}", 12)

    # ---------- tab test động cơ ----------
    def set_tab(self, tab):
        if tab == self.tab:
            return
        self.disarm()
        self.mt_stop()
        self.tab = tab
        self.mt_locked = True
        if tab == "motor":
            self.say("TEST ĐỘNG CƠ: bấm MỞ KHOÁ rồi kéo thanh trượt, hoặc chọn động cơ và bấm +10 %", 6)
        else:
            self.say("Tab BAY: đã dừng mọi động cơ test", 3)

    def mt_stop(self, msg=None):
        self.mt = [0.0] * 4
        self.mt_seq, self.mt_seq_k = None, -1
        self._sdrag = None
        if msg:
            self.say(msg)

    def mt_lock_reason(self):
        if self.mt_locked:
            return "Động cơ đang KHOÁ — bấm nút MỞ KHOÁ"
        link = self.link
        if link.connected and link.status & ST_ARMED:
            return "ESP đang ARM — DISARM trước khi test động cơ"
        if link.connected and link.busy:
            return f"ESP đang được điều khiển qua {link.drone_src} — lệnh test bị bỏ qua"
        imu = link.imu
        if imu and imu["cal_state"]:
            return "ESP đang hiệu chuẩn — chờ xong đã"
        return None

    def mt_set(self, idx, pct):
        """idx 0..3 = M1..M4, 4 = cả 4 động cơ."""
        why = self.mt_lock_reason()
        if why:
            self.say(why, 4)
            self._sdrag = None
            return
        if self.mt_seq is not None:                 # đang chạy lần lượt -> huỷ, tắt hết rồi mới đặt
            self.mt = [0.0] * 4
            self.mt_seq, self.mt_seq_k = None, -1
        pct = float(max(0, min(TEST_MAX_PCT, round(pct))))
        self.mt_select(idx)
        if idx == 4:
            self.mt = [pct] * 4
        else:
            self.mt[idx] = pct

    def mt_toggle_lock(self):
        if self.mt_locked:
            self.mt_locked = False
            self.say("ĐÃ MỞ KHOÁ động cơ — cẩn thận!", 4)
        else:
            self.mt_locked = True
            self.mt_stop("Đã KHOÁ: cả 4 động cơ về 0, kéo thanh trượt cũng không chạy")

    def mt_select(self, idx):
        """Chọn động cơ cho nút −10 % / +10 % (idx 4 = cả 4)."""
        self.mt_sel = [0, 1, 2, 3] if idx == 4 else [idx]

    def mt_bump(self, d):
        """Cộng/trừ thẳng d % vào PWM đang xuất của các động cơ đang chọn."""
        why = self.mt_lock_reason()
        if why:
            self.say(why, 4)
            return
        if self.mt_seq is not None:
            self.mt = [0.0] * 4
            self.mt_seq, self.mt_seq_k = None, -1
        for i in self.mt_sel:
            self.mt[i] = float(max(0, min(TEST_MAX_PCT, round(self.mt[i] + d))))
        names = "cả 4" if len(self.mt_sel) == 4 else MOTORS[self.mt_sel[0]][0]
        vals = ", ".join(f"{MOTORS[i][0]} {self.mt[i]:.0f}%" for i in self.mt_sel)
        self.say(f"{'+' if d > 0 else '−'}{abs(d)} % → {names}: {vals}", 2)

    def mt_seq_start(self):
        if self.mt_seq is not None:
            self.mt_stop("Đã dừng chạy lần lượt")
            return
        why = self.mt_lock_reason()
        if why:
            self.say(why, 4)
            return
        self.mt = [0.0] * 4
        self.mt_seq, self.mt_seq_k = time.monotonic(), -1
        self.say(f"Chạy lần lượt M1 → M4 ở {SEQ_LEVEL}%: nhìn xem đúng động cơ & đúng chiều quay", 5)

    def mt_seq_update(self, now):
        if self.mt_seq is None:
            return
        el = now - self.mt_seq
        cyc = SEQ_ON_S + SEQ_GAP_S
        k = int(el // cyc)
        if k >= 4:
            self.mt_stop("Chạy lần lượt xong ✓ — vị trí và chiều quay có khớp mô phỏng không?")
            return
        on = el - k * cyc < SEQ_ON_S
        self.mt = [float(SEQ_LEVEL) if (j == k and on) else 0.0 for j in range(4)]
        self.mt_seq_k = k

    def mt_drag_to(self, lp):
        if not self._sdrag:
            return
        idx, r = self._sdrag
        pct = (r.bottom - lp[1]) / r.h * TEST_MAX_PCT
        self.mt_set(idx, pct)

    def mt_safety(self):
        """Gọi mỗi khung hình ở tab test: tự đưa về 0 khi điều kiện không còn an toàn."""
        conn = self.link.connected
        if conn != self._mt_conn:
            if any(self.mt) or self.mt_seq is not None:
                self.mt_stop("Kết nối thay đổi → đã đưa tất cả động cơ về 0")
            self._mt_conn = conn
        if (any(self.mt) or self.mt_seq is not None) and self.mt_lock_reason():
            self.mt_stop(self.mt_lock_reason() + " → đã dừng động cơ")

    def toggle_connect(self):
        self.disconnect() if (self.link.is_open or self.uart_lost) else self.connect()

    def rescan(self):
        cur = self.port_dev
        self.ports = scan_ports(self.args.serial)
        devs = [d for d, _ in self.ports]
        self.port_idx = devs.index(cur) if cur in devs else 0
        if self.mode == "uart":
            self.say(f"Tìm thấy {len(self.ports)} cổng COM" if self.ports else "Không thấy cổng COM nào")

    def step_port(self, k):
        if not self.ports:
            self.rescan()
            return
        if self.mode == "uart" and self.link.is_open:
            self.disconnect()
        self.port_idx = (self.port_idx + k) % len(self.ports)

    def step_baud(self):
        if self.mode == "uart" and self.link.is_open:
            self.disconnect()
        self.baud_idx = (self.baud_idx + 1) % len(BAUDS)

    # ---------- vẽ: thanh trên ----------
    def render_top(self, g):
        link = self.link
        g.text("b", "SPARC LAB", (18, 12), WHITE)
        tx = 18 + g.text_w("b", "SPARC LAB") + 12
        g.text("s", "DRONE GROUND STATION", (tx, 20), (170, 196, 240))
        if link.connected:
            rtt = f"  ·  RTT {link.rtt_ms:.0f} ms" if link.rtt_ms is not None else ""
            dot, s = OK, f"KẾT NỐI {link.kind}{rtt}"
        elif link.is_open:
            dot, s = BAD, f"CHỜ ESP trả lời ({link.kind})"
        else:
            dot, s = HEADER_DIM, "CHƯA KẾT NỐI"
        pill_x = tx + g.text_w("s", "DRONE GROUND STATION") + 22
        pw = g.text_w("m", s) + 40
        g.rect((10, 16, 30), (pill_x, 11, pw, 30), radius=15)
        g.rect(FRAME, (pill_x, 11, pw, 30), 1, radius=15)
        g.disc(dot, (pill_x + 16, 26), 6)
        g.text("m", s, (pill_x + 28, 15), FG if link.is_open else HEADER_DIM)

        # ---- tab ----
        tw1, tw2 = 124, 214
        tx0 = W - 16 - tw1 - tw2 - 8
        button(g, "m", (tx0, 10, tw1, 32), "BAY", self.hits,
               lambda: self.set_tab("fly"), active=self.tab == "fly")
        button(g, "m", (tx0 + tw1 + 8, 10, tw2, 32), "TEST ĐỘNG CƠ", self.hits,
               lambda: self.set_tab("motor"), active=self.tab == "motor", color=(196, 92, 24))

        # ---- thanh chọn kênh ----
        y, h = 61, 34
        g.text("m", "Kênh", (16, y + 7), DIM)
        button(g, "m", (66, y, 110, h), "WiFi", self.hits,
               lambda: self.set_mode("wifi"), active=self.mode == "wifi")
        button(g, "m", (182, y, 110, h), "UART", self.hits,
               lambda: self.set_mode("uart"), active=self.mode == "uart",
               enabled=serial is not None)
        g.line(FRAME, (306, y + 4), (306, y + h - 4))
        if self.mode == "wifi":
            g.text("m", "Drone", (320, y + 7), DIM)
            g.rect(SUNK, (378, y, 260, h), radius=7)
            g.rect(FRAME, (378, y, 260, h), 1, radius=7)
            g.text("m", f"{self.ip} : {self.udp_port}", (390, y + 6), FG)
        else:
            button(g, "m", (320, y, 36, h), "‹", self.hits,
                   lambda: self.step_port(-1), enabled=bool(self.ports))
            box = pygame.Rect(360, y, 380, h)
            g.rect(SUNK, box, radius=7)
            g.rect(FRAME, box, 1, radius=7)
            if self.ports:
                dev, desc = self.ports[self.port_idx]
                s = f"{dev}  ·  {desc}" if desc else dev
                g.text("m", elide(g, "m", s, box.w - 20), (box.x + 10, y + 6), FG)
                self.hits.append((g.logical_rect(box), lambda: self.step_port(+1)))
            else:
                g.text("m", "Không có cổng COM", (box.x + 10, y + 6), DIM)
            button(g, "m", (744, y, 36, h), "›", self.hits,
                   lambda: self.step_port(+1), enabled=bool(self.ports))
            button(g, "m", (784, y, 70, h), "Quét", self.hits, self.rescan)
            button(g, "m", (858, y, 96, h), f"{BAUDS[self.baud_idx]}", self.hits, self.step_baud)
        if link.is_open or self.uart_lost:
            button(g, "m", (W - 16 - 136, y, 136, h), "Ngắt",
                   self.hits, self.toggle_connect, active=True, color=BAD)
        else:
            button(g, "m", (W - 16 - 136, y, 136, h), "Kết nối",
                   self.hits, self.toggle_connect, active=True, color=OK)

    # ---------- vẽ: cột trái — tư thế thật ----------
    def render_imu(self, g):
        x0, x1 = LEFT_X + 14, LEFT_X + LEFT_W - 14
        card(g, LEFT_X, LEFT_W, "TƯ THẾ · IMU")
        tm = self.link.imu
        imu = tm if tm and tm["imu_ok"] else None
        if imu:
            chip(g, "s", f"LIVE {self.telem_hz:.0f} Hz", x1, CARD_Y + 9, OK)
        elif tm:
            chip(g, "s", "LỖI IMU", x1, CARD_Y + 9, BAD)
        else:
            chip(g, "s", "OFFLINE", x1, CARD_Y + 9, MUTED_CHIP)

        bc = (LEFT_X + LEFT_W // 2, CARD_Y + 168)
        draw_bubble(g, bc, 106, imu)
        cap = "chấm = phía bị chúc xuống"
        if imu and not imu["imu_map"] and not imu["cal_state"]:
            cap = "⚠ Chưa dò hướng gắn → bấm “Hướng gắn”"
        elif imu and not imu["level_cal"] and not imu["cal_state"]:
            cap = "⚠ Chưa có mặt phẳng 0 → đặt phẳng, bấm “Phẳng 0”"
        elif imu:
            tilt, side, _, _ = balance_of(imu["roll"], imu["pitch"])
            if side and tilt >= 0.5:
                cap = f"đang chúc về: {side}"
        cap_col = WARN if cap.startswith("⚠") else DIM
        for i, ln in enumerate(wrap_text(g, "s", cap, x1 - x0, 2)):
            g.text("s", ln, (bc[0], bc[1] + 124 + i * 17), cap_col, center=True)

        y = CARD_Y + 322
        box = pygame.Rect(x0, y, x1 - x0, 44)
        if imu:
            tilt, side, col, lab = balance_of(imu["roll"], imu["pitch"])
            g.rect(col, box, radius=10)
            g.text("b", f"{lab}  ·  {tilt:.1f}°", box.center, WHITE, center=True)
        else:
            g.rect(SUNK, box, radius=10)
            g.rect(FRAME, box, 1, radius=10)
            msg = "Nạp firmware v3 rồi kết nối" if tm is None else "Kiểm tra dây SPI (GP10–13)"
            g.text("m", msg, box.center, DIM, center=True)

        # ---- các số đo ----
        y = CARD_Y + 380
        hdg = self.heading() if tm else None

        def row(name, val, col=FG, note=""):
            nonlocal y
            g.text("m", name, (x0, y + 3), DIM)
            g.text("lb", val, (x0 + 110, y), col)
            if note:
                g.text("s", elide(g, "s", note, x1 - x0 - 204), (x0 + 204, y + 6), DIM)
            y += 29

        if imu:
            row("Roll (X)", f"{imu['roll']:+6.2f}°", dev_color(imu["roll"], BAL_OK_DEG, BAL_WARN_DEG),
                "phải" if imu["roll"] > 0.05 else "trái" if imu["roll"] < -0.05 else "")
            row("Pitch (Y)", f"{imu['pitch']:+6.2f}°", dev_color(imu["pitch"], BAL_OK_DEG, BAL_WARN_DEG),
                "ngóc" if imu["pitch"] > 0.05 else "chúc" if imu["pitch"] < -0.05 else "")
        else:
            row("Roll (X)", "--")
            row("Pitch (Y)", "--")
        if tm and (tm["imu_ok"] or tm["mag_ok"]):
            src = MAG_NAMES.get(tm["mag_type"], "") if tm["hdg_mag"] else "gyro"
            row("Hướng", f"{hdg:6.1f}°", FG, src)
            if self.ref_heading is not None:
                dv = ang_diff(hdg, self.ref_heading)
                row("Lệch hướng", f"{dv:+6.1f}°", dev_color(dv, HDG_OK_DEG, HDG_WARN_DEG), "so gốc")
            else:
                row("Lệch hướng", "--", DIM, "bấm H")
        else:
            row("Hướng", "--")
            row("Lệch hướng", "--")
        if imu:
            row("Tốc độ xoay", f"{imu['r']:+5.1f}°/s", dev_color(imu["r"], 2, 10))
            row("Gia tốc |a|", f"{imu['acc']:.2f} g", FG, f"{imu['temp']:.0f}°C")
        else:
            row("Tốc độ xoay", "--")
            row("Gia tốc |a|", "--")

        # ---- hiệu chuẩn ----
        y = CARD_Y + CARD_H - 46
        if tm and tm["cal_state"]:
            box = pygame.Rect(x0, y, x1 - x0, 34)
            g.rect(SUNK, box, radius=7)
            g.rect(PROGRESS, (box.x, box.y, box.w * tm["cal_progress"] / 100, box.h), radius=7)
            g.rect(FRAME, box, 1, radius=7)
            if tm["cal_state"] == 4:
                label = ("1/2: giữ PHẲNG, đứng yên…" if tm["cal_progress"] < 50 else
                         "2/2: nâng mũi (M1–M4) ~30°, giữ yên")
            else:
                label = f"Hiệu chuẩn {CAL_NAMES.get(tm['cal_state'], '')}… {tm['cal_progress']}%"
            g.text("s", elide(g, "s", label, box.w - 8), box.center, FG, center=True)
        else:
            ok = bool(tm) and self.link.connected and not self.st["armed"]
            imu_ok = ok and bool(tm and tm["imu_ok"])
            bx = x0
            need_map = bool(tm and tm["imu_ok"] and not tm["imu_map"])
            need_lvl = bool(tm and tm["imu_ok"] and tm["imu_map"] and not tm["level_cal"])
            for lab, flag, en, w in (("Hướng gắn", FLAG_CAL_ORIENT, imu_ok, 80),
                                     ("Phẳng 0", FLAG_CAL_LEVEL, imu_ok, 64),
                                     ("Gyro", FLAG_CAL_GYRO, imu_ok, 48),
                                     ("La bàn", FLAG_CAL_MAG, ok and bool(tm and tm["mag_ok"]), x1 - x0 - 204)):
                button(g, "s", (bx, y, w, 34), lab, self.hits, lambda f=flag: self.request_cal(f), enabled=en,
                       active=(need_map and flag == FLAG_CAL_ORIENT) or (need_lvl and flag == FLAG_CAL_LEVEL),
                       color=WARN)
                bx += w + 4

    # ---------- vẽ: cột giữa — khung nhìn 3D + đồng hồ ----------
    def render_model(self, g, motors):
        tm, st = self.link.imu, self.st
        real = bool(tm and tm["imu_ok"])
        hdg = self.heading()
        if real:
            roll, pitch = tm["roll"], tm["pitch"]
        else:
            roll, pitch = st["roll"] / 500 * MODEL_TILT_DEG, st["pitch"] / 500 * MODEL_TILT_DEG
        cardinal = bool(tm and tm["hdg_mag"])

        vp = pygame.Rect(MID_X, CARD_Y, MID_W, CARD_H)
        draw_view_bg(g, vp, self.cam)
        g.rect(FRAME, vp, 1, radius=12)
        clip = g.surf.get_clip()
        g.surf.set_clip(g.R(vp.inflate(-4, -4)))
        draw_quad3d(g, roll, pitch, ang_diff(hdg, self.z_offset), motors, self.prop_ang, self.cam)
        g.surf.set_clip(clip)

        # ---- thông số (góc trên trái) ----
        x0, y0 = MID_X + 16, CARD_Y + 12
        if tm and tm["hdg_mag"]:
            l1 = f"Hướng la bàn:  {hdg:.1f}°  {CARD8[int((hdg + 22.5) // 45) % 8]}"
        elif real:
            l1 = f"Hướng (gyro):  {hdg:.1f}°"
        else:
            l1 = f"Hướng (mô phỏng):  {hdg:.1f}°"
        glass(g, (x0 - 8, y0 - 6, 330, 108))
        for i, txt in enumerate((l1, f"Pitch:  {pitch:+.1f}°", f"Roll:  {roll:+.1f}°")):
            g.text("m", txt, (x0, y0 + i * 25), V_TXT)
        g.text("s", "Kéo chuột: xoay góc nhìn · lăn chuột: zoom", (x0, y0 + 80), V_DIM)

        # ---- đặt lại trục Z (góc trên phải) ----
        bw = 210
        button(g, "s", (MID_X + MID_W - 16 - bw, y0, bw, 30), f"Đặt lại trục Z · lệch {self.z_offset:.0f}°",
               self.hits, self.set_ref_heading)
        chip(g, "s", "IMU THẬT" if real else "MÔ PHỎNG", MID_X + MID_W - 16, y0 + 40, OK if real else WARN)

        # ---- đồng hồ bay ----
        cxm = MID_X + MID_W // 2
        rate = tm["r"] if real else st["yaw"] / 500 * MODEL_YAW_DPS
        draw_attitude(g, (cxm - 150, GAUGE_Y), GAUGE_R, roll, pitch)
        draw_heading_ind(g, (cxm, GAUGE_Y), GAUGE_R, hdg, cardinal)
        draw_rate_gauge(g, (cxm + 150, GAUGE_Y), GAUGE_R, rate)

    def update_props(self, motors, dt):
        for i, ((_, _, spin, _), us) in enumerate(zip(MOTORS, motors)):
            lvl = max(0.0, (us - ESC_MIN_US) / (ESC_MAX_US - ESC_MIN_US))
            w = lvl * 2 * math.pi * 9                       # tốc độ quay hiển thị (rad/s)
            self.prop_ang[i] = (self.prop_ang[i] + (-w if spin == "CW" else w) * dt) % (2 * math.pi)

    # ---------- vẽ: cột phải — lệnh ----------
    def render_cmd(self, g):
        link, st = self.link, self.st
        card(g, RIGHT_X, RIGHT_W, "LỆNH ĐIỀU KHIỂN")
        x0, x1 = RIGHT_X + 14, RIGHT_X + RIGHT_W - 14
        # trạng thái ARM (thay cho 2 nhãn trên thanh tiêu đề)
        if link.connected and link.busy:
            arm = (f"BẬN ({link.drone_src})", BAD)
        elif link.connected and link.status & ST_FAILSAFE:
            arm = ("FAILSAFE", BAD)
        elif st["armed"] or (link.connected and link.status & ST_ARMED):
            arm = ("ARM", BAD)
        else:
            arm = ("DISARM", MUTED_CHIP)
        chip(g, "s", arm[0], x1, CARD_Y + 9, arm[1])
        def _click_arm():
            imu = self.link.imu
            if st["armed"]:
                self.disarm(); self.say("Đã DISARM")
            elif not self.link.is_open:
                self.say("Chưa kết nối — chọn kênh rồi bấm Kết nối")
            elif imu and imu["cal_state"]:
                self.say("Đang hiệu chuẩn — chờ xong mới ARM được")
            elif st["thr"] > ARM_THR_LIMIT:
                self.say("Giảm ga về 0 (giữ S) trước khi ARM")
            else:
                st["armed"] = True; self.say("ĐÃ ARM — cẩn thận!")
        self.hits.append((pygame.Rect(x1 - 110, CARD_Y + 4, 110, 34), _click_arm))

        sz = 128
        draw_stick(g, (x0, CARD_Y + 72, sz, sz), st["yaw"] / 500, 1 - 2 * st["thr"] / 1000,
                   "Ga / Xoay", "W S · A D")
        draw_stick(g, (x1 - sz, CARD_Y + 72, sz, sz), st["roll"] / 500, st["pitch"] / 500,
                   "Nghiêng", "↑ ↓ ← →")

        def hint(v, neg, pos):
            return pos if v > 1 else neg if v < -1 else ""
        rows = [("Ga", f"{st['thr'] / 10:5.1f} %", ""),
                ("Roll", f"{st['roll']:+5.0f}", hint(st["roll"], "trái", "phải")),
                ("Pitch", f"{st['pitch']:+5.0f}", hint(st["pitch"], "tiến", "lùi")),
                ("Yaw", f"{st['yaw']:+5.0f}", hint(st["yaw"], "xoay trái", "xoay phải"))]
        y = CARD_Y + 244
        for name, val, hn in rows:
            g.text("l", name, (x0, y), DIM)
            g.text("lb", val, (x0 + 76, y), FG)
            g.text("m", hn, (x0 + 170, y + 3), OK)
            y += 32
        y += 6
        g.text("m", f"Gửi {link.tx_count} · ACK {link.ack_count}"
               + (f" · BẬN {link.busy_count}" if link.busy_count else ""), (x0, y), DIM)
        y += 24
        g.text("m", f"Telemetry: {self.telem_hz:.0f} Hz" if link.telem_count else "Telemetry: --", (x0, y), DIM)
        y += 32
        if self.boot_text:
            g.text("s", elide(g, "s", f"ESP khởi động: {self.boot_text}", x1 - x0), (x0, y - 6),
                   OK if self.boot_text.startswith("POWERON") else WARN)
            y += 16
        hint = self.net_hint or self.uart_hint
        if hint:
            for ln in wrap_text(g, "s", hint, x1 - x0, 6):
                g.text("s", ln, (x0, y), BAD)
                y += 18
            y += 6
        elif link.error:
            for ln in wrap_text(g, "s", f"Lỗi: {link.error}", x1 - x0, 3):
                g.text("s", ln, (x0, y), BAD)
                y += 18
            y += 6
        room = int((CARD_Y + CARD_H - 10 - y) // 22)
        if time.monotonic() < self.msg_until and room > 0:
            for ln in wrap_text(g, "m", self.msg_text, x1 - x0, min(5, room)):
                g.text("m", ln, (x0, y), WARN)
                y += 22

    # ---------- tab TEST ĐỘNG CƠ: cột trái — trạng thái ----------
    def render_mt_safety(self, g):
        link = self.link
        x0, x1 = LEFT_X + 14, LEFT_X + LEFT_W - 14
        card(g, LEFT_X, LEFT_W, "TRẠNG THÁI")
        if link.connected and link.status & ST_MOTOR_TEST:
            chip(g, "s", "ESP: ĐANG TEST", x1, CARD_Y + 9, (196, 92, 24))
        elif link.connected:
            chip(g, "s", "ESP SẴN SÀNG", x1, CARD_Y + 9, OK)
        else:
            chip(g, "s", "OFFLINE", x1, CARD_Y + 9, MUTED_CHIP)

        # trạng thái
        y = CARD_Y + 52
        if not link.is_open:
            esp, ec = "chưa kết nối", DIM
        elif not link.connected:
            esp, ec = "chờ ESP trả lời…", BAD
        elif link.busy:
            esp, ec = f"BẬN — đang lái qua {link.drone_src}", BAD
        elif link.status & ST_ARMED:
            esp, ec = "đang ARM — không test được", BAD
        elif link.status & ST_MOTOR_TEST:
            esp, ec = "đang chạy chế độ test", WARN
        elif link.status & ST_FAILSAFE:
            esp, ec = "failsafe (sẽ xoá khi nhận lệnh)", WARN
        else:
            esp, ec = "sẵn sàng", OK
        live = link.esc_live
        rows = [("Kênh", f"{link.kind} · {link.label}" if link.is_open else "—", FG),
                ("ESP", esp, ec),
                ("Xung ESP", "  ".join(f"{u}" for u in live) + " µs" if live
                 else ("chỉ đọc được qua UART" if link.is_open and link.kind != "UART" else "—"), FG if live else DIM)]
        for name, val, col in rows:
            g.text("m", name, (x0, y), DIM)
            key = "s" if name == "Xung ESP" else "m"
            g.text(key, elide(g, key, val, x1 - x0 - 92), (x0 + 92, y + (3 if key == "s" else 0)), col)
            y += 26
        if self.boot_text:
            g.text("m", "Khởi động", (x0, y), DIM)
            for ln in wrap_text(g, "s", self.boot_text, x1 - x0 - 92, 2):
                g.text("s", ln, (x0 + 92, y + 2), OK if self.boot_text.startswith("POWERON") else WARN)
                y += 18
            y += 8

    # ---------- tab TEST ĐỘNG CƠ: cột giữa — mô phỏng 3D ----------
    def render_mt_model(self, g, motors):
        tm = self.link.imu
        real = bool(tm and tm["imu_ok"])
        roll, pitch = (tm["roll"], tm["pitch"]) if real else (0.0, 0.0)
        levels = [v / 100.0 for v in self.mt]
        vp = pygame.Rect(MID_X, CARD_Y, MID_W, CARD_H)
        draw_view_bg(g, vp, self.cam)
        g.rect(FRAME, vp, 1, radius=12)
        clip = g.surf.get_clip()
        g.surf.set_clip(g.R(vp.inflate(-4, -4)))
        labels = []
        for (name, _, spin, _), v in zip(MOTORS, self.mt):
            if v > 0:
                labels.append((f"{name} · {v:.0f}%", _level_color(v / 100.0), "mb"))
            else:
                labels.append((name, V_DIM, "s"))
        draw_quad3d(g, roll, pitch, 0.0, motors, self.prop_ang, self.cam, spin_min=0.004, labels=labels,
                    before=lambda gg: draw_motor_rings(gg, roll, pitch, 0.0, levels, self.cam, "glow"))
        draw_motor_rings(g, roll, pitch, 0.0, levels, self.cam, "ring")
        g.surf.set_clip(clip)

        # ---- góc trên phải: ESP đang chạy thật hay mô phỏng ----
        y0 = CARD_Y + 12
        st_real = self.link.connected and self.link.status & ST_MOTOR_TEST
        chip(g, "s", "ESP ĐANG CHẠY THẬT" if st_real else ("MÔ PHỎNG" if not self.link.connected else "ESP CHỜ LỆNH"),
             MID_X + MID_W - 16, y0, (196, 92, 24) if st_real else (WARN if not self.link.connected else OK))
        if real:
            chip(g, "s", f"IMU  R {roll:+.1f}°  P {pitch:+.1f}°", MID_X + MID_W - 16, y0 + 32, MUTED_CHIP)

        # ---- bảng 4 động cơ (bấm để chọn; khung xanh = đang chọn) ----
        tb = pygame.Rect(MID_X + 12, CARD_Y + CARD_H - 132, MID_W - 24, 120)
        glass(g, tb, (0, 0, 0, 140), 12)
        live = self.link.esc_live
        cw = tb.w / 4
        pos = {(-1, -1): "Trước-Trái", (-1, 1): "Sau-Trái", (1, 1): "Sau-Phải", (1, -1): "Trước-Phải"}
        for i, ((name, gpio, spin, xy), v) in enumerate(zip(MOTORS, self.mt)):
            cell = pygame.Rect(tb.x + i * cw + 6, tb.y + 6, cw - 12, tb.h - 12)
            lvl = v / 100.0
            if i in self.mt_sel:
                g.rect(ACCENT, cell, 3, radius=9)
            elif v > 0:
                g.rect(_level_color(lvl), cell, 2, radius=9)
            cx = cell.centerx
            g.text("lb", name, (cx - 28, cell.y + 16), _level_color(lvl) if v > 0 else V_TXT, center=True)
            g.text("s", f"{spin}", (cx + 26, cell.y + 16), CW_COL if spin == "CW" else CCW_COL, center=True)
            g.text("s", f"GP{gpio} · {pos[xy]}", (cx, cell.y + 40), V_DIM, center=True)
            g.text("xl", f"{v:.0f}%", (cx, cell.y + 68), _level_color(lvl) if v > 0 else V_DIM, center=True)
            us = f"{ESC_MIN_US + v * 10:.0f} µs" + (f" · ESP {live[i]}" if live else "")
            g.text("s", us, (cx, cell.y + 96), V_TXT if v > 0 else V_DIM, center=True)
            self.hits.append((g.logical_rect(cell), lambda i=i: self.mt_select(i)))

    # ---------- tab TEST ĐỘNG CƠ: cột phải — thanh trượt ----------
    def render_mt_ctrl(self, g):
        x0, x1 = RIGHT_X + 14, RIGHT_X + RIGHT_W - 14
        card(g, RIGHT_X, RIGHT_W, "ĐIỀU KHIỂN")
        locked = self.mt_lock_reason()
        # nút KHOÁ / MỞ KHOÁ: khi khoá, cả 4 động cơ luôn = 0 dù kéo thanh trượt
        lk = pygame.Rect(x0, CARD_Y + 42, x1 - x0, 38)
        if self.mt_locked:
            button(g, "mb", lk, "ĐANG KHOÁ  ·  bấm để mở", self.hits, self.mt_toggle_lock,
                   active=True, color=(150, 40, 40))
        else:
            button(g, "mb", lk, "ĐÃ MỞ  ·  bấm để khoá", self.hits, self.mt_toggle_lock,
                   active=True, color=(30, 140, 80))
        top, sh, sw = CARD_Y + 134, 178, 30
        sel = self.mt_sel
        for k in range(5):
            cx = x0 + 22 + k * 52
            r = pygame.Rect(cx - sw // 2, top, sw, sh)
            if k < 4:
                name, _, spin, _ = MOTORS[k]
                g.text("s", spin, (cx, top - 14), CW_COL if spin == "CW" else CCW_COL, center=True)
                draw_vslider(g, r, self.mt[k], TEST_MAX_PCT, name, FG, not locked, self.slider_hits, k,
                             selected=len(sel) == 1 and sel[0] == k)
            else:
                g.line(FRAME, (cx - 26, top - 40), (cx - 26, top + sh + 44))
                g.text("s", "cả 4", (cx, top - 14), DIM, center=True)
                draw_vslider(g, r, min(self.mt), TEST_MAX_PCT, "ALL", WARN, not locked, self.slider_hits, 4,
                             selected=len(sel) == 4)
        sel_name = "cả 4" if len(sel) == 4 else MOTORS[sel[0]][0]
        g.text("s", f"Đang chọn: {sel_name}  ·  bấm thanh trượt để đổi", (x0, top + sh + 56), DIM)

        y = top + sh + 80
        bw = 72
        button(g, "mb", (x0, y, bw, 40), f"−{BUMP_STEP} %", self.hits, lambda: self.mt_bump(-BUMP_STEP),
               enabled=not locked)
        mid = pygame.Rect(x0 + bw + 8, y, x1 - x0 - 2 * bw - 16, 40)
        g.rect(SUNK, mid, radius=7)
        g.rect(ACCENT, mid, 1, radius=7)
        cur = min(self.mt[i] for i in sel)
        txt = f"{sel_name if len(sel) == 1 else 'Cả 4'} · {cur:.0f}%"
        g.text("m", txt, mid.center, FG if not locked else DISABLED_FG, center=True)
        button(g, "mb", (x1 - bw, y, bw, 40), f"+{BUMP_STEP} %", self.hits, lambda: self.mt_bump(+BUMP_STEP),
               enabled=not locked)
        y += 48
        button(g, "mb", (x0, y, x1 - x0, 46), "DỪNG TẤT CẢ", self.hits,
               lambda: self.mt_stop("Đã DỪNG tất cả động cơ"), active=True, color=BAD)
        y += 58
        hint = self.net_hint or self.uart_hint or (f"Lỗi: {self.link.error}" if self.link.error else "")
        if locked and not hint and not self.mt_locked:
            hint = locked
        if hint:
            for ln in wrap_text(g, "s", hint, x1 - x0, 3):
                g.text("s", ln, (x0, y), BAD if hint is not locked else WARN)
                y += 18
            y += 4
        room = int((CARD_Y + CARD_H - 8 - y) // 20)
        if time.monotonic() < self.msg_until and room > 0:
            for ln in wrap_text(g, "s", self.msg_text, x1 - x0, min(4, room)):
                g.text("s", ln, (x0, y), WARN)
                y += 20

    # ---------- vẽ: toàn màn hình ----------
    def render(self, surf, motors, kd):
        g = self.g
        g.begin(surf)
        self.hits = []
        self.slider_hits = []
        draw_app_bg(g)
        self.render_top(g)
        if self.tab == "motor":
            self.render_mt_safety(g)
            self.render_mt_model(g, motors)
            self.render_mt_ctrl(g)
        else:
            self.render_imu(g)
            self.render_model(g, motors)
            self.render_cmd(g)

    # ---------- vòng lặp ----------
    def handle_key(self, k):
        st = self.st
        if k == pygame.K_F6:
            self.set_tab("fly")
            return
        if k == pygame.K_F7:
            self.set_tab("motor")
            return
        if self.tab == "motor":
            if k == pygame.K_SPACE:
                self.mt_stop("Đã DỪNG tất cả động cơ")
                return
            if k in (pygame.K_1, pygame.K_2, pygame.K_3, pygame.K_4):
                self.mt_select(k - pygame.K_1)
                return
            if k == pygame.K_t:
                self.mt_select(4)
                return
            if k == pygame.K_k:
                self.mt_toggle_lock()
                return
            if k in (pygame.K_PAGEUP, pygame.K_RIGHTBRACKET):
                self.mt_bump(+BUMP_STEP)
                return
            if k in (pygame.K_PAGEDOWN, pygame.K_LEFTBRACKET):
                self.mt_bump(-BUMP_STEP)
                return
            if k == pygame.K_l:
                self.mt_seq_start()
                return
            if k in (pygame.K_r, pygame.K_h):
                self.say("Đang ở tab TEST ĐỘNG CƠ — về tab BAY để ARM / đặt hướng")
                return
        if k == pygame.K_SPACE:
            st["armed"], st["thr"] = False, 0.0
            self.say("DỪNG KHẨN CẤP: đã DISARM, ga = 0")
        elif k == pygame.K_r:
            imu = self.link.imu
            if st["armed"]:
                self.disarm()
                self.say("Đã DISARM")
            elif not self.link.is_open:
                self.say("Chưa kết nối — chọn kênh rồi bấm Kết nối")
            elif imu and imu["cal_state"]:
                self.say("Đang hiệu chuẩn — chờ xong mới ARM được")
            elif st["thr"] > ARM_THR_LIMIT:
                self.say("Giảm ga về 0 (giữ S) trước khi ARM")
            else:
                st["armed"] = True
                self.say("ĐÃ ARM — cẩn thận!")
        elif k == pygame.K_h:
            self.set_ref_heading()
        elif k == pygame.K_v:
            self.cam = list(CAM_DEFAULT)
        elif k == pygame.K_F1:
            self.set_mode("wifi")
        elif k == pygame.K_F2:
            self.set_mode("uart")
        elif k == pygame.K_F3:
            self.step_port(+1)
        elif k == pygame.K_F4:
            self.step_baud()
        elif k == pygame.K_F5:
            self.rescan()
        elif k == pygame.K_F11:
            self.toggle_fullscreen()
        elif k in (pygame.K_EQUALS, pygame.K_PLUS, pygame.K_KP_PLUS):
            self.zoom_step(+1)
        elif k in (pygame.K_MINUS, pygame.K_KP_MINUS):
            self.zoom_step(-1)
        elif k in (pygame.K_0, pygame.K_KP0):
            self.set_zoom(self.zoom0)
        elif k in (pygame.K_RETURN, pygame.K_KP_ENTER):
            self.toggle_connect()

    def update_telemetry_state(self):
        now = time.monotonic()
        if now - self._tc_t >= 1.0:                      # đếm tần số telemetry
            self.telem_hz = (self.link.telem_count - self._tc_prev) / (now - self._tc_t)
            self._tc_prev, self._tc_t = self.link.telem_count, now
        tm = self.link.imu
        if tm is None:
            return
        cs = tm["cal_state"]
        if self.prev_cal and not cs:                     # vừa hiệu chuẩn xong
            name = CAL_NAMES.get(self.prev_cal, "")
            if tm["cal_failed"]:
                why = {1: "drone bị rung/xoay — giữ yên rồi thử lại",
                       3: "xoay chưa đủ nhiều hướng — vừa xoay vừa nghiêng/lật",
                       2: "không đọc được IMU",
                       4: "giữ phẳng chưa yên, không nâng phía trước (M1–M4) lên ≥20° trong 25 s, "
                          "hoặc trục đo được khác cấu hình trong firmware — xem log ESP"}.get(self.prev_cal, "")
                self.say(f"{name.capitalize()} LỖI: {why}", 10)
            elif self.prev_cal == 4:
                self.say("Đã lưu hướng gắn IMU + mặt phẳng 0 ✓. Tiếp theo: hiệu chuẩn La bàn.", 8)
            elif self.prev_cal == 3:
                self.say("La bàn xong ✓ (đã tự nhận hướng gắn HMC5883L). 0° = mũi M1–M4 chỉ Bắc.", 8)
            else:
                self.say(f"Hiệu chuẩn {name} xong ✓", 5)
        self.prev_cal = cs
        if cs and self.st["armed"]:
            self.disarm("ESP đang hiệu chuẩn → đã DISARM")

    def run(self):
        dpi = windows_dpi_scale()                 # phải gọi trước khi tạo cửa sổ
        pygame.init()
        self.zoom0 = max(0.5, min(dpi, self.max_zoom()))
        pygame.display.set_mode((int(W * self.zoom0), int(H * self.zoom0)), pygame.RESIZABLE)
        pygame.display.set_caption("SPARC LAB — Drone Controller (WiFi / UART)")
        pygame.key.stop_text_input()              # tắt bộ gõ (IME) cho cửa sổ app: phím đi thẳng vào app
        self.keys = start_key_hook()              # Windows: đọc phím vật lý, không bị Unikey/EVKey nuốt
        if sys.platform == "win32" and self.keys is None:
            self.say("Nếu W/A/S/D bị khựng: tắt bộ gõ tiếng Việt (Unikey/EVKey) khi điều khiển", 8)
        edge_keys = {"r": pygame.K_r, "h": pygame.K_h, "v": pygame.K_v,
                     "k": pygame.K_k, "t": pygame.K_t, "l": pygame.K_l,
                     "1": pygame.K_1, "2": pygame.K_2, "3": pygame.K_3, "4": pygame.K_4}
        clock = pygame.time.Clock()
        st = self.st

        if self.mode == "wifi" or self.port_dev:
            self.connect()
        else:
            self.say("Không thấy cổng COM nào. Cắm ESP rồi bấm Quét", 5)

        send_period = 1.0 / SEND_HZ
        send_acc = 0.0
        last = time.monotonic()
        running = True
        try:
            while running:
                now = time.monotonic()
                dt = min(now - last, 0.1)
                last = now

                for ev in pygame.event.get():
                    if ev.type == pygame.QUIT:
                        running = False
                    elif ev.type == pygame.KEYDOWN:
                        if ev.key == pygame.K_ESCAPE:
                            if self.fullscreen:
                                self.toggle_fullscreen()      # Esc thoát toàn màn hình trước
                            else:
                                running = False
                        elif self.keys and ev.key in edge_keys.values():
                            pass                                  # R/H/V lấy từ hook (tránh xử lý 2 lần)
                        else:
                            self.handle_key(ev.key)
                    elif ev.type == getattr(pygame, "WINDOWFOCUSGAINED", -1) and self.keys:
                        self.keys.reinstall()                     # đứng lại trước bộ gõ trong chuỗi hook
                    elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                        lp = self.g.to_logical(ev.pos)
                        sl = next((h for h in self.slider_hits if h[0].collidepoint(lp)), None)
                        if sl:
                            self._sdrag = (sl[1], sl[2])            # bắt đầu kéo thanh trượt động cơ
                            self.mt_drag_to(lp)
                            continue
                        for rect, action in self.hits:
                            if rect.collidepoint(lp):
                                action()
                                break
                        else:
                            if pygame.Rect(MID_X, CARD_Y, MID_W, CARD_H).collidepoint(lp):
                                self._drag = True                # bắt đầu kéo xoay góc nhìn 3D
                    elif ev.type == pygame.MOUSEBUTTONUP and ev.button == 1:
                        self._drag = None
                        self._sdrag = None
                    elif ev.type == pygame.MOUSEMOTION and self._sdrag:
                        self.mt_drag_to(self.g.to_logical(ev.pos))
                    elif ev.type == pygame.MOUSEMOTION and self._drag:
                        dx, dy = ev.rel[0] / self.g.s, ev.rel[1] / self.g.s
                        self.cam[0] = (self.cam[0] - dx * 0.4) % 360
                        self.cam[1] = max(-5.0, min(85.0, self.cam[1] + dy * 0.3))
                    elif ev.type == pygame.MOUSEWHEEL:
                        mp = self.g.to_logical(pygame.mouse.get_pos())
                        sl = next((h for h in self.slider_hits if h[0].collidepoint(mp)), None)
                        if pygame.key.get_mods() & pygame.KMOD_CTRL:
                            self.zoom_step(+1 if ev.y > 0 else -1)   # Ctrl + lăn chuột: phóng to cửa sổ
                        elif sl:                                      # lăn trên thanh trượt: ±1 %
                            cur = min(self.mt) if sl[1] == 4 else self.mt[sl[1]]
                            self.mt_set(sl[1], cur + ev.y)
                        elif pygame.Rect(MID_X, CARD_Y, MID_W, CARD_H).collidepoint(
                                self.g.to_logical(pygame.mouse.get_pos())):
                            self.cam[2] = max(420.0, min(1600.0, self.cam[2] * (0.9 ** ev.y)))

                # ---- phím giữ liên tục ----
                focused = pygame.key.get_focused()
                if self.keys:                             # Windows: phím vật lý từ hook
                    self.keys.hwnd = pygame.display.get_wm_info().get("window")
                    for name in self.keys.pop_events():
                        self.handle_key(edge_keys[name])
                    held = self.keys.held() if focused else set()
                    kd = {n: n in held for n in ("up", "down", "left", "right", "w", "s", "a", "d")}
                else:
                    pressed = pygame.key.get_pressed() if focused else None

                    def down(k):
                        return bool(pressed is not None and pressed[k])

                    kd = {"up": down(pygame.K_UP), "down": down(pygame.K_DOWN),
                          "left": down(pygame.K_LEFT), "right": down(pygame.K_RIGHT),
                          "w": down(pygame.K_w), "s": down(pygame.K_s),
                          "a": down(pygame.K_a), "d": down(pygame.K_d)}

                if self.tab == "motor":                   # tab test: không dùng cần lái
                    kd = dict.fromkeys(kd, False)
                tgt_pitch = (-STICK_MAX if kd["up"] else 0) + (STICK_MAX if kd["down"] else 0)
                tgt_roll = (-STICK_MAX if kd["left"] else 0) + (STICK_MAX if kd["right"] else 0)
                tgt_yaw = (-STICK_MAX if kd["a"] else 0) + (STICK_MAX if kd["d"] else 0)
                st["pitch"] = approach(st["pitch"], tgt_pitch, dt)
                st["roll"] = approach(st["roll"], tgt_roll, dt)
                st["yaw"] = approach(st["yaw"], tgt_yaw, dt)
                st["thr"] = min(1000.0, max(0.0, st["thr"] + THR_RATE * dt * (kd["w"] - kd["s"])))
                # hướng mô phỏng (chỉ dùng khi chưa có IMU)
                self.sim_heading = (self.sim_heading + st["yaw"] / 500 * MODEL_YAW_DPS * dt) % 360.0

                # ---- nhận ACK, telemetry, log & xử lý trạng thái drone ----
                err = self.link.poll()
                if err:
                    self.on_link_lost(err)
                link = self.link
                self.check_boot()
                self.update_telemetry_state()
                self.diagnose_wifi()
                self.diagnose_uart()
                if self.tab == "motor":
                    self.mt_seq_update(now)
                    self.mt_safety()
                if link.connected:
                    if link.busy and st["armed"]:
                        self.disarm(f"ESP đang được lái qua {link.drone_src} → lệnh bị bỏ qua, đã DISARM")
                    elif link.status & ST_FAILSAFE:
                        if link.status & ST_ARMED:
                            self.say("Drone đang FAILSAFE: tự giảm ga. SPACE = cắt động cơ ngay", 0.5)
                        elif st["armed"]:
                            self.disarm("Drone đã FAILSAFE → DISARM. Kiểm tra rồi ARM lại (R)")

                # ---- gửi lệnh ----
                send_acc += dt
                if send_acc >= send_period:
                    if self.tab == "motor":
                        err = link.send_test(self.mt)        # cũng là heartbeat: ngừng gửi 0.3 s -> ESP tự dừng
                    else:
                        extra = self.cal_flags if now < self.cal_until else 0
                        err = link.send(st["armed"], st["thr"], st["roll"], st["pitch"], st["yaw"], extra)
                    if err:
                        self.on_link_lost(err)
                    send_acc = 0.0 if send_acc > 3 * send_period else send_acc - send_period

                if self.tab == "motor":
                    motors = [ESC_MIN_US + v * 10 for v in self.mt]
                else:
                    motors = mix_preview(st["armed"], st["thr"], st["roll"], st["pitch"], st["yaw"])
                self.update_props(motors, dt)
                self.render(pygame.display.get_surface(), motors, kd)
                pygame.display.flip()
                clock.tick(120)
        finally:
            self.link.close()                    # luôn gửi DISARM khi thoát
            pygame.quit()


def main():
    ap = argparse.ArgumentParser(description="SPARC LAB — điều khiển drone ESP32-S3 qua WiFi (UDP) hoặc UART")
    ap.add_argument("--link", choices=["wifi", "uart"], default="wifi", help="kênh lúc khởi động")
    ap.add_argument("--ip", default=DEFAULT_IP, help="IP của drone (mặc định 192.168.4.1)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="UDP port (mặc định 4210)")
    ap.add_argument("--serial", default=None, help="cổng COM, vd. COM5 hoặc /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200, help="baud UART (mặc định 115200)")
    args = ap.parse_args()
    if args.baud not in BAUDS:
        BAUDS.insert(0, args.baud)
    if args.link == "uart" and serial is None:
        ap.error("UART cần pyserial:  pip install pyserial")
    App(args).run()


if __name__ == "__main__":
    main()