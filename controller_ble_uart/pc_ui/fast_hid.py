"""
ESP32-S3 Binary Fast-Path HID SDK (921600 bps, Zero-ACK Fire-and-Forget)
Frame Format: [0xAA][0x55][LEN][PAYLOAD...][XOR_CHK]  where XOR_CHK = LEN ^ payload[0] ^ ...
"""
import ctypes
from datetime import datetime
import json
import math
import os
import queue
import random
import re
import struct
import threading
import time
import urllib.request
import serial

_ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")

BAUDRATE = 921600

# Sub-Opcodes
OP_MOUSE_MOVE    = 0x01  # <Bhh  (5B)
OP_MOUSE_WHEEL   = 0x02  # <Bb   (2B)
OP_MOUSE_MOV_WHL = 0x03  # <Bhhb (6B)
OP_KEY_PRESS     = 0x04  # <BB   (2B)
OP_KEY_RELEASE   = 0x05  # <BB   (2B)
OP_SET_VAR       = 0x06  # <BBi  (6B)
OP_RELEASE_ALL   = 0x07  # <B    (1B)
OP_SET_DPI       = 0x08  # <BH   (3B) pct 10..500

# Common HID / Virtual Key Codes
KEY = {
    "A": 0x04, "B": 0x05, "C": 0x06, "D": 0x07, "E": 0x08, "F": 0x09, "G": 0x0A,
    "H": 0x0B, "I": 0x0C, "J": 0x0D, "K": 0x0E, "L": 0x0F, "M": 0x10, "N": 0x11,
    "O": 0x12, "P": 0x13, "Q": 0x14, "R": 0x15, "S": 0x16, "T": 0x17, "U": 0x18,
    "V": 0x19, "W": 0x1A, "X": 0x1B, "Y": 0x1C, "Z": 0x1D,
    "1": 0x1E, "2": 0x1F, "3": 0x20, "4": 0x21, "5": 0x22,
    "6": 0x23, "7": 0x24, "8": 0x25, "9": 0x26, "0": 0x27,
    "ENTER": 0x28, "ESC": 0x29, "BACKSPACE": 0x2A, "TAB": 0x2B, "SPACE": 0x2C,
    "F1": 0x3A, "F2": 0x3B, "F3": 0x3C, "F4": 0x3D, "F5": 0x3E, "F6": 0x3F,
    "F7": 0x40, "F8": 0x41, "F9": 0x42, "F10": 0x43, "F11": 0x44, "F12": 0x45,
    "RIGHT": 0x4F, "LEFT": 0x50, "DOWN": 0x51, "UP": 0x52,
    "LCTRL": 0xE0, "LSHIFT": 0xE1, "LALT": 0xE2, "LWIN": 0xE3,
    "RCTRL": 0xE4, "RSHIFT": 0xE5, "RALT": 0xE6, "RWIN": 0xE7,
    "M_LEFT": 0xF0, "M_RIGHT": 0xF1, "M_MIDDLE": 0xF2, "M_BACK": 0xF3, "M_FORWARD": 0xF4,
    "WHEEL_UP": 0xF5, "WHEEL_DOWN": 0xF6,
}


def resolve_code(key) -> int:
    if isinstance(key, int):
        return key & 0xFF
    s = str(key).strip().upper()
    if s in KEY:
        return KEY[s]
    if s.startswith("0X"):
        return int(s, 16) & 0xFF
    return int(s, 16) & 0xFF


def _sleep_until(deadline: float) -> None:
    # High-resolution deadline sleeper avoiding Windows 15.6ms timer overshoot
    while True:
        rem = deadline - time.perf_counter()
        if rem <= 0.0:
            break
        if rem > 0.004:
            time.sleep(rem * 0.5)
        elif rem > 0.001:
            time.sleep(0.0005)


def generate_human_trajectory(
    dx: int,
    dy: int,
    duration: float = None,
    step_sec: float = 0.008,
    arc_scale: float = 0.12,
    jitter: float = 0.8,
    overshoot: bool = True,
) -> list:
    # Generate realistic human mouse delta steps [(step_dx, step_dy, dt_sec), ...]
    # guaranteed to sum 100% exactly to (int(dx), int(dy)).
    tx = int(round(dx))
    ty = int(round(dy))
    dist = math.hypot(tx, ty)
    if dist == 0.0:
        return []
    if dist <= 2.5:
        return [(tx, ty, max(0.004, float(step_sec)))]

    if duration is None:
        base_dur = 0.055 + 0.068 * math.log2(dist / 12.0 + 1.0)
        duration = base_dur * random.uniform(0.88, 1.15)
    duration = max(step_sec * 2.0, float(duration))
    n_steps = max(2, int(round(duration / step_sec)))

    nx = -ty / dist
    ny = tx / dist

    arc_sign = random.choice((-1.0, 1.0))
    arc_amp = min(85.0, dist * float(arc_scale) * random.uniform(0.35, 1.15)) * arc_sign
    s_curve = random.uniform(0.25, 0.95) * random.choice((1.0, 1.0, -0.35))

    over_x = over_y = 0.0
    if overshoot and dist >= 80.0 and random.random() < 0.28:
        ov_mag = min(14.0, max(2.0, dist * random.uniform(0.015, 0.04)))
        ov_ang = math.atan2(ty, tx) + random.uniform(-0.35, 0.35)
        over_x = math.cos(ov_ang) * ov_mag
        over_y = math.sin(ov_ang) * ov_mag

    skew = random.uniform(0.80, 0.96)
    wx = wy = 0.0
    sent_x = sent_y = 0
    steps = []

    for i in range(1, n_steps + 1):
        u = i / n_steps
        if i == n_steps:
            ix = tx - sent_x
            iy = ty - sent_y
        else:
            ut = u ** skew
            s = ut * ut * ut * (10.0 + ut * (-15.0 + 6.0 * ut))
            lat = 4.0 * s * (1.0 - s) * arc_amp * ((1.0 - s) + s_curve * s)

            env = math.sin(math.pi * u)
            wx = 0.65 * wx + random.gauss(0.0, float(jitter))
            wy = 0.65 * wy + random.gauss(0.0, float(jitter))

            ov_env = 0.0
            if over_x != 0.0 or over_y != 0.0:
                ov_env = math.exp(-((u - 0.88) / 0.07) ** 2) * env

            want_x = s * tx + nx * lat + wx * env + over_x * ov_env
            want_y = s * ty + ny * lat + wy * env + over_y * ov_env
            ix = int(round(want_x)) - sent_x
            iy = int(round(want_y)) - sent_y

        sent_x += ix
        sent_y += iy
        dt = (duration / n_steps) * random.uniform(0.85, 1.15)
        steps.append((ix, iy, dt))

    return steps


def build_frame(payload: bytes) -> bytes:
    n = len(payload)
    if n < 1 or n > 240:
        raise ValueError(f"Binary payload length must be 1..240 bytes (got {n})")
    chk = n
    for b in payload:
        chk ^= b
    return bytes((0xAA, 0x55, n)) + payload + bytes((chk,))


class BatchBuilder:
    def __init__(self, sender_fn=None):
        self._buf = bytearray()
        self._sender = sender_fn

    def move(self, dx: int, dy: int):
        dx = max(-32768, min(32767, int(dx)))
        dy = max(-32768, min(32767, int(dy)))
        self._buf += struct.pack("<Bhh", OP_MOUSE_MOVE, dx, dy)
        return self

    def wheel(self, delta: int):
        delta = max(-127, min(127, int(delta)))
        self._buf += struct.pack("<Bb", OP_MOUSE_WHEEL, delta)
        return self

    def move_wheel(self, dx: int, dy: int, wheel: int):
        dx = max(-32768, min(32767, int(dx)))
        dy = max(-32768, min(32767, int(dy)))
        wheel = max(-127, min(127, int(wheel)))
        self._buf += struct.pack("<Bhhb", OP_MOUSE_MOV_WHL, dx, dy, wheel)
        return self

    def press(self, key):
        self._buf += struct.pack("<BB", OP_KEY_PRESS, resolve_code(key))
        return self

    def release(self, key):
        self._buf += struct.pack("<BB", OP_KEY_RELEASE, resolve_code(key))
        return self

    def set_var(self, var_idx: int, val: int):
        self._buf += struct.pack("<BBi", OP_SET_VAR, var_idx & 0x1F, int(val))
        return self

    def release_all(self):
        self._buf += struct.pack("<B", OP_RELEASE_ALL)
        return self

    def set_dpi_scale(self, pct: int):
        pct = max(10, min(500, int(pct)))
        self._buf += struct.pack("<BH", OP_SET_DPI, pct)
        return self

    def to_frame(self) -> bytes:
        return build_frame(bytes(self._buf))

    def send(self):
        frame = self.to_frame()
        self._buf.clear()
        if self._sender:
            self._sender(frame)
        return frame


class FastHIDClient:
    """Direct COM Port Client (<0.2ms latency) or Shared Flask HTTP Mode"""

    def __init__(
        self,
        port: str = None,
        baudrate: int = BAUDRATE,
        flask_url: str = None,
        print_rx: bool = False,
        rx_prefix: str = None,
        strip_ansi: bool = True,
        reset_on_open: bool = False,
        on_rx=None,
    ):
        self.ser = None
        self.flask_url = flask_url.rstrip("/") if flask_url else None
        self.print_rx = bool(print_rx)
        self.rx_prefix = rx_prefix
        self.strip_ansi = bool(strip_ansi)
        self.on_rx = on_rx
        self._write_lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._rsp_queue = queue.Queue()
        self._stop_evt = threading.Event()
        self._rx_thread = None
        self._flask_last_seq = 0

        if port:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = baudrate
            ser.timeout = 0.03
            ser.write_timeout = 0.5
            ser.dtr = False
            ser.rts = False
            ser.open()
            self.ser = ser

        if self.print_rx or self.on_rx is not None:
            self._ensure_rx_thread()
        if reset_on_open and self.ser:
            self.reset_board()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()
        return False

    def _ensure_rx_thread(self):
        if self._rx_thread and self._rx_thread.is_alive():
            return
        self._stop_evt.clear()
        target = self._serial_rx_loop if self.ser else (self._flask_rx_loop if self.flask_url else None)
        if target:
            self._rx_thread = threading.Thread(target=target, name="FastHID_RX", daemon=True)
            self._rx_thread.start()

    def set_debug_rx(self, enabled: bool = True, rx_prefix: str = None):
        """Enable or disable live ESP32 RX printing at runtime."""
        if rx_prefix is not None:
            self.rx_prefix = rx_prefix
        self.print_rx = bool(enabled)
        if self.print_rx:
            self._ensure_rx_thread()

    def _format_prefix(self) -> str:
        if self.rx_prefix is not None:
            return self.rx_prefix
        now = datetime.now()
        return f"{now:%H:%M:%S}.{now.microsecond // 1000:03d} -> "

    def _emit_rx_line(self, line: str):
        out = _ANSI_RE.sub("", line) if self.strip_ansi else line
        if self.print_rx:
            print(f"{self._format_prefix()}{out}", flush=True)
        if self.on_rx is not None:
            try:
                self.on_rx(out)
            except Exception:
                pass

    def reset_board(self):
        """Pulse RTS on UART0 to reboot ESP32-S3 and stream full boot logs."""
        if not self.ser or not self.ser.is_open:
            return
        self._ensure_rx_thread()
        with self._write_lock:
            self.ser.dtr = False
            self.ser.rts = True
            time.sleep(0.08)
            self.ser.rts = False

    def _serial_rx_loop(self):
        buf = bytearray()
        last_rx_t = 0.0
        while not self._stop_evt.is_set():
            ser = self.ser
            if not ser or not ser.is_open:
                break
            try:
                waiting = ser.in_waiting
                chunk = ser.read(waiting if waiting > 0 else 1)
            except Exception:
                break
            if chunk:
                buf.extend(chunk)
                last_rx_t = time.monotonic()
                while True:
                    nl = buf.find(b"\n")
                    if nl == -1:
                        break
                    raw_line = bytes(buf[:nl])
                    del buf[: nl + 1]
                    line = raw_line.decode("utf-8", errors="replace").rstrip("\r")
                    clean = _ANSI_RE.sub("", line).strip()
                    if clean.startswith("@RSP:"):
                        try:
                            self._rsp_queue.put_nowait(json.loads(clean[5:]))
                        except Exception:
                            pass
                    self._emit_rx_line(line)
            elif buf and (time.monotonic() - last_rx_t) >= 0.08:
                line = bytes(buf).decode("utf-8", errors="replace").rstrip("\r")
                buf.clear()
                if line:
                    self._emit_rx_line(line)

    def _flask_rx_loop(self):
        while not self._stop_evt.is_set():
            if not self.print_rx and self.on_rx is None:
                time.sleep(0.2)
                continue
            try:
                url = f"{self.flask_url}/api/logs?since={self._flask_last_seq}"
                raw = urllib.request.urlopen(url, timeout=1.5).read()
                data = json.loads(raw.decode("utf-8"))
                if isinstance(data.get("last_seq"), int) and data["last_seq"] < self._flask_last_seq:
                    self._flask_last_seq = 0
                for it in data.get("logs") or []:
                    seq = int(it.get("seq", 0))
                    if seq > self._flask_last_seq:
                        self._flask_last_seq = seq
                    self._emit_rx_line(f"@PRINT:{json.dumps(it, ensure_ascii=False)}")
            except Exception:
                pass
            self._stop_evt.wait(0.25)

    def close(self):
        self._stop_evt.set()
        t = self._rx_thread
        self._rx_thread = None
        if t and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=0.3)
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass

    def send_frame(self, frame: bytes):
        if self.ser:
            with self._write_lock:
                self.ser.write(frame)
        elif self.flask_url:
            req = urllib.request.Request(
                f"{self.flask_url}/api/fast",
                data=json.dumps({"hex": frame.hex()}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            urllib.request.urlopen(req, timeout=1.0).read()
        else:
            raise RuntimeError("No serial port or flask_url configured")

    def send_cmd(self, cmd: str, timeout: float = 2.5) -> dict:
        """Send a text @CMD:<cmd> (e.g. STATUS, GET_DPI) and return parsed @RSP JSON."""
        if self.ser:
            self._ensure_rx_thread()
            with self._cmd_lock:
                while not self._rsp_queue.empty():
                    try:
                        self._rsp_queue.get_nowait()
                    except queue.Empty:
                        break
                payload = f"@CMD:{cmd.strip()}\n".encode("utf-8")
                with self._write_lock:
                    self.ser.write(payload)
                    self.ser.flush()
                try:
                    return self._rsp_queue.get(timeout=timeout)
                except queue.Empty as exc:
                    raise TimeoutError(f"Timeout waiting for @RSP of {cmd!r}") from exc
        elif self.flask_url:
            verb = cmd.strip().upper()
            if verb == "STATUS":
                raw = urllib.request.urlopen(f"{self.flask_url}/api/status", timeout=timeout).read()
                return json.loads(raw.decode("utf-8"))
            if verb == "GET_DPI":
                raw = urllib.request.urlopen(f"{self.flask_url}/api/dpi", timeout=timeout).read()
                return json.loads(raw.decode("utf-8"))
            raise NotImplementedError(f"send_cmd({cmd!r}) in Flask mode supports STATUS / GET_DPI")
        raise RuntimeError("No serial port or flask_url configured")

    def batch(self) -> BatchBuilder:
        return BatchBuilder(self.send_frame)

    def move(self, dx: int, dy: int):
        self.batch().move(dx, dy).send()

    def wheel(self, delta: int):
        self.batch().wheel(delta).send()

    def press(self, key):
        self.batch().press(key).send()

    def release(self, key):
        self.batch().release(key).send()

    def click(self, key="M_LEFT", hold_sec: float = 0.012):
        self.press(key)
        time.sleep(hold_sec)
        self.release(key)

    def set_var(self, var_idx: int, val: int):
        self.batch().set_var(var_idx, val).send()

    def release_all(self):
        self.batch().release_all().send()

    def set_dpi_scale(self, pct: int):
        self.batch().set_dpi_scale(pct).send()

    @staticmethod
    def get_cursor_pos() -> tuple:
        # Return current Windows screen cursor (x, y) via ctypes
        if os.name != "nt":
            raise NotImplementedError("get_cursor_pos() requires Windows OS")

        class _POINT(ctypes.Structure):
            _fields_ = [("x", ctypes.c_long), ("y", ctypes.c_long)]

        pt = _POINT()
        if not ctypes.windll.user32.GetCursorPos(ctypes.byref(pt)):
            raise OSError("GetCursorPos failed")
        return (int(pt.x), int(pt.y))

    def move_human(
        self,
        dx: int,
        dy: int,
        duration: float = None,
        step_sec: float = 0.008,
        arc_scale: float = 0.12,
        jitter: float = 0.8,
        overshoot: bool = True,
    ) -> float:
        # Move mouse relatively by (dx, dy) along a natural human curve
        steps = generate_human_trajectory(
            dx=dx,
            dy=dy,
            duration=duration,
            step_sec=step_sec,
            arc_scale=arc_scale,
            jitter=jitter,
            overshoot=overshoot,
        )
        if not steps:
            return 0.0
        t0 = time.perf_counter()
        deadline = t0
        for sx, sy, dt in steps:
            if sx != 0 or sy != 0:
                self.move(sx, sy)
            deadline += dt
            _sleep_until(deadline)
        return time.perf_counter() - t0

    def move_human_to(
        self,
        target_x: int,
        target_y: int,
        duration: float = None,
        tolerance_px: int = 2,
        max_corrections: int = 3,
        arc_scale: float = 0.12,
        jitter: float = 0.8,
    ) -> tuple:
        # Closed-loop human move to absolute Windows screen coordinates (target_x, target_y)
        tx, ty = int(target_x), int(target_y)
        for attempt in range(max(1, int(max_corrections) + 1)):
            cx, cy = self.get_cursor_pos()
            rem_x, rem_y = tx - cx, ty - cy
            if math.hypot(rem_x, rem_y) <= tolerance_px:
                break
            is_first = attempt == 0
            self.move_human(
                rem_x,
                rem_y,
                duration=duration if is_first else None,
                arc_scale=arc_scale if is_first else 0.04,
                jitter=jitter if is_first else 0.3,
                overshoot=is_first,
            )
            time.sleep(0.016)
        return self.get_cursor_pos()

    def click_human(
        self,
        key: str = "M_LEFT",
        hold_range: tuple = (0.045, 0.095),
        pre_delay: tuple = (0.015, 0.045),
    ):
        # Human-like click with natural reaction pre-delay and randomized finger hold time
        if pre_delay and pre_delay[1] > 0:
            time.sleep(random.uniform(pre_delay[0], pre_delay[1]))
        self.click(key=key, hold_sec=random.uniform(hold_range[0], hold_range[1]))

    def random_roam(
        self,
        radius_px: int = 180,
        moves: int = 3,
        pause_range: tuple = (0.08, 0.35),
        return_origin: bool = False,
    ):
        # Perform `moves` natural random human mouse wanders within `radius_px`
        net_x = net_y = 0
        count = max(1, int(moves))
        for i in range(count):
            if return_origin and i == count - 1 and count > 1:
                dx, dy = -net_x, -net_y
            else:
                ang = random.uniform(0.0, 2.0 * math.pi)
                mag = random.uniform(radius_px * 0.25, float(radius_px))
                dx = int(round(math.cos(ang) * mag))
                dy = int(round(math.sin(ang) * mag))
            net_x += dx
            net_y += dy
            self.move_human(dx, dy)
            if pause_range and pause_range[1] > 0:
                time.sleep(random.uniform(pause_range[0], pause_range[1]))
