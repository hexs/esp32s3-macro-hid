"""
ESP32-S3 Binary Fast-Path HID SDK (921600 bps, Zero-ACK Fire-and-Forget)
Frame Format: [0xAA][0x55][LEN][PAYLOAD...][XOR_CHK]  where XOR_CHK = LEN ^ payload[0] ^ ...
"""
from datetime import datetime
import json
import queue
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
