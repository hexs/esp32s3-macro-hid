import json
import queue
import threading
from collections import deque
from pathlib import Path

import hexss

hexss.check_packages('flask>=3.0.0', 'pyserial>=3.5', auto_install=True)

import serial
from flask import Flask, jsonify, request, send_from_directory
from serial.tools import list_ports

BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"
BAUDRATE = 921600

app = Flask(__name__, static_folder=str(STATIC_DIR), static_url_path="")


class SerialBridge:
    def __init__(self):
        self.lock = threading.RLock()
        self.cmd_lock = threading.Lock()
        self.ser = None
        self.port_name = None
        self.stop_evt = threading.Event()
        self.reader_thread = None
        self.rsp_queue = queue.Queue()
        self.print_logs = deque(maxlen=300)
        self.last_seq = 0
        self.last_err = ""

    def list_com_ports(self):
        ports = []
        for p in list_ports.comports():
            ports.append({
                "device": p.device,
                "description": p.description or p.device,
            })
        return ports

    def is_connected(self):
        with self.lock:
            return bool(self.ser and self.ser.is_open)

    def connect(self, port: str):
        self.disconnect()
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = BAUDRATE
        ser.timeout = 0.2
        ser.write_timeout = 2.0
        # ป้องกันบอร์ด ESP32-S3 รีเซ็ตเองตอนเปิดพอร์ต Serial
        ser.dtr = False
        ser.rts = False
        ser.open()

        with self.lock:
            self.ser = ser
            self.port_name = port
            self.last_err = ""
            self.stop_evt.clear()
            while not self.rsp_queue.empty():
                try:
                    self.rsp_queue.get_nowait()
                except queue.Empty:
                    break
            self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
            self.reader_thread.start()

    def disconnect(self):
        self.stop_evt.set()
        t = None
        with self.lock:
            t = self.reader_thread
            self.reader_thread = None
            if self.ser is not None:
                try:
                    if self.ser.is_open:
                        self.ser.close()
                except Exception:
                    pass
                self.ser = None
            self.port_name = None
        if t and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=1.0)

    def _reader_loop(self):
        while not self.stop_evt.is_set():
            ser = self.ser
            if not ser or not ser.is_open:
                break
            try:
                raw = ser.readline()
            except Exception as exc:
                self.last_err = str(exc)
                break
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            if line.startswith("@RSP:"):
                try:
                    self.rsp_queue.put(json.loads(line[5:]))
                except Exception:
                    pass
            elif line.startswith("@PRINT:"):
                try:
                    item = json.loads(line[7:])
                    with self.lock:
                        self.print_logs.append(item)
                        seq = int(item.get("seq", 0))
                        if seq > self.last_seq:
                            self.last_seq = seq
                except Exception:
                    pass

    def send_cmd(self, cmd_line: str, timeout: float = 3.0):
        with self.cmd_lock:
            if not self.is_connected():
                raise RuntimeError("Serial port is not connected")
            while not self.rsp_queue.empty():
                try:
                    self.rsp_queue.get_nowait()
                except queue.Empty:
                    break
            payload = (f"@CMD:{cmd_line}\n").encode("utf-8")
            with self.lock:
                self.ser.write(payload)
                self.ser.flush()
            try:
                return self.rsp_queue.get(timeout=timeout)
            except queue.Empty as exc:
                raise TimeoutError(f"ESP32-S3 did not reply to '@CMD:{cmd_line.split()[0]}'") from exc

    def send_raw_bytes(self, raw_bytes: bytes):
        with self.lock:
            if not self.ser or not self.ser.is_open:
                raise RuntimeError('Serial port is not connected')
            self.ser.write(raw_bytes)

    def get_logs_since(self, since: int):
        with self.lock:
            logs = [it for it in self.print_logs if int(it.get("seq", 0)) > since]
            return {"last_seq": self.last_seq, "logs": logs}

    def clear_local_logs(self):
        with self.lock:
            self.print_logs.clear()


bridge = SerialBridge()


@app.route("/")
def index():
    return send_from_directory(STATIC_DIR, "index.html")


@app.route("/api/serial/ports", methods=["GET"])
def api_serial_ports():
    return jsonify({
        "connected": bridge.is_connected(),
        "port": bridge.port_name,
        "ports": bridge.list_com_ports(),
        "last_err": bridge.last_err,
    })


@app.route("/api/serial/connect", methods=["POST"])
def api_serial_connect():
    data = request.get_json(silent=True) or {}
    port = (data.get("port") or "").strip()
    if not port:
        return jsonify({"ok": False, "err": "กรุณาเลือกพอร์ต COM"}), 400
    try:
        bridge.connect(port)
        return jsonify({"ok": True, "port": port})
    except Exception as exc:
        return jsonify({"ok": False, "err": str(exc)}), 500


@app.route("/api/serial/disconnect", methods=["POST"])
def api_serial_disconnect():
    bridge.disconnect()
    return jsonify({"ok": True})


@app.route("/api/get", methods=["GET"])
def api_get():
    if not bridge.is_connected():
        return jsonify({"ok": False, "err": "ยังไม่ได้เชื่อมต่อพอร์ต COM"}), 503
    try:
        rsp = bridge.send_cmd("GET", timeout=3.0)
        return jsonify(rsp.get("rules", []))
    except Exception as exc:
        return jsonify({"ok": False, "err": str(exc)}), 504


@app.route("/api/save", methods=["POST"])
def api_save():
    if not bridge.is_connected():
        return "ยังไม่ได้เชื่อมต่อพอร์ต COM", 503
    raw = request.get_data(as_text=True).strip()
    try:
        # ทำให้เป็น JSON บรรทัดเดียวเพื่อส่งผ่านโปรโตคอล @CMD:SAVE
        compact = json.dumps(json.loads(raw), separators=(",", ":"), ensure_ascii=False)
        rsp = bridge.send_cmd(f"SAVE {compact}", timeout=5.0)
        if not rsp.get("ok"):
            return rsp.get("err", "Save failed"), 400
        return "OK", 200
    except Exception as exc:
        return str(exc), 500


@app.route("/api/status", methods=["GET"])
def api_status():
    if not bridge.is_connected():
        return jsonify({"serial_connected": False, "ble_connected": False, "port": None})
    try:
        rsp = bridge.send_cmd("STATUS", timeout=2.0)
        rsp["serial_connected"] = True
        rsp["port"] = bridge.port_name
        return jsonify(rsp)
    except Exception as exc:
        return jsonify(
            {"serial_connected": True, "ble_connected": False, "port": bridge.port_name, "err": str(exc)}), 504


@app.route("/api/dpi", methods=["GET", "POST"])
def api_dpi():
    if not bridge.is_connected():
        return jsonify({"ok": False, "err": "ยังไม่ได้เชื่อมต่อพอร์ต COM"}), 503
    if request.method == "GET":
        try:
            rsp = bridge.send_cmd("GET_DPI", timeout=2.5)
            return jsonify(rsp)
        except Exception as exc:
            return jsonify({"ok": False, "err": str(exc)}), 504
    try:
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            return jsonify({"ok": False, "err": "JSON payload must be an object"}), 400
        compact = json.dumps(data, separators=(",", ":"), ensure_ascii=False)
        rsp = bridge.send_cmd(f"SET_DPI {compact}", timeout=3.5)
        if not rsp.get("ok"):
            return jsonify(rsp), 400
        return jsonify(rsp)
    except Exception as exc:
        return jsonify({"ok": False, "err": str(exc)}), 500


@app.route("/api/fast", methods=["POST"])
def api_fast():
    if not bridge.is_connected():
        return jsonify({"ok": False, "err": "Serial port not connected"}), 503
    data = request.get_json(silent=True) or {}
    try:
        raw = bytes.fromhex((data.get("hex") or "").strip())
        bridge.send_raw_bytes(raw)
        return jsonify({"ok": True, "len": len(raw)})
    except Exception as exc:
        return jsonify({"ok": False, "err": str(exc)}), 400


@app.route("/api/logs", methods=["GET"])
def api_logs():
    since = request.args.get("since", default=0, type=int)
    return jsonify(bridge.get_logs_since(since))


@app.route("/api/logs/clear", methods=["POST"])
def api_logs_clear():
    bridge.clear_local_logs()
    if bridge.is_connected():
        try:
            bridge.send_cmd("CLEAR_LOGS", timeout=2.0)
        except Exception:
            pass
    return "OK", 200


if __name__ == "__main__":
    print("==========================================================")
    print("🚀 ESP32-S3 KeyScript Studio (UART Mode) -> http://127.0.0.1:5000")
    print("==========================================================")
    app.run(host="127.0.0.1", port=5000, debug=False, threaded=True)
