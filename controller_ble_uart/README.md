# ESP32-S3 USB Host to Pure BLE HID Controller (`controller_ble_uart`)

ระบบรับสัญญาณคีย์บอร์ดและเมาส์จริงผ่านพอร์ต **USB OTG (Host)** ประมวลผลด้วยเอนจิน **Slim KeyScript VM v2 (Pure RISC)** และส่งสัญญาณไร้สายความหน่วงต่ำออกทาง **Bluetooth Low Energy (BLE HID)** ไปยังคอมพิวเตอร์ โดยตัดระบบ Wi-Fi ออก 100% เพื่อให้คลื่นความถี่ 2.4 GHz เป็นของ BLE ล้วน พร้อมช่องทางสื่อสารผ่านสาย **UART0 (`921600 bps`)** สำหรับตั้งค่าผ่านหน้าเว็บ **KeyScript Studio (Flask UI)** และส่งคำสั่งควบคุมแบบ **Binary Fast-Path** ความเร็วสูง

---

## 1. โครงสร้างไฟล์ในโปรเจกต์

```text
Projects/
├── run_build_flash.py                 # สคริปต์อัตโนมัติสำหรับ Build, Flash และเปิด Monitor (921600 bps)
└── controller_ble_uart/
    ├── README.md                      # เอกสารสรุปสถาปัตยกรรม โปรโตคอล และคู่มือการใช้งาน
    ├── CMakeLists.txt
    ├── partitions.csv                 # ตารางพาร์ติชัน (NVS 24KB + Factory App 3MB)
    ├── sdkconfig.defaults             # ตั้งค่า CPU 240MHz, Tick 1000Hz, ปิด Wi-Fi, UART0 921600 bps
    ├── main/
    │   ├── CMakeLists.txt
    │   ├── idf_component.yml          # Dependencies: usb_host_hid, cjson
    │   └── main.c                     # เฟิร์มแวร์หลัก (USB Host + Slim VM v2 + BLE HID + Dual UART Engine)
    └── pc_ui/
        ├── requirements.txt           # ไลบรารีฝั่ง PC (flask, pyserial)
        ├── server.py                  # Flask Server + Serial Bridge (dtr=False, rts=False)
        ├── fast_hid.py                # Python Binary Fast-Path SDK สำหรับสคริปต์อัตโนมัติบน PC
        └── static/
            ├── index.html             # หน้าเว็บ KeyScript Studio + แถบควบคุมพอร์ต COM
            ├── style.css
            └── app.js                 # ตัวจำลองคีย์บอร์ด/เมาส์ + ตัวตรวจสอบไวยากรณ์ Slim KeyScript v2
```

---

## 2. หลักการทำงานและสถาปัตยกรรมระบบ (System Architecture)

บอร์ด **ESP32-S3** รุ่นที่มีพอร์ต USB แยก 2 ช่อง แบ่งหน้าที่ฮาร์ดแวร์และแกนประมวลผล (Dual-Core Isolation) อย่างชัดเจนเพื่อป้องกันการแย่งทรัพยากรระหว่าง USB และ Bluetooth:

### 2.1 การใช้พอร์ตบนบอร์ด ESP32-S3
1. **พอร์ต USB OTG (USB Host):** ต่อเข้ากับเมาส์หรือคีย์บอร์ดจริง (หรือต่อร่วมกันผ่าน USB Hub)
2. **พอร์ต UART (USB-to-UART / COM Port):** ต่อสายเข้ากับ PC สำหรับจ่ายไฟเลี้ยงบอร์ด แฟลชโปรแกรม ตั้งค่าสคริปต์ ดูข้อความ `print` สด และรับคำสั่งควบคุมแบบ Binary
3. **คลื่นวิทยุ 2.4 GHz (Pure BLE HID):** เชื่อมต่อ Bluetooth กับ PC ในชื่ออุปกรณ์ `ESP32S3_Macro_HID` โดยปิดโมดูล Wi-Fi และ Software Coexistence ทั้งหมด (0% RF Interference)

### 2.2 การแบ่งภาระงานแยกคอร์ (Core & Task Priority Allocation)

| Task / โมดูล | Core | Priority | หน้าที่หลัก |
| :--- | :---: | :---: | :--- |
| `usb_events` (`usb_lib_task`) | **Core 1** | 23 | ดูแล USB Host Library และ Interrupt ของตัวรับส่งสัญญาณ DWC2 |
| `hid_host_driver` | **Core 1** | 22 | รับแพ็กเก็ต Raw HID จากคีย์บอร์ดและเมาส์จริง ส่งเข้า Bitmap Diff & VM |
| Bluetooth Controller & Bluedroid | **Core 0** | High | จัดการสแต็ก BLE GATT / GAP และการเข้ารหัส |
| `ble_mouse_tx_task` | **Core 0** | 19 | ส่งรายงานเมาส์ออก BLE (คลิกส่งทันที 0 ms / ขยับคุมจังหวะ 7000 us) |
| `uart_rx_fast` (`uart_rx_task`) | **Core 0** | 18 | ตื่นจาก UART Event Queue ทันทีเพื่อแยกเฟรม Binary (`0xAA 0x55`) และ `@CMD:` |
| `script_worker` | **Core 0** | 10 | รันลูป `while` และคำสั่ง `delay` ของ KeyScript แบบ Asynchronous (สูงสุด 8 ปุ่มพร้อมกัน) |
| `uart_cmd` & `uart_print` | **Core 0** | 4 | ประมวลผลคำสั่ง JSON (`GET`/`SAVE`), เขียน NVS Flash และดันข้อความ `@PRINT:` ออกสาย |

### 2.3 กลไกความลื่นของเมาส์ (Zero-Loss Mouse Pipeline)
* **Native 16-bit USB Mouse Mode:** เฟิร์มแวร์บังคับ Boot Protocol เฉพาะคีย์บอร์ดเท่านั้น และปล่อยให้เมาส์ USB ทำงานในโหมด Native 16-bit โดยตรวจจับตัด Report ID นำหน้า (`0x01`..`0x05`) อัตโนมัติ รองรับความละเอียดการขยับเมาส์สูงโดยไม่ติดเพดาน +-127 ของ Boot Mode
* **Zero-Loss Spinlock Accumulator:** ระยะขยับเมาส์ทั้งหมดจากเมาส์จริง คำสั่ง `mouse_move` ในสคริปต์ และคำสั่ง Binary จาก PC จะถูกบวกรวมเข้าตัวสะสม `s_acc_dx`, `s_acc_dy`, `s_acc_wheel` ที่ป้องกันด้วย Spinlock (`s_state_mux`) เวลาส่งออก BLE จะตัดแบ่งส่งทีละช่วง +-127 และ**หากคิว BLE GATT เต็มชั่วคราว ระยะที่ส่งไม่ผ่านจะถูกบวกกลับเข้าตัวสะสมทันที** จึงไม่มีระยะเมาส์ตกหล่น 100%
* **Preemptible 7000 us Pacing & 7.5 ms BLE Interval:**
  * ทันทีที่จับคู่ Bluetooth สำเร็จ บอร์ดจะขอ Connection Interval เร็วสุดของมาตรฐาน BLE HID คือ `7.5 ms - 11.25 ms` (`min_int=0x06`, `max_int=0x09`, `latency=0`)
  * การขยับเคอร์เซอร์ล้วนจะถูกคุมจังหวะส่งด้วย `esp_timer` ความละเอียดไมโครวินาทีทุกๆ `7000 us` (`7.0 ms`) ให้สอดคล้องกับหน้าต่างรับสัญญาณ BLE
  * ทันทีที่มี **การคลิกหรือปล่อยปุ่มเมาส์** บิตแจ้งเตือน `NOTIFY_BTN_IMMEDIATE` จะปลุก Task ให้หยุดตัวนับเวลาแล้วยิงแพ็กเก็ตคลิกออกทาง BLE ทันทีแบบ **0 ms Delay**

### 2.4 ระบบสถานะปุ่มแบบ 2 ชั้น (Dual 256-bit Bitmaps)
1. **`s_phys_bitmap` (Physical State):** สถานะปุ่มจริงที่นิ้วกำลังกดอยู่บนฮาร์ดแวร์ USB (ตรวจสอบในสคริปต์ด้วย `is_phys_down(KEY)`)
2. **`s_virt_bitmap` (Virtual BLE State):** สถานะปุ่มจำลองที่บอร์ดกำลังส่งออกไปยังคอมพิวเตอร์ผ่าน BLE (ตรวจสอบในสคริปต์ด้วย `is_virt_down(KEY)`)

---

## 3. หลักการส่งข้อมูลผ่าน UART0 (`921600 bps`)

พอร์ต UART0 ตั้งค่าความเร็วไว้ที่ **`921600 bps` (8N1)** พร้อมบัฟเฟอร์รับข้อมูลขนาดใหญ่ (`RX Buffer = 16 KB`, `TX Buffer = 4 KB`) และตั้งค่า `uart_set_rx_timeout(UART_NUM_0, 2)` เพื่อให้แจ้งเตือนข้อมูลเข้าภายในเวลาไม่ถึง 25 us หลังจบเฟรม โดยทำงานในระบบ **Dual-Mode State Machine** รองรับทั้งข้อความตั้งค่าและเฟรมคำสั่งด่วนแบบ Binary บนสายเส้นเดียวกัน

### 3.1 โหมดข้อความ Text + JSON (`@CMD:`, `@RSP:`, `@PRINT:`)
แต่ละข้อความต้องปิดท้ายด้วย `\n` เสมอ (บรรทัด `ESP_LOG` ปกติที่ไม่ได้ขึ้นต้นด้วย Prefix เหล่านี้จะถูกฝั่ง PC ข้ามไปโดยอัตโนมัติ):

| Prefix | ทิศทาง | รูปแบบข้อมูล | คำอธิบาย |
| :--- | :--- | :--- | :--- |
| `@CMD:` | PC -> ESP32-S3 | ข้อความคำสั่ง | รับคำสั่งอ่าน/บันทึกโปรไฟล์สคริปต์ เช็กสถานะ หรือล้าง Log |
| `@RSP:` | ESP32-S3 -> PC | JSON 1 บรรทัด | ตอบกลับผลลัพธ์ของ `@CMD:` ทีละคำสั่ง |
| `@PRINT:` | ESP32-S3 -> PC | JSON 1 บรรทัด | ส่งข้อความจากคำสั่ง `print` ในสคริปต์ขึ้น PC แบบ Push ทันที |

**รายการคำสั่ง `@CMD:` ทั้งหมด:**
* **อ่านกฎสคริปต์ทั้งหมด:**
  * ส่ง: `@CMD:GET\n`
  * รับ: `@RSP:{"ok":true,"cmd":"get","rules":[{"trigger":"04","key":"A","script":"..."}]}\n`
* **คอมไพล์และบันทึกกฎลง NVS Flash (สูงสุด 12 KB):**
  * ส่ง: `@CMD:SAVE [{"trigger":"04","key":"A","script":"on_press:\n    press A\non_release:\n    release A"}]\n` *(ต้องบีบ JSON เป็นบรรทัดเดียว)*
  * รับ (สำเร็จ): `@RSP:{"ok":true,"cmd":"save","rules_count":1,"bytes":92}\n`
  * รับ (ผิดพลาด): `@RSP:{"ok":false,"cmd":"save","err":"[Key A] Line 2: Unknown key 'X1'"}\n`
* **ตรวจสอบสถานะบอร์ดและหน่วยความจำ:**
  * ส่ง: `@CMD:STATUS\n`
  * รับ: `@RSP:{"ok":true,"cmd":"status","ble_connected":true,"rules_count":1,"max_rules":32,"max_nvs_bytes":12288,"free_heap":184320}\n`
* **อ่าน/ตั้งค่าความไวเมาส์ (Mouse DPI & Stages):**
  * ส่งอ่านค่า: `@CMD:GET_DPI\n`
  * ส่งตั้งค่าและบันทึกลง NVS: `@CMD:SET_DPI {"scale_pct":75,"base_dpi":1600,"stages":[50,75,100,150,200],"active_stage":1,"save":true}\n` *(หรือส่งตัวเลขด่วน `@CMD:SET_DPI 50\n`)*
* **ล้างบัฟเฟอร์ Log บนบอร์ด:**
  * ส่ง: `@CMD:CLEAR_LOGS\n`
  * รับ: `@RSP:{"ok":true,"cmd":"clear_logs"}\n`
* **รูปแบบข้อความ `@PRINT:` ที่ส่งออกจากบอร์ดอัตโนมัติ:**
  * รับ: `@PRINT:{"seq":1,"ts":15420,"key":"M_Left","msg":"count: 5"}\n`

---

### 3.2 โหมดคำสั่งด่วน Binary Fast-Path (`0xAA 0x55`)
ออกแบบมาสำหรับงานที่ต้องการความหน่วงต่ำสุด (< 0.25 ms) แบบ **Fire-and-Forget (ไม่ต้องรอ `@RSP:` ตอบกลับ และไม่พาร์ส JSON)** สามารถมัดรวมหลายคำสั่งย่อยใส่ลงในเฟรมเดียวได้ และไม่เกิดปัญหาไบต์ข้อมูล `0x0A` ไปตัดบรรทัดผิดพลาด

```text
+--------+--------+-------------+------------------------+------------+
|  0xAA  |  0x55  | LEN (1B)    | PAYLOAD (1..240 Bytes) | XOR_CHK(1B)|
+--------+--------+-------------+------------------------+------------+
```
* **Magic Header (2 Bytes):** `0xAA` ตามด้วย `0x55`
* **`LEN` (1 Byte):** ความยาวของ `PAYLOAD` มีค่าระหว่าง `1` ถึง `240` ไบต์
* **`PAYLOAD` (`LEN` Bytes):** คำสั่งย่อย (Sub-Opcodes) เรียงต่อกันกี่คำสั่งก็ได้
* **`XOR_CHK` (1 Byte):** คำนวณจาก `LEN ^ payload[0] ^ payload[1] ^ ... ^ payload[LEN - 1]`

| Opcode | ชื่อคำสั่ง | โครงสร้างไบต์ (Little-Endian) | ขนาด | การทำงาน |
| :---: | :--- | :--- | :---: | :--- |
| `0x01` | `MOUSE_MOVE` | `[0x01] [dx_lo] [dx_hi] [dy_lo] [dy_hi]` | 5 B | บวกระยะขยับ `int16` (+-32767) เข้าตัวสะสมเมาส์ |
| `0x02` | `MOUSE_WHEEL` | `[0x02] [wheel_i8]` | 2 B | บวกระยะหมุนลูกกลิ้ง `int8` (+-127) เข้าตัวสะสม |
| `0x03` | `MOUSE_MOV_WHL` | `[0x03] [dx_lo] [dx_hi] [dy_lo] [dy_hi] [wheel_i8]` | 6 B | ขยับเมาส์ `int16` พร้อมหมุนลูกกลิ้ง `int8` ในคำสั่งเดียว |
| `0x04` | `KEY_PRESS` | `[0x04] [vcode_u8]` | 2 B | กดปุ่มคีย์บอร์ด (`0x04`..`0xE7`) หรือปุ่มเมาส์ (`0xF0`..`0xF4`) ค้างไว้ |
| `0x05` | `KEY_RELEASE` | `[0x05] [vcode_u8]` | 2 B | ปล่อยปุ่มคีย์บอร์ดหรือปุ่มเมาส์ทันที |
| `0x06` | `SET_VAR` | `[0x06] [var_idx_u8] [b0] [b1] [b2] [b3]` | 6 B | เขียนค่า `int32` ลงตัวแปร `s_vm_vars[var_idx]` (`0..31`) สดๆ |
| `0x07` | `RELEASE_ALL` | `[0x07]` | 1 B | **Panic Reset:** ปล่อยทุกปุ่มทั้งเมาส์/คีย์บอร์ด และล้างระยะเมาส์ค้างทันที |
| `0x08` | `SET_DPI` | `[0x08] [pct_lo] [pct_hi]` | 3 B | ปรับตัวคูณความไวเมาส์จริง `uint16` (`10..500`%) แบบ Real-time |

---

## 4. คู่มือไวยากรณ์ Slim KeyScript v2 (Pure RISC)

* ใช้การย่อหน้า (**4 Spaces** ต่อ 1 ชั้น) กำหนดขอบเขตบล็อกเหมือน Python และรองรับคอมเมนต์ด้วย `#` หรือ `//`
* ปุ่มที่ไม่ได้ตั้งสคริปต์จะทำงานแบบ **Default Pass-through** อัตโนมัติ
* หากตอนปล่อยปุ่มไม่ต้องการสั่งงานใดๆ **ไม่ต้องเขียนบล็อก `on_release:`**
* **ตัวแปรเริ่มต้นด้านบนสุด (Indent = 0):** เขียนไว้ก่อน `on_press:` เก็บค่าเป็น `int32` และแชร์ค่าร่วมกันข้ามทุกปุ่ม รองรับ `=`, `+=`, `-=`, `*=`, `/=`, `%=` และนิพจน์คู่ `+ - * / %` (1 ตัวดำเนินการต่อบรรทัด)
* **หัวข้ออีเวนต์:** `on_press:` และ `on_release:` (ตัดจังหวะลูป `while` ของปุ่มเดียวกันให้หยุดทันทีเมื่อปล่อยนิ้ว)
* **เงื่อนไขและลูป:** `if`, `elif`, `else:`, `while`, `break`, `continue` รองรับ `not`, `is_phys_down(KEY)`, `is_virt_down(KEY)` และการเปรียบเทียบ `== != < <= > >=`
* **คำสั่งปฏิบัติการ:**
  * `press KEY` / `release KEY` / `delay MS` (`0..10000`)
  * `mouse_move DX DY` (`-127..127`) / `mouse_wheel DELTA` (`-127..127`)
  * `mouse_dpi PCT` (`10..500` หรือตัวแปร เช่น `mouse_dpi 50` สำหรับโหมดซูมสไนเปอร์) / `dpi_next` / `dpi_prev` (วนเปลี่ยนระดับ DPI Stages พร้อมแจ้งผลออก `@PRINT:`)
  * `print "ข้อความ"` / `print i` / `print "ข้อความ" i` (ไร้วงเล็บและไร้ลูกน้ำ)

### ตัวอย่างสคริปต์ใช้งานจริง
```python
# สคริปต์ที่ปุ่ม F1: สลับค่าตัวแปรโหมดทำงาน (0 / 1)
offset_mode = 0

on_press:
    if offset_mode == 0:
        offset_mode = 1
        print "Mode:" offset_mode
    else:
        offset_mode = 0
        print "Mode:" offset_mode
```

```python
# สคริปต์ที่ปุ่ม M_Left: ชดเชยแกนเมาส์อัตโนมัติขณะกดค้างเมื่อเปิดโหมดและกด M_Right ค้างไว้
on_press:
    press M_Left
    while is_phys_down(M_Left):
        if offset_mode == 1:
            if is_phys_down(M_Right):
                mouse_move 0 3
        delay 18

on_release:
    release M_Left
```

### รหัสปุ่มหลักที่ใช้บ่อย
* **เมาส์:** `M_Left` (`0xF0`), `M_Right` (`0xF1`), `M_Middle` (`0xF2`), `M_Back` (`0xF3`), `M_Forward` (`0xF4`), `WheelUp` (`0xF5`), `WheelDown` (`0xF6`)
* **Modifiers:** `LCtrl` (`0xE0`), `LShift` (`0xE1`), `LAlt` (`0xE2`), `LWin` (`0xE3`), `RCtrl` (`0xE4`), `RShift` (`0xE5`), `RAlt` (`0xE6`), `RWin` (`0xE7`)
* **คีย์บอร์ดทั่วไป:** `A`-`Z` (`0x04`-`0x1D`), `1`-`0` (`0x1E`-`0x27`), `Enter` (`0x28`), `Esc` (`0x29`), `Backspace` (`0x2A`), `Tab` (`0x2B`), `Space` (`0x2C`), `F1`-`F12` (`0x3A`-`0x45`), `Right` (`0x4F`), `Left` (`0x50`), `Down` (`0x51`), `Up` (`0x52`)

---

## 5. วิธีใช้งานจริงครบวงจร (Step-by-Step Guide)

### 5.1 คอมไพล์ แฟลช และจับคู่ Bluetooth
1. ต่อสาย USB ช่อง **UART** เข้ากับ PC ตรวจสอบค่า `PORT` ใน `run_build_flash.py` แล้วรัน:
   ```bash
   python run_build_flash.py
   ```
2. เมื่อเห็นข้อความ `SYSTEM STARTED: Pure BLE HID + UART0 Config Ready` ให้กด `Ctrl+]` เพื่อปิด Monitor คืนพอร์ต COM
3. ต่อเมาส์/คีย์บอร์ดเข้าช่อง **USB OTG** ของบอร์ด แล้วเปิด Bluetooth บน Windows จับคู่กับ **`ESP32S3_Macro_HID`**

### 5.2 เปิดหน้าเว็บตั้งค่า KeyScript Studio (Flask UI)
1. รัน `python controller_ble_uart/pc_ui/server.py` แล้วเปิดเบราว์เซอร์ไปที่ `http://127.0.0.1:5000`
2. เลือกพอร์ต COM แล้วกด **Connect COM** เพื่อแก้ไข/บันทึกสคริปต์และดูค่า `print` สด
3. ก่อนสั่งรัน `run_build_flash.py` รอบถัดไป ให้กดปุ่ม **Disconnect / Release COM Port** บนหน้าเว็บทุกครั้ง

### 5.3 การสื่อสารจาก Python โดยตรงด้วย `pyserial` / `hexss.serial`
> **ข้อสำคัญ:** ต้องตั้ง `ser.dtr = False` และ `ser.rts = False` ก่อนเรียก `ser.open()` เสมอเพื่อไม่ให้บอร์ดรีเซ็ต และคำสั่ง `@CMD:` ต้องปิดท้ายด้วย `\n` ทุกครั้ง

```python
import json
import struct
import time
import serial
from hexss.serial import get_comport


def open_esp_serial(port_hint="USB Serial Port", baudrate=921600):
    comport = get_comport(port_hint)
    if not comport:
        raise RuntimeError(f"Port not found: {port_hint}")
    ser = serial.Serial()
    ser.port = comport
    ser.baudrate = baudrate
    ser.timeout = 2.0
    ser.dtr = False
    ser.rts = False
    ser.open()
    ser.reset_input_buffer()
    return ser


def send_cmd(ser: serial.Serial, cmd: str) -> dict:
    ser.write(f"@CMD:{cmd}\n".encode("utf-8"))
    ser.flush()
    while True:
        line = ser.readline()
        if not line:
            raise TimeoutError(f"Timeout waiting for @RSP of {cmd}")
        if line.startswith(b"@RSP:"):
            return json.loads(line[5:].decode("utf-8"))


def send_bin(ser: serial.Serial, payload: bytes):
    chk = len(payload)
    for b in payload:
        chk ^= b
    ser.write(bytes((0xAA, 0x55, len(payload))) + payload + bytes((chk,)))


ser = open_esp_serial("USB Serial Port")
print("STATUS:", send_cmd(ser, "STATUS"))
print("RULES:", send_cmd(ser, "GET"))

# ส่งคำสั่ง Binary Fast-Path (Fire-and-Forget ไม่ต้องรออ่าน @RSP:)
send_bin(ser, struct.pack("<Bhh", 0x01, 200, -50))  # ขยับเมาส์ dx=200, dy=-50
send_bin(ser, b"\x07")                              # Panic Reset ปล่อยทุกปุ่ม
ser.close()
```

### 5.4 การสั่งงานผ่านไลบรารี `FastHIDClient` (`fast_hid.py`)
```python
import time
from hexss.serial import get_comport
from controller_ble_uart.pc_ui.fast_hid import FastHIDClient

# เปิด print_rx=True เพื่อดูข้อความ ESP_LOG, @PRINT: และ @RSP: จากบอร์ดแบบสดๆ ตอนดีบัก (ค่าเริ่มต้น False)
with FastHIDClient(port=get_comport("USB Serial Port"), print_rx=True) as hid:
    print("Board Status:", hid.send_cmd("STATUS"))

    hid.move(250, -80)
    time.sleep(0.05)
    hid.click("M_LEFT", hold_sec=0.020)
    time.sleep(0.10)

    # เลื่อนเมาส์เสมือนมนุษย์จริง (Fitts's Law + Minimum-Jerk + เส้นโค้งข้อมือ + Micro-tremor)
    hid.move_human(320, -140)                         # เลื่อนสัมพัทธ์ (dx, dy) แบบธรรมชาติ
    hid.move_human_to(960, 540, tolerance_px=3)       # วิ่งเข้าหาพิกัดจอ Windows (x, y) เป้าหมาย
    hid.random_roam(radius_px=150, moves=3)           # ขยับเมาส์สุ่มรอบๆ แบบคนจับเมาส์พักมือ
    hid.click_human("M_LEFT")                         # คลิกด้วยระยะเวลากดค้างสุ่มแบบนิ้วคนจริง

    # กด LSHIFT + A พร้อมกันในเฟรมเดียว แล้วหน่วงสั้นๆ ก่อนปล่อย
    hid.batch().press("LSHIFT").press("A").send()
    time.sleep(0.020)
    hid.batch().release("A").release("LSHIFT").send()
    time.sleep(0.05)
```

---

## 6. ขีดจำกัดทางเทคนิค (System Limits)
* **ความเร็วพอร์ต UART0:** `921600 bps` (`RX Buffer = 16 KB`, `TX Buffer = 4 KB`)
* **จำนวนปุ่มที่ผูกสคริปต์ได้สูงสุด:** `32` ปุ่ม (ความยาวสคริปต์สูงสุด `511` ไบต์ต่อปุ่ม)
* **ความจุคำสั่ง VM สูงสุดต่ออีเวนต์:** `64` Instructions (`on_init` สูงสุด `16` Instructions)
* **จำนวนตัวแปรแชร์ (`int32`) สูงสุด:** `32` ตัวแปร (`var_idx` `0..31`)
* **จำนวนสคริปต์ Async (`while` / `delay`) ที่รันขนานกันได้:** `8` Slots พร้อมกัน
* **ขนาดข้อมูลรวมสูงสุดใน NVS Flash:** `12,288` ไบต์ (`12 KB`)
