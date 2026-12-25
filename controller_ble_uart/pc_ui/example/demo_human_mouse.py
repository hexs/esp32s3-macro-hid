import sys
import time
from pathlib import Path

# ให้รันไฟล์นี้จากโฟลเดอร์ไหนก็ได้โดยหาแพ็กเกจโปรเจกต์เจอเสมอ
ROOT_DIR = Path(__file__).resolve().parents[3]
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from hexss.serial import get_comport
from controller_ble_uart.pc_ui.fast_hid import FastHIDClient


def main():
    comport = get_comport("USB Serial Port")
    if not comport:
        raise RuntimeError("ไม่พบพอร์ต USB Serial Port ของ ESP32-S3")

    with FastHIDClient(port=comport, print_rx=True) as hid:
        st = hid.send_cmd("STATUS")
        print("Connected! BLE Ready:", st.get("ble_connected"), "| Effective DPI:", st.get("effective_dpi"))
        time.sleep(0.3)

        # # 1. เลื่อนเมาส์สัมพัทธ์แบบมนุษย์จริง (โค้งข้อมือ + เร่งต้น/ชะลอปลาย + มือสั่นไมโคร)
        # print("1) ทดสอบ move_human(320, -140)...")
        # elapsed = hid.move_human(320, -140,duration=0.01)
        # print(f"   ใช้เวลาเลื่อนจริง: {elapsed:.3f}s")
        # time.sleep(0.25)

        # แบบที่ 1: หากยังเปิด Mouse Acceleration บน Windows แต่อยากขยับไป (320, -140) พิกเซลบนจอเป๊ะๆ ทุกครั้ง
        cur_x, cur_y = hid.get_cursor_pos()
        hid.move_human_to(cur_x + 320, cur_y - 140, tolerance_px=2, duration=0.1)

        # แบบที่ 2: หากปิด Enhance pointer precision บน Windows แล้ว ใช้เวลาอัตโนมัติจะได้ทั้งความพริ้วและระยะคงที่ 100%
        # elapsed = hid.move_human(320, -140)

        # # 2. ขยับเมาส์สุ่มวนรอบๆ แบบคนขยับมือพักเมาส์ แล้ววนกลับมาจุดเดิม
        # print("2) ทดสอบ random_roam(radius_px=160, moves=4, return_origin=True)...")
        # hid.random_roam(radius_px=160, moves=4, pause_range=(0.10, 0.28), return_origin=True)
        # time.sleep(0.25)

        # # 3. เลื่อนเมาส์วิ่งเข้าหาพิกัดหน้าจอ Windows เป้าหมายแบบ Closed-loop
        # start_x, start_y = hid.get_cursor_pos()
        # goal_x, goal_y = start_x - 260, start_y + 120
        # print(f"3) ทดสอบ move_human_to({goal_x}, {goal_y}) จาก ({start_x}, {start_y})...")
        # end_pos = hid.move_human_to(goal_x, goal_y,duration=0.2, tolerance_px=3)
        # print("   พิกัดสุดท้าย:", end_pos)

        # 4. คลิกแบบจังหวะนิ้วคนกดจริง (สุ่ม reaction + hold time)
        # hid.click_human("M_LEFT")
        time.sleep(0.1)


if __name__ == "__main__":
    main()
