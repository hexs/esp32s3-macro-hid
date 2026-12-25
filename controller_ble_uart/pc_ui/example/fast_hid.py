from hexss.serial import get_comport
from controller_ble_uart.pc_ui.fast_hid import FastHIDClient
from hexss import keyboard

comport = get_comport("USB Serial Port")
hid = FastHIDClient(port=comport, print_rx=True)
hid.send_cmd("STATUS")


def on_press(k):
    if k.name == "1":
        hid.send_cmd("STATUS")
    if k.name == "2":
        hid.move(20, 20)


l = keyboard.Listener(on_press)
l.start()
l.join()
