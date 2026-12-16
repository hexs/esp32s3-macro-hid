#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"

// USB Host Includes
#include "usb/usb_host.h"
#include "usb/hid_host.h"
#include "usb/hid_usage_keyboard.h"
#include "usb/hid_usage_mouse.h"

// Bluetooth BLE HID Includes
#include "esp_bt.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gatt_defs.h"
#include "esp_hidd.h"

static const char *TAG = "USB_TO_BLE";

// สถานะการเชื่อมต่อ Bluetooth
static esp_hidd_dev_t *s_ble_hid_dev = NULL;
static bool s_ble_connected = false;

// Report ID สำหรับแยก Mouse และ Keyboard ใน Bluetooth ตัวเดียวกัน
#define REPORT_ID_KEYBOARD  1
#define REPORT_ID_MOUSE     2

// --- HID Report Map (รวม Keyboard Report ID 1 + Mouse Report ID 2) ---
static const unsigned char hid_report_map[] = {
    // Keyboard (Report ID 1)
    0x05, 0x01,        // Usage Page (Generic Desktop Ctrls)
    0x09, 0x06,        // Usage (Keyboard)
    0xA1, 0x01,        // Collection (Application)
    0x85, REPORT_ID_KEYBOARD, //   Report ID (1)
    0x05, 0x07,        //   Usage Page (Kbrd/Keypad)
    0x19, 0xE0,        //   Usage Minimum (0xE0)
    0x29, 0xE7,        //   Usage Maximum (0xE7)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x08,        //   Report Count (8)
    0x81, 0x02,        //   Input (Data,Var,Abs) -> Modifier byte
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x01,        //   Input (Const) -> Reserved byte
    0x95, 0x06,        //   Report Count (6)
    0x75, 0x08,        //   Report Size (8)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x65,        //   Logical Maximum (101)
    0x05, 0x07,        //   Usage Page (Kbrd/Keypad)
    0x19, 0x00,        //   Usage Minimum (0x00)
    0x29, 0x65,        //   Usage Maximum (0x65)
    0x81, 0x00,        //   Input (Data,Array,Abs) -> 6 Keycodes
    0xC0,              // End Collection

    // Mouse (Report ID 2)
    0x05, 0x01,        // Usage Page (Generic Desktop Ctrls)
    0x09, 0x02,        // Usage (Mouse)
    0xA1, 0x01,        // Collection (Application)
    0x85, REPORT_ID_MOUSE,    //   Report ID (2)
    0x09, 0x01,        //   Usage (Pointer)
    0xA1, 0x00,        //   Collection (Physical)
    0x05, 0x09,        //     Usage Page (Button)
    0x19, 0x01,        //     Usage Minimum (0x01)
    0x29, 0x05,        //     Usage Maximum (0x05)
    0x15, 0x00,        //     Logical Minimum (0)
    0x25, 0x01,        //     Logical Maximum (1)
    0x95, 0x05,        //     Report Count (5 Buttons)
    0x75, 0x01,        //     Report Size (1)
    0x81, 0x02,        //     Input (Data,Var,Abs)
    0x95, 0x01,        //     Report Count (1)
    0x75, 0x03,        //     Report Size (3)
    0x81, 0x01,        //     Input (Const) -> Padding
    0x05, 0x01,        //     Usage Page (Generic Desktop Ctrls)
    0x09, 0x30,        //     Usage (X)
    0x09, 0x31,        //     Usage (Y)
    0x09, 0x38,        //     Usage (Wheel)
    0x15, 0x81,        //     Logical Minimum (-127)
    0x25, 0x7F,        //     Logical Maximum (127)
    0x75, 0x08,        //     Report Size (8)
    0x95, 0x03,        //     Report Count (3: X, Y, Wheel)
    0x81, 0x06,        //     Input (Data,Var,Rel)
    0xC0,              //   End Collection
    0xC0               // End Collection
};

static esp_hid_raw_report_map_t ble_report_maps[] = {
    {
        .data = hid_report_map,
        .len = sizeof(hid_report_map)
    }
};

static esp_hid_device_config_t ble_hid_config = {
    .vendor_id = 0x16C0,
    .product_id = 0x05DF,
    .version = 0x0100,
    .device_name = "ESP32S3_Macro_HID",
    .manufacturer_name = "Espressif",
    .serial_number = "S3MACRO01",
    .report_maps = ble_report_maps,
    .report_maps_len = 1
};

// --- ตั้งค่าการกระจายสัญญาณ Bluetooth (BLE Advertising) ---
static uint8_t hidd_service_uuid128[] = {
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0x12, 0x18, 0x00, 0x00,
};

static esp_ble_adv_data_t ble_adv_data = {
    .set_scan_rsp = false,
    .include_name = true,
    .include_txpower = true,
    .min_interval = 0x0006, // 7.5 ms (เร็วที่สุดของ BLE)
    .max_interval = 0x000C, // 15 ms
    .appearance = 0x03C0,   // Generic HID
    .manufacturer_len = 0,
    .p_manufacturer_data =  NULL,
    .service_data_len = 0,
    .p_service_data = NULL,
    .service_uuid_len = sizeof(hidd_service_uuid128),
    .p_service_uuid = hidd_service_uuid128,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

static esp_ble_adv_params_t ble_adv_params = {
    .adv_int_min        = 0x20,
    .adv_int_max        = 0x30,
    .adv_type           = ADV_TYPE_IND,
    .own_addr_type      = BLE_ADDR_TYPE_PUBLIC,
    .channel_map        = ADV_CHNL_ALL,
    .adv_filter_policy  = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

// --- GAP Callback สำหรับจัดการ Pairing และ Advertising ---
static void ble_gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        esp_ble_gap_start_advertising(&ble_adv_params);
        break;
    case ESP_GAP_BLE_SEC_REQ_EVT:
        esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
        break;
    case ESP_GAP_BLE_AUTH_CMPL_EVT:
        if (param->ble_security.auth_cmpl.success) {
            ESP_LOGI(TAG, "BLE Pairing & Auth Success!");
        } else {
            ESP_LOGW(TAG, "BLE Auth Failed, reason: 0x%x", param->ble_security.auth_cmpl.fail_reason);
        }
        break;
    default:
        break;
    }
}

// --- Callback ของระบบ BLE HID Device ---
static void ble_hidd_event_callback(void *handler_args, esp_event_base_t base, int32_t id, void *event_data) {
    esp_hidd_event_t event = (esp_hidd_event_t)id;
    switch (event) {
    case ESP_HIDD_START_EVENT:
        ESP_LOGI(TAG, "BLE HID Started, Advertising as '%s'...", ble_hid_config.device_name);
        esp_ble_gap_config_adv_data(&ble_adv_data);
        break;
    case ESP_HIDD_CONNECT_EVENT:
        s_ble_connected = true;
        ESP_LOGI(TAG, ">>> Bluetooth Connected to PC/Device! <<<");
        break;
    case ESP_HIDD_DISCONNECT_EVENT:
        s_ble_connected = false;
        ESP_LOGW(TAG, "Bluetooth Disconnected! Restarting Advertising...");
        esp_ble_gap_start_advertising(&ble_adv_params);
        break;
    default:
        break;
    }
}

// --- เริ่มต้นระบบ Bluetooth BLE HID ---
static void init_ble_hid(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(ble_gap_event_handler));
    ESP_ERROR_CHECK(esp_ble_gap_set_device_name(ble_hid_config.device_name));

    // ตั้งค่า Security (Just Works + Bonding เพื่อให้ Windows/Mac ยอมรับเป็นเมาส์/คีย์บอร์ด)
    esp_ble_auth_req_t auth_req = ESP_LE_AUTH_REQ_SC_MITM_BOND;
    esp_ble_io_cap_t iocap = ESP_IO_CAP_NONE;
    uint8_t key_size = 16;
    uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    uint8_t rsp_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(uint8_t));

    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(esp_hidd_gatts_event_handler));
    ESP_ERROR_CHECK(esp_hidd_dev_init(&ble_hid_config, ESP_HID_TRANSPORT_BLE, ble_hidd_event_callback, &s_ble_hid_dev));
}

// =========================================================================
// ฟังก์ชันจัดการข้อมูล Mouse & Keyboard จาก USB และส่งออกทาง Bluetooth
// =========================================================================

static inline int8_t clamp_int8(int16_t val) {
    if (val > 127) return 127;
    if (val < -127) return -127;
    return (int8_t)val;
}

static void process_mouse_report(const uint8_t *const data, const int length) {
    if (length < 3) return;

    uint8_t buttons = data[0];
    int16_t dx = 0, dy = 0;
    int8_t wheel = 0;

    if (length == 4) {
        dx = (int8_t)data[1];
        dy = (int8_t)data[2];
        wheel = (int8_t)data[3];
    } else if (length >= 6) {
        dx = (int16_t)(data[1] | (data[2] << 8));
        dy = (int16_t)(data[3] | (data[4] << 8));
        wheel = (int8_t)data[5];
    } else {
        dx = (int8_t)data[1];
        dy = (int8_t)data[2];
    }

    // --- จุดแทรกลอจิก Macro (ตัวอย่าง: กดคลิกซ้าย + ปุ่มข้างเมาส์ เพื่อดึงเมาส์ลง) ---
    if ((buttons & 0x01) && (buttons & 0x08)) {
        dy += 3;
    }

    // ส่งออก Bluetooth ทันทีหากเชื่อมต่ออยู่
    if (s_ble_connected && s_ble_hid_dev) {
        uint8_t mouse_report[] = {
            buttons,
            (uint8_t)clamp_int8(dx),
            (uint8_t)clamp_int8(dy),
            (uint8_t)wheel
        };
        esp_hidd_dev_input_set(s_ble_hid_dev, 0, REPORT_ID_MOUSE, mouse_report, sizeof(mouse_report));
    }

    ESP_LOGI(TAG, "[MOUSE] Btn:0x%02X | dX:%4d | dY:%4d | Wheel:%2d | BLE:%d", buttons, dx, dy, wheel, s_ble_connected);
}

static void process_keyboard_report(const uint8_t *const data, const int length) {
    if (length < sizeof(hid_keyboard_input_report_boot_t)) return;

    hid_keyboard_input_report_boot_t *kb_report = (hid_keyboard_input_report_boot_t *)data;

    // ส่งออก Bluetooth ทันทีหากเชื่อมต่ออยู่ (8 Bytes มาตรฐาน: Modifier, Reserved, 6 Keycodes)
    if (s_ble_connected && s_ble_hid_dev) {
        uint8_t kbd_report[8] = {0};
        kbd_report[0] = kb_report->modifier.val;
        kbd_report[1] = 0x00;
        memcpy(&kbd_report[2], kb_report->key, 6);
        esp_hidd_dev_input_set(s_ble_hid_dev, 0, REPORT_ID_KEYBOARD, kbd_report, sizeof(kbd_report));
    }

    ESP_LOGI(TAG, "[KBD] Mod:0x%02X | Keys: %02X %02X %02X %02X %02X %02X | BLE:%d",
             kb_report->modifier.val,
             kb_report->key[0], kb_report->key[1], kb_report->key[2],
             kb_report->key[3], kb_report->key[4], kb_report->key[5],
             s_ble_connected);
}

// --- Callback ของ USB HID Host ---
static void hid_host_interface_callback(hid_host_device_handle_t hid_device_handle,
                                        const hid_host_interface_event_t event,
                                        void *arg) {
    uint8_t data[64] = {0};
    size_t data_length = 0;
    hid_host_dev_params_t dev_params;
    ESP_ERROR_CHECK(hid_host_device_get_params(hid_device_handle, &dev_params));

    switch (event) {
    case HID_HOST_INTERFACE_EVENT_INPUT_REPORT:
        if (hid_host_device_get_raw_input_report_data(hid_device_handle, data, sizeof(data), &data_length) == ESP_OK) {
            if (dev_params.sub_class == HID_SUBCLASS_BOOT_INTERFACE) {
                if (dev_params.proto == HID_PROTOCOL_KEYBOARD) {
                    process_keyboard_report(data, data_length);
                } else if (dev_params.proto == HID_PROTOCOL_MOUSE) {
                    process_mouse_report(data, data_length);
                }
            } else {
                process_mouse_report(data, data_length);
            }
        }
        break;

    case HID_HOST_INTERFACE_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "USB HID Device (Proto %d) Disconnected", dev_params.proto);
        ESP_ERROR_CHECK(hid_host_device_close(hid_device_handle));
        break;

    default:
        break;
    }
}

static void hid_host_device_callback(hid_host_device_handle_t hid_device_handle,
                                     const hid_host_driver_event_t event,
                                     void *arg) {
    hid_host_dev_params_t dev_params;
    ESP_ERROR_CHECK(hid_host_device_get_params(hid_device_handle, &dev_params));

    const hid_host_device_config_t dev_config = {
        .callback = hid_host_interface_callback,
        .callback_arg = NULL
    };

    if (event == HID_HOST_DRIVER_EVENT_CONNECTED) {
        ESP_LOGI(TAG, "USB HID Device Connected! Proto: %d (1=Kbd, 2=Mouse)", dev_params.proto);
        ESP_ERROR_CHECK(hid_host_device_open(hid_device_handle, &dev_config));

        if (dev_params.sub_class == HID_SUBCLASS_BOOT_INTERFACE) {
            esp_err_t err = hid_class_request_set_protocol(hid_device_handle, HID_REPORT_PROTOCOL_BOOT);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Set protocol skipped (0x%x)", err);
            }
            if (dev_params.proto == HID_PROTOCOL_KEYBOARD) {
                err = hid_class_request_set_idle(hid_device_handle, 0, 0);
                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "Set idle skipped (0x%x)", err);
                }
            }
        }
        ESP_ERROR_CHECK(hid_host_device_start(hid_device_handle));
    }
}

static void usb_lib_task(void *arg) {
    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    ESP_ERROR_CHECK(usb_host_install(&host_config));
    xTaskNotifyGive(arg);

    while (true) {
        uint32_t event_flags;
        usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "Starting Single-Board USB Host to BLE HID Bridge...");

    // 1. เริ่มต้นระบบ Bluetooth BLE HID
    init_ble_hid();

    // 2. สร้าง Task ดูแลระบบ USB Host บน Core 0
    BaseType_t task_created = xTaskCreatePinnedToCore(
        usb_lib_task, "usb_events", 4096, xTaskGetCurrentTaskHandle(), 20, NULL, 0
    );
    assert(task_created == pdTRUE);
    ulTaskNotifyTake(false, 1000);

    // 3. ติดตั้ง USB HID Host Driver บน Core 1
    const hid_host_driver_config_t hid_host_driver_config = {
        .create_background_task = true,
        .task_priority = 22,
        .stack_size = 4096,
        .core_id = 1,
        .callback = hid_host_device_callback,
        .callback_arg = NULL
    };
    ESP_ERROR_CHECK(hid_host_install(&hid_host_driver_config));

    ESP_LOGI(TAG, "Ready! Pair Bluetooth 'ESP32S3_Macro_HID' on your PC and plug in USB Mouse/Keyboard.");
}
