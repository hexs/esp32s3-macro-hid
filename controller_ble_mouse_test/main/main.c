#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"

// USB Host Includes
#include "usb/usb_host.h"
#include "usb/hid_host.h"

// Bluetooth BLE Includes
#include "esp_bt.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gatt_defs.h"
#include "esp_hidd.h"

#define TAG "BLE_MOUSE_TEST"
#define BLE_DEVICE_NAME "ESP32S3_Macro_HID"

// เปลี่ยนเป็น 1 หากต้องการดู Log ทุกแพ็กเก็ตแบบรายครั้ง (แนะนำ 0 เพื่อความสมูทสูงสุด ไม่ติดคอขวด UART)
#define LOG_EVERY_PACKET   0

#define REPORT_ID_KEYBOARD 1
#define REPORT_ID_MOUSE    2

static esp_hidd_dev_t *s_ble_hid_dev = NULL;
static volatile bool s_ble_connected = false;
static esp_bd_addr_t s_peer_bd_addr = {0};

// ตัวแปรสะสมระยะเมาส์ (Zero-Loss Accumulator) ป้องกันระยะตกหล่นเมื่อเมาส์จริงส่งเร็วกว่า BLE
static portMUX_TYPE s_accum_mux = portMUX_INITIALIZER_UNLOCKED;
static int32_t s_acc_dx = 0;
static int32_t s_acc_dy = 0;
static int32_t s_acc_wheel = 0;
static uint8_t s_cur_buttons = 0;
static uint8_t s_last_sent_buttons = 0;
static TaskHandle_t s_ble_tx_task_handle = NULL;

// =========================================================================
// 1. HID Report Map (ตรงกับ controller_ble_web 100% เพื่อไม่ให้ Windows GATT Cache เพี้ยน!)
// =========================================================================
static const unsigned char hid_report_map[] = {
    // Keyboard (Report ID 1) - คงไว้ให้ GATT Attribute Handle ตรงกับ Cache ของ Windows เป๊ะ
    0x05, 0x01,        // Usage Page (Generic Desktop Ctrls)
    0x09, 0x06,        // Usage (Keyboard)
    0xA1, 0x01,        // Collection (Application)
    0x85, REPORT_ID_KEYBOARD, // Report ID (1)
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
    0x85, REPORT_ID_MOUSE, // Report ID (2)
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

static inline int8_t clamp_i8(int32_t v) {
    if (v > 127) return 127;
    if (v < -127) return -127;
    return (int8_t)v;
}

static esp_err_t send_ble_mouse_report(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel) {
    if (!s_ble_connected || !s_ble_hid_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t report[4] = {
        (uint8_t)(buttons & 0x1F),
        (uint8_t)dx,
        (uint8_t)dy,
        (uint8_t)wheel
    };
    return esp_hidd_dev_input_set(s_ble_hid_dev, 0, REPORT_ID_MOUSE, report, sizeof(report));
}

// =========================================================================
// 2. Task ส่งข้อมูลขยับเมาส์เข้าคอมผ่าน BLE แบบ Direct Low-Latency
// =========================================================================
static void ble_mouse_tx_task(void *arg) {
    (void)arg;
    uint32_t tx_ok_cnt = 0;
    uint32_t tx_err_cnt = 0;
    int32_t sum_tx_dx = 0, sum_tx_dy = 0;
    int64_t last_stat_us = esp_timer_get_time();
    int64_t last_unconn_warn_us = 0;

    while (true) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));

        while (true) {
            int32_t dx_raw = 0, dy_raw = 0, wheel_raw = 0;
            uint8_t btns = 0;
            bool btn_changed = false;

            portENTER_CRITICAL(&s_accum_mux);
            dx_raw = s_acc_dx;
            dy_raw = s_acc_dy;
            wheel_raw = s_acc_wheel;
            btns = s_cur_buttons;
            btn_changed = (btns != s_last_sent_buttons);

            if (!s_ble_connected) {
                s_acc_dx = 0;
                s_acc_dy = 0;
                s_acc_wheel = 0;
                s_last_sent_buttons = btns;
                portEXIT_CRITICAL(&s_accum_mux);

                if (dx_raw != 0 || dy_raw != 0 || wheel_raw != 0 || btn_changed) {
                    int64_t now_w = esp_timer_get_time();
                    if (now_w - last_unconn_warn_us >= 1500000) {
                        ESP_LOGW(TAG, "[BLE NOT CONNECTED] รับค่าเมาส์แล้ว แต่รอเชื่อมต่อ Bluetooth ชื่อ '%s' กับคอมพิวเตอร์...", BLE_DEVICE_NAME);
                        last_unconn_warn_us = now_w;
                    }
                }
                break;
            }

            // หั่นส่งทีละ ±127 โดยเก็บเศษที่เกินไว้ส่งต่อในเฟรมถัดไปทันที (ระยะไม่หาย 100%)
            int8_t send_dx = clamp_i8(dx_raw);
            int8_t send_dy = clamp_i8(dy_raw);
            int8_t send_wheel = clamp_i8(wheel_raw);

            if (send_dx != 0 || send_dy != 0 || send_wheel != 0 || btn_changed) {
                s_acc_dx -= send_dx;
                s_acc_dy -= send_dy;
                s_acc_wheel -= send_wheel;
                s_last_sent_buttons = btns;
            }
            portEXIT_CRITICAL(&s_accum_mux);

            if (send_dx == 0 && send_dy == 0 && send_wheel == 0 && !btn_changed) {
                break;
            }

            esp_err_t err = send_ble_mouse_report(btns, send_dx, send_dy, send_wheel);
            if (err == ESP_OK) {
                tx_ok_cnt++;
                sum_tx_dx += send_dx;
                sum_tx_dy += send_dy;
            } else {
                tx_err_cnt++;
                if (s_ble_connected) {
                    portENTER_CRITICAL(&s_accum_mux);
                    s_acc_dx += send_dx;
                    s_acc_dy += send_dy;
                    s_acc_wheel += send_wheel;
                    portEXIT_CRITICAL(&s_accum_mux);
                }
            }

#if LOG_EVERY_PACKET
            ESP_LOGI(TAG, "[BLE TX -> PC] btn=0x%02X dx=%d dy=%d wheel=%d (err=0x%x)",
                     btns, (int)send_dx, (int)send_dy, (int)send_wheel, err);
#else
            if (btn_changed || send_wheel != 0) {
                ESP_LOGI(TAG, "[BLE TX EVENT -> PC] btn=0x%02X dx=%d dy=%d wheel=%d",
                         btns, (int)send_dx, (int)send_dy, (int)send_wheel);
            }
#endif
            // Pacing 7 ms สอดคล้องพอดีกับ BLE Connection Interval 7.5 ms (133 Hz)
            // หากมีการเปลี่ยนปุ่มคลิกให้ส่งทะลุทันทีแบบ 0 ms delay!
            if (!btn_changed) {
                vTaskDelay(pdMS_TO_TICKS(7));
            }
        }

        int64_t now_us = esp_timer_get_time();
        if (now_us - last_stat_us >= 250000 && (tx_ok_cnt > 0 || tx_err_cnt > 0)) {
            float dt_sec = (float)(now_us - last_stat_us) / 1000000.0f;
            ESP_LOGI(TAG, "[BLE TX -> PC] sent=%lu (~%.0f Hz) move=(%+ld, %+ld) retry=%lu",
                     (unsigned long)tx_ok_cnt, tx_ok_cnt / dt_sec,
                     (long)sum_tx_dx, (long)sum_tx_dy, (unsigned long)tx_err_cnt);
            tx_ok_cnt = 0;
            tx_err_cnt = 0;
            sum_tx_dx = 0;
            sum_tx_dy = 0;
            last_stat_us = now_us;
        }
    }
}

// =========================================================================
// 3. ฝั่งรับค่าจากเมาส์จริง (รองรับทั้ง Boot Mode 3-4B และ Non-Boot Report ID 8B)
// =========================================================================
static void parse_usb_mouse_packet(const uint8_t *data, size_t len) {
    if (len < 3) return;

    const uint8_t *p = data;
    size_t plen = len;

    // ตรวจจับ Report ID นำหน้า (เช่นแพ็กเก็ต 8 ไบต์ของเมาส์คุณที่ขึ้นต้นด้วย 0x01: [01, Btn, X_L, X_H, Y_L, Y_H, Wheel, ...])
    if (len >= 5 && data[0] >= 0x01 && data[0] <= 0x05) {
        p = &data[1];
        plen = len - 1;
    }

    uint8_t buttons = (uint8_t)(p[0] & 0x1F);
    int32_t dx = 0, dy = 0, wheel = 0;

    if (plen == 3) {
        dx = (int8_t)p[1];
        dy = (int8_t)p[2];
    } else if (plen == 4 || plen == 5) {
        dx = (int8_t)p[1];
        dy = (int8_t)p[2];
        wheel = (int8_t)p[3];
    } else if (plen >= 6) {
        // 16-bit Little Endian X, Y + 8-bit Wheel (ตรงกับแพ็กเก็ต len=8 -> plen=7 ของเมาส์คุณเป๊ะ!)
        dx = (int16_t)((uint16_t)p[1] | ((uint16_t)p[2] << 8));
        dy = (int16_t)((uint16_t)p[3] | ((uint16_t)p[4] << 8));
        wheel = (int8_t)p[5];
    }

    static uint32_t s_usb_rx_cnt = 0;
    static int32_t s_sum_rx_dx = 0, s_sum_rx_dy = 0;
    static int64_t s_usb_stat_us = 0;
    if (s_usb_stat_us == 0) s_usb_stat_us = esp_timer_get_time();
    s_usb_rx_cnt++;
    s_sum_rx_dx += dx;
    s_sum_rx_dy += dy;

#if LOG_EVERY_PACKET
    ESP_LOGI(TAG, "[USB RX len=%u] raw=%02X %02X %02X %02X %02X %02X %02X %02X -> btn=0x%02X dx=%ld dy=%ld w=%ld",
             (unsigned)len,
             len > 0 ? data[0] : 0, len > 1 ? data[1] : 0, len > 2 ? data[2] : 0, len > 3 ? data[3] : 0,
             len > 4 ? data[4] : 0, len > 5 ? data[5] : 0, len > 6 ? data[6] : 0, len > 7 ? data[7] : 0,
             buttons, (long)dx, (long)dy, (long)wheel);
#else
    int64_t now_us = esp_timer_get_time();
    if (now_us - s_usb_stat_us >= 250000) {
        float dt_sec = (float)(now_us - s_usb_stat_us) / 1000000.0f;
        ESP_LOGI(TAG, "[USB RX] %.0f Hz (len=%u) sum=(%+ld, %+ld) raw=[%02X %02X %02X %02X %02X %02X %02X %02X] btn=0x%02X w=%ld",
                 s_usb_rx_cnt / dt_sec, (unsigned)len, (long)s_sum_rx_dx, (long)s_sum_rx_dy,
                 len > 0 ? data[0] : 0, len > 1 ? data[1] : 0, len > 2 ? data[2] : 0, len > 3 ? data[3] : 0,
                 len > 4 ? data[4] : 0, len > 5 ? data[5] : 0, len > 6 ? data[6] : 0, len > 7 ? data[7] : 0,
                 buttons, (long)wheel);
        s_usb_rx_cnt = 0;
        s_sum_rx_dx = 0;
        s_sum_rx_dy = 0;
        s_usb_stat_us = now_us;
    }
#endif

    portENTER_CRITICAL(&s_accum_mux);
    s_acc_dx += dx;
    s_acc_dy += dy;
    s_acc_wheel += wheel;
    s_cur_buttons = buttons;
    portEXIT_CRITICAL(&s_accum_mux);

    if (s_ble_tx_task_handle) {
        xTaskNotifyGive(s_ble_tx_task_handle);
    }
}

static void hid_host_interface_callback(hid_host_device_handle_t hid_device_handle,
                                        const hid_host_interface_event_t event,
                                        void *arg) {
    uint8_t data[64] = {0};
    size_t data_length = 0;

    switch (event) {
    case HID_HOST_INTERFACE_EVENT_INPUT_REPORT:
        if (hid_host_device_get_raw_input_report_data(hid_device_handle, data, sizeof(data), &data_length) == ESP_OK) {
            parse_usb_mouse_packet(data, data_length);
        }
        break;

    case HID_HOST_INTERFACE_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "USB Mouse Disconnected!");
        portENTER_CRITICAL(&s_accum_mux);
        s_acc_dx = 0;
        s_acc_dy = 0;
        s_acc_wheel = 0;
        s_cur_buttons = 0;
        portEXIT_CRITICAL(&s_accum_mux);
        if (s_ble_tx_task_handle) xTaskNotifyGive(s_ble_tx_task_handle);
        hid_host_device_close(hid_device_handle);
        break;

    default:
        break;
    }
}

static void hid_host_device_callback(hid_host_device_handle_t hid_device_handle,
                                     const hid_host_driver_event_t event,
                                     void *arg) {
    hid_host_dev_params_t dev_params;
    if (hid_host_device_get_params(hid_device_handle, &dev_params) != ESP_OK) {
        return;
    }

    if (event == HID_HOST_DRIVER_EVENT_CONNECTED) {
        // เปิดเฉพาะอินเทอร์เฟซเมาส์ (Proto=2) ทันที ไม่แตะ Proto=0/1 เพื่อไม่ให้เกิด Control transfer timeout ค้างตอนเสียบ!
        if (dev_params.proto != HID_PROTOCOL_MOUSE) {
            ESP_LOGI(TAG, "Skipping non-mouse HID interface (SubClass=%d, Proto=%d)",
                     dev_params.sub_class, dev_params.proto);
            return;
        }

        const hid_host_device_config_t dev_config = {
            .callback = hid_host_interface_callback,
            .callback_arg = NULL
        };

        if (hid_host_device_open(hid_device_handle, &dev_config) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to open USB Mouse");
            return;
        }

        // ไม่ยิง SET_PROTOCOL(BOOT) บังคับเมาส์แล้ว! เพราะเมาส์เกมมิ่งของคุณทำงานใน Native 16-bit Report Mode (len=8) ได้ละเอียดกว่าและไม่ติด Control transfer timeout 5 วินาที!
        ESP_ERROR_CHECK(hid_host_device_start(hid_device_handle));
        ESP_LOGI(TAG, ">>> USB Mouse Started Instantly (Native 16-bit Mode)! ขยับเมาส์ได้เลย <<<");
    }
}

static void usb_lib_task(void *arg) {
    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    ESP_ERROR_CHECK(usb_host_install(&host_config));
    xTaskNotifyGive((TaskHandle_t)arg);

    while (true) {
        uint32_t event_flags;
        usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
}

// =========================================================================
// 4. ฝั่งตั้งค่า BLE HID (ใช้ VID/PID/Name/ReportMap ชุดเดียวกับ controller_ble_web)
// =========================================================================
static esp_hid_raw_report_map_t s_ble_report_maps[] = {
    { .data = hid_report_map, .len = sizeof(hid_report_map) }
};

static esp_hid_device_config_t s_ble_hid_config = {
    .vendor_id = 0x16C0,
    .product_id = 0x05DF,
    .version = 0x0100,
    .device_name = BLE_DEVICE_NAME,
    .manufacturer_name = "Espressif",
    .serial_number = "S3MACRO01",
    .report_maps = s_ble_report_maps,
    .report_maps_len = 1
};

static uint8_t s_hidd_service_uuid128[16] = {
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0x12, 0x18, 0x00, 0x00
};

static esp_ble_adv_data_t s_ble_adv_data = {
    .set_scan_rsp = false,
    .include_name = true,
    .include_txpower = true,
    .min_interval = 0x0006, // 7.5 ms
    .max_interval = 0x000C, // 15 ms
    .appearance = 0x03C0,   // HID Generic
    .service_uuid_len = sizeof(s_hidd_service_uuid128),
    .p_service_uuid = s_hidd_service_uuid128,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

static esp_ble_adv_params_t s_ble_adv_params = {
    .adv_int_min = 0x20,
    .adv_int_max = 0x30,
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static void request_fast_ble_conn_interval(const esp_bd_addr_t bd_addr) {
    esp_ble_conn_update_params_t conn_params = {0};
    memcpy(conn_params.bda, bd_addr, sizeof(esp_bd_addr_t));
    conn_params.min_int = 0x06; // 7.5 ms (เร็วสุดของ BLE)
    conn_params.max_int = 0x09; // 11.25 ms
    conn_params.latency = 0;
    conn_params.timeout = 400;  // 4s
    esp_ble_gap_update_conn_params(&conn_params);
}

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        esp_ble_gap_start_advertising(&s_ble_adv_params);
        break;
    case ESP_GAP_BLE_SEC_REQ_EVT:
        esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
        break;
    case ESP_GAP_BLE_AUTH_CMPL_EVT:
        if (param->ble_security.auth_cmpl.success) {
            memcpy(s_peer_bd_addr, param->ble_security.auth_cmpl.bd_addr, sizeof(esp_bd_addr_t));
            s_ble_connected = true;
            ESP_LOGI(TAG, ">>> BLE Pairing & Auth Success! ขอ Connection Interval 7.5ms... <<<");
            request_fast_ble_conn_interval(s_peer_bd_addr);
        } else {
            ESP_LOGW(TAG, "BLE Auth Failed (reason=0x%x) - กรุณากด Remove Device บน Windows แล้วจับคู่ใหม่",
                     param->ble_security.auth_cmpl.fail_reason);
        }
        break;
    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
        ESP_LOGI(TAG, ">>> BLE Connection Interval ปัจจุบัน: %.2f ms (status=%d, latency=%d) <<<",
                 param->update_conn_params.conn_int * 1.25f,
                 param->update_conn_params.status,
                 param->update_conn_params.latency);
        break;
    default:
        break;
    }
}

static void ble_hidd_event_callback(void *handler_args, esp_event_base_t base, int32_t id, void *event_data) {
    esp_hidd_event_t event = (esp_hidd_event_t)id;
    switch (event) {
    case ESP_HIDD_START_EVENT:
        ESP_LOGI(TAG, "BLE HID Started, Advertising as '%s'...", s_ble_hid_config.device_name);
        esp_ble_gap_config_adv_data(&s_ble_adv_data);
        break;
    case ESP_HIDD_CONNECT_EVENT:
        s_ble_connected = true;
        ESP_LOGI(TAG, ">>> Bluetooth Connected to PC! เมาส์ในคอมพร้อมขยับแล้ว <<<");
        break;
    case ESP_HIDD_DISCONNECT_EVENT:
        s_ble_connected = false;
        ESP_LOGW(TAG, "Bluetooth Disconnected! Restarting Advertising...");
        esp_ble_gap_start_advertising(&s_ble_adv_params);
        break;
    default:
        break;
    }
}

static void init_ble_hid(void) {
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));
    ESP_ERROR_CHECK(esp_ble_gap_set_device_name(s_ble_hid_config.device_name));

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
    ESP_ERROR_CHECK(esp_hidd_dev_init(&s_ble_hid_config, ESP_HID_TRANSPORT_BLE, ble_hidd_event_callback, &s_ble_hid_dev));
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 1. เริ่มต้นระบบ Bluetooth BLE HID บน Core 0
    init_ble_hid();

    // 2. สร้าง Task ส่งข้อมูลขยับเมาส์เข้าคอมบน Core 0
    xTaskCreatePinnedToCore(ble_mouse_tx_task, "ble_mouse_tx", 4096, NULL, 19, &s_ble_tx_task_handle, 0);

    // 3. เริ่มต้นระบบ USB Host รับค่าเมาส์จริงบน Core 1
    BaseType_t ok = xTaskCreatePinnedToCore(
        usb_lib_task, "usb_events", 4096, xTaskGetCurrentTaskHandle(), 23, NULL, 1
    );
    assert(ok == pdTRUE);
    ulTaskNotifyTake(false, pdMS_TO_TICKS(1000));

    const hid_host_driver_config_t hid_cfg = {
        .create_background_task = true,
        .task_priority = 22,
        .stack_size = 4096,
        .core_id = 1,
        .callback = hid_host_device_callback,
        .callback_arg = NULL
    };
    ESP_ERROR_CHECK(hid_host_install(&hid_cfg));

    ESP_LOGI(TAG, "=========================================================");
    ESP_LOGI(TAG, "PHASE 2: USB->BLE SMOOTH MOUSE PASSTHROUGH READY!");
    ESP_LOGI(TAG, "Bluetooth Device Name: %s", BLE_DEVICE_NAME);
    ESP_LOGI(TAG, "หมายเหตุ: หากใน Windows Bluetooth เคยผูกตารางเก่าเพี้ยนไว้");
    ESP_LOGI(TAG, "ให้กด Remove Device (ลบอุปกรณ์) แล้วกดจับคู่ใหม่เพียงครั้งเดียวครับ");
    ESP_LOGI(TAG, "=========================================================");
}
