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
#define BLE_DEVICE_NAME "ESP32S3_Mouse_Test"

// เปลี่ยนเป็น 1 หากต้องการพิมพ์ทุกแพ็กเก็ต (ระวัง: UART 115200 อาจคอขวดถ้าขยับเมาส์ 1000Hz)
// แนะนำให้เป็น 0 เพื่อพิมพ์สรุปทุก 200ms ขณะเลื่อน และพิมพ์ทันทีเมื่อกดปุ่ม/หมุนลูกกลิ้ง
#define LOG_EVERY_PACKET  0

#define REPORT_ID_MOUSE   1

static esp_hidd_dev_t *s_ble_hid_dev = NULL;
static volatile bool s_ble_connected = false;
static esp_bd_addr_t s_peer_bd_addr = {0};

// ตัวแปรสะสมระยะเมาส์ (Accumulator) ป้องกันระยะหายเมื่อ USB เร็วกว่า BLE
static portMUX_TYPE s_accum_mux = portMUX_INITIALIZER_UNLOCKED;
static int32_t s_acc_dx = 0;
static int32_t s_acc_dy = 0;
static int32_t s_acc_wheel = 0;
static uint8_t s_cur_buttons = 0;
static uint8_t s_last_sent_buttons = 0;
static TaskHandle_t s_ble_tx_task_handle = NULL;

// BLE HID Report Map: Mouse 5 ปุ่ม + 16-bit X/Y (-32767..32767) + 8-bit Wheel
static const unsigned char hid_mouse_report_map[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop Ctrls)
    0x09, 0x02,        // Usage (Mouse)
    0xA1, 0x01,        // Collection (Application)
    0x85, REPORT_ID_MOUSE, // Report ID (1)
    0x09, 0x01,        //   Usage (Pointer)
    0xA1, 0x00,        //   Collection (Physical)
    // 5 Buttons + 3-bit padding (Byte 0)
    0x05, 0x09,        //     Usage Page (Button)
    0x19, 0x01,        //     Usage Minimum (0x01)
    0x29, 0x05,        //     Usage Maximum (0x05)
    0x15, 0x00,        //     Logical Minimum (0)
    0x25, 0x01,        //     Logical Maximum (1)
    0x95, 0x05,        //     Report Count (5)
    0x75, 0x01,        //     Report Size (1)
    0x81, 0x02,        //     Input (Data,Var,Abs)
    0x95, 0x01,        //     Report Count (1)
    0x75, 0x03,        //     Report Size (3)
    0x81, 0x01,        //     Input (Const)
    // 16-bit X, 16-bit Y (Bytes 1..4)
    0x05, 0x01,        //     Usage Page (Generic Desktop Ctrls)
    0x09, 0x30,        //     Usage (X)
    0x09, 0x31,        //     Usage (Y)
    0x16, 0x01, 0x80,  //     Logical Minimum (-32767)
    0x26, 0xFF, 0x7F,  //     Logical Maximum (32767)
    0x75, 0x10,        //     Report Size (16)
    0x95, 0x02,        //     Report Count (2)
    0x81, 0x06,        //     Input (Data,Var,Rel)
    // 8-bit Wheel (Byte 5)
    0x09, 0x38,        //     Usage (Wheel)
    0x15, 0x81,        //     Logical Minimum (-127)
    0x25, 0x7F,        //     Logical Maximum (127)
    0x75, 0x08,        //     Report Size (8)
    0x95, 0x01,        //     Report Count (1)
    0x81, 0x06,        //     Input (Data,Var,Rel)
    0xC0,              //   End Collection
    0xC0               // End Collection
};

static inline int16_t clamp_i16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32767) return -32767;
    return (int16_t)v;
}

static inline int8_t clamp_i8(int32_t v) {
    if (v > 127) return 127;
    if (v < -127) return -127;
    return (int8_t)v;
}

static esp_err_t send_ble_mouse_16bit(uint8_t buttons, int16_t dx, int16_t dy, int8_t wheel) {
    if (!s_ble_connected || !s_ble_hid_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t report[6];
    report[0] = (uint8_t)(buttons & 0x1F);
    report[1] = (uint8_t)(dx & 0xFF);
    report[2] = (uint8_t)((dx >> 8) & 0xFF);
    report[3] = (uint8_t)(dy & 0xFF);
    report[4] = (uint8_t)((dy >> 8) & 0xFF);
    report[5] = (uint8_t)wheel;
    return esp_hidd_dev_input_set(s_ble_hid_dev, 0, REPORT_ID_MOUSE, report, sizeof(report));
}

// Task ส่งค่าออก BLE พร้อมจำกัดจังหวะไม่ให้ Bluedroid Queue ล้น (รัน ~125-250 Hz ตาม BLE Interval)
static void ble_mouse_tx_task(void *arg) {
    (void)arg;
    uint32_t tx_ok_cnt = 0;
    uint32_t tx_err_cnt = 0;
    int64_t last_stat_us = esp_timer_get_time();

    while (true) {
        // รอสัญญาณจาก USB Callback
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

            int16_t send_dx = clamp_i16(dx_raw);
            int16_t send_dy = clamp_i16(dy_raw);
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

            esp_err_t err = send_ble_mouse_16bit(btns, send_dx, send_dy, send_wheel);
            if (err == ESP_OK) {
                tx_ok_cnt++;
            } else {
                tx_err_cnt++;
                // ถ้าส่งไม่ผ่าน (เช่น BLE คิวเต็ม หรือยังไม่ต่อ) คืนระยะกลับเข้า Accumulator ไม่ให้ระยะหาย
                if (s_ble_connected) {
                    portENTER_CRITICAL(&s_accum_mux);
                    s_acc_dx += send_dx;
                    s_acc_dy += send_dy;
                    s_acc_wheel += send_wheel;
                    portEXIT_CRITICAL(&s_accum_mux);
                }
            }

#if LOG_EVERY_PACKET
            ESP_LOGI(TAG, "[BLE TX] btn=0x%02X dx=%d dy=%d wheel=%d (err=0x%x)",
                     btns, (int)send_dx, (int)send_dy, (int)send_wheel, err);
#else
            if (btn_changed || send_wheel != 0) {
                ESP_LOGI(TAG, "[BLE TX EVENT] btn=0x%02X dx=%d dy=%d wheel=%d",
                         btns, (int)send_dx, (int)send_dy, (int)send_wheel);
            }
#endif
            // หน่วง 4 ms (~250 Hz max) เพื่อให้สอดคล้องกับ BLE Connection Interval (7.5ms) ไม่ให้ GATT Queue ตัน
            if (!btn_changed) {
                vTaskDelay(pdMS_TO_TICKS(4));
            }
        }

        int64_t now_us = esp_timer_get_time();
        if (now_us - last_stat_us >= 200000 && (tx_ok_cnt > 0 || tx_err_cnt > 0)) {
            float dt_sec = (float)(now_us - last_stat_us) / 1000000.0f;
            ESP_LOGI(TAG, "[BLE TX STAT] sent=%lu (~%.0f pkt/s) | queue_full_retry=%lu | ble=%d",
                     (unsigned long)tx_ok_cnt, tx_ok_cnt / dt_sec,
                     (unsigned long)tx_err_cnt, s_ble_connected);
            tx_ok_cnt = 0;
            tx_err_cnt = 0;
            last_stat_us = now_us;
        }
    }
}

// =========================================================================
// ฝั่งรับค่าจากเมาส์จริง (USB HID Host) + แกะ Raw Data
// =========================================================================
static void parse_and_forward_usb_mouse(const uint8_t *data, size_t len, bool is_boot_mode) {
    if (len < 3) return;

    static uint32_t s_usb_rx_cnt = 0;
    static int64_t s_usb_stat_us = 0;
    if (s_usb_stat_us == 0) s_usb_stat_us = esp_timer_get_time();
    s_usb_rx_cnt++;

    const uint8_t *p = data;
    size_t plen = len;

    // หากไม่ได้อยู่ใน Boot Mode และไบต์แรกดูเหมือน Report ID (1..5) ที่มีความยาวเกินมาตรฐาน Boot
    if (!is_boot_mode && len >= 5 && data[0] >= 1 && data[0] <= 5) {
        p = &data[1];
        plen = len - 1;
    }

    uint8_t buttons = (uint8_t)(p[0] & 0x1F);
    int16_t dx = 0, dy = 0;
    int8_t wheel = 0;

    if (is_boot_mode || plen == 3 || plen == 4) {
        // มาตรฐาน Boot Protocol: [Buttons, int8 X, int8 Y, (optional int8 Wheel)]
        dx = (int8_t)p[1];
        dy = (int8_t)p[2];
        if (plen >= 4) {
            wheel = (int8_t)p[3];
        }
    } else if (plen == 5) {
        // เมาส์บางรุ่นส่ง [Buttons, int8 X, int8 Y, int8 Wheel, int8 Pan]
        dx = (int8_t)p[1];
        dy = (int8_t)p[2];
        wheel = (int8_t)p[3];
    } else if (plen >= 6) {
        // เมาส์เกมมิ่ง 16-bit: [Buttons, X_L, X_H, Y_L, Y_H, Wheel, ...]
        dx = (int16_t)((uint16_t)p[1] | ((uint16_t)p[2] << 8));
        dy = (int16_t)((uint16_t)p[3] | ((uint16_t)p[4] << 8));
        wheel = (int8_t)p[5];
    }

#if LOG_EVERY_PACKET
    ESP_LOGI(TAG, "[USB RX len=%u] raw=%02X %02X %02X %02X %02X %02X -> btn=0x%02X dx=%d dy=%d w=%d",
             (unsigned)len,
             len > 0 ? data[0] : 0, len > 1 ? data[1] : 0, len > 2 ? data[2] : 0,
             len > 3 ? data[3] : 0, len > 4 ? data[4] : 0, len > 5 ? data[5] : 0,
             buttons, (int)dx, (int)dy, (int)wheel);
#else
    int64_t now_us = esp_timer_get_time();
    if (now_us - s_usb_stat_us >= 200000) {
        float dt_sec = (float)(now_us - s_usb_stat_us) / 1000000.0f;
        ESP_LOGI(TAG, "[USB RX STAT] rate=%.0f Hz (pkts=%lu, len=%u, boot=%d) sample: raw=[%02X %02X %02X %02X %02X %02X] -> dx=%d dy=%d w=%d btn=0x%02X",
                 s_usb_rx_cnt / dt_sec, (unsigned long)s_usb_rx_cnt, (unsigned)len, is_boot_mode,
                 len > 0 ? data[0] : 0, len > 1 ? data[1] : 0, len > 2 ? data[2] : 0,
                 len > 3 ? data[3] : 0, len > 4 ? data[4] : 0, len > 5 ? data[5] : 0,
                 (int)dx, (int)dy, (int)wheel, buttons);
        s_usb_rx_cnt = 0;
        s_usb_stat_us = now_us;
    }
#endif

    // สะสมค่าเข้าตัวแปรกลางแล้วปลุก BLE TX Task ทันที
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

static bool s_mouse_boot_protocol_ok = false;

static void hid_host_interface_callback(hid_host_device_handle_t hid_device_handle,
                                        const hid_host_interface_event_t event,
                                        void *arg) {
    uint8_t data[64] = {0};
    size_t data_length = 0;
    hid_host_dev_params_t dev_params;
    if (hid_host_device_get_params(hid_device_handle, &dev_params) != ESP_OK) {
        return;
    }

    switch (event) {
    case HID_HOST_INTERFACE_EVENT_INPUT_REPORT:
        if (dev_params.proto == HID_PROTOCOL_MOUSE) {
            if (hid_host_device_get_raw_input_report_data(hid_device_handle, data, sizeof(data), &data_length) == ESP_OK) {
                parse_and_forward_usb_mouse(data, data_length, s_mouse_boot_protocol_ok);
            }
        }
        break;

    case HID_HOST_INTERFACE_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "USB Mouse Disconnected!");
        s_mouse_boot_protocol_ok = false;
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
        if (dev_params.proto != HID_PROTOCOL_MOUSE) {
            ESP_LOGI(TAG, "Ignoring non-mouse HID interface (SubClass=%d, Proto=%d)",
                     dev_params.sub_class, dev_params.proto);
            return;
        }

        const hid_host_device_config_t dev_config = {
            .callback = hid_host_interface_callback,
            .callback_arg = NULL
        };

        ESP_LOGI(TAG, "USB Mouse Connected! (SubClass=%d, Proto=%d)", dev_params.sub_class, dev_params.proto);
        if (hid_host_device_open(hid_device_handle, &dev_config) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to open USB Mouse");
            return;
        }

        s_mouse_boot_protocol_ok = false;
        if (dev_params.sub_class == HID_SUBCLASS_BOOT_INTERFACE) {
            esp_err_t err = hid_class_request_set_protocol(hid_device_handle, HID_REPORT_PROTOCOL_BOOT);
            if (err == ESP_OK) {
                s_mouse_boot_protocol_ok = true;
                ESP_LOGI(TAG, "USB Mouse set to BOOT Protocol successfully");
            } else {
                ESP_LOGW(TAG, "USB Mouse refused BOOT Protocol (0x%x), falling back to Report mode", err);
            }
        }

        ESP_ERROR_CHECK(hid_host_device_start(hid_device_handle));
        ESP_LOGI(TAG, "USB Mouse Started!");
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
// ฝั่งตั้งค่า BLE HID + ขอ Connection Interval ต่ำสุด (7.5 ms)
// =========================================================================
static esp_hid_raw_report_map_t s_ble_report_maps[] = {
    { .data = hid_mouse_report_map, .len = sizeof(hid_mouse_report_map) }
};

static esp_hid_device_config_t s_ble_hid_config = {
    .vendor_id = 0x16C0,
    .product_id = 0x05E0, // เปลี่ยน PID ไม่ให้ตีกับ Cache Descriptor เดิมของ Windows
    .version = 0x0100,
    .device_name = BLE_DEVICE_NAME,
    .manufacturer_name = "Espressif",
    .serial_number = "S3MTEST01",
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
    .max_interval = 0x0006, // 7.5 ms
    .appearance = 0x03C2,   // Mouse Appearance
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
    conn_params.min_int = 0x06; // 6 * 1.25ms = 7.5 ms (เร็วสุดของมาตรฐาน BLE)
    conn_params.max_int = 0x09; // 9 * 1.25ms = 11.25 ms
    conn_params.latency = 0;
    conn_params.timeout = 400;  // 400 * 10ms = 4s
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
            ESP_LOGI(TAG, "BLE Auth Success! Requesting 7.5ms connection interval...");
            request_fast_ble_conn_interval(s_peer_bd_addr);
        } else {
            ESP_LOGW(TAG, "BLE Auth Failed: 0x%x", param->ble_security.auth_cmpl.fail_reason);
        }
        break;
    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
        ESP_LOGI(TAG, ">>> BLE Conn Params Updated: status=%d, interval=%.2f ms, latency=%d <<<",
                 param->update_conn_params.status,
                 param->update_conn_params.conn_int * 1.25f,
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
        ESP_LOGI(TAG, "BLE HID Started! Pair '%s' on your PC.", s_ble_hid_config.device_name);
        esp_ble_gap_config_adv_data(&s_ble_adv_data);
        break;
    case ESP_HIDD_CONNECT_EVENT:
        s_ble_connected = true;
        ESP_LOGI(TAG, ">>> BLE Connected! <<<");
        break;
    case ESP_HIDD_DISCONNECT_EVENT:
        s_ble_connected = false;
        ESP_LOGW(TAG, "BLE Disconnected! Restarting Advertising...");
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

    // 1. เริ่มต้น BLE HID (ไม่มี Wi-Fi / Web Server มารบกวนคลื่น 2.4 GHz)
    init_ble_hid();

    // 2. สร้าง Task ส่งข้อมูลเมาส์ออก BLE บน Core 0
    xTaskCreatePinnedToCore(ble_mouse_tx_task, "ble_mouse_tx", 4096, NULL, 18, &s_ble_tx_task_handle, 0);

    // 3. เริ่มต้น USB Host บน Core 1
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

    ESP_LOGI(TAG, "==========================================");
    ESP_LOGI(TAG, "PURE USB->BLE MOUSE TEST READY!");
    ESP_LOGI(TAG, "Pair Bluetooth device: %s", BLE_DEVICE_NAME);
    ESP_LOGI(TAG, "==========================================");
}
