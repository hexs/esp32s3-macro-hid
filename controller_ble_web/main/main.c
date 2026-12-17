#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "cJSON.h"

// USB Host Includes
#include "usb/usb_host.h"
#include "usb/hid_host.h"
#include "usb/hid_usage_keyboard.h"
#include "usb/hid_usage_mouse.h"

// Bluetooth BLE Includes
#include "esp_bt.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gatt_defs.h"

#include "esp_hidd.h"

// เรียกใช้รหัสผ่าน Wi-Fi บ้านจากไฟล์ลับ
#include "wifi_secrets.h"

#define TAG "MACRO_BLE_WEB"
#define BLE_DEVICE_NAME "ESP32S3_Macro_HID"

// =========================================================================
// 1. โครงสร้างข้อมูล Remap & Macro Engine
// =========================================================================
#define MAX_REMAP_RULES 20
#define MAX_MACRO_STEPS 10

typedef enum {
    STEP_PRESS = 1,
    STEP_RELEASE = 2
} macro_step_type_t;

typedef struct {
    macro_step_type_t type;
    uint8_t keycode;
} macro_step_t;

typedef struct {
    uint8_t trigger_key;
    bool on_press_enabled;
    macro_step_t press_macro[MAX_MACRO_STEPS];
    uint8_t press_steps_count;
    char press_raw_str[128];

    bool on_release_enabled;
    macro_step_t release_macro[MAX_MACRO_STEPS];
    uint8_t release_steps_count;
    char release_raw_str[128];
} remap_rule_t;

static remap_rule_t s_remap_rules[MAX_REMAP_RULES];
static uint8_t s_rules_count = 0;

// =========================================================================
// 2. ตัวแปรสถานะ BLE GATT HID และ Wi-Fi
// =========================================================================
#define WIFI_CONNECTED_BIT BIT0
static EventGroupHandle_t s_wifi_event_group;
static char s_local_ip[32] = "0.0.0.0";

static esp_hidd_dev_t *s_ble_hid_dev = NULL;
static bool s_ble_connected = false;

#define REPORT_ID_KEYBOARD  1
#define REPORT_ID_MOUSE     2

// HID Report Map ชุดเดียวกับ controller_ble (Keyboard Report ID 1 + Mouse Report ID 2)
static const unsigned char hid_report_map[] = {
    // Keyboard (Report ID 1)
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

// ส่ง Keyboard Report ผ่าน Official esp_hidd API (เหมือน controller_ble)
static void send_keyboard_report(uint8_t modifiers, const uint8_t *keys) {
    if (!s_ble_connected || !s_ble_hid_dev) {
        return;
    }
    uint8_t report[8] = {0};
    report[0] = modifiers;
    report[1] = 0x00;
    memcpy(&report[2], keys, 6);
    esp_hidd_dev_input_set(s_ble_hid_dev, 0, REPORT_ID_KEYBOARD, report, sizeof(report));
}

typedef struct {
    macro_step_t steps[MAX_MACRO_STEPS];
    uint8_t count;
} macro_job_t;

static QueueHandle_t s_macro_queue = NULL;

// การจำลองการกดลำดับ Macro คีย์บอร์ด (รันใน Background Worker Task ไม่บล็อก USB Callback)
static void execute_macro_sequence(const macro_step_t *steps, uint8_t count) {
    uint8_t current_mod = 0;
    uint8_t current_keys[6] = {0};

    for (uint8_t s = 0; s < count; s++) {
        uint8_t code = steps[s].keycode;
        if (steps[s].type == STEP_PRESS) {
            if (code >= 0xE0 && code <= 0xE7) {
                current_mod |= (1 << (code - 0xE0));
            } else {
                current_keys[0] = code;
            }
        } else {
            if (code >= 0xE0 && code <= 0xE7) {
                current_mod &= ~(1 << (code - 0xE0));
            } else if (current_keys[0] == code) {
                current_keys[0] = 0;
            }
        }
        send_keyboard_report(current_mod, current_keys);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    // ส่งรายงานว่างเปล่าเพื่อป้องกันปุ่มค้างคาในคอมพิวเตอร์
    uint8_t empty_keys[6] = {0};
    send_keyboard_report(0, empty_keys);
}

static void enqueue_macro_sequence(const macro_step_t *steps, uint8_t count) {
    if (!s_macro_queue || count == 0) {
        return;
    }
    macro_job_t job = {0};
    job.count = (count > MAX_MACRO_STEPS) ? MAX_MACRO_STEPS : count;
    memcpy(job.steps, steps, sizeof(macro_step_t) * job.count);
    if (xQueueSend(s_macro_queue, &job, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Macro queue full, dropping macro trigger");
    }
}

static void macro_worker_task(void *arg) {
    macro_job_t job;
    while (true) {
        if (xQueueReceive(s_macro_queue, &job, portMAX_DELAY) == pdTRUE) {
            execute_macro_sequence(job.steps, job.count);
        }
    }
}

// =========================================================================
// 3. ระบบวิเคราะห์การ Mapping ปุ่ม (Event-Driven + Non-Blocking Queue)
// =========================================================================
static void process_keyboard_input(uint8_t modifiers, const uint8_t *keys) {
    static uint8_t prev_modifiers = 0;
    static uint8_t prev_keys[6] = {0};
    bool consumed_by_macro = false;
    uint8_t out_modifiers = modifiers;
    uint8_t out_keys[6] = {0};
    int out_idx = 0;

    // 3.1 สแกนปุ่มแบบ Modifier (0xE0 - 0xE7 เช่น Right Ctrl = 0xE4)
    for (int bit = 0; bit < 8; bit++) {
        uint8_t mod_mask = (1 << bit);
        uint8_t mod_keycode = 0xE0 + bit;
        bool now_pressed = (modifiers & mod_mask) != 0;
        bool was_pressed = (prev_modifiers & mod_mask) != 0;
        bool is_mapped_mod = false;

        for (int r = 0; r < s_rules_count; r++) {
            if (s_remap_rules[r].trigger_key == mod_keycode &&
                (s_remap_rules[r].on_press_enabled || s_remap_rules[r].on_release_enabled)) {
                is_mapped_mod = true;
                if (now_pressed && !was_pressed && s_remap_rules[r].on_press_enabled) {
                    ESP_LOGI(TAG, "Macro Trigger ON PRESS (Modifier 0x%02X)", mod_keycode);
                    enqueue_macro_sequence(s_remap_rules[r].press_macro, s_remap_rules[r].press_steps_count);
                    consumed_by_macro = true;
                } else if (!now_pressed && was_pressed && s_remap_rules[r].on_release_enabled) {
                    ESP_LOGI(TAG, "Macro Trigger ON RELEASE (Modifier 0x%02X)", mod_keycode);
                    enqueue_macro_sequence(s_remap_rules[r].release_macro, s_remap_rules[r].release_steps_count);
                    consumed_by_macro = true;
                }
                break;
            }
        }
        // ซ่อนปุ่ม Modifier ที่ถูกผูกกฎไว้ไม่ให้ส่งทะลุไปค้างบน PC
        if (is_mapped_mod) {
            out_modifiers &= ~mod_mask;
        }
    }

    // 3.2 สแกนปุ่มปกติ (Press Event & กรองปุ่มที่ติดกฎออกจากการส่งปกติ)
    for (int i = 0; i < 6; i++) {
        if (keys[i] != 0) {
            bool is_new = true;
            for (int j = 0; j < 6; j++) {
                if (keys[i] == prev_keys[j]) {
                    is_new = false;
                    break;
                }
            }
            bool is_mapped_key = false;
            for (int r = 0; r < s_rules_count; r++) {
                if (s_remap_rules[r].trigger_key == keys[i] &&
                    (s_remap_rules[r].on_press_enabled || s_remap_rules[r].on_release_enabled)) {
                    is_mapped_key = true;
                    if (is_new && s_remap_rules[r].on_press_enabled) {
                        ESP_LOGI(TAG, "Macro Trigger ON PRESS (Key 0x%02X)", keys[i]);
                        enqueue_macro_sequence(s_remap_rules[r].press_macro, s_remap_rules[r].press_steps_count);
                        consumed_by_macro = true;
                    }
                    break;
                }
            }
            if (!is_mapped_key && out_idx < 6) {
                out_keys[out_idx++] = keys[i];
            }
        }
    }

    // 3.3 สแกนปุ่มปกติ (Release Event)
    for (int i = 0; i < 6; i++) {
        if (prev_keys[i] != 0) {
            bool is_rel = true;
            for (int j = 0; j < 6; j++) {
                if (prev_keys[i] == keys[j]) {
                    is_rel = false;
                    break;
                }
            }
            if (is_rel) {
                for (int r = 0; r < s_rules_count; r++) {
                    if (s_remap_rules[r].trigger_key == prev_keys[i] && s_remap_rules[r].on_release_enabled) {
                        ESP_LOGI(TAG, "Macro Trigger ON RELEASE (Key 0x%02X)", prev_keys[i]);
                        enqueue_macro_sequence(s_remap_rules[r].release_macro, s_remap_rules[r].release_steps_count);
                        consumed_by_macro = true;
                        break;
                    }
                }
            }
        }
    }

    if (!consumed_by_macro) {
        send_keyboard_report(out_modifiers, out_keys);
    }

    prev_modifiers = modifiers;
    memcpy(prev_keys, keys, 6);
}

// =========================================================================
// 4. สถาปัตยกรรมไร้สาย BLE HID (Official esp_hidd ชุดเดียวกับ controller_ble)
// =========================================================================
static esp_hid_raw_report_map_t s_ble_report_maps[] = {
    {
        .data = hid_report_map,
        .len = sizeof(hid_report_map)
    }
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
    .min_interval = 0x0006,
    .max_interval = 0x000C,
    .appearance = 0x03C0,
    .manufacturer_len = 0,
    .p_manufacturer_data = NULL,
    .service_data_len = 0,
    .p_service_data = NULL,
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
            ESP_LOGI(TAG, "BLE Pairing & Auth Success!");
        } else {
            ESP_LOGW(TAG, "BLE Auth Failed, reason: 0x%x", param->ble_security.auth_cmpl.fail_reason);
        }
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
        ESP_LOGI(TAG, ">>> Bluetooth Connected to PC/Device! <<<");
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

// =========================================================================
// 5. หน้าเว็บ HTML และ JSON API สำหรับควบคุม Remap
// =========================================================================
const char* html_page =
"<!DOCTYPE html><html><head><meta charset='UTF-8'><title>ESP32-S3 Key Remapper</title>"
"<style>body{font-family:sans-serif;background:#1e1e1e;color:#fff;padding:20px;}"
".container{max-width:800px;margin:0 auto;background:#2d2d2d;padding:20px;border-radius:10px;}"
"h2{color:#4fc3f7;}input,select,button{padding:8px;margin:5px;background:#444;color:#fff;border:1px solid #666;border-radius:4px;}"
"button{background:#0288d1;cursor:pointer;font-weight:bold;}button:hover{background:#039be5;}"
"table{width:100%;border-collapse:collapse;margin-top:20px;}th,td{padding:10px;border:1px solid #555;text-align:left;}"
"</style></head><body>"
"<div class='container'><h2>⌨️ ESP32-S3 Hardware Remapper & Macro Setting</h2>"
"<p>ปรับแต่งและ Mapping ปุ่มคีย์บอร์ดที่จังหวะกดลง (Press) และปล่อย (Release) ได้ทันที</p>"
"<h3>🔧 เพิ่มกฎ Remap ใหม่</h3>"
"<form id='ruleForm'>"
"Trigger Key (Hex, e.g. E4 for R-Ctrl): <input type='text' id='triggerKey' size='5' placeholder='E4' required><br>"
"<b>📥 ตอนกดปุ่ม (ON PRESS):</b> <input type='text' id='pressMacro' size='45' placeholder='Press:E0,Press:06,Release:06,Release:E0'><br>"
"<b>📤 ตอนปล่อยปุ่ม (ON RELEASE):</b> <input type='text' id='releaseMacro' size='45' placeholder='Press:E0,Press:19,Release:19,Release:E0'><br>"
"<button type='submit'>เพิ่มกฎเข้าระบบ</button>"
"</form>"
"<h3>📋 รายการกฎ Remap ปัจจุบัน</h3>"
"<table id='rulesTable'><thead><tr><th>Trigger Key (Hex)</th><th>ON PRESS Sequence</th><th>ON RELEASE Sequence</th><th>จัดการ</th></tr></thead><tbody></tbody></table>"
"<br><button onclick='saveToESP()'>💾 บันทึกค่าลงบอร์ด (Save to Flash)</button>"
"</div>"
"<script>"
"let rules = [];"
"document.getElementById('ruleForm').addEventListener('submit', function(e){"
"  e.preventDefault();"
"  let trg = document.getElementById('triggerKey').value;"
"  let prs = document.getElementById('pressMacro').value;"
"  let rel = document.getElementById('releaseMacro').value;"
"  rules.push({trigger: trg, press: prs, release: rel});"
"  renderTable();"
"});"
"function renderTable(){"
"  let html = '';"
"  rules.forEach((r, idx)=>{"
"    html += `<tr><td>0x${r.trigger}</td><td>${r.press}</td><td>${r.release}</td><td><button onclick='deleteRule(${idx})'>ลบ</button></td></tr>`;"
"  });"
"  document.getElementById('rulesTable').querySelector('tbody').innerHTML = html;"
"}"
"function deleteRule(idx){ rules.splice(idx, 1); renderTable(); }"
"function saveToESP(){"
"  fetch('/api/save', {method:'POST', body: JSON.stringify(rules)})"
"  .then(r=>r.text()).then(t=>alert('บันทึกข้อมูลเรียบร้อย!'));"
"}"
"fetch('/api/get').then(r=>r.json()).then(data=>{"
"  rules = data; renderTable();"
"});"
"</script></body></html>";

static esp_err_t get_html_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html_page, HTTPD_RESP_USE_STRLEN);
}

#define NVS_NAMESPACE "remap_cfg"
#define NVS_KEY_JSON  "rules_json"

static uint8_t parse_macro_string(const char *raw, char *out_raw, size_t out_raw_sz, macro_step_t *out_steps) {
    snprintf(out_raw, out_raw_sz, "%s", raw ? raw : "");
    if (!raw || raw[0] == '\0') {
        return 0;
    }
    char temp[128];
    snprintf(temp, sizeof(temp), "%s", raw);
    uint8_t count = 0;
    char *saveptr = NULL;
    char *token = strtok_r(temp, ",", &saveptr);
    while (token != NULL && count < MAX_MACRO_STEPS) {
        while (*token == ' ') token++;
        if (strncmp(token, "Press:", 6) == 0) {
            out_steps[count].type = STEP_PRESS;
            out_steps[count].keycode = (uint8_t)strtol(token + 6, NULL, 16);
            count++;
        } else if (strncmp(token, "Release:", 8) == 0) {
            out_steps[count].type = STEP_RELEASE;
            out_steps[count].keycode = (uint8_t)strtol(token + 8, NULL, 16);
            count++;
        }
        token = strtok_r(NULL, ",", &saveptr);
    }
    return count;
}

static bool apply_rules_from_json(const char *json_str) {
    cJSON *root = cJSON_Parse(json_str);
    if (!cJSON_IsArray(root)) {
        cJSON_Delete(root);
        return false;
    }
    int arr_size = cJSON_GetArraySize(root);
    int limit = (arr_size > MAX_REMAP_RULES) ? MAX_REMAP_RULES : arr_size;
    uint8_t valid_count = 0;

    for (int i = 0; i < limit; i++) {
        cJSON *item = cJSON_GetArrayItem(root, i);
        cJSON *trg = cJSON_GetObjectItem(item, "trigger");
        cJSON *prs = cJSON_GetObjectItem(item, "press");
        cJSON *rel = cJSON_GetObjectItem(item, "release");
        if (cJSON_IsString(trg) && cJSON_IsString(prs) && cJSON_IsString(rel)) {
            remap_rule_t *rule = &s_remap_rules[valid_count];
            memset(rule, 0, sizeof(*rule));
            rule->trigger_key = (uint8_t)strtol(trg->valuestring, NULL, 16);

            rule->press_steps_count = parse_macro_string(
                prs->valuestring, rule->press_raw_str, sizeof(rule->press_raw_str), rule->press_macro
            );
            rule->on_press_enabled = (rule->press_steps_count > 0);

            rule->release_steps_count = parse_macro_string(
                rel->valuestring, rule->release_raw_str, sizeof(rule->release_raw_str), rule->release_macro
            );
            rule->on_release_enabled = (rule->release_steps_count > 0);
            valid_count++;
        }
    }
    s_rules_count = valid_count;
    cJSON_Delete(root);
    return true;
}

static esp_err_t save_rules_json_to_nvs(const char *json_str) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    err = nvs_set_str(handle, NVS_KEY_JSON, json_str);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static bool load_rules_from_nvs(void) {
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    size_t required_size = 0;
    esp_err_t err = nvs_get_str(handle, NVS_KEY_JSON, NULL, &required_size);
    if (err != ESP_OK || required_size == 0 || required_size > 4096) {
        nvs_close(handle);
        return false;
    }
    char *buf = (char *)malloc(required_size);
    if (!buf) {
        nvs_close(handle);
        return false;
    }
    bool ok = false;
    if (nvs_get_str(handle, NVS_KEY_JSON, buf, &required_size) == ESP_OK) {
        ok = apply_rules_from_json(buf);
    }
    free(buf);
    nvs_close(handle);
    return ok;
}

static esp_err_t save_config_handler(httpd_req_t *req) {
    if (req->content_len == 0 || req->content_len > 4096) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid payload size");
        return ESP_FAIL;
    }
    char *buf = (char *)calloc(1, req->content_len + 1);
    if (!buf) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
        return ESP_FAIL;
    }

    size_t received = 0;
    while (received < req->content_len) {
        int ret = httpd_req_recv(req, buf + received, req->content_len - received);
        if (ret <= 0) {
            if (ret == HTTPD_SOCK_ERR_TIMEOUT) continue;
            free(buf);
            return ESP_FAIL;
        }
        received += (size_t)ret;
    }
    buf[received] = '\0';

    if (!apply_rules_from_json(buf)) {
        free(buf);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON format");
        return ESP_FAIL;
    }

    esp_err_t nvs_err = save_rules_json_to_nvs(buf);
    free(buf);
    if (nvs_err == ESP_OK) {
        ESP_LOGI(TAG, "Saved %u remap rule(s) to NVS Flash!", s_rules_count);
    } else {
        ESP_LOGW(TAG, "Rules applied in RAM, but NVS write failed: %s", esp_err_to_name(nvs_err));
    }

    httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t get_config_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateArray();
    for (int i = 0; i < s_rules_count; i++) {
        cJSON *item = cJSON_CreateObject();
        char trg_str[16];
        snprintf(trg_str, sizeof(trg_str), "%02X", s_remap_rules[i].trigger_key);
        cJSON_AddStringToObject(item, "trigger", trg_str);
        cJSON_AddStringToObject(item, "press", s_remap_rules[i].press_raw_str);
        cJSON_AddStringToObject(item, "release", s_remap_rules[i].release_raw_str);
        cJSON_AddItemToArray(root, item);
    }
    char *json_str = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_str, strlen(json_str));
    free(json_str);
    cJSON_Delete(root);
    return ESP_OK;
}

// =========================================================================
// 6. การจัดการเชื่อมต่อ Wi-Fi Station
// =========================================================================
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGI(TAG, "Wi-Fi disconnected. Reconnecting...");
        esp_wifi_connect();
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        esp_ip4addr_ntoa(&event->ip_info.ip, s_local_ip, sizeof(s_local_ip));
        ESP_LOGI(TAG, "Got IP Address: %s", s_local_ip);
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

void init_wifi(void) {
    s_wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    
    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &instance_got_ip));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    // ใช้ WIFI_PS_MIN_MODEM คู่กับ BLE Coexistence เพื่อไม่ให้วิทยุกระชากจังหวะเดียวกับ USB
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    ESP_LOGI(TAG, "Wi-Fi Station Init complete. Connecting to SSID: %s", WIFI_SSID);
}

void start_web_server(void) {
    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;

    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t index_uri = { .uri = "/", .method = HTTP_GET, .handler = get_html_handler, .user_ctx = NULL };
        httpd_register_uri_handler(server, &index_uri);
        
        httpd_uri_t save_uri = { .uri = "/api/save", .method = HTTP_POST, .handler = save_config_handler, .user_ctx = NULL };
        httpd_register_uri_handler(server, &save_uri);

        httpd_uri_t get_uri = { .uri = "/api/get", .method = HTTP_GET, .handler = get_config_handler, .user_ctx = NULL };
        httpd_register_uri_handler(server, &get_uri);
        
        ESP_LOGI(TAG, "Web Server running on port 80");
    }
}

// =========================================================================
// 7. ฟังก์ชันฝั่ง USB Host (แยกไปรันบน Core 1 ไม่ชนกับ Wi-Fi/BLE บน Core 0)
// =========================================================================
static inline int8_t clamp_int8(int16_t val) {
    if (val > 127) return 127;
    if (val < -127) return -127;
    return (int8_t)val;
}

static void process_mouse_report(const uint8_t *const data, const size_t length) {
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
    if (s_ble_connected && s_ble_hid_dev) {
        uint8_t mouse_report[] = {
            buttons,
            (uint8_t)clamp_int8(dx),
            (uint8_t)clamp_int8(dy),
            (uint8_t)wheel
        };
        esp_hidd_dev_input_set(s_ble_hid_dev, 0, REPORT_ID_MOUSE, mouse_report, sizeof(mouse_report));
    }
}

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
        if (hid_host_device_get_raw_input_report_data(hid_device_handle, data, sizeof(data), &data_length) == ESP_OK) {
            if (dev_params.proto == HID_PROTOCOL_KEYBOARD && data_length >= 8) {
                // รองรับทั้ง Boot Report 8 ไบต์ และ Non-Boot Report ที่มี Report ID นำหน้า (เช่น 9 ไบต์)
                const uint8_t *kbd = &data[0];
                if (data_length >= 9 && data[0] >= 0x01 && data[0] <= 0x05 && data[2] == 0x00) {
                    kbd = &data[1];
                }
                uint8_t modifiers = kbd[0];
                uint8_t pressed_keys[6];
                memcpy(pressed_keys, &kbd[2], 6);
                ESP_LOGI(TAG, "[KBD len=%u] Mod:0x%02X | Keys: %02X %02X %02X %02X %02X %02X | BLE:%d",
                         (unsigned)data_length, modifiers,
                         pressed_keys[0], pressed_keys[1], pressed_keys[2],
                         pressed_keys[3], pressed_keys[4], pressed_keys[5],
                         s_ble_connected);
                process_keyboard_input(modifiers, pressed_keys);
            } else if (dev_params.proto == HID_PROTOCOL_MOUSE) {
                process_mouse_report(data, data_length);
            }
        }
        break;

    case HID_HOST_INTERFACE_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "USB HID Device (Proto %d) Disconnected", dev_params.proto);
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

    const hid_host_device_config_t dev_config = {
        .callback = hid_host_interface_callback,
        .callback_arg = NULL
    };

    if (event == HID_HOST_DRIVER_EVENT_CONNECTED) {
        // เปิดเฉพาะอินเทอร์เฟซ Keyboard (1) และ Mouse (2) เท่านั้น ข้าม Proto 0 (Vendor/Media) เพื่อไม่ให้แย่ง Endpoint
        if (dev_params.proto != HID_PROTOCOL_KEYBOARD && dev_params.proto != HID_PROTOCOL_MOUSE) {
            ESP_LOGI(TAG, "Skipping non-boot HID interface (SubClass:%d, Proto:%d)",
                     dev_params.sub_class, dev_params.proto);
            return;
        }

        ESP_LOGI(TAG, "USB HID Device Connected! Proto: %d (1=Kbd, 2=Mouse)", dev_params.proto);
        if (hid_host_device_open(hid_device_handle, &dev_config) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to open HID device (Proto %d)", dev_params.proto);
            return;
        }

        if (dev_params.sub_class == HID_SUBCLASS_BOOT_INTERFACE) {
            esp_err_t err = hid_class_request_set_protocol(hid_device_handle, HID_REPORT_PROTOCOL_BOOT);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Set boot protocol skipped (0x%x)", err);
            } else if (dev_params.proto == HID_PROTOCOL_KEYBOARD) {
                err = hid_class_request_set_idle(hid_device_handle, 0, 0);
                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "Set idle skipped (0x%x)", err);
                }
            }
        }

        ESP_ERROR_CHECK(hid_host_device_start(hid_device_handle));
        ESP_LOGI(TAG, "USB HID Interface (Proto %d) Started Successfully!", dev_params.proto);
    }
}

static void usb_lib_task(void *arg) {
    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    // ติดตั้ง USB Host บน Core 1 เพื่อให้ USB DWC2 ISR ผูกกับ Core 1 ไม่ชนกับ Wi-Fi/BLE บน Core 0
    ESP_ERROR_CHECK(usb_host_install(&host_config));
    xTaskNotifyGive((TaskHandle_t)arg);

    ESP_LOGI(TAG, "USB Host Library event task started on Core 1");
    while (true) {
        uint32_t event_flags;
        usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
}

// =========================================================================
// 8. เริ่มต้นบอร์ด (Main)
// =========================================================================
void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 0. สร้าง Queue และ Worker Task สำหรับรันลำดับ Macro แบบไม่บล็อก USB Callback
    s_macro_queue = xQueueCreate(8, sizeof(macro_job_t));
    assert(s_macro_queue != NULL);
    xTaskCreatePinnedToCore(macro_worker_task, "macro_worker", 4096, NULL, 10, NULL, 0);

    // 1. เริ่มต้น BLE HID (Official esp_hidd) ก่อนเหมือน controller_ble
    init_ble_hid();

    // 2. สร้าง Task ดูแลระบบ USB Host บน Core 1 (แยกขาดจาก Wi-Fi/BLE บน Core 0)
    BaseType_t task_created = xTaskCreatePinnedToCore(
        usb_lib_task, "usb_events", 4096, xTaskGetCurrentTaskHandle(), 23, NULL, 1
    );
    assert(task_created == pdTRUE);
    ulTaskNotifyTake(false, pdMS_TO_TICKS(1000));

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

    // 4. เริ่มต้น Wi-Fi และ Web Server บน Core 0
    init_wifi();
    xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(5000));
    start_web_server();

    // โหลดค่า Remap จาก NVS Flash ก่อน หากยังไม่มีให้ใช้ค่าเริ่มต้น (Right Ctrl -> Ctrl+C / Ctrl+V)
    if (load_rules_from_nvs()) {
        ESP_LOGI(TAG, "Loaded %u remap rule(s) from NVS Flash", s_rules_count);
    } else {
        ESP_LOGI(TAG, "No saved rules in NVS, applying default rule (Right Ctrl -> Copy/Paste)");
        s_remap_rules[0].trigger_key = 0xE4;
        s_remap_rules[0].on_press_enabled = true;
        s_remap_rules[0].press_macro[0] = (macro_step_t){STEP_PRESS, 0xE0};
        s_remap_rules[0].press_macro[1] = (macro_step_t){STEP_PRESS, 0x06};
        s_remap_rules[0].press_macro[2] = (macro_step_t){STEP_RELEASE, 0x06};
        s_remap_rules[0].press_macro[3] = (macro_step_t){STEP_RELEASE, 0xE0};
        s_remap_rules[0].press_steps_count = 4;
        snprintf(s_remap_rules[0].press_raw_str, sizeof(s_remap_rules[0].press_raw_str),
                 "%s", "Press:E0,Press:06,Release:06,Release:E0");

        s_remap_rules[0].on_release_enabled = true;
        s_remap_rules[0].release_macro[0] = (macro_step_t){STEP_PRESS, 0xE0};
        s_remap_rules[0].release_macro[1] = (macro_step_t){STEP_PRESS, 0x19};
        s_remap_rules[0].release_macro[2] = (macro_step_t){STEP_RELEASE, 0x19};
        s_remap_rules[0].release_macro[3] = (macro_step_t){STEP_RELEASE, 0xE0};
        s_remap_rules[0].release_steps_count = 4;
        snprintf(s_remap_rules[0].release_raw_str, sizeof(s_remap_rules[0].release_raw_str),
                 "%s", "Press:E0,Press:19,Release:19,Release:E0");
        s_rules_count = 1;
    }

    // หลีกเลี่ยงคอมไพเลอร์เตือนตัวแปรไม่ได้ใช้งาน (Unused variables)
    ESP_LOGI(TAG, "HID Descriptor Registry Length: %d", (int)sizeof(hid_report_map));
    ESP_LOGI(TAG, "================================================");
    ESP_LOGI(TAG, "SYSTEM STARTED: Open http://%s on your PC browser", s_local_ip);
    ESP_LOGI(TAG, "================================================");
}
