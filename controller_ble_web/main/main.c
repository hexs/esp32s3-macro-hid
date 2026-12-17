#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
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
// 1. โครงสร้างข้อมูล KeyScript VM & Bitmap State-Tracking Engine
// =========================================================================
#define MAX_SCRIPT_RULES     24
#define MAX_SCRIPT_TEXT_LEN  512
#define MAX_VM_OPS           48

typedef enum {
    OP_NOP = 0,
    OP_PRESS = 1,
    OP_RELEASE = 2,
    OP_DELAY = 3,
    OP_JZ_PHYS = 4,
    OP_JNZ_PHYS = 5,
    OP_JZ_VIRT = 6,
    OP_JNZ_VIRT = 7,
    OP_JMP = 8
} vm_opcode_t;

typedef struct {
    uint8_t opcode;
    uint8_t arg8;
    uint16_t arg16;
} vm_op_t;

typedef struct {
    vm_op_t ops[MAX_VM_OPS];
    uint8_t len;
    bool has_delay;
} vm_prog_t;

typedef struct {
    uint8_t trigger_key;
    bool active;
    vm_prog_t on_press;
    vm_prog_t on_release;
    vm_prog_t on_hold;
    char script[MAX_SCRIPT_TEXT_LEN];
} key_script_rule_t;

static key_script_rule_t s_script_rules[MAX_SCRIPT_RULES];
static uint8_t s_rules_count = 0;

// 256-bit Bitmap สำหรับจำสถานะปุ่มจริง (Physical USB) และปุ่มจำลอง (Virtual BLE)
static uint8_t s_phys_bitmap[32] = {0};
static uint8_t s_virt_bitmap[32] = {0};
static portMUX_TYPE s_state_mux = portMUX_INITIALIZER_UNLOCKED;

static inline bool bitmap_get(const uint8_t *bm, uint8_t code) {
    return (bm[code >> 3] & (1U << (code & 7))) != 0;
}

static inline void bitmap_set(uint8_t *bm, uint8_t code, bool val) {
    if (val) {
        bm[code >> 3] |= (uint8_t)(1U << (code & 7));
    } else {
        bm[code >> 3] &= (uint8_t)~(1U << (code & 7));
    }
}

typedef struct {
    uint8_t code;
    const char *name;
} key_name_entry_t;

// ตาราง 104-Key ANSI มาตรฐาน + ชื่อเรียกย่อ (Aliases)
static const key_name_entry_t s_key_name_table[] = {
    // Function Row (R0)
    {0x29, "Esc"},
    {0x3A, "F1"}, {0x3B, "F2"}, {0x3C, "F3"}, {0x3D, "F4"},
    {0x3E, "F5"}, {0x3F, "F6"}, {0x40, "F7"}, {0x41, "F8"},
    {0x42, "F9"}, {0x43, "F10"}, {0x44, "F11"}, {0x45, "F12"},
    {0x46, "PrtSc"}, {0x47, "ScrLk"}, {0x48, "Pause"},
    // Number Row (R1)
    {0x35, "Grave"},
    {0x1E, "1"}, {0x1F, "2"}, {0x20, "3"}, {0x21, "4"}, {0x22, "5"},
    {0x23, "6"}, {0x24, "7"}, {0x25, "8"}, {0x26, "9"}, {0x27, "0"},
    {0x2D, "Minus"}, {0x2E, "Equal"}, {0x2A, "Backspace"},
    {0x49, "Ins"}, {0x4A, "Home"}, {0x4B, "PgUp"},
    {0x53, "NumLock"}, {0x54, "KP_Slash"}, {0x55, "KP_Asterisk"}, {0x56, "KP_Minus"},
    // QWERTY Row (R2)
    {0x2B, "Tab"},
    {0x14, "Q"}, {0x1A, "W"}, {0x08, "E"}, {0x15, "R"}, {0x17, "T"},
    {0x1C, "Y"}, {0x18, "U"}, {0x0C, "I"}, {0x12, "O"}, {0x13, "P"},
    {0x2F, "LBracket"}, {0x30, "RBracket"}, {0x31, "Backslash"},
    {0x4C, "Del"}, {0x4D, "End"}, {0x4E, "PgDn"},
    {0x5F, "KP_7"}, {0x60, "KP_8"}, {0x61, "KP_9"}, {0x57, "KP_Plus"},
    // ASDF Row (R3)
    {0x39, "CapsLock"},
    {0x04, "A"}, {0x16, "S"}, {0x07, "D"}, {0x09, "F"}, {0x0A, "G"},
    {0x0B, "H"}, {0x0D, "J"}, {0x0E, "K"}, {0x0F, "L"},
    {0x33, "Semicolon"}, {0x34, "Quote"}, {0x28, "Enter"},
    {0x5C, "KP_4"}, {0x5D, "KP_5"}, {0x5E, "KP_6"},
    // ZXCV Row (R4)
    {0xE1, "LShift"},
    {0x1D, "Z"}, {0x1B, "X"}, {0x06, "C"}, {0x19, "V"}, {0x05, "B"},
    {0x11, "N"}, {0x10, "M"}, {0x36, "Comma"}, {0x37, "Period"}, {0x38, "Slash"},
    {0xE5, "RShift"},
    {0x52, "Up"},
    {0x59, "KP_1"}, {0x5A, "KP_2"}, {0x5B, "KP_3"}, {0x58, "KP_Enter"},
    // Bottom Row (R5)
    {0xE0, "LCtrl"}, {0xE3, "LWin"}, {0xE2, "LAlt"},
    {0x2C, "Space"},
    {0xE6, "RAlt"}, {0xE7, "RWin"}, {0x65, "Menu"}, {0xE4, "RCtrl"},
    {0x50, "Left"}, {0x51, "Down"}, {0x4F, "Right"},
    {0x62, "KP_0"}, {0x63, "KP_Dot"},
    // Friendly Aliases
    {0xE0, "L-Ctrl"}, {0xE4, "R-Ctrl"}, {0xE0, "Ctrl"},
    {0xE1, "L-Shift"}, {0xE5, "R-Shift"}, {0xE1, "Shift"},
    {0xE2, "L-Alt"}, {0xE6, "R-Alt"}, {0xE2, "Alt"},
    {0xE3, "L-GUI"}, {0xE7, "R-GUI"}, {0xE3, "Win"},
    {0x39, "Caps"}, {0x2A, "Bksp"}, {0x28, "Return"},
    {0x2C, "Spacebar"}, {0x4C, "Delete"}, {0x49, "Insert"}
};

static bool resolve_key_name(const char *token, uint8_t *out_code) {
    if (!token || !token[0]) return false;
    char clean[32];
    size_t j = 0;
    for (size_t i = 0; token[i] != '\0' && j < sizeof(clean) - 1; i++) {
        if (!isspace((unsigned char)token[i])) {
            clean[j++] = token[i];
        }
    }
    clean[j] = '\0';
    if (j == 0) return false;

    size_t count = sizeof(s_key_name_table) / sizeof(s_key_name_table[0]);
    for (size_t i = 0; i < count; i++) {
        if (strcasecmp(clean, s_key_name_table[i].name) == 0) {
            *out_code = s_key_name_table[i].code;
            return true;
        }
    }
    if (strncasecmp(clean, "0x", 2) == 0 && clean[2] != '\0') {
        char *endp = NULL;
        long val = strtol(clean + 2, &endp, 16);
        if (endp && *endp == '\0' && val >= 0 && val <= 0xFF) {
            *out_code = (uint8_t)val;
            return true;
        }
    }
    if (strlen(clean) == 2 && isxdigit((unsigned char)clean[0]) && isxdigit((unsigned char)clean[1])) {
        *out_code = (uint8_t)strtol(clean, NULL, 16);
        return true;
    }
    return false;
}

static const char *get_key_display_name(uint8_t code) {
    size_t count = sizeof(s_key_name_table) / sizeof(s_key_name_table[0]);
    for (size_t i = 0; i < count; i++) {
        if (s_key_name_table[i].code == code) {
            return s_key_name_table[i].name;
        }
    }
    return "Key";
}

// =========================================================================
// 1.1 ตัวแปลภาษา KeyScript DSL -> Compact VM Bytecode
// =========================================================================
typedef struct {
    int indent;
    bool is_else;
    uint8_t patch_idx;
} block_frame_t;

static void close_vm_blocks(vm_prog_t *prog, block_frame_t *stack, int *sp, int target_indent, bool next_is_else) {
    while (*sp > 0 && stack[*sp - 1].indent > target_indent) {
        (*sp)--;
        prog->ops[stack[*sp].patch_idx].arg16 = prog->len;
    }
    if (next_is_else) {
        if (*sp > 0 && stack[*sp - 1].indent == target_indent && !stack[*sp - 1].is_else && prog->len < MAX_VM_OPS) {
            uint8_t if_patch = stack[*sp - 1].patch_idx;
            uint8_t jmp_idx = prog->len;
            prog->ops[prog->len++] = (vm_op_t){OP_JMP, 0, 0};
            prog->ops[if_patch].arg16 = prog->len;
            stack[*sp - 1].is_else = true;
            stack[*sp - 1].patch_idx = jmp_idx;
        }
    } else {
        while (*sp > 0 && stack[*sp - 1].indent >= target_indent) {
            (*sp)--;
            prog->ops[stack[*sp].patch_idx].arg16 = prog->len;
        }
    }
}

static bool parse_condition_expr(char *cond, uint8_t *out_op, uint8_t *out_kcode, int line_no, char *err_buf, size_t err_sz) {
    while (*cond && isspace((unsigned char)*cond)) cond++;
    bool neg = false;
    if (strncasecmp(cond, "not ", 4) == 0) {
        neg = true;
        cond += 4;
        while (*cond && isspace((unsigned char)*cond)) cond++;
    }
    size_t clen = strlen(cond);
    while (clen > 0 && isspace((unsigned char)cond[clen - 1])) {
        cond[--clen] = '\0';
    }

    if (clen > 14 && strncasecmp(cond, "is_virt_down(", 13) == 0 && cond[clen - 1] == ')') {
        cond[clen - 1] = '\0';
        if (!resolve_key_name(cond + 13, out_kcode)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, cond + 13);
            return false;
        }
        *out_op = neg ? OP_JNZ_VIRT : OP_JZ_VIRT;
        return true;
    }
    if (clen > 14 && strncasecmp(cond, "is_phys_down(", 13) == 0 && cond[clen - 1] == ')') {
        cond[clen - 1] = '\0';
        if (!resolve_key_name(cond + 13, out_kcode)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, cond + 13);
            return false;
        }
        *out_op = neg ? OP_JNZ_PHYS : OP_JZ_PHYS;
        return true;
    }
    if (clen > 6 && strncasecmp(cond, "down(", 5) == 0 && cond[clen - 1] == ')') {
        cond[clen - 1] = '\0';
        if (!resolve_key_name(cond + 5, out_kcode)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, cond + 5);
            return false;
        }
        *out_op = neg ? OP_JNZ_VIRT : OP_JZ_VIRT;
        return true;
    }
    if (clen > 6 && strncasecmp(cond, "press ", 6) == 0) {
        if (!resolve_key_name(cond + 6, out_kcode)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, cond + 6);
            return false;
        }
        *out_op = neg ? OP_JNZ_VIRT : OP_JZ_VIRT;
        return true;
    }
    if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid condition '%s'", line_no, cond);
    return false;
}

static bool compile_keyscript(const char *src, key_script_rule_t *rule, char *err_buf, size_t err_sz) {
    memset(&rule->on_press, 0, sizeof(vm_prog_t));
    memset(&rule->on_release, 0, sizeof(vm_prog_t));
    memset(&rule->on_hold, 0, sizeof(vm_prog_t));
    if (err_buf && err_sz > 0) err_buf[0] = '\0';
    if (!src || src[0] == '\0') return true;

    vm_prog_t *cur_prog = NULL;
    block_frame_t stack[12];
    int sp = 0;
    int line_no = 0;
    const char *p = src;

    while (*p != '\0') {
        line_no++;
        char line[160];
        size_t len = 0;
        while (*p != '\0' && *p != '\n' && *p != '\r') {
            if (len < sizeof(line) - 1) line[len++] = *p;
            p++;
        }
        if (*p == '\r') p++;
        if (*p == '\n') p++;
        line[len] = '\0';

        for (size_t i = 0; line[i] != '\0'; i++) {
            if (line[i] == '#' || (line[i] == '/' && line[i + 1] == '/')) {
                line[i] = '\0';
                break;
            }
        }

        int indent = 0;
        size_t idx = 0;
        while (line[idx] == ' ' || line[idx] == '\t') {
            indent += (line[idx] == '\t') ? 4 : 1;
            idx++;
        }

        char *s = &line[idx];
        size_t slen = strlen(s);
        while (slen > 0 && isspace((unsigned char)s[slen - 1])) {
            s[--slen] = '\0';
        }
        if (slen == 0) continue;

        if (indent == 0 && s[slen - 1] == ':') {
            if (cur_prog) {
                close_vm_blocks(cur_prog, stack, &sp, 0, false);
            }
            s[--slen] = '\0';
            while (slen > 0 && isspace((unsigned char)s[slen - 1])) {
                s[--slen] = '\0';
            }
            if (strcasecmp(s, "on_press") == 0 || strcasecmp(s, "press") == 0) {
                cur_prog = &rule->on_press;
            } else if (strcasecmp(s, "on_release") == 0 || strcasecmp(s, "release") == 0) {
                cur_prog = &rule->on_release;
            } else if (strcasecmp(s, "on_hold") == 0 || strcasecmp(s, "hold") == 0) {
                cur_prog = &rule->on_hold;
            } else if (strncasecmp(s, "if press ", 9) == 0) {
                cur_prog = (rule->on_press.len == 0) ? &rule->on_press : &rule->on_hold;
            } else if (strncasecmp(s, "if release ", 11) == 0) {
                cur_prog = &rule->on_release;
            } else {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown event '%s:'", line_no, s);
                return false;
            }
            sp = 0;
            continue;
        }

        if (!cur_prog) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Statement outside on_press/on_release/on_hold", line_no);
            return false;
        }

        if (strcasecmp(s, "else:") == 0 || strcasecmp(s, "else") == 0) {
            while (sp > 0 && stack[sp - 1].indent > indent) {
                sp--;
                cur_prog->ops[stack[sp].patch_idx].arg16 = cur_prog->len;
            }
            if (sp == 0 || stack[sp - 1].indent != indent || stack[sp - 1].is_else || cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: 'else:' without matching 'if'", line_no);
                return false;
            }
            close_vm_blocks(cur_prog, stack, &sp, indent, true);
            continue;
        }

        if (strncasecmp(s, "elif ", 5) == 0 && s[slen - 1] == ':') {
            while (sp > 0 && stack[sp - 1].indent > indent) {
                sp--;
                cur_prog->ops[stack[sp].patch_idx].arg16 = cur_prog->len;
            }
            if (sp == 0 || stack[sp - 1].indent != indent || stack[sp - 1].is_else || sp >= 12 || cur_prog->len + 2 > MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: 'elif' without matching 'if'", line_no);
                return false;
            }
            close_vm_blocks(cur_prog, stack, &sp, indent, true);
            s[slen - 1] = '\0';
            uint8_t op = OP_NOP, kcode = 0;
            if (!parse_condition_expr(s + 5, &op, &kcode, line_no, err_buf, err_sz)) {
                return false;
            }
            uint8_t patch_idx = cur_prog->len;
            cur_prog->ops[cur_prog->len++] = (vm_op_t){op, kcode, 0};
            stack[sp++] = (block_frame_t){indent, false, patch_idx};
            continue;
        }

        close_vm_blocks(cur_prog, stack, &sp, indent, false);

        if (strncasecmp(s, "if ", 3) == 0 && s[slen - 1] == ':') {
            if (sp >= 12 || cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Script nesting/length limit exceeded", line_no);
                return false;
            }
            s[slen - 1] = '\0';
            uint8_t op = OP_NOP, kcode = 0;
            if (!parse_condition_expr(s + 3, &op, &kcode, line_no, err_buf, err_sz)) {
                return false;
            }
            uint8_t patch_idx = cur_prog->len;
            cur_prog->ops[cur_prog->len++] = (vm_op_t){op, kcode, 0};
            stack[sp++] = (block_frame_t){indent, false, patch_idx};
            continue;
        }

        if (strcasecmp(s, "pass") == 0) {
            if (cur_prog->len < MAX_VM_OPS) {
                cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_NOP, 0, 0};
            }
            continue;
        }

        char cmd[24] = {0};
        char arg1[32] = {0};
        int arg2 = 15;
        int n = sscanf(s, "%23s %31s %d", cmd, arg1, &arg2);
        if (n >= 2 && strcasecmp(cmd, "press") == 0) {
            uint8_t kcode = 0;
            if (!resolve_key_name(arg1, &kcode)) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, arg1);
                return false;
            }
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_PRESS, kcode, 0};
        } else if (n >= 2 && strcasecmp(cmd, "release") == 0) {
            uint8_t kcode = 0;
            if (!resolve_key_name(arg1, &kcode)) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, arg1);
                return false;
            }
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_RELEASE, kcode, 0};
        } else if (n >= 2 && strcasecmp(cmd, "tap") == 0) {
            uint8_t kcode = 0;
            if (!resolve_key_name(arg1, &kcode)) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, arg1);
                return false;
            }
            uint16_t ms = (n >= 3 && arg2 > 0) ? (uint16_t)arg2 : 15;
            if (cur_prog->len + 3 > MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_PRESS, kcode, 0};
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_DELAY, 0, ms};
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_RELEASE, kcode, 0};
            cur_prog->has_delay = true;
        } else if (n >= 2 && (strcasecmp(cmd, "delay") == 0 || strcasecmp(cmd, "wait") == 0 || strcasecmp(cmd, "sleep") == 0)) {
            int ms = atoi(arg1);
            if (ms < 0) ms = 0;
            if (ms > 10000) ms = 10000;
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_DELAY, 0, (uint16_t)ms};
            cur_prog->has_delay = true;
        } else {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown command '%s'", line_no, s);
            return false;
        }
    }

    if (cur_prog) {
        close_vm_blocks(cur_prog, stack, &sp, 0, false);
    }
    return true;
}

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

// สังเคราะห์ HID Report 8 ไบต์จาก s_virt_bitmap แล้วส่งออก BLE ทันทีเมื่อมีการเปลี่ยนแปลง
static void sync_virtual_keyboard_ble(bool force_send) {
    static uint8_t last_mod = 0;
    static uint8_t last_keys[6] = {0};
    static bool first_run = true;

    uint8_t mod = 0;
    uint8_t keys[6] = {0};
    int k_idx = 0;

    portENTER_CRITICAL(&s_state_mux);
    mod = s_virt_bitmap[0xE0 >> 3];
    for (uint16_t code = 0x04; code <= 0x65 && k_idx < 6; code++) {
        if (bitmap_get(s_virt_bitmap, (uint8_t)code)) {
            keys[k_idx++] = (uint8_t)code;
        }
    }
    portEXIT_CRITICAL(&s_state_mux);

    if (force_send || first_run || mod != last_mod || memcmp(keys, last_keys, 6) != 0) {
        send_keyboard_report(mod, keys);
        last_mod = mod;
        memcpy(last_keys, keys, 6);
        first_run = false;
    }
}

static void reset_keyboard_states(void) {
    portENTER_CRITICAL(&s_state_mux);
    memset(s_phys_bitmap, 0, sizeof(s_phys_bitmap));
    memset(s_virt_bitmap, 0, sizeof(s_virt_bitmap));
    portEXIT_CRITICAL(&s_state_mux);
    sync_virtual_keyboard_ble(true);
}

typedef struct {
    vm_prog_t prog;
} vm_job_t;

static QueueHandle_t s_vm_queue = NULL;

// รัน Bytecode ของ KeyScript (รองรับทั้งโหมด Inline ระดับไมโครวินาที และโหมด Worker เมื่อมี delay)
static void execute_vm_prog(const vm_prog_t *prog, bool allow_sleep) {
    uint8_t pc = 0;
    uint16_t guard = 0;

    while (pc < prog->len && guard++ < 256) {
        vm_op_t ins = prog->ops[pc];
        switch (ins.opcode) {
        case OP_NOP:
            pc++;
            break;
        case OP_PRESS: {
            bool changed = false;
            portENTER_CRITICAL(&s_state_mux);
            if (!bitmap_get(s_virt_bitmap, ins.arg8)) {
                bitmap_set(s_virt_bitmap, ins.arg8, true);
                changed = true;
            }
            portEXIT_CRITICAL(&s_state_mux);
            if (changed) {
                sync_virtual_keyboard_ble(true);
            }
            pc++;
            break;
        }
        case OP_RELEASE: {
            bool changed = false;
            portENTER_CRITICAL(&s_state_mux);
            if (bitmap_get(s_virt_bitmap, ins.arg8)) {
                bitmap_set(s_virt_bitmap, ins.arg8, false);
                changed = true;
            }
            portEXIT_CRITICAL(&s_state_mux);
            if (changed) {
                sync_virtual_keyboard_ble(true);
            }
            pc++;
            break;
        }
        case OP_DELAY:
            if (allow_sleep && ins.arg16 > 0) {
                vTaskDelay(pdMS_TO_TICKS(ins.arg16));
            }
            pc++;
            break;
        case OP_JZ_PHYS: {
            bool down;
            portENTER_CRITICAL(&s_state_mux);
            down = bitmap_get(s_phys_bitmap, ins.arg8);
            portEXIT_CRITICAL(&s_state_mux);
            pc = down ? (uint8_t)(pc + 1) : (uint8_t)ins.arg16;
            break;
        }
        case OP_JNZ_PHYS: {
            bool down;
            portENTER_CRITICAL(&s_state_mux);
            down = bitmap_get(s_phys_bitmap, ins.arg8);
            portEXIT_CRITICAL(&s_state_mux);
            pc = down ? (uint8_t)ins.arg16 : (uint8_t)(pc + 1);
            break;
        }
        case OP_JZ_VIRT: {
            bool down;
            portENTER_CRITICAL(&s_state_mux);
            down = bitmap_get(s_virt_bitmap, ins.arg8);
            portEXIT_CRITICAL(&s_state_mux);
            pc = down ? (uint8_t)(pc + 1) : (uint8_t)ins.arg16;
            break;
        }
        case OP_JNZ_VIRT: {
            bool down;
            portENTER_CRITICAL(&s_state_mux);
            down = bitmap_get(s_virt_bitmap, ins.arg8);
            portEXIT_CRITICAL(&s_state_mux);
            pc = down ? (uint8_t)ins.arg16 : (uint8_t)(pc + 1);
            break;
        }
        case OP_JMP:
            pc = (uint8_t)ins.arg16;
            break;
        default:
            pc = prog->len;
            break;
        }
    }
}

static void dispatch_vm_prog(const vm_prog_t *prog) {
    if (!prog || prog->len == 0) {
        return;
    }
    if (!prog->has_delay) {
        execute_vm_prog(prog, false);
    } else if (s_vm_queue) {
        vm_job_t job;
        job.prog = *prog;
        if (xQueueSend(s_vm_queue, &job, 0) != pdTRUE) {
            ESP_LOGW(TAG, "VM queue full, dropping delayed macro");
        }
    }
}

static void script_worker_task(void *arg) {
    (void)arg;
    vm_job_t job;
    while (true) {
        if (xQueueReceive(s_vm_queue, &job, pdMS_TO_TICKS(20)) == pdTRUE) {
            execute_vm_prog(&job.prog, true);
        }
        for (uint8_t r = 0; r < s_rules_count; r++) {
            if (s_script_rules[r].active && s_script_rules[r].on_hold.len > 0) {
                uint8_t trig = s_script_rules[r].trigger_key;
                bool held = false;
                portENTER_CRITICAL(&s_state_mux);
                held = bitmap_get(s_phys_bitmap, trig);
                portEXIT_CRITICAL(&s_state_mux);
                if (held) {
                    execute_vm_prog(&s_script_rules[r].on_hold, true);
                }
            }
        }
    }
}

static int find_script_rule_index(uint8_t keycode) {
    for (uint8_t r = 0; r < s_rules_count; r++) {
        if (s_script_rules[r].active && s_script_rules[r].trigger_key == keycode) {
            return (int)r;
        }
    }
    return -1;
}

// =========================================================================
// 3. ระบบวิเคราะห์การกดปุ่มแบบ Bitmap Diff + KeyScript Engine
// =========================================================================
static void process_keyboard_input(uint8_t modifiers, const uint8_t *keys) {
    uint8_t new_phys[32] = {0};
    new_phys[0xE0 >> 3] = modifiers;
    for (int i = 0; i < 6; i++) {
        if (keys[i] >= 0x04) {
            bitmap_set(new_phys, keys[i], true);
        }
    }

    uint8_t prev_phys[32];
    portENTER_CRITICAL(&s_state_mux);
    memcpy(prev_phys, s_phys_bitmap, 32);
    memcpy(s_phys_bitmap, new_phys, 32);
    portEXIT_CRITICAL(&s_state_mux);

    bool unscripted_changed = false;

    // 3.1 ประมวลผลขอบขาขึ้น (Release Events) ก่อนเสมอ
    for (int code = 0x04; code <= 0xE7; code++) {
        if (code > 0x65 && code < 0xE0) continue;
        bool was_down = bitmap_get(prev_phys, (uint8_t)code);
        bool now_down = bitmap_get(new_phys, (uint8_t)code);
        if (was_down && !now_down) {
            int r_idx = find_script_rule_index((uint8_t)code);
            if (r_idx >= 0) {
                dispatch_vm_prog(&s_script_rules[r_idx].on_release);
            } else {
                portENTER_CRITICAL(&s_state_mux);
                bitmap_set(s_virt_bitmap, (uint8_t)code, false);
                portEXIT_CRITICAL(&s_state_mux);
                unscripted_changed = true;
            }
        }
    }

    // 3.2 ประมวลผลขอบขาลง (Press Events)
    for (int code = 0x04; code <= 0xE7; code++) {
        if (code > 0x65 && code < 0xE0) continue;
        bool was_down = bitmap_get(prev_phys, (uint8_t)code);
        bool now_down = bitmap_get(new_phys, (uint8_t)code);
        if (!was_down && now_down) {
            int r_idx = find_script_rule_index((uint8_t)code);
            if (r_idx >= 0) {
                dispatch_vm_prog(&s_script_rules[r_idx].on_press);
            } else {
                portENTER_CRITICAL(&s_state_mux);
                bitmap_set(s_virt_bitmap, (uint8_t)code, true);
                portEXIT_CRITICAL(&s_state_mux);
                unscripted_changed = true;
            }
        }
    }

    if (unscripted_changed) {
        sync_virtual_keyboard_ble(false);
    }
}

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
const char* html_page = R"rawhtml(<!DOCTYPE html>
<html lang="th">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ESP32-S3 KeyScript Studio (104-Key ANSI)</title>
<style>
:root{
  --pitch:46px;
  --gap:4px;
  --bg:#0f1115;
  --panel:#181b22;
  --panel-2:#1f2430;
  --border:#2c3344;
  --accent:#00e5ff;
  --accent-dim:rgba(0,229,255,0.16);
  --ok:#00e676;
  --err:#ff5252;
  --warn:#ffd740;
  --text:#e6edf3;
  --muted:#8b949e;
}
*{box-sizing:border-box;}
body{
  font-family:"Segoe UI",system-ui,-apple-system,sans-serif;
  background:var(--bg);
  color:var(--text);
  margin:0;
  padding:20px 16px 56px;
}
.app{max-width:1180px;margin:0 auto;}
.topbar{
  display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:12px;
  background:var(--panel);border:1px solid var(--border);border-radius:12px;
  padding:16px 20px;margin-bottom:12px;box-shadow:0 8px 24px rgba(0,0,0,0.35);
}
.title-wrap h2{margin:0;font-size:1.22rem;color:var(--accent);display:flex;align-items:center;gap:8px;}
.title-wrap p{margin:4px 0 0;font-size:0.84rem;color:var(--muted);}
.toolbar{display:flex;flex-wrap:wrap;align-items:center;gap:8px;}

.status-strip{
  display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:12px;
  background:var(--panel);border:1px solid var(--border);border-radius:10px;
  padding:10px 16px;margin-bottom:14px;font-size:0.82rem;
}
.strip-left,.strip-right{display:flex;flex-wrap:wrap;align-items:center;gap:10px;}
.pill{
  display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:999px;
  background:var(--panel-2);border:1px solid var(--border);color:var(--text);font-weight:600;
}
.pill .dot{width:8px;height:8px;border-radius:50%;background:#6e7681;}
.pill.online .dot{background:var(--ok);box-shadow:0 0 6px var(--ok);}
.pill.dirty{border-color:var(--warn);color:var(--warn);background:rgba(255,215,64,0.1);}

.meter-wrap{display:flex;align-items:center;gap:8px;}
.meter-bar{width:130px;height:8px;background:#0d1016;border:1px solid var(--border);border-radius:999px;overflow:hidden;}
.meter-fill{height:100%;width:0%;background:linear-gradient(90deg,#00e5ff,#00e676);transition:width 0.2s;}
.meter-fill.warn{background:linear-gradient(90deg,#ffd740,#ff9100);}
.meter-fill.crit{background:#ff5252;}

button,select,input[type="text"]{
  font-family:inherit;font-size:0.84rem;font-weight:600;
  padding:8px 13px;border-radius:8px;border:1px solid var(--border);
  background:var(--panel-2);color:var(--text);transition:0.15s;
}
input[type="text"]{font-weight:400;background:#12151c;}
input[type="text"]:focus,select:focus{outline:none;border-color:var(--accent);}
button,select{cursor:pointer;}
button:hover{border-color:var(--accent);color:#fff;}
button:disabled{opacity:0.45;cursor:not-allowed;border-color:var(--border);color:var(--muted);}
.btn-primary{background:var(--accent);color:#0b0e14;border-color:var(--accent);font-weight:700;}
.btn-primary:hover{background:#33ebff;color:#0b0e14;}
.btn-danger{background:rgba(255,82,82,0.15);color:#ff8a80;border-color:rgba(255,82,82,0.4);}
.btn-danger:hover{background:#ff5252;color:#fff;border-color:#ff5252;}
.btn-tester.active{background:rgba(0,230,118,0.18);border-color:var(--ok);color:#69f0ae;}

.banner{
  display:none;padding:10px 14px;border-radius:8px;margin-bottom:14px;font-size:0.86rem;
}
.banner.ok{display:block;background:rgba(0,230,118,0.12);border:1px solid var(--ok);color:#69f0ae;}
.banner.err{display:block;background:rgba(255,82,82,0.14);border:1px solid var(--err);color:#ff8a80;}

/* Live Tester Panel */
.tester-bar{
  display:none;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:10px;
  background:rgba(0,230,118,0.08);border:1px solid rgba(0,230,118,0.4);border-radius:10px;
  padding:10px 16px;margin-bottom:14px;font-size:0.86rem;
}
.tester-bar.open{display:flex;}
.tester-readout code{
  background:#121820;color:#69f0ae;padding:2px 7px;border-radius:5px;
  font-family:Consolas,monospace;font-weight:700;
}

/* Full-Size 104-Key ANSI Keyboard Case */
.kb-scroll{overflow-x:auto;padding-bottom:6px;}
.kb-case{
  display:inline-flex;align-items:flex-start;gap:calc(var(--pitch) * 0.35);
  background:linear-gradient(180deg,#1b1f27 0%,#12151b 100%);
  border:2px solid #2d3446;border-radius:14px;padding:18px;
  box-shadow:0 14px 34px rgba(0,0,0,0.55),inset 0 1px 0 rgba(255,255,255,0.05);
  user-select:none;min-width:max-content;
}
.kb-zone{display:flex;flex-direction:column;gap:var(--gap);}
.kb-row{display:flex;gap:var(--gap);height:calc(var(--pitch) - var(--gap));}
.kb-row.fn-row{margin-bottom:calc(var(--pitch) * 0.28);}
.kb-spacer{height:100%;flex:0 0 auto;}
.kb-empty-row{height:calc(var(--pitch) - var(--gap));}

.numpad-leds{
  height:calc(var(--pitch) - var(--gap));
  margin-bottom:calc(var(--pitch) * 0.28);
  background:#11141a;border:1px solid #252b38;border-radius:6px;
  display:flex;align-items:center;justify-content:space-around;padding:0 10px;
  font-size:0.65rem;color:var(--muted);letter-spacing:0.5px;
}
.led-item{display:flex;align-items:center;gap:5px;}
.led-dot{width:7px;height:7px;border-radius:50%;background:#00e5ff;box-shadow:0 0 6px #00e5ff;}
.numpad-grid{
  display:grid;
  grid-template-columns:repeat(4,calc(var(--pitch) - var(--gap)));
  grid-template-rows:repeat(5,calc(var(--pitch) - var(--gap)));
  gap:var(--gap);
}

.key{
  position:relative;
  background:linear-gradient(180deg,#2e3440 0%,#242933 100%);
  border:1px solid #3b4252;border-bottom:3px solid #151820;
  border-radius:6px;padding:4px 6px;
  display:flex;flex-direction:column;justify-content:center;align-items:center;
  cursor:pointer;color:#e5e9f0;font-size:0.76rem;font-weight:600;line-height:1.1;
  box-shadow:0 2px 4px rgba(0,0,0,0.4);transition:transform 0.06s,border-color 0.12s,box-shadow 0.12s;
}
.key.dual{justify-content:space-between;align-items:flex-start;padding:4px 6px;}
.key .top-lbl{font-size:0.66rem;color:#9aa5b4;font-weight:500;}
.key .main-lbl{font-size:0.78rem;font-weight:700;}
.key.mod{background:linear-gradient(180deg,#232832 0%,#1b1f28 100%);color:#b8c4d4;font-size:0.7rem;}
.key.fn2{background:linear-gradient(180deg,#222733 0%,#1a1e27 100%);color:#9fd8e5;}
.key.arr{background:linear-gradient(180deg,#1f303c 0%,#17242e 100%);color:#7ce7ff;border-color:#2b4c5e;}
.key.accent{background:linear-gradient(180deg,#006978 0%,#004d5a 100%);color:#e0f7fa;border-color:#008fa3;}
.key:hover{
  border-color:var(--accent);transform:translateY(-1px);
  box-shadow:0 0 10px rgba(0,229,255,0.28);z-index:2;
}
.key:active{transform:translateY(1px);border-bottom-width:1px;}
.key.selected{outline:2px solid #fff;outline-offset:1px;z-index:3;}
.key.has-script{
  border-color:var(--accent)!important;
  box-shadow:0 0 12px rgba(0,229,255,0.35),inset 0 0 8px rgba(0,229,255,0.18);
  color:#fff;
}
.key.has-script::after{
  content:"";position:absolute;top:4px;right:4px;
  width:6px;height:6px;border-radius:50%;
  background:var(--accent);box-shadow:0 0 6px var(--accent);
}
.key.live-down{
  background:linear-gradient(180deg,#00c853 0%,#009624 100%)!important;
  color:#08120c!important;border-color:#b9f6ca!important;
  transform:translateY(1px);border-bottom-width:1px;
  box-shadow:0 0 16px rgba(0,230,118,0.75)!important;z-index:4;
}

.inspect-bar{
  margin-top:14px;background:var(--panel);border:1px solid var(--border);border-radius:10px;
  padding:12px 18px;display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:12px;
}
.inspect-info{font-size:0.88rem;color:var(--muted);}
.inspect-info b{color:var(--accent);}

/* Summary Table Section */
.summary-panel{
  margin-top:18px;background:var(--panel);border:1px solid var(--border);
  border-radius:12px;padding:18px 20px;box-shadow:0 8px 24px rgba(0,0,0,0.3);
}
.summary-hdr{
  display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:10px;
  margin-bottom:12px;
}
.summary-hdr h3{margin:0;font-size:1.02rem;color:var(--accent);}
.table-wrap{overflow-x:auto;}
table{width:100%;border-collapse:collapse;font-size:0.85rem;}
th,td{padding:11px 12px;border-bottom:1px solid var(--border);text-align:left;vertical-align:top;}
th{background:var(--panel-2);color:var(--accent);font-weight:600;}
tr:hover td{background:rgba(255,255,255,0.02);}
.key-chip{
  display:inline-flex;align-items:center;gap:6px;padding:4px 9px;border-radius:6px;
  background:#232a38;border:1px solid #3c475e;color:#fff;font-weight:700;cursor:pointer;
}
.key-chip:hover{border-color:var(--accent);color:var(--accent);}
.ev-tag{
  display:inline-block;padding:2px 7px;border-radius:5px;font-size:0.74rem;
  margin:0 4px 4px 0;background:#1d2533;border:1px solid #32415a;color:#9fd8e5;
  font-family:Consolas,monospace;
}
.ev-tag.fast{border-color:rgba(0,230,118,0.45);color:#69f0ae;background:rgba(0,230,118,0.08);}
.ev-tag.async{border-color:rgba(255,215,64,0.45);color:#ffd740;background:rgba(255,215,64,0.08);}
.code-preview{
  margin:0;max-height:110px;overflow:auto;white-space:pre-wrap;
  background:#11141c;border:1px solid #242b3a;border-radius:6px;padding:7px 10px;
  font-family:Consolas,monospace;font-size:0.8rem;color:#c9d1d9;line-height:1.4;
}

/* Right-Click Context Menu */
.ctx-menu{
  position:fixed;display:none;z-index:1000;min-width:210px;
  background:#1b202b;border:1px solid #3c465c;border-radius:10px;
  box-shadow:0 12px 28px rgba(0,0,0,0.65);padding:6px;
}
.ctx-hdr{
  padding:6px 10px;font-size:0.76rem;font-weight:700;color:var(--accent);
  border-bottom:1px solid #2c3446;margin-bottom:4px;
}
.ctx-item{
  padding:8px 10px;border-radius:6px;font-size:0.85rem;cursor:pointer;
  display:flex;align-items:center;justify-content:space-between;color:var(--text);
}
.ctx-item:hover{background:var(--accent-dim);color:var(--accent);}
.ctx-item.disabled{opacity:0.4;pointer-events:none;}
.ctx-item.danger:hover{background:rgba(255,82,82,0.16);color:#ff8a80;}

/* Script Editor Modal */
.modal-backdrop{
  position:fixed;inset:0;background:rgba(0,0,0,0.72);backdrop-filter:blur(3px);
  display:none;align-items:center;justify-content:center;z-index:1100;padding:16px;
}
.modal-backdrop.open{display:flex;}
.modal{
  width:100%;max-width:780px;background:var(--panel);border:1px solid #394359;
  border-radius:14px;box-shadow:0 20px 50px rgba(0,0,0,0.75);overflow:hidden;
  display:flex;flex-direction:column;max-height:92vh;
}
.modal-hdr{
  padding:14px 20px;background:#14171f;border-bottom:1px solid var(--border);
  display:flex;justify-content:space-between;align-items:center;
}
.modal-hdr h3{margin:0;font-size:1.05rem;color:var(--accent);}
.modal-body{padding:16px 20px;overflow-y:auto;display:flex;flex-direction:column;gap:12px;}
.tpl-bar{display:flex;flex-wrap:wrap;gap:6px;align-items:center;}
.tpl-bar span{font-size:0.8rem;color:var(--muted);margin-right:2px;}
.tpl-bar button,.tpl-bar select{padding:5px 10px;font-size:0.78rem;}

.editor-wrap{
  display:flex;border:1px solid #364054;border-radius:8px;overflow:hidden;
  background:#0d1016;height:270px;
}
.line-nums{
  width:42px;padding:12px 6px;background:#131720;color:#586376;
  font-family:Consolas,"Courier New",monospace;font-size:0.88rem;line-height:1.5;
  text-align:right;user-select:none;overflow:hidden;border-right:1px solid #242b3a;
}
#scriptEditor{
  flex:1;background:transparent;color:#e6edf3;border:none;outline:none;resize:none;
  padding:12px;font-family:Consolas,"Courier New",monospace;font-size:0.88rem;line-height:1.5;
  white-space:pre;overflow:auto;tab-size:4;
}
.diag-bar{
  display:flex;justify-content:space-between;align-items:center;gap:10px;
  padding:8px 12px;border-radius:8px;font-size:0.82rem;font-family:Consolas,monospace;
}
.diag-bar.valid{background:rgba(0,230,118,0.1);border:1px solid rgba(0,230,118,0.4);color:#69f0ae;}
.diag-bar.invalid{background:rgba(255,82,82,0.12);border:1px solid rgba(255,82,82,0.45);color:#ff8a80;}
.cheat{
  background:#131720;border:1px solid #262e3f;border-radius:8px;padding:10px 14px;
  font-size:0.78rem;color:var(--muted);line-height:1.55;
}
.cheat code{color:#80deea;font-family:Consolas,monospace;background:#1d2432;padding:1px 5px;border-radius:4px;}
.modal-ftr{
  padding:12px 20px;background:#14171f;border-top:1px solid var(--border);
  display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:8px;
}
</style>
</head>
<body>
<div class="app">
  <div class="topbar">
    <div class="title-wrap">
      <h2>⌨️ ESP32-S3 KeyScript Studio — Full-Size ANSI (104 Keys)</h2>
      <p>คลิกขวาที่ปุ่มเลือก <b>Set Script</b> | ดับเบิลคลิกปุ่มเพื่อแก้ไขด่วน | รองรับ Import/Export โปรไฟล์และ Live Key Tester</p>
    </div>
    <div class="toolbar">
      <button id="btnLiveTester" class="btn-tester" onclick="toggleLiveTester()">🧪 Live Tester: OFF</button>
      <button onclick="exportProfileJSON()">📤 Export .json</button>
      <button onclick="triggerImportJSON()">📥 Import .json</button>
      <input type="file" id="importFileInput" accept=".json,application/json" style="display:none;" onchange="handleImportFile(event)">
      <button onclick="loadFromESP(false)">🔄 โหลดค่า</button>
      <button class="btn-danger" onclick="clearAllRules()">🗑️ ล้างทั้งหมด</button>
      <button class="btn-primary" onclick="saveAllToESP()">💾 บันทึกลงบอร์ด (Save to Flash)</button>
    </div>
  </div>

  <div class="status-strip">
    <div class="strip-left">
      <span class="pill" id="blePill"><span class="dot"></span><span id="bleText">BLE: กำลังเช็ค...</span></span>
      <span class="pill" id="ramPill">RAM: -- KB</span>
      <span class="pill" id="ruleCountBadge">ปุ่มที่มีสคริปต์: 0 / 24</span>
      <span class="pill dirty" id="dirtyBadge" style="display:none;">⚠️ มีการแก้ไขที่ยังไม่บันทึกลงบอร์ด</span>
    </div>
    <div class="strip-right">
      <div class="meter-wrap" title="ขนาด JSON ที่จะบันทึกลงหน่วยความจำถาวร NVS Flash (สูงสุด 12,288 bytes)">
        <span style="color:var(--muted);">NVS Payload:</span>
        <div class="meter-bar"><div class="meter-fill" id="nvsMeterFill"></div></div>
        <span id="nvsMeterText" style="font-family:Consolas,monospace;">0 / 12288 B</span>
      </div>
    </div>
  </div>

  <div id="bannerBox" class="banner"></div>

  <div id="testerBar" class="tester-bar">
    <div class="tester-readout" id="testerReadout">
      🟢 <b>โหมดทดสอบปุ่มทำงานอยู่:</b> ลองกดปุ่มบนคีย์บอร์ดของคุณเพื่อเช็คชื่อปุ่มและรหัส HID บนผังด้านล่างได้เลย
    </div>
    <div style="display:flex;gap:8px;">
      <button id="btnEditLastTested" onclick="editLastTestedKey()" disabled>📝 Set Script ปุ่มที่เพิ่งกด</button>
      <button onclick="toggleLiveTester()">ปิดโหมดทดสอบ</button>
    </div>
  </div>

  <div class="kb-scroll">
    <div class="kb-case">
      <div class="kb-zone" id="zoneMain"></div>
      <div class="kb-zone" id="zoneNav"></div>
      <div class="kb-zone" id="zoneNumpad">
        <div class="numpad-leds">
          <div class="led-item"><span class="led-dot"></span><span>ANSI</span></div>
          <div class="led-item"><span class="led-dot"></span><span>BLE</span></div>
          <div class="led-item"><span class="led-dot"></span><span>VM</span></div>
        </div>
        <div class="numpad-grid" id="gridNumpad"></div>
      </div>
    </div>
  </div>

  <div class="inspect-bar">
    <div class="inspect-info" id="inspectText">
      คลิกซ้ายเลือกปุ่มเพื่อดูสถานะ หรือ <b>คลิกขวาที่ปุ่ม -&gt; Set Script</b> เพื่อเขียนสคริปต์ควบคุม
    </div>
    <div style="display:flex;gap:8px;">
      <button id="btnQuickEdit" onclick="openEditorForSelected()" disabled>📝 Set Script ปุ่มที่เลือก</button>
    </div>
  </div>

  <!-- Summary Table of Scripted Keys -->
  <div class="summary-panel">
    <div class="summary-hdr">
      <h3>📋 ตารางสรุปปุ่มที่ตั้งค่า KeyScript ไว้ (<span id="summaryCount">0</span> ปุ่ม)</h3>
      <input type="text" id="searchFilter" placeholder="🔍 ค้นหาชื่อปุ่ม หรือคำสั่งในสคริปต์..." style="width:280px;" oninput="renderSummaryTable()">
    </div>
    <div class="table-wrap">
      <table>
        <thead>
          <tr>
            <th style="width:140px;">ปุ่ม (Key)</th>
            <th style="width:240px;">อีเวนต์ &amp; โหมดการทำงาน</th>
            <th>สคริปต์ (KeyScript Preview)</th>
            <th style="width:90px;">ขนาด</th>
            <th style="width:175px;">จัดการด่วน</th>
          </tr>
        </thead>
        <tbody id="summaryTableBody"></tbody>
      </table>
    </div>
  </div>
</div>

<!-- Right-Click Context Menu -->
<div id="ctxMenu" class="ctx-menu">
  <div class="ctx-hdr" id="ctxHeader">Key: A (0x04)</div>
  <div class="ctx-item" onclick="ctxAction('edit')"><span>📝 Set Script...</span><span style="color:#8b949e;font-size:0.75rem;">DblClick</span></div>
  <div class="ctx-item" onclick="ctxAction('copy')"><span>📋 Copy Script</span></div>
  <div class="ctx-item" id="ctxPasteItem" onclick="ctxAction('paste')"><span>📥 Paste Script</span></div>
  <div class="ctx-item danger" id="ctxResetItem" onclick="ctxAction('reset')"><span>🔄 Reset to Default</span></div>
</div>

<!-- Script Editor Modal -->
<div id="editorModal" class="modal-backdrop">
  <div class="modal">
    <div class="modal-hdr">
      <h3 id="modalTitle">แก้ไขสคริปต์ปุ่ม A (0x04)</h3>
      <button onclick="closeModal()" style="padding:4px 10px;">✕</button>
    </div>
    <div class="modal-body">
      <div class="tpl-bar">
        <span>เทมเพลตด่วน:</span>
        <button onclick="applyTemplate('default')">ค่าเริ่มต้น (Default)</button>
        <button onclick="applyTemplate('socd')">สลับปุ่มตรงข้าม (A↔D / W↔S)</button>
        <select id="pairKeySelect" title="ปุ่มคู่ตรงข้ามสำหรับเทมเพลต"></select>
        <button onclick="applyTemplate('turbo')">รัวปุ่มขณะกดค้าง (Turbo)</button>
        <button onclick="applyTemplate('combo')">คีย์ลัด (Ctrl+C)</button>
      </div>
      <div class="tpl-bar">
        <span>แทรกชื่อปุ่ม:</span>
        <select id="insertKeySelect"></select>
        <button onclick="insertSelectedKeyName()">＋ แทรกชื่อปุ่มที่เคอร์เซอร์</button>
      </div>

      <div class="editor-wrap">
        <div class="line-nums" id="lineNums">1</div>
        <textarea id="scriptEditor" spellcheck="false"></textarea>
      </div>

      <div id="diagBar" class="diag-bar valid">
        <span id="diagMsg">พร้อมตรวจสอบไวยากรณ์</span>
        <span id="byteCount">0 / 511 bytes</span>
      </div>

      <div class="cheat">
        <b>ไวยากรณ์ KeyScript:</b> อีเวนต์หลัก <code>on_press:</code> (ขอบขาลง), <code>on_release:</code> (ขอบขาขึ้น), <code>on_hold:</code> (กดค้างซ้ำทุก 20ms) |
        เงื่อนไข <code>if is_virt_down(D):</code> (ปุ่มที่ส่งออกค้างอยู่), <code>if is_phys_down(D):</code> (นิ้วกดปุ่มจริงค้างอยู่), <code>elif ...:</code>, <code>else:</code> (รองรับ <code>not</code>) |
        คำสั่ง <code>press KEY</code>, <code>release KEY</code>, <code>tap KEY [ms]</code>, <code>delay MS</code>, <code>pass</code>
      </div>
    </div>
    <div class="modal-ftr">
      <button class="btn-danger" onclick="resetCurrentModalKey()">🗑️ Reset ปุ่มนี้เป็นค่าเริ่มต้น</button>
      <div style="display:flex;gap:8px;flex-wrap:wrap;">
        <button onclick="closeModal()">ยกเลิก</button>
        <button onclick="applyModalScript(false)">✔️ นำไปใช้บนเว็บก่อน</button>
        <button class="btn-primary" onclick="applyModalScript(true)">💾 นำไปใช้ &amp; บันทึกลงบอร์ดทันที</button>
      </div>
    </div>
  </div>
</div>

<script>
const MAX_RULES = 24;
const MAX_BYTES = 511;
const MAX_OPS = 48;
const MAX_NVS_BYTES = 12288;

const MAIN_ROWS = [
  [
    ["29","Esc","Esc","",1,"mod"], {gap:1},
    ["3A","F1","F1","",1,""], ["3B","F2","F2","",1,""], ["3C","F3","F3","",1,""], ["3D","F4","F4","",1,""], {gap:0.5},
    ["3E","F5","F5","",1,"fn2"], ["3F","F6","F6","",1,"fn2"], ["40","F7","F7","",1,"fn2"], ["41","F8","F8","",1,"fn2"], {gap:0.5},
    ["42","F9","F9","",1,""], ["43","F10","F10","",1,""], ["44","F11","F11","",1,""], ["45","F12","F12","",1,""]
  ],
  [
    ["35","Grave","\x60","~",1,""],
    ["1E","1","1","!",1,""], ["1F","2","2","@",1,""], ["20","3","3","#",1,""], ["21","4","4","$",1,""], ["22","5","5","%",1,""],
    ["23","6","6","^",1,""], ["24","7","7","&",1,""], ["25","8","8","*",1,""], ["26","9","9","(",1,""], ["27","0","0",")",1,""],
    ["2D","Minus","-","_",1,""], ["2E","Equal","=","+",1,""],
    ["2A","Backspace","Backspace","",2,"mod"]
  ],
  [
    ["2B","Tab","Tab","",1.5,"mod"],
    ["14","Q","Q","",1,""], ["1A","W","W","",1,""], ["08","E","E","",1,""], ["15","R","R","",1,""], ["17","T","T","",1,""],
    ["1C","Y","Y","",1,""], ["18","U","U","",1,""], ["0C","I","I","",1,""], ["12","O","O","",1,""], ["13","P","P","",1,""],
    ["2F","LBracket","[","{",1,""], ["30","RBracket","]","}",1,""], ["31","Backslash","\x5C","|",1.5,""]
  ],
  [
    ["39","CapsLock","Caps Lock","",1.75,"mod"],
    ["04","A","A","",1,""], ["16","S","S","",1,""], ["07","D","D","",1,""], ["09","F","F","",1,""], ["0A","G","G","",1,""],
    ["0B","H","H","",1,""], ["0D","J","J","",1,""], ["0E","K","K","",1,""], ["0F","L","L","",1,""],
    ["33","Semicolon",";",":",1,""], ["34","Quote","\x27","\x22",1,""],
    ["28","Enter","Enter","",2.25,"accent"]
  ],
  [
    ["E1","LShift","Shift","",2.25,"mod"],
    ["1D","Z","Z","",1,""], ["1B","X","X","",1,""], ["06","C","C","",1,""], ["19","V","V","",1,""], ["05","B","B","",1,""],
    ["11","N","N","",1,""], ["10","M","M","",1,""],
    ["36","Comma",",","<",1,""], ["37","Period",".",">",1,""], ["38","Slash","/","?",1,""],
    ["E5","RShift","Shift","",2.75,"mod"]
  ],
  [
    ["E0","LCtrl","Ctrl","",1.25,"mod"], ["E3","LWin","Win","",1.25,"mod"], ["E2","LAlt","Alt","",1.25,"mod"],
    ["2C","Space","Space","",6.25,""],
    ["E6","RAlt","Alt","",1.25,"mod"], ["E7","RWin","Win","",1.25,"mod"], ["65","Menu","Menu","",1.25,"mod"], ["E4","RCtrl","Ctrl","",1.25,"mod"]
  ]
];

const NAV_ROWS = [
  [ ["46","PrtSc","PrtSc","",1,"fn2"], ["47","ScrLk","ScrLk","",1,"fn2"], ["48","Pause","Pause","",1,"fn2"] ],
  [ ["49","Ins","Ins","",1,"mod"], ["4A","Home","Home","",1,"mod"], ["4B","PgUp","PgUp","",1,"mod"] ],
  [ ["4C","Del","Del","",1,"mod"], ["4D","End","End","",1,"mod"], ["4E","PgDn","PgDn","",1,"mod"] ],
  [ {emptyRow:true} ],
  [ {gap:1}, ["52","Up","▲","",1,"arr"], {gap:1} ],
  [ ["50","Left","◀","",1,"arr"], ["51","Down","▼","",1,"arr"], ["4F","Right","▶","",1,"arr"] ]
];

const NUMPAD_KEYS = [
  ["53","NumLock","Num","",1,1,"mod"], ["54","KP_Slash","/","",1,1,"mod"], ["55","KP_Asterisk","*","",1,1,"mod"], ["56","KP_Minus","-","",1,1,"mod"],
  ["5F","KP_7","7","Home",1,1,""], ["60","KP_8","8","▲",1,1,""], ["61","KP_9","9","PgUp",1,1,""], ["57","KP_Plus","+","",1,2,"mod"],
  ["5C","KP_4","4","◀",1,1,""], ["5D","KP_5","5","",1,1,""], ["5E","KP_6","6","▶",1,1,""],
  ["59","KP_1","1","End",1,1,""], ["5A","KP_2","2","▼",1,1,""], ["5B","KP_3","3","PgDn",1,1,""], ["58","KP_Enter","Enter","",1,2,"accent"],
  ["62","KP_0","0","Ins",2,1,""], ["63","KP_Dot",".","Del",1,1,""]
];

const ALIAS_MAP = {
  "l-ctrl":"E0","r-ctrl":"E4","ctrl":"E0",
  "l-shift":"E1","r-shift":"E5","shift":"E1",
  "l-alt":"E2","r-alt":"E6","alt":"E2",
  "l-gui":"E3","r-gui":"E7","win":"E3",
  "caps":"39","bksp":"2A","return":"28","spacebar":"2C","delete":"4C","insert":"49"
};

// Mapping W3C KeyboardEvent.code -> ANSI 104 HID Hex
const BROWSER_CODE_TO_HEX = {
  Escape:"29", F1:"3A", F2:"3B", F3:"3C", F4:"3D", F5:"3E", F6:"3F", F7:"40", F8:"41", F9:"42", F10:"43", F11:"44", F12:"45",
  PrintScreen:"46", ScrollLock:"47", Pause:"48",
  Backquote:"35", Digit1:"1E", Digit2:"1F", Digit3:"20", Digit4:"21", Digit5:"22",
  Digit6:"23", Digit7:"24", Digit8:"25", Digit9:"26", Digit0:"27", Minus:"2D", Equal:"2E", Backspace:"2A",
  Insert:"49", Home:"4A", PageUp:"4B", NumLock:"53", NumpadDivide:"54", NumpadMultiply:"55", NumpadSubtract:"56",
  Tab:"2B", KeyQ:"14", KeyW:"1A", KeyE:"08", KeyR:"15", KeyT:"17", KeyY:"1C", KeyU:"18", KeyI:"0C", KeyO:"12", KeyP:"13",
  BracketLeft:"2F", BracketRight:"30", Backslash:"31", Delete:"4C", End:"4D", PageDown:"4E",
  Numpad7:"5F", Numpad8:"60", Numpad9:"61", NumpadAdd:"57",
  CapsLock:"39", KeyA:"04", KeyS:"16", KeyD:"07", KeyF:"09", KeyG:"0A", KeyH:"0B", KeyJ:"0D", KeyK:"0E", KeyL:"0F",
  Semicolon:"33", Quote:"34", Enter:"28", Numpad4:"5C", Numpad5:"5D", Numpad6:"5E",
  ShiftLeft:"E1", KeyZ:"1D", KeyX:"1B", KeyC:"06", KeyV:"19", KeyB:"05", KeyN:"11", KeyM:"10",
  Comma:"36", Period:"37", Slash:"38", ShiftRight:"E5", ArrowUp:"52",
  Numpad1:"59", Numpad2:"5A", Numpad3:"5B", NumpadEnter:"58",
  ControlLeft:"E0", MetaLeft:"E3", OSLeft:"E3", AltLeft:"E2", Space:"2C",
  AltRight:"E6", MetaRight:"E7", OSRight:"E7", ContextMenu:"65", ControlRight:"E4",
  ArrowLeft:"50", ArrowDown:"51", ArrowRight:"4F", Numpad0:"62", NumpadDecimal:"63"
};

const ALL_KEYS = [];
const HEX_TO_KEY = {};
const NAME_TO_HEX = {};

let rules = [];
let isDirty = false;
let selectedKey = null;
let ctxKey = null;
let modalKey = null;
let copiedScript = "";
let liveTesterOn = false;
let lastTestedKey = null;

function registerKey(kObj){
  ALL_KEYS.push(kObj);
  HEX_TO_KEY[kObj.hex] = kObj;
  NAME_TO_HEX[kObj.name.toLowerCase()] = kObj.hex;
}

function unitCss(u){
  return `calc(var(--pitch) * ${u} - var(--gap))`;
}

function createKeyElement(hex, name, mainLbl, topLbl, cls){
  const kObj = {hex: hex.toUpperCase(), name, mainLbl, topLbl};
  registerKey(kObj);

  const el = document.createElement("div");
  el.className = "key" + (cls ? " " + cls : "") + (topLbl ? " dual" : "");
  el.dataset.hex = kObj.hex;
  if(topLbl){
    const sTop = document.createElement("span");
    sTop.className = "top-lbl";
    sTop.textContent = topLbl;
    const sMain = document.createElement("span");
    sMain.className = "main-lbl";
    sMain.textContent = mainLbl;
    el.appendChild(sTop);
    el.appendChild(sMain);
  } else {
    el.textContent = mainLbl;
  }

  el.addEventListener("click", (e) => {
    e.stopPropagation();
    selectKey(kObj);
  });
  el.addEventListener("dblclick", (e) => {
    e.stopPropagation();
    selectKey(kObj);
    openEditorModal(kObj);
  });
  el.addEventListener("contextmenu", (e) => {
    e.preventDefault();
    e.stopPropagation();
    selectKey(kObj);
    openCtxMenu(e, kObj);
  });
  kObj.el = el;
  return el;
}

function buildKeyboardDOM(){
  const renderRows = (rowsData, containerId) => {
    const zone = document.getElementById(containerId);
    rowsData.forEach((row, rIdx) => {
      if(row.length === 1 && row[0].emptyRow){
        const empty = document.createElement("div");
        empty.className = "kb-empty-row";
        zone.appendChild(empty);
        return;
      }
      const rEl = document.createElement("div");
      rEl.className = "kb-row" + (rIdx === 0 ? " fn-row" : "");
      row.forEach(item => {
        if(item.gap){
          const sp = document.createElement("div");
          sp.className = "kb-spacer";
          sp.style.width = unitCss(item.gap);
          rEl.appendChild(sp);
        } else {
          const [hex, name, mainLbl, topLbl, u, cls] = item;
          const kEl = createKeyElement(hex, name, mainLbl, topLbl, cls);
          kEl.style.width = unitCss(u);
          rEl.appendChild(kEl);
        }
      });
      zone.appendChild(rEl);
    });
  };

  renderRows(MAIN_ROWS, "zoneMain");
  renderRows(NAV_ROWS, "zoneNav");

  const npGrid = document.getElementById("gridNumpad");
  NUMPAD_KEYS.forEach(item => {
    const [hex, name, mainLbl, subLbl, cSpan, rSpan, cls] = item;
    const kEl = createKeyElement(hex, name, mainLbl, subLbl, cls);
    if(cSpan > 1) kEl.style.gridColumn = `span ${cSpan}`;
    if(rSpan > 1) kEl.style.gridRow = `span ${rSpan}`;
    npGrid.appendChild(kEl);
  });

  Object.entries(ALIAS_MAP).forEach(([alias, hex]) => {
    NAME_TO_HEX[alias] = hex;
  });

  const insSel = document.getElementById("insertKeySelect");
  const pairSel = document.getElementById("pairKeySelect");
  ALL_KEYS.forEach(k => {
    insSel.add(new Option(`${k.name} (0x${k.hex})`, k.name));
    pairSel.add(new Option(`คู่กับ: ${k.name}`, k.name));
  });
}

function defaultScriptFor(keyName){
  return `on_press:\n    press ${keyName}\n\non_release:\n    release ${keyName}\n\non_hold:\n    pass`;
}

function findRuleByHex(hex){
  return rules.find(r => (r.trigger || "").toUpperCase() === hex.toUpperCase());
}

function computeSerializedBytes(arr){
  return new TextEncoder().encode(JSON.stringify(arr)).length;
}

function updateNvsMeter(){
  const used = computeSerializedBytes(rules);
  const pct = Math.min(100, (used / MAX_NVS_BYTES) * 100);
  const fill = document.getElementById("nvsMeterFill");
  fill.style.width = pct.toFixed(1) + "%";
  fill.className = "meter-fill" + (pct > 90 ? " crit" : (pct > 70 ? " warn" : ""));
  document.getElementById("nvsMeterText").textContent = `${used} / ${MAX_NVS_BYTES} B`;
}

function markDirty(val){
  isDirty = val;
  document.getElementById("dirtyBadge").style.display = val ? "inline-flex" : "none";
}

function showBanner(msg, isErr){
  const b = document.getElementById("bannerBox");
  b.className = "banner " + (isErr ? "err" : "ok");
  b.textContent = msg;
}

function escapeHtml(str){
  return (str || "").replace(/&/g,"&amp;").replace(/</g,"&lt;").replace(/>/g,"&gt;");
}

function refreshUI(){
  ALL_KEYS.forEach(k => {
    const r = findRuleByHex(k.hex);
    if(r){
      k.el.classList.add("has-script");
      k.el.title = `[${k.name} — Custom Script]\n${r.script}`;
    } else {
      k.el.classList.remove("has-script");
      k.el.title = `${k.name} (0x${k.hex}) — Default Pass-through\nคลิกขวาเพื่อ Set Script`;
    }
    k.el.classList.toggle("selected", Boolean(selectedKey && selectedKey.hex === k.hex));
  });
  document.getElementById("ruleCountBadge").textContent = `ปุ่มที่มีสคริปต์: ${rules.length} / ${MAX_RULES}`;
  updateNvsMeter();
  updateInspectBar();
  renderSummaryTable();
}

function selectKey(kObj){
  selectedKey = kObj;
  document.getElementById("btnQuickEdit").disabled = false;
  refreshUI();
}

function updateInspectBar(){
  const el = document.getElementById("inspectText");
  if(!selectedKey){
    el.innerHTML = "คลิกซ้ายเลือกปุ่มเพื่อดูสถานะ หรือ <b>คลิกขวาที่ปุ่ม -&gt; Set Script</b> เพื่อเขียนสคริปต์ควบคุม";
    return;
  }
  const r = findRuleByHex(selectedKey.hex);
  const statusTxt = r
    ? `<span style="color:#00e676;font-weight:700;">ตั้งค่า Custom Script ไว้แล้ว (${new TextEncoder().encode(r.script).length} B)</span>`
    : "<span>ค่าเริ่มต้น (Default Pass-through)</span>";
  el.innerHTML = `ปุ่มที่เลือก: <b>${selectedKey.name}</b> (ชื่อใช้ในสคริปต์: <code>${selectedKey.name}</code> | HID <code>0x${selectedKey.hex}</code>) — สถานะ: ${statusTxt}`;
}

function openEditorForSelected(){
  if(selectedKey) openEditorModal(selectedKey);
}

/* Summary Table */
function renderSummaryTable(){
  const tbody = document.getElementById("summaryTableBody");
  const q = (document.getElementById("searchFilter").value || "").trim().toLowerCase();
  document.getElementById("summaryCount").textContent = String(rules.length);

  const filtered = rules.filter(r => {
    const kObj = HEX_TO_KEY[(r.trigger || "").toUpperCase()];
    const kName = (kObj ? kObj.name : (r.key || r.trigger || "")).toLowerCase();
    const hex = (r.trigger || "").toLowerCase();
    const scr = (r.script || "").toLowerCase();
    return !q || kName.includes(q) || hex.includes(q) || scr.includes(q);
  });

  if(!filtered.length){
    tbody.innerHTML = `<tr><td colspan="5" style="color:var(--muted);text-align:center;padding:22px;">${
      rules.length ? "ไม่พบสคริปต์ที่ตรงกับคำค้นหา" : "ยังไม่มีปุ่มที่ตั้งสคริปต์ไว้ — คลิกขวาที่ปุ่มใดก็ได้บนคีย์บอร์ดด้านบนแล้วเลือก Set Script"
    }</td></tr>`;
    return;
  }

  let html = "";
  filtered.forEach(r => {
    const hex = (r.trigger || "").toUpperCase();
    const kObj = HEX_TO_KEY[hex];
    const kName = kObj ? kObj.name : (r.key || hex);
    const diag = validateKeyScriptJS(r.script || "");
    const bytes = new TextEncoder().encode(r.script || "").length;

    let badges = "";
    if(diag.ok){
      if(diag.counts.press > 0) badges += `<span class="ev-tag">on_press (${diag.counts.press})</span>`;
      if(diag.counts.release > 0) badges += `<span class="ev-tag">on_release (${diag.counts.release})</span>`;
      if(diag.counts.hold > 0) badges += `<span class="ev-tag">on_hold (${diag.counts.hold})</span>`;
      badges += diag.hasDelay
        ? `<span class="ev-tag async">⏱️ Async Delay</span>`
        : `<span class="ev-tag fast">⚡ Zero-Latency</span>`;
    } else {
      badges = `<span class="ev-tag" style="border-color:#ff5252;color:#ff8a80;">Syntax Error</span>`;
    }

    html += `<tr>
      <td><span class="key-chip" onclick="focusAndEditHex('${hex}')">${escapeHtml(kName)} <small style="color:#8b949e;">0x${hex}</small></span></td>
      <td>${badges}</td>
      <td><pre class="code-preview">${escapeHtml(r.script || "")}</pre></td>
      <td style="font-family:Consolas,monospace;color:var(--muted);">${bytes} B</td>
      <td>
        <button onclick="focusAndEditHex('${hex}')" style="padding:5px 9px;font-size:0.78rem;">📝 แก้ไข</button>
        <button onclick="copyByHex('${hex}')" style="padding:5px 9px;font-size:0.78rem;">📋</button>
        <button class="btn-danger" onclick="deleteByHex('${hex}')" style="padding:5px 9px;font-size:0.78rem;">🗑️</button>
      </td>
    </tr>`;
  });
  tbody.innerHTML = html;
}

function focusAndEditHex(hex){
  const kObj = HEX_TO_KEY[hex];
  if(!kObj) return;
  selectKey(kObj);
  openEditorModal(kObj);
}

function copyByHex(hex){
  const r = findRuleByHex(hex);
  const kObj = HEX_TO_KEY[hex];
  if(!r) return;
  copiedScript = r.script;
  if(navigator.clipboard) navigator.clipboard.writeText(copiedScript).catch(()=>{});
  showBanner(`คัดลอกสคริปต์ของปุ่ม ${kObj ? kObj.name : hex} แล้ว`, false);
}

function deleteByHex(hex){
  const kObj = HEX_TO_KEY[hex];
  removeRuleInMemory(hex);
  markDirty(true);
  refreshUI();
  showBanner(`ลบสคริปต์ปุ่ม ${kObj ? kObj.name : hex} ออกจากรายการแล้ว (กด บันทึกลงบอร์ด เพื่อบันทึกถาวร)`, false);
}

/* Export / Import JSON Profile */
function exportProfileJSON(){
  const payload = {
    app: "ESP32S3_KeyScript_Studio",
    version: 1,
    exported_at: new Date().toISOString(),
    rules: rules.map(r => ({
      trigger: (r.trigger || "").toUpperCase(),
      key: (HEX_TO_KEY[(r.trigger || "").toUpperCase()] || {}).name || r.key || r.trigger,
      script: r.script || ""
    }))
  };
  const blob = new Blob([JSON.stringify(payload, null, 2)], {type: "application/json"});
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = "esp32s3_keyscript_profile.json";
  document.body.appendChild(a);
  a.click();
  a.remove();
  URL.revokeObjectURL(url);
  showBanner(`ส่งออกโปรไฟล์สำเร็จ (${rules.length} ปุ่ม)`, false);
}

function triggerImportJSON(){
  document.getElementById("importFileInput").click();
}

function handleImportFile(ev){
  const file = ev.target.files && ev.target.files[0];
  ev.target.value = "";
  if(!file) return;

  const reader = new FileReader();
  reader.onload = () => {
    try {
      const parsed = JSON.parse(String(reader.result || ""));
      const list = Array.isArray(parsed) ? parsed : (parsed && Array.isArray(parsed.rules) ? parsed.rules : null);
      if(!list) throw new Error("รูปแบบไฟล์ JSON ไม่ถูกต้อง (ต้องเป็น Array หรือมีฟิลด์ rules)");

      const dedupMap = new Map();
      for(let i = 0; i < list.length; i++){
        const item = list[i] || {};
        const rawKey = item.key || item.trigger || "";
        const hex = resolveKeyJS(String(rawKey));
        if(!hex) throw new Error(`รายการที่ ${i + 1}: ไม่รู้จักปุ่ม '${rawKey}'`);
        if(typeof item.script !== "string") throw new Error(`รายการที่ ${i + 1} (${rawKey}): ไม่มีข้อมูล script`);

        const check = validateKeyScriptJS(item.script);
        if(!check.ok) throw new Error(`[ปุ่ม ${HEX_TO_KEY[hex] ? HEX_TO_KEY[hex].name : hex}] ${check.err}`);

        const kName = HEX_TO_KEY[hex] ? HEX_TO_KEY[hex].name : String(rawKey);
        dedupMap.set(hex, {trigger: hex, key: kName, script: item.script});
      }

      const importedRules = Array.from(dedupMap.values());
      if(importedRules.length > MAX_RULES){
        throw new Error(`จำนวนปุ่มในไฟล์ (${importedRules.length}) เกินขีดจำกัดสูงสุด ${MAX_RULES} ปุ่ม`);
      }
      const totalBytes = computeSerializedBytes(importedRules);
      if(totalBytes > MAX_NVS_BYTES){
        throw new Error(`ขนาดข้อมูลรวม (${totalBytes} B) เกินความจุ NVS สูงสุด ${MAX_NVS_BYTES} B`);
      }

      rules = importedRules;
      markDirty(true);
      refreshUI();
      showBanner(`นำเข้าโปรไฟล์สำเร็จ (${rules.length} ปุ่ม) — กด "บันทึกลงบอร์ด" เพื่อเขียนลง NVS Flash`, false);
    } catch(err){
      showBanner("นำเข้าไฟล์ .json ไม่สำเร็จ: " + err.message, true);
    }
  };
  reader.readAsText(file, "utf-8");
}

/* Live Key Tester Mode */
function clearAllLiveDown(){
  ALL_KEYS.forEach(k => k.el.classList.remove("live-down"));
}

function toggleLiveTester(){
  liveTesterOn = !liveTesterOn;
  const btn = document.getElementById("btnLiveTester");
  const bar = document.getElementById("testerBar");
  btn.classList.toggle("active", liveTesterOn);
  btn.textContent = liveTesterOn ? "🧪 Live Tester: ON" : "🧪 Live Tester: OFF";
  bar.classList.toggle("open", liveTesterOn);
  if(!liveTesterOn){
    clearAllLiveDown();
  }
}

function editLastTestedKey(){
  if(lastTestedKey){
    openEditorModal(lastTestedKey);
  }
}

window.addEventListener("blur", clearAllLiveDown);

window.addEventListener("keydown", (e) => {
  if(e.key === "Escape" && !document.getElementById("editorModal").classList.contains("open")){
    closeCtxMenu();
  }
  if(!liveTesterOn) return;
  if(document.getElementById("editorModal").classList.contains("open")) return;
  const tag = (e.target && e.target.tagName) ? e.target.tagName.toLowerCase() : "";
  if(tag === "input" || tag === "textarea" || tag === "select") return;

  const hex = BROWSER_CODE_TO_HEX[e.code];
  if(!hex) return;
  e.preventDefault();

  const kObj = HEX_TO_KEY[hex];
  if(!kObj) return;
  kObj.el.classList.add("live-down");
  lastTestedKey = kObj;
  selectKey(kObj);
  document.getElementById("btnEditLastTested").disabled = false;
  const hasScr = findRuleByHex(hex) ? "มี Custom Script" : "Default Pass-through";
  document.getElementById("testerReadout").innerHTML =
    `🟢 <b>กดลง (KEYDOWN):</b> ชื่อปุ่มในสคริปต์ <code>${kObj.name}</code> | HID <code>0x${hex}</code> | Browser Code <code>${e.code}</code> (${hasScr})`;
});

window.addEventListener("keyup", (e) => {
  if(!liveTesterOn) return;
  if(document.getElementById("editorModal").classList.contains("open")) return;
  const tag = (e.target && e.target.tagName) ? e.target.tagName.toLowerCase() : "";
  if(tag === "input" || tag === "textarea" || tag === "select") return;

  const hex = BROWSER_CODE_TO_HEX[e.code];
  if(!hex) return;
  e.preventDefault();

  const kObj = HEX_TO_KEY[hex];
  if(!kObj) return;
  kObj.el.classList.remove("live-down");
  document.getElementById("testerReadout").innerHTML =
    `⚪ <b>ปล่อยปุ่ม (KEYUP):</b> ชื่อปุ่มในสคริปต์ <code>${kObj.name}</code> | HID <code>0x${hex}</code>`;
});

/* Context Menu */
function openCtxMenu(e, kObj){
  ctxKey = kObj;
  const menu = document.getElementById("ctxMenu");
  document.getElementById("ctxHeader").textContent = `ปุ่ม: ${kObj.name} (0x${kObj.hex})`;
  const hasRule = Boolean(findRuleByHex(kObj.hex));
  document.getElementById("ctxResetItem").classList.toggle("disabled", !hasRule);
  document.getElementById("ctxPasteItem").classList.toggle("disabled", !copiedScript);

  menu.style.display = "block";
  const x = Math.min(e.clientX, window.innerWidth - 225);
  const y = Math.min(e.clientY, window.innerHeight - 190);
  menu.style.left = Math.max(8, x) + "px";
  menu.style.top = Math.max(8, y) + "px";
}

function closeCtxMenu(){
  document.getElementById("ctxMenu").style.display = "none";
}

function ctxAction(act){
  const k = ctxKey;
  closeCtxMenu();
  if(!k) return;
  if(act === "edit"){
    openEditorModal(k);
  } else if(act === "copy"){
    const r = findRuleByHex(k.hex);
    copiedScript = r ? r.script : defaultScriptFor(k.name);
    if(navigator.clipboard) navigator.clipboard.writeText(copiedScript).catch(()=>{});
    showBanner(`คัดลอกสคริปต์ของปุ่ม ${k.name} แล้ว`, false);
  } else if(act === "paste"){
    if(!copiedScript) return;
    const check = validateKeyScriptJS(copiedScript);
    if(!check.ok){
      showBanner(`วางสคริปต์ไม่ได้: ${check.err}`, true);
      return;
    }
    if(!upsertRuleInMemory(k, copiedScript)) return;
    markDirty(true);
    refreshUI();
    showBanner(`วางสคริปต์ลงปุ่ม ${k.name} แล้ว (กด บันทึกลงบอร์ด เพื่อใช้งานจริง)`, false);
  } else if(act === "reset"){
    removeRuleInMemory(k.hex);
    markDirty(true);
    refreshUI();
    showBanner(`รีเซ็ตปุ่ม ${k.name} กลับเป็นค่าเริ่มต้นแล้ว (กด บันทึกลงบอร์ด เพื่อบันทึก)`, false);
  }
}

document.addEventListener("click", () => closeCtxMenu());

/* Client-Side KeyScript Validator */
function resolveKeyJS(tok){
  const clean = (tok || "").replace(/\s+/g, "").toLowerCase();
  if(!clean) return null;
  if(NAME_TO_HEX[clean]) return NAME_TO_HEX[clean];
  if(clean.startsWith("0x") && clean.length > 2){
    const v = parseInt(clean.slice(2), 16);
    if(!Number.isNaN(v) && v >= 0 && v <= 255 && /^[0-9a-f]+$/.test(clean.slice(2))) return v.toString(16).toUpperCase().padStart(2,"0");
  }
  if(clean.length === 2 && /^[0-9a-f]{2}$/.test(clean)){
    return clean.toUpperCase();
  }
  return null;
}

function parseCondJS(rawCond, lineNo){
  let c = rawCond.trim();
  if(c.toLowerCase().startsWith("not ")){
    c = c.slice(4).trim();
  }
  const cl = c.toLowerCase();
  let inner = null;
  if(cl.startsWith("is_virt_down(") && cl.endsWith(")")) inner = c.slice(13, -1);
  else if(cl.startsWith("is_phys_down(") && cl.endsWith(")")) inner = c.slice(13, -1);
  else if(cl.startsWith("down(") && cl.endsWith(")")) inner = c.slice(5, -1);
  else if(cl.startsWith("press ")) inner = c.slice(6);
  else return `บรรทัด ${lineNo}: เงื่อนไข '${rawCond}' ไม่ถูกต้อง (ใช้ is_virt_down(KEY) หรือ is_phys_down(KEY))`;

  if(!resolveKeyJS(inner)){
    return `บรรทัด ${lineNo}: ไม่รู้จักชื่อปุ่ม '${inner.trim()}'`;
  }
  return null;
}

function validateKeyScriptJS(src){
  const bytes = new TextEncoder().encode(src || "").length;
  if(bytes > MAX_BYTES){
    return {ok:false, bytes, err:`ความยาวสคริปต์เกินกำหนด (${bytes} / ${MAX_BYTES} bytes)`};
  }
  const counts = {press:0, release:0, hold:0};
  let hasDelay = false;
  let cur = null;
  let stack = [];
  const lines = (src || "").split(/\r?\n/);

  for(let idx = 0; idx < lines.length; idx++){
    const lineNo = idx + 1;
    let line = lines[idx];
    const hashPos = line.indexOf("#");
    if(hashPos !== -1) line = line.slice(0, hashPos);
    const slashPos = line.indexOf("//");
    if(slashPos !== -1) line = line.slice(0, slashPos);

    let indent = 0, i = 0;
    while(i < line.length && (line[i] === " " || line[i] === "\t")){
      indent += (line[i] === "\t") ? 4 : 1;
      i++;
    }
    const s = line.slice(i).trim();
    if(!s) continue;

    if(indent === 0 && s.endsWith(":")){
      const hdr = s.slice(0, -1).trim().toLowerCase();
      if(hdr === "on_press" || hdr === "press") cur = "press";
      else if(hdr === "on_release" || hdr === "release") cur = "release";
      else if(hdr === "on_hold" || hdr === "hold") cur = "hold";
      else if(hdr.startsWith("if press ")) cur = (counts.press === 0) ? "press" : "hold";
      else if(hdr.startsWith("if release ")) cur = "release";
      else return {ok:false, bytes, err:`บรรทัด ${lineNo}: ไม่รู้จักหัวข้ออีเวนต์ '${s}'`};
      stack = [];
      continue;
    }

    if(!cur){
      return {ok:false, bytes, err:`บรรทัด ${lineNo}: คำสั่งต้องอยู่ภายในบล็อก on_press:, on_release: หรือ on_hold:`};
    }

    const sl = s.toLowerCase();
    if(sl === "else:" || sl === "else"){
      while(stack.length && stack[stack.length - 1].indent > indent) stack.pop();
      if(!stack.length || stack[stack.length - 1].indent !== indent || stack[stack.length - 1].isElse){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: 'else:' ไม่มี 'if' ที่ย่อหน้าตรงกัน`};
      }
      counts[cur] += 1;
      if(counts[cur] > MAX_OPS) return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งในบล็อกเกิน ${MAX_OPS} ขั้นตอน`};
      stack[stack.length - 1].isElse = true;
      continue;
    }

    if(sl.startsWith("elif ") && s.endsWith(":")){
      while(stack.length && stack[stack.length - 1].indent > indent) stack.pop();
      if(!stack.length || stack[stack.length - 1].indent !== indent || stack[stack.length - 1].isElse || stack.length >= 12){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: 'elif' ไม่มี 'if' ที่ย่อหน้าตรงกัน`};
      }
      const cErr = parseCondJS(s.slice(5, -1), lineNo);
      if(cErr) return {ok:false, bytes, err:cErr};
      counts[cur] += 2;
      if(counts[cur] > MAX_OPS) return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งในบล็อกเกิน ${MAX_OPS} ขั้นตอน`};
      continue;
    }

    while(stack.length && stack[stack.length - 1].indent >= indent) stack.pop();

    if(sl.startsWith("if ") && s.endsWith(":")){
      if(stack.length >= 12) return {ok:false, bytes, err:`บรรทัด ${lineNo}: ซ้อนบล็อก if ลึกเกิน 12 ชั้น`};
      const cErr = parseCondJS(s.slice(3, -1), lineNo);
      if(cErr) return {ok:false, bytes, err:cErr};
      counts[cur] += 1;
      if(counts[cur] > MAX_OPS) return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งในบล็อกเกิน ${MAX_OPS} ขั้นตอน`};
      stack.push({indent, isElse:false});
      continue;
    }

    if(sl === "pass"){
      counts[cur] += 1;
      continue;
    }

    const parts = s.split(/\s+/);
    const cmd = parts[0].toLowerCase();
    if((cmd === "press" || cmd === "release") && parts.length === 2){
      if(!resolveKeyJS(parts[1])) return {ok:false, bytes, err:`บรรทัด ${lineNo}: ไม่รู้จักชื่อปุ่ม '${parts[1]}'`};
      counts[cur] += 1;
    } else if(cmd === "tap" && (parts.length === 2 || parts.length === 3)){
      if(!resolveKeyJS(parts[1])) return {ok:false, bytes, err:`บรรทัด ${lineNo}: ไม่รู้จักชื่อปุ่ม '${parts[1]}'`};
      if(parts.length === 3 && (!/^\d+$/.test(parts[2]) || parseInt(parts[2],10) <= 0)){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: เวลาของ tap ต้องเป็นตัวเลขจำนวนเต็มบวก (ms)`};
      }
      counts[cur] += 3;
      hasDelay = true;
    } else if((cmd === "delay" || cmd === "wait" || cmd === "sleep") && parts.length === 2){
      if(!/^\d+$/.test(parts[1]) || parseInt(parts[1],10) > 10000){
        return {ok:false, bytes, err:`บรรทัด ${lineNo}: ค่า delay ต้องอยู่ระหว่าง 0..10000 ms`};
      }
      counts[cur] += 1;
      hasDelay = true;
    } else {
      return {ok:false, bytes, err:`บรรทัด ${lineNo}: ไม่รู้จักคำสั่ง '${s}'`};
    }

    if(counts[cur] > MAX_OPS){
      return {ok:false, bytes, err:`บรรทัด ${lineNo}: จำนวนคำสั่งใน on_${cur} เกิน ${MAX_OPS} ขั้นตอน`};
    }
  }

  if(counts.hold > 0) hasDelay = true;
  return {ok:true, bytes, counts, hasDelay};
}

/* Modal Editor */
const editorEl = document.getElementById("scriptEditor");
const lineNumsEl = document.getElementById("lineNums");

function smartDefaultOppKey(name){
  const pairs = {A:"D", D:"A", W:"S", S:"W", Left:"Right", Right:"Left", Up:"Down", Down:"Up"};
  return pairs[name] || (name === "A" ? "D" : "A");
}

function openEditorModal(kObj){
  clearAllLiveDown();
  modalKey = kObj;
  document.getElementById("modalTitle").textContent = `แก้ไขสคริปต์ปุ่ม ${kObj.name} (HID 0x${kObj.hex})`;
  document.getElementById("pairKeySelect").value = smartDefaultOppKey(kObj.name);
  const existing = findRuleByHex(kObj.hex);
  editorEl.value = existing ? existing.script : defaultScriptFor(kObj.name);
  document.getElementById("editorModal").classList.add("open");
  updateEditorDiagnostics();
  editorEl.focus();
}

function closeModal(){
  document.getElementById("editorModal").classList.remove("open");
  modalKey = null;
}

function updateEditorDiagnostics(){
  const val = editorEl.value;
  const lineCount = val.split("\n").length;
  let nums = "";
  for(let i = 1; i <= lineCount; i++) nums += i + "\n";
  lineNumsEl.textContent = nums;

  const res = validateKeyScriptJS(val);
  const bar = document.getElementById("diagBar");
  document.getElementById("byteCount").textContent = `${res.bytes} / ${MAX_BYTES} bytes`;
  if(res.ok){
    bar.className = "diag-bar valid";
    document.getElementById("diagMsg").textContent =
      `✅ ไวยากรณ์ถูกต้อง (press: ${res.counts.press}, release: ${res.counts.release}, hold: ${res.counts.hold} ops)`;
  } else {
    bar.className = "diag-bar invalid";
    document.getElementById("diagMsg").textContent = `❌ ${res.err}`;
  }
  return res;
}

editorEl.addEventListener("input", updateEditorDiagnostics);
editorEl.addEventListener("scroll", () => {
  lineNumsEl.scrollTop = editorEl.scrollTop;
});

editorEl.addEventListener("keydown", function(e){
  if(e.key === "Tab"){
    e.preventDefault();
    const s = this.selectionStart, end = this.selectionEnd;
    if(e.shiftKey){
      const before = this.value.slice(0, s);
      const lineStart = before.lastIndexOf("\n") + 1;
      if(this.value.slice(lineStart, lineStart + 4) === "    "){
        this.value = this.value.slice(0, lineStart) + this.value.slice(lineStart + 4);
        this.selectionStart = Math.max(lineStart, s - 4);
        this.selectionEnd = Math.max(lineStart, end - 4);
      }
    } else {
      this.value = this.value.slice(0, s) + "    " + this.value.slice(end);
      this.selectionStart = this.selectionEnd = s + 4;
    }
    updateEditorDiagnostics();
  } else if(e.key === "Enter"){
    e.preventDefault();
    const s = this.selectionStart, end = this.selectionEnd;
    const before = this.value.slice(0, s);
    const lineStart = before.lastIndexOf("\n") + 1;
    const curLine = before.slice(lineStart);
    const matchIndent = curLine.match(/^[ ]*/)[0];
    const trimmed = curLine.replace(/(#|\/\/).*$/, "").trimEnd();
    const extra = trimmed.endsWith(":") ? "    " : "";
    const ins = "\n" + matchIndent + extra;
    this.value = this.value.slice(0, s) + ins + this.value.slice(end);
    this.selectionStart = this.selectionEnd = s + ins.length;
    updateEditorDiagnostics();
  }
});

function applyTemplate(kind){
  if(!modalKey) return;
  const k = modalKey.name;
  const opp = document.getElementById("pairKeySelect").value || "D";
  if(kind === "default"){
    editorEl.value = defaultScriptFor(k);
  } else if(kind === "socd"){
    editorEl.value =
`on_press:
    if is_virt_down(${opp}):
        release ${opp}
        press ${k}
    else:
        press ${k}

on_release:
    release ${k}
    if is_phys_down(${opp}):
        press ${opp}

on_hold:
    pass`;
  } else if(kind === "turbo"){
    editorEl.value =
`on_press:
    press ${k}

on_release:
    release ${k}

on_hold:
    tap ${k} 15
    delay 25`;
  } else if(kind === "combo"){
    editorEl.value =
`on_press:
    press LCtrl
    tap C 15
    release LCtrl

on_release:
    pass

on_hold:
    pass`;
  }
  updateEditorDiagnostics();
}

function insertSelectedKeyName(){
  const name = document.getElementById("insertKeySelect").value;
  const s = editorEl.selectionStart, end = editorEl.selectionEnd;
  editorEl.value = editorEl.value.slice(0, s) + name + editorEl.value.slice(end);
  editorEl.selectionStart = editorEl.selectionEnd = s + name.length;
  editorEl.focus();
  updateEditorDiagnostics();
}

function upsertRuleInMemory(kObj, scriptText){
  const idx = rules.findIndex(r => (r.trigger || "").toUpperCase() === kObj.hex);
  const candidate = rules.slice();
  const entry = {trigger: kObj.hex, key: kObj.name, script: scriptText};
  if(idx >= 0){
    candidate[idx] = entry;
  } else {
    if(candidate.length >= MAX_RULES){
      alert(`ตั้งค่าสคริปต์คัสตอมได้สูงสุด ${MAX_RULES} ปุ่มครับ กรุณาคลิกขวา Reset ปุ่มที่ไม่ได้ใช้ก่อน`);
      return false;
    }
    candidate.push(entry);
  }
  const bytes = computeSerializedBytes(candidate);
  if(bytes > MAX_NVS_BYTES){
    alert(`ขนาดข้อมูลรวม (${bytes} B) เกินความจุ NVS สูงสุด (${MAX_NVS_BYTES} B) กรุณาย่อสคริปต์บางปุ่มลงครับ`);
    return false;
  }
  rules = candidate;
  return true;
}

function removeRuleInMemory(hex){
  rules = rules.filter(r => (r.trigger || "").toUpperCase() !== hex.toUpperCase());
}

function resetCurrentModalKey(){
  if(!modalKey) return;
  const kName = modalKey.name;
  removeRuleInMemory(modalKey.hex);
  markDirty(true);
  refreshUI();
  closeModal();
  showBanner(`รีเซ็ตปุ่ม ${kName} กลับเป็นค่าเริ่มต้นแล้ว (กด บันทึกลงบอร์ด เพื่อบันทึกถาวร)`, false);
}

function applyModalScript(saveNow){
  if(!modalKey) return;
  const res = updateEditorDiagnostics();
  if(!res.ok){
    alert("กรุณาแก้ไขข้อผิดพลาดของสคริปต์ก่อนครับ:\n" + res.err);
    return;
  }
  if(!upsertRuleInMemory(modalKey, editorEl.value)) return;
  const kName = modalKey.name;
  markDirty(true);
  refreshUI();
  closeModal();
  if(saveNow){
    saveAllToESP();
  } else {
    showBanner(`อัปเดตสคริปต์ปุ่ม ${kName} บนหน้าเว็บแล้ว (อย่าลืมกด บันทึกลงบอร์ด)`, false);
  }
}

function clearAllRules(){
  if(!rules.length) return;
  if(!confirm("ต้องการล้างสคริปต์คัสตอมทั้งหมดกลับเป็นค่าเริ่มต้นใช่หรือไม่?")) return;
  rules = [];
  markDirty(true);
  refreshUI();
  showBanner("ล้างรายการสคริปต์บนหน้าเว็บแล้ว (กด บันทึกลงบอร์ด เพื่อยืนยันลง NVS)", false);
}

function saveAllToESP(){
  const used = computeSerializedBytes(rules);
  if(used > MAX_NVS_BYTES){
    showBanner(`บันทึกไม่ได้: ขนาด JSON รวม (${used} B) เกินเพดาน NVS (${MAX_NVS_BYTES} B)`, true);
    return;
  }
  fetch("/api/save", {
    method:"POST",
    headers:{"Content-Type":"application/json"},
    body: JSON.stringify(rules)
  })
  .then(async r => {
    const t = await r.text();
    if(!r.ok) throw new Error(t || "Save failed");
    return t;
  })
  .then(() => {
    markDirty(false);
    showBanner(`คอมไพล์และบันทึกสคริปต์ทั้ง ${rules.length} ปุ่มลง NVS Flash สำเร็จ!`, false);
    loadFromESP(true);
    pollBoardStatus();
  })
  .catch(err => {
    showBanner("บันทึกลงบอร์ดไม่สำเร็จ: " + err.message, true);
  });
}

function loadFromESP(silent){
  fetch("/api/get")
  .then(r => r.json())
  .then(data => {
    rules = Array.isArray(data) ? data : [];
    markDirty(false);
    refreshUI();
    if(!silent) showBanner(`โหลดข้อมูลสคริปต์จากบอร์ดเรียบร้อย (${rules.length} ปุ่ม)`, false);
  })
  .catch(err => {
    showBanner("ไม่สามารถโหลดข้อมูลจากบอร์ดได้: " + err.message, true);
  });
}

function pollBoardStatus(){
  fetch("/api/status")
  .then(r => r.json())
  .then(st => {
    const blePill = document.getElementById("blePill");
    const bleText = document.getElementById("bleText");
    if(st.ble_connected){
      blePill.classList.add("online");
      bleText.textContent = "BLE HID: เชื่อมต่อแล้ว";
    } else {
      blePill.classList.remove("online");
      bleText.textContent = "BLE HID: รอการเชื่อมต่อ";
    }
    if(typeof st.free_heap === "number"){
      document.getElementById("ramPill").textContent = `Free RAM: ${(st.free_heap / 1024).toFixed(1)} KB`;
    }
  })
  .catch(() => {});
}

buildKeyboardDOM();
refreshUI();
loadFromESP(true);
pollBoardStatus();
setInterval(pollBoardStatus, 4000);
</script>
</body>
</html>)rawhtml";

static esp_err_t get_html_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html_page, HTTPD_RESP_USE_STRLEN);
}

#define NVS_NAMESPACE     "remap_cfg"
#define NVS_KEY_JSON_OLD  "scripts_v1"
#define NVS_KEY_BLOB      "scripts_b1"
#define MAX_NVS_PAYLOAD   12288

static bool apply_rules_from_json(const char *json_str, char *err_buf, size_t err_sz) {
    if (err_buf && err_sz > 0) err_buf[0] = '\0';
    cJSON *root = cJSON_Parse(json_str);
    if (!cJSON_IsArray(root)) {
        cJSON_Delete(root);
        if (err_buf) snprintf(err_buf, err_sz, "JSON root must be an array");
        return false;
    }

    int arr_size = cJSON_GetArraySize(root);
    if (arr_size > MAX_SCRIPT_RULES) {
        cJSON_Delete(root);
        if (err_buf) snprintf(err_buf, err_sz, "Too many scripted keys (%d > max %d)", arr_size, MAX_SCRIPT_RULES);
        return false;
    }

    key_script_rule_t *staging = (key_script_rule_t *)calloc(MAX_SCRIPT_RULES, sizeof(key_script_rule_t));
    if (!staging) {
        cJSON_Delete(root);
        if (err_buf) snprintf(err_buf, err_sz, "Out of memory during compilation");
        return false;
    }

    uint8_t valid_count = 0;
    for (int i = 0; i < arr_size; i++) {
        cJSON *item = cJSON_GetArrayItem(root, i);
        cJSON *j_key = cJSON_GetObjectItem(item, "key");
        cJSON *j_trg = cJSON_GetObjectItem(item, "trigger");
        cJSON *j_scr = cJSON_GetObjectItem(item, "script");

        const char *key_token = cJSON_IsString(j_key) ? j_key->valuestring :
                                (cJSON_IsString(j_trg) ? j_trg->valuestring : NULL);
        if (!key_token || !cJSON_IsString(j_scr)) {
            continue;
        }

        uint8_t kcode = 0;
        if (!resolve_key_name(key_token, &kcode)) {
            if (err_buf) snprintf(err_buf, err_sz, "Unknown trigger key '%s'", key_token);
            free(staging);
            cJSON_Delete(root);
            return false;
        }

        if (strlen(j_scr->valuestring) >= MAX_SCRIPT_TEXT_LEN) {
            if (err_buf) snprintf(err_buf, err_sz, "[Key %s] Script exceeds %d bytes", get_key_display_name(kcode), MAX_SCRIPT_TEXT_LEN - 1);
            free(staging);
            cJSON_Delete(root);
            return false;
        }

        int target_slot = -1;
        for (uint8_t ex = 0; ex < valid_count; ex++) {
            if (staging[ex].trigger_key == kcode) {
                target_slot = (int)ex;
                break;
            }
        }
        if (target_slot < 0) {
            target_slot = (int)valid_count++;
        }

        key_script_rule_t *rule = &staging[target_slot];
        memset(rule, 0, sizeof(*rule));
        rule->trigger_key = kcode;
        rule->active = true;
        snprintf(rule->script, sizeof(rule->script), "%s", j_scr->valuestring);

        char comp_err[128] = {0};
        if (!compile_keyscript(rule->script, rule, comp_err, sizeof(comp_err))) {
            if (err_buf) snprintf(err_buf, err_sz, "[Key %s] %s", get_key_display_name(kcode), comp_err);
            free(staging);
            cJSON_Delete(root);
            return false;
        }
    }

    portENTER_CRITICAL(&s_state_mux);
    memcpy(s_script_rules, staging, sizeof(s_script_rules));
    s_rules_count = valid_count;
    memset(s_virt_bitmap, 0, sizeof(s_virt_bitmap));
    portEXIT_CRITICAL(&s_state_mux);
    sync_virtual_keyboard_ble(true);

    free(staging);
    cJSON_Delete(root);
    return true;
}

static esp_err_t save_rules_json_to_nvs(const char *json_str) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    size_t len = strlen(json_str) + 1;
    err = nvs_set_blob(handle, NVS_KEY_BLOB, json_str, len);
    if (err == ESP_OK) {
        nvs_erase_key(handle, NVS_KEY_JSON_OLD);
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

    // 1. อ่านจาก Multipage Blob ก่อน (รองรับข้อมูลเกิน 4KB ได้อย่างเสถียร)
    size_t required_size = 0;
    esp_err_t err = nvs_get_blob(handle, NVS_KEY_BLOB, NULL, &required_size);
    if (err == ESP_OK && required_size > 0 && required_size <= MAX_NVS_PAYLOAD + 1) {
        char *buf = (char *)calloc(1, required_size + 1);
        if (!buf) {
            nvs_close(handle);
            return false;
        }
        bool ok = false;
        char err_msg[128];
        if (nvs_get_blob(handle, NVS_KEY_BLOB, buf, &required_size) == ESP_OK) {
            buf[required_size] = '\0';
            ok = apply_rules_from_json(buf, err_msg, sizeof(err_msg));
        }
        free(buf);
        nvs_close(handle);
        return ok;
    }

    // 2. Fallback รองรับข้อมูลเดิมจาก Phase 1-2 ที่เคยเก็บแบบ nvs_set_str
    required_size = 0;
    err = nvs_get_str(handle, NVS_KEY_JSON_OLD, NULL, &required_size);
    if (err != ESP_OK || required_size == 0 || required_size > MAX_NVS_PAYLOAD) {
        nvs_close(handle);
        return false;
    }
    char *buf = (char *)malloc(required_size);
    if (!buf) {
        nvs_close(handle);
        return false;
    }
    bool ok = false;
    char err_msg[128];
    if (nvs_get_str(handle, NVS_KEY_JSON_OLD, buf, &required_size) == ESP_OK) {
        ok = apply_rules_from_json(buf, err_msg, sizeof(err_msg));
    }
    free(buf);
    nvs_close(handle);
    return ok;
}

static esp_err_t save_config_handler(httpd_req_t *req) {
    if (req->content_len == 0 || req->content_len > MAX_NVS_PAYLOAD) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_send(req, "Invalid payload size (max 12KB)", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }
    char *buf = (char *)calloc(1, req->content_len + 1);
    if (!buf) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_send(req, "Out of memory", HTTPD_RESP_USE_STRLEN);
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

    char err_msg[160] = {0};
    if (!apply_rules_from_json(buf, err_msg, sizeof(err_msg))) {
        free(buf);
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_send(req, err_msg[0] ? err_msg : "Invalid script or JSON", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }
    free(buf);

    cJSON *clean_arr = cJSON_CreateArray();
    for (int i = 0; i < s_rules_count; i++) {
        cJSON *obj = cJSON_CreateObject();
        char hex_str[8];
        snprintf(hex_str, sizeof(hex_str), "%02X", s_script_rules[i].trigger_key);
        cJSON_AddStringToObject(obj, "trigger", hex_str);
        cJSON_AddStringToObject(obj, "key", get_key_display_name(s_script_rules[i].trigger_key));
        cJSON_AddStringToObject(obj, "script", s_script_rules[i].script);
        cJSON_AddItemToArray(clean_arr, obj);
    }
    char *clean_json = cJSON_PrintUnformatted(clean_arr);
    cJSON_Delete(clean_arr);

    if (!clean_json) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_send(req, "Failed to serialize JSON", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }

    size_t clean_len = strlen(clean_json);
    if (clean_len > MAX_NVS_PAYLOAD) {
        free(clean_json);
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_send(req, "Serialized rules exceed 12KB NVS limit", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }

    esp_err_t nvs_err = save_rules_json_to_nvs(clean_json);
    free(clean_json);
    if (nvs_err != ESP_OK) {
        ESP_LOGE(TAG, "NVS blob write failed: %s", esp_err_to_name(nvs_err));
        char nvs_msg[96];
        snprintf(nvs_msg, sizeof(nvs_msg), "Active in RAM, but NVS save failed: %s", esp_err_to_name(nvs_err));
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_send(req, nvs_msg, HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Saved %u KeyScript rule(s) (%u bytes) to NVS Blob!", s_rules_count, (unsigned)clean_len);
    httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t get_config_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateArray();
    for (int i = 0; i < s_rules_count; i++) {
        cJSON *item = cJSON_CreateObject();
        char trg_str[8];
        snprintf(trg_str, sizeof(trg_str), "%02X", s_script_rules[i].trigger_key);
        cJSON_AddStringToObject(item, "trigger", trg_str);
        cJSON_AddStringToObject(item, "key", get_key_display_name(s_script_rules[i].trigger_key));
        cJSON_AddStringToObject(item, "script", s_script_rules[i].script);
        cJSON_AddItemToArray(root, item);
    }

    char *json_str = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_str, strlen(json_str));
    free(json_str);
    cJSON_Delete(root);
    return ESP_OK;
}

static esp_err_t get_status_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ble_connected", s_ble_connected);
    cJSON_AddNumberToObject(root, "rules_count", s_rules_count);
    cJSON_AddNumberToObject(root, "max_rules", MAX_SCRIPT_RULES);
    cJSON_AddNumberToObject(root, "max_nvs_bytes", MAX_NVS_PAYLOAD);
    cJSON_AddNumberToObject(root, "free_heap", (double)esp_get_free_heap_size());
    cJSON_AddStringToObject(root, "ip", s_local_ip);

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
    config.stack_size = 8192;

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
        if (dev_params.proto == HID_PROTOCOL_KEYBOARD) {
            reset_keyboard_states();
        }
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

    // 0. สร้าง Queue และ Worker Task สำหรับรัน KeyScript ที่มี delay และ on_hold
    s_vm_queue = xQueueCreate(8, sizeof(vm_job_t));
    assert(s_vm_queue != NULL);
    xTaskCreatePinnedToCore(script_worker_task, "script_worker", 4096, NULL, 10, NULL, 0);

    // 1. เริ่มต้น BLE HID (Official esp_hidd)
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

    // 5. โหลดค่า KeyScript จาก NVS Flash (หากไม่มี ทุกปุ่มจะทำงานเป็น Default Pass-through)
    if (load_rules_from_nvs()) {
        ESP_LOGI(TAG, "Loaded %u KeyScript rule(s) from NVS Flash", s_rules_count);
    } else {
        ESP_LOGI(TAG, "No saved KeyScript rules in NVS (all keys in default mode)");
        s_rules_count = 0;
    }

    ESP_LOGI(TAG, "HID Descriptor Registry Length: %d", (int)sizeof(hid_report_map));
    ESP_LOGI(TAG, "================================================");
    ESP_LOGI(TAG, "SYSTEM STARTED: Open http://%s on your PC browser", s_local_ip);
    ESP_LOGI(TAG, "================================================");
}
