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
const char* html_page = R"rawhtml(<!DOCTYPE html><html><head><meta charset='UTF-8'><title>ESP32-S3 KeyScript Engine</title>
<style>
body{font-family:'Segoe UI',Tahoma,sans-serif;background:#121212;color:#e0e0e0;padding:20px;margin:0;}
.container{max-width:960px;margin:0 auto;background:#1e1e1e;padding:28px;border-radius:12px;box-shadow:0 8px 24px rgba(0,0,0,0.5);}
h2{color:#00e5ff;margin-top:0;}
.section{background:#252525;padding:18px;border-radius:8px;margin-bottom:18px;border:1px solid #333;}
h3{margin-top:0;color:#00e5ff;font-size:1.05rem;border-bottom:1px solid #3a3a3a;padding-bottom:8px;}
input,textarea,button{padding:10px;background:#181818;color:#fff;border:1px solid #444;border-radius:6px;font-family:Consolas,monospace;font-size:0.9rem;}
textarea{width:100%;box-sizing:border-box;min-height:170px;line-height:1.45;}
button{background:#00e5ff;color:#121212;cursor:pointer;font-weight:bold;border:none;font-family:'Segoe UI',sans-serif;margin-top:8px;margin-right:6px;}
button:hover{background:#00b3cc;}
.btn-danger{background:#ff1744;color:#fff;}
table{width:100%;border-collapse:collapse;margin-top:10px;}
th,td{padding:10px;border-bottom:1px solid #333;text-align:left;vertical-align:top;}
th{background:#2d2d2d;color:#00e5ff;}
pre{margin:0;white-space:pre-wrap;font-family:Consolas,monospace;font-size:0.85rem;color:#b2ebf2;}
.status{padding:8px 12px;border-radius:6px;margin-top:10px;display:none;}
.ok{background:rgba(0,200,83,0.18);border:1px solid #00c853;color:#69f0ae;display:block;}
.err{background:rgba(255,23,68,0.18);border:1px solid #ff1744;color:#ff8a80;display:block;}
</style></head><body>
<div class='container'>
  <h2>ESP32-S3 KeyScript Engine (Phase 1 Core Ready)</h2>
  <p style='color:#aaa;'>โหมด SOCD แบบตายตัวถูกลบออกแล้ว พร้อมรับคำสั่ง KeyScript รายปุ่ม (Full-Size ANSI 104-Key UI และคลิกขวา Set Script จะอยู่ใน Phase 2)</p>
  <div class='section'>
    <h3>ทดสอบเพิ่ม/แก้ไข KeyScript รายปุ่ม</h3>
    <div style='margin-bottom:10px;'>
      <label><b>ชื่อปุ่ม (เช่น A, D, RCtrl, Space, F1):</b> </label>
      <input type='text' id='keyInput' value='A' style='width:160px;'>
    </div>
    <textarea id='scriptInput' spellcheck='false'>on_press:
    if is_virt_down(D):
        release D
        press A
    else:
        press A

on_release:
    release A
    if is_phys_down(D):
        press D

on_hold:
    pass</textarea>
    <button onclick='upsertRule()'>อัปเดตสคริปต์ในรายการ</button>
    <button onclick='saveAll()'>บันทึกลงบอร์ด (Compile &amp; Save to NVS)</button>
    <div id='statusBox' class='status'></div>
  </div>
  <div class='section'>
    <h3>รายการ KeyScript ที่ตั้งไว้</h3>
    <table id='rulesTable'><thead><tr><th style='width:140px;'>Key</th><th>Script</th><th style='width:130px;'>จัดการ</th></tr></thead><tbody></tbody></table>
  </div>
</div>
<script>
let rules = [];
function showStatus(msg, isErr){
  const el = document.getElementById('statusBox');
  el.className = 'status ' + (isErr ? 'err' : 'ok');
  el.textContent = msg;
}
function upsertRule(){
  const k = document.getElementById('keyInput').value.trim();
  const s = document.getElementById('scriptInput').value;
  if(!k){ showStatus('กรุณาระบุชื่อปุ่มก่อนครับ', true); return; }
  const idx = rules.findIndex(r => (r.key || r.trigger || '').toLowerCase() === k.toLowerCase());
  if(idx >= 0) rules[idx] = {key: k, script: s};
  else rules.push({key: k, script: s});
  renderTable();
  showStatus('อัปเดตปุ่ม ' + k + ' ในรายการแล้ว (กด บันทึกลงบอร์ด เพื่อคอมไพล์ลง NVS)', false);
}
function editRule(idx){
  document.getElementById('keyInput').value = rules[idx].key || rules[idx].trigger;
  document.getElementById('scriptInput').value = rules[idx].script || '';
}
function deleteRule(idx){
  rules.splice(idx, 1);
  renderTable();
}
function renderTable(){
  let html = '';
  rules.forEach((r, idx) => {
    const label = r.key ? (r.key + (r.trigger ? ' (0x' + r.trigger + ')' : '')) : ('0x' + r.trigger);
    const esc = (r.script || '').replace(/&/g,'&amp;').replace(/</g,'&lt;');
    html += '<tr><td><b>' + label + '</b></td><td><pre>' + esc + '</pre></td>' +
            '<td><button onclick="editRule(' + idx + ')">แก้</button>' +
            '<button class="btn-danger" onclick="deleteRule(' + idx + ')">ลบ</button></td></tr>';
  });
  document.querySelector('#rulesTable tbody').innerHTML = html || '<tr><td colspan="3" style="color:#777;">ยังไม่มีสคริปต์คัสตอม (ทุกปุ่มทำงานตามปกติ)</td></tr>';
}
function saveAll(){
  fetch('/api/save', {method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify(rules)})
  .then(async r => { const t = await r.text(); if(!r.ok) throw new Error(t); return t; })
  .then(() => { showStatus('คอมไพล์และบันทึกลง NVS Flash สำเร็จ!', false); loadRules(); })
  .catch(e => showStatus('คอมไพล์ไม่ผ่าน: ' + e.message, true));
}
function loadRules(){
  fetch('/api/get').then(r => r.json()).then(data => { rules = Array.isArray(data) ? data : []; renderTable(); });
}
document.getElementById('scriptInput').addEventListener('keydown', function(e){
  if(e.key === 'Tab'){
    e.preventDefault();
    const s = this.selectionStart, end = this.selectionEnd;
    this.value = this.value.substring(0, s) + '    ' + this.value.substring(end);
    this.selectionStart = this.selectionEnd = s + 4;
  }
});
loadRules();
</script></body></html>)rawhtml";

static esp_err_t get_html_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html_page, HTTPD_RESP_USE_STRLEN);
}

#define NVS_NAMESPACE "remap_cfg"
#define NVS_KEY_JSON  "scripts_v1"

static bool apply_rules_from_json(const char *json_str, char *err_buf, size_t err_sz) {
    if (err_buf && err_sz > 0) err_buf[0] = '\0';
    cJSON *root = cJSON_Parse(json_str);
    if (!cJSON_IsArray(root)) {
        cJSON_Delete(root);
        if (err_buf) snprintf(err_buf, err_sz, "JSON root must be an array");
        return false;
    }

    int arr_size = cJSON_GetArraySize(root);
    int limit = (arr_size > MAX_SCRIPT_RULES) ? MAX_SCRIPT_RULES : arr_size;

    key_script_rule_t *staging = (key_script_rule_t *)calloc(MAX_SCRIPT_RULES, sizeof(key_script_rule_t));
    if (!staging) {
        cJSON_Delete(root);
        if (err_buf) snprintf(err_buf, err_sz, "Out of memory during compilation");
        return false;
    }

    uint8_t valid_count = 0;
    for (int i = 0; i < limit; i++) {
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

        // หากมีปุ่มซ้ำใน JSON ให้เขียนทับรายการเดิมแทนการสร้างซ้ำ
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
    if (err != ESP_OK || required_size == 0 || required_size > 16384) {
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
    if (nvs_get_str(handle, NVS_KEY_JSON, buf, &required_size) == ESP_OK) {
        ok = apply_rules_from_json(buf, err_msg, sizeof(err_msg));
    }
    free(buf);
    nvs_close(handle);
    return ok;
}

static esp_err_t save_config_handler(httpd_req_t *req) {
    if (req->content_len == 0 || req->content_len > 16384) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid payload size (max 16KB)");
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

    if (clean_json) {
        esp_err_t nvs_err = save_rules_json_to_nvs(clean_json);
        free(clean_json);
        if (nvs_err == ESP_OK) {
            ESP_LOGI(TAG, "Saved %u KeyScript rule(s) to NVS Flash!", s_rules_count);
        } else {
            ESP_LOGW(TAG, "Rules active in RAM, NVS write failed: %s", esp_err_to_name(nvs_err));
        }
    }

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
