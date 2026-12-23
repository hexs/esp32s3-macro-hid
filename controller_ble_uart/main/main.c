#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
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
#define TAG "MACRO_BLE_UART"
#define LOG_HID_PACKETS 0
#define BLE_DEVICE_NAME "ESP32S3_Macro_HID"

// =========================================================================
// 1. โครงสร้างข้อมูล KeyScript VM v2 & Cross-Device Bitmap Engine (Keyboard + Mouse)
// =========================================================================
#define MAX_SCRIPT_RULES     32
#define MAX_SCRIPT_TEXT_LEN  512
#define MAX_VM_OPS           64
#define MAX_INIT_OPS         16
#define MAX_VM_VARS          32
#define MAX_VAR_NAME_LEN     16
#define MAX_PRINT_STRINGS    32
#define MAX_PRINT_STR_LEN    32
#define PRINT_RING_SIZE      64

// รหัสจำลองสำหรับเมาส์ใน 256-bit Bitmap (Byte 30: 0xF0..0xF6 ไม่ชนกับ Keyboard 0x04..0xE7)
#define VKEY_MOUSE_LEFT      0xF0
#define VKEY_MOUSE_RIGHT     0xF1
#define VKEY_MOUSE_MIDDLE    0xF2
#define VKEY_MOUSE_BACK      0xF3
#define VKEY_MOUSE_FORWARD   0xF4
#define VKEY_WHEEL_UP        0xF5
#define VKEY_WHEEL_DOWN      0xF6

typedef enum {
    OP_NOP = 0,
    OP_PRESS = 1,
    OP_RELEASE = 2,
    OP_DELAY = 3,
    OP_JZ_PHYS = 4,
    OP_JNZ_PHYS = 5,
    OP_JZ_VIRT = 6,
    OP_JNZ_VIRT = 7,
    OP_JMP = 8,
    OP_MOUSE_MOVE = 9,      // arg8 = (uint8_t)(int8_t)dx, arg16 = (uint16_t)(uint8_t)(int8_t)dy
    OP_MOUSE_WHEEL = 10,    // arg8 = (uint8_t)(int8_t)wheel_delta
    OP_SET_IMM = 11,        // arg8 = var_idx, imm32 = val
    OP_MOV = 12,            // arg8 = dst_idx, arg16 = src_idx
    OP_MATH_IMM = 13,       // arg8 = dst_idx, arg16 = math_op (0:+,1:-,2:*,3:/,4:%), imm32 = val
    OP_MATH_REG = 14,       // arg8 = dst_idx, arg16 = (math_op << 8) | src_idx
    OP_CMP_IMM_JFALSE = 15, // arg8 = (cmp_op << 5) | var_idx, arg16 = target_pc, imm32 = val
    OP_CMP_REG_JFALSE = 16, // arg8 = (cmp_op << 5) | var1_idx, arg16 = target_pc, imm32 = var2_idx
    OP_PRINT_VAR = 17,      // arg8 = var_idx
    OP_PRINT_STR = 18,      // arg8 = str_idx
    OP_PRINT_STR_VAR = 19,  // arg8 = str_idx, arg16 = var_idx
    OP_MOUSE_DPI = 20,      // arg8 = 0:imm_pct(arg16), 1:var_pct(arg16=var_idx)
    OP_DPI_STEP = 21        // arg8 = (uint8_t)(int8_t)delta (+1=next, -1=prev)
} vm_opcode_t;

typedef enum {
    MATH_ADD = 0,
    MATH_SUB = 1,
    MATH_MUL = 2,
    MATH_DIV = 3,
    MATH_MOD = 4
} vm_math_op_t;

typedef enum {
    CMP_EQ = 0,
    CMP_NE = 1,
    CMP_LT = 2,
    CMP_LE = 3,
    CMP_GT = 4,
    CMP_GE = 5
} vm_cmp_op_t;

typedef struct {
    uint8_t opcode;
    uint8_t arg8;
    uint16_t arg16;
    int32_t imm32;
} vm_op_t;

typedef struct {
    vm_op_t ops[MAX_VM_OPS];
    uint8_t len;
    bool has_async;
} vm_prog_t;

typedef struct {
    vm_op_t ops[MAX_INIT_OPS];
    uint8_t len;
} vm_init_prog_t;

typedef struct {
    uint8_t trigger_key;
    bool active;
    vm_init_prog_t on_init;
    vm_prog_t on_press;
    vm_prog_t on_release;
    char script[MAX_SCRIPT_TEXT_LEN];
} key_script_rule_t;

typedef struct {
    char var_names[MAX_VM_VARS][MAX_VAR_NAME_LEN];
    uint8_t var_count;
    char print_pool[MAX_PRINT_STRINGS][MAX_PRINT_STR_LEN];
    uint8_t print_count;
} vm_symtab_t;

static key_script_rule_t s_script_rules[MAX_SCRIPT_RULES];
static uint8_t s_rules_count = 0;
static vm_symtab_t s_symtab;
static int32_t s_vm_vars[MAX_VM_VARS] = {0};

// Lock-free-style Ring Buffer สำหรับเก็บข้อความจากคำสั่ง print(...) ไปแสดงบนหน้าเว็บ
typedef struct {
    uint32_t seq;
    uint32_t ts_ms;
    uint8_t key_code;
    char msg[64];
} vm_log_entry_t;

static vm_log_entry_t s_print_ring[PRINT_RING_SIZE];
static uint32_t s_print_seq = 0;
static portMUX_TYPE s_log_mux = portMUX_INITIALIZER_UNLOCKED;

static QueueHandle_t s_uart_print_queue = NULL;
static SemaphoreHandle_t s_uart_tx_mux = NULL;

static void vm_log_push(uint8_t key_code, const char *msg) {
    uint32_t ts = (uint32_t)(esp_timer_get_time() / 1000ULL);
    vm_log_entry_t entry;
    portENTER_CRITICAL(&s_log_mux);
    s_print_seq++;
    uint32_t idx = (s_print_seq - 1U) % PRINT_RING_SIZE;
    s_print_ring[idx].seq = s_print_seq;
    s_print_ring[idx].ts_ms = ts;
    s_print_ring[idx].key_code = key_code;
    snprintf(s_print_ring[idx].msg, sizeof(s_print_ring[idx].msg), "%s", msg ? msg : "");
    entry = s_print_ring[idx];
    portEXIT_CRITICAL(&s_log_mux);

    if (s_uart_print_queue) {
        xQueueSend(s_uart_print_queue, &entry, 0);
    }
}

static void vm_log_clear(void) {
    portENTER_CRITICAL(&s_log_mux);
    memset(s_print_ring, 0, sizeof(s_print_ring));
    portEXIT_CRITICAL(&s_log_mux);
}

// 256-bit Bitmap สำหรับจำสถานะปุ่มจริง (Physical USB) และปุ่มจำลอง (Virtual BLE) ทั้งคีย์บอร์ดและเมาส์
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

static inline int8_t clamp_int8(int32_t val) {
    if (val > 127) return 127;
    if (val < -127) return -127;
    return (int8_t)val;
}

typedef struct {
    uint8_t code;
    const char *name;
} key_name_entry_t;

// ตาราง 104-Key ANSI + 7 Mouse Inputs + ชื่อเรียกย่อ (Aliases)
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
    // Mouse Buttons & Scroll Wheel (Canonical Names)
    {VKEY_MOUSE_LEFT,    "M_Left"},
    {VKEY_MOUSE_RIGHT,   "M_Right"},
    {VKEY_MOUSE_MIDDLE,  "M_Middle"},
    {VKEY_MOUSE_BACK,    "M_Back"},
    {VKEY_MOUSE_FORWARD, "M_Forward"},
    {VKEY_WHEEL_UP,      "WheelUp"},
    {VKEY_WHEEL_DOWN,    "WheelDown"},
    // Friendly Aliases (Keyboard + Mouse)
    {0xE0, "L-Ctrl"}, {0xE4, "R-Ctrl"}, {0xE0, "Ctrl"},
    {0xE1, "L-Shift"}, {0xE5, "R-Shift"}, {0xE1, "Shift"},
    {0xE2, "L-Alt"}, {0xE6, "R-Alt"}, {0xE2, "Alt"},
    {0xE3, "L-GUI"}, {0xE7, "R-GUI"}, {0xE3, "Win"},
    {0x39, "Caps"}, {0x2A, "Bksp"}, {0x28, "Return"},
    {0x2C, "Spacebar"}, {0x4C, "Delete"}, {0x49, "Insert"},
    {VKEY_MOUSE_LEFT,    "LMB"},    {VKEY_MOUSE_LEFT,    "Mouse1"},
    {VKEY_MOUSE_RIGHT,   "RMB"},    {VKEY_MOUSE_RIGHT,   "Mouse2"},
    {VKEY_MOUSE_MIDDLE,  "MMB"},    {VKEY_MOUSE_MIDDLE,  "Mouse3"},
    {VKEY_MOUSE_BACK,    "MB4"},    {VKEY_MOUSE_BACK,    "Mouse4"},
    {VKEY_MOUSE_FORWARD, "MB5"},    {VKEY_MOUSE_FORWARD, "Mouse5"},
    {VKEY_WHEEL_UP,      "ScrollUp"},   {VKEY_WHEEL_UP,   "MWU"},
    {VKEY_WHEEL_DOWN,    "ScrollDown"}, {VKEY_WHEEL_DOWN, "MWD"}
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
// 1.1 ตัวแปลภาษา KeyScript DSL v2 -> Compact VM Bytecode
// =========================================================================
#define MAX_BREAKS_PER_LOOP 8

typedef struct {
    int indent;
    bool is_else;
    bool is_while;
    uint8_t loop_start;
    uint8_t patch_idx;
    bool has_cond_patch;
    uint8_t break_patches[MAX_BREAKS_PER_LOOP];
    uint8_t break_count;
} block_frame_t;

static bool is_valid_ident(const char *s) {
    if (!s || (!isalpha((unsigned char)s[0]) && s[0] != '_')) return false;
    for (size_t i = 1; s[i] != '\0'; i++) {
        if (!isalnum((unsigned char)s[i]) && s[i] != '_') return false;
    }
    return true;
}

static bool get_or_add_var(vm_symtab_t *sym, const char *name, uint8_t *out_idx) {
    if (!is_valid_ident(name)) return false;
    for (uint8_t i = 0; i < sym->var_count; i++) {
        if (strcmp(sym->var_names[i], name) == 0) {
            *out_idx = i;
            return true;
        }
    }
    if (sym->var_count >= MAX_VM_VARS) return false;
    uint8_t idx = sym->var_count++;
    snprintf(sym->var_names[idx], MAX_VAR_NAME_LEN, "%s", name);
    *out_idx = idx;
    return true;
}

static bool add_print_string(vm_symtab_t *sym, const char *text, uint8_t *out_idx) {
    for (uint8_t i = 0; i < sym->print_count; i++) {
        if (strcmp(sym->print_pool[i], text) == 0) {
            *out_idx = i;
            return true;
        }
    }
    if (sym->print_count >= MAX_PRINT_STRINGS) return false;
    uint8_t idx = sym->print_count++;
    snprintf(sym->print_pool[idx], MAX_PRINT_STR_LEN, "%.*s", MAX_PRINT_STR_LEN - 1, text);
    *out_idx = idx;
    return true;
}

static bool parse_strict_int32(const char *str, int32_t *out_val) {
    if (!str || !str[0]) return false;
    char *endp = NULL;
    long v = strtol(str, &endp, 10);
    if (!endp || *endp != '\0') return false;
    *out_val = (int32_t)v;
    return true;
}

static bool parse_strict_int(const char *str, int min_v, int max_v, int *out_val) {
    int32_t v = 0;
    if (!parse_strict_int32(str, &v)) return false;
    if (v < min_v || v > max_v) return false;
    *out_val = (int)v;
    return true;
}

static void trim_inplace(char *s) {
    char *p = s;
    while (*p && isspace((unsigned char)*p)) p++;
    if (p != s) memmove(s, p, strlen(p) + 1);
    size_t len = strlen(s);
    while (len > 0 && isspace((unsigned char)s[len - 1])) s[--len] = '\0';
}

static bool close_single_frame(vm_prog_t *prog, block_frame_t *f, int line_no, char *err_buf, size_t err_sz) {
    if (f->is_while) {
        if (prog->len >= MAX_VM_OPS) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions closing while loop", line_no);
            return false;
        }
        prog->ops[prog->len++] = (vm_op_t){OP_JMP, 0, f->loop_start, 0};
        if (f->has_cond_patch) {
            prog->ops[f->patch_idx].arg16 = prog->len;
        }
        for (uint8_t b = 0; b < f->break_count; b++) {
            prog->ops[f->break_patches[b]].arg16 = prog->len;
        }
    } else {
        if (f->has_cond_patch) {
            prog->ops[f->patch_idx].arg16 = prog->len;
        }
    }
    return true;
}

static bool close_vm_blocks(vm_prog_t *prog, block_frame_t *stack, int *sp, int target_indent, bool next_is_else,
                            int line_no, char *err_buf, size_t err_sz) {
    while (*sp > 0 && stack[*sp - 1].indent > target_indent) {
        (*sp)--;
        if (!close_single_frame(prog, &stack[*sp], line_no, err_buf, err_sz)) return false;
    }
    if (next_is_else) {
        if (*sp > 0 && stack[*sp - 1].indent == target_indent &&
            !stack[*sp - 1].is_else && !stack[*sp - 1].is_while && prog->len < MAX_VM_OPS) {
            uint8_t if_patch = stack[*sp - 1].patch_idx;
            uint8_t jmp_idx = prog->len;
            prog->ops[prog->len++] = (vm_op_t){OP_JMP, 0, 0, 0};
            prog->ops[if_patch].arg16 = prog->len;
            stack[*sp - 1].is_else = true;
            stack[*sp - 1].patch_idx = jmp_idx;
            stack[*sp - 1].has_cond_patch = true;
        }
    } else {
        while (*sp > 0 && stack[*sp - 1].indent >= target_indent) {
            (*sp)--;
            if (!close_single_frame(prog, &stack[*sp], line_no, err_buf, err_sz)) return false;
        }
    }
    return true;
}

static bool parse_condition_op(char *cond, vm_symtab_t *sym, vm_op_t *out_ins, bool *out_always_true,
                               int line_no, char *err_buf, size_t err_sz) {
    *out_always_true = false;
    trim_inplace(cond);
    if (strcasecmp(cond, "true") == 0 || strcmp(cond, "1") == 0) {
        *out_always_true = true;
        return true;
    }

    bool neg = false;
    if (strncasecmp(cond, "not ", 4) == 0) {
        neg = true;
        cond += 4;
        trim_inplace(cond);
    }

    size_t clen = strlen(cond);
    uint8_t kcode = 0;

    if (clen > 14 && strncasecmp(cond, "is_virt_down(", 13) == 0 && cond[clen - 1] == ')') {
        cond[clen - 1] = '\0';
        if (!resolve_key_name(cond + 13, &kcode)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, cond + 13);
            return false;
        }
        *out_ins = (vm_op_t){neg ? OP_JNZ_VIRT : OP_JZ_VIRT, kcode, 0, 0};
        return true;
    }
    if (clen > 14 && strncasecmp(cond, "is_phys_down(", 13) == 0 && cond[clen - 1] == ')') {
        cond[clen - 1] = '\0';
        if (!resolve_key_name(cond + 13, &kcode)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, cond + 13);
            return false;
        }
        *out_ins = (vm_op_t){neg ? OP_JNZ_PHYS : OP_JZ_PHYS, kcode, 0, 0};
        return true;
    }
    if (clen > 6 && strncasecmp(cond, "down(", 5) == 0 && cond[clen - 1] == ')') {
        cond[clen - 1] = '\0';
        if (!resolve_key_name(cond + 5, &kcode)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, cond + 5);
            return false;
        }
        *out_ins = (vm_op_t){neg ? OP_JNZ_VIRT : OP_JZ_VIRT, kcode, 0, 0};
        return true;
    }

    // ตรวจสอบเงื่อนไขเปรียบเทียบตัวแปร: var <op> val/var2
    const char *ops[] = {"==", "!=", "<=", ">=", "<", ">"};
    const vm_cmp_op_t cmp_codes[] = {CMP_EQ, CMP_NE, CMP_LE, CMP_GE, CMP_LT, CMP_GT};
    const vm_cmp_op_t cmp_neg[]   = {CMP_NE, CMP_EQ, CMP_GT, CMP_LT, CMP_GE, CMP_LE};

    for (int oi = 0; oi < 6; oi++) {
        char *pos = strstr(cond, ops[oi]);
        if (pos) {
            char lhs[32] = {0};
            char rhs[32] = {0};
            size_t llen = (size_t)(pos - cond);
            if (llen >= sizeof(lhs)) llen = sizeof(lhs) - 1;
            memcpy(lhs, cond, llen);
            lhs[llen] = '\0';
            snprintf(rhs, sizeof(rhs), "%s", pos + strlen(ops[oi]));
            trim_inplace(lhs);
            trim_inplace(rhs);

            uint8_t v1 = 0;
            if (!get_or_add_var(sym, lhs, &v1)) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid variable '%.32s'", line_no, lhs);
                return false;
            }
            vm_cmp_op_t cop = neg ? cmp_neg[oi] : cmp_codes[oi];
            int32_t imm = 0;
            if (parse_strict_int32(rhs, &imm)) {
                *out_ins = (vm_op_t){OP_CMP_IMM_JFALSE, (uint8_t)(((uint8_t)cop << 5) | (v1 & 0x1F)), 0, imm};
                return true;
            }
            uint8_t v2 = 0;
            if (get_or_add_var(sym, rhs, &v2)) {
                *out_ins = (vm_op_t){OP_CMP_REG_JFALSE, (uint8_t)(((uint8_t)cop << 5) | (v1 & 0x1F)), 0, (int32_t)v2};
                return true;
            }
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid comparison RHS '%s'", line_no, rhs);
            return false;
        }
    }

    if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid condition '%s'", line_no, cond);
    return false;
}

static bool parse_assignment_stmt(const char *stmt, vm_symtab_t *sym, vm_op_t *out_ops, uint8_t *out_count,
                                  int line_no, char *err_buf, size_t err_sz) {
    *out_count = 0;
    char buf[128];
    snprintf(buf, sizeof(buf), "%s", stmt);

    // 1. Compound assignment: +=, -=, *=, /=, %=
    const char *cops[] = {"+=", "-=", "*=", "/=", "%="};
    const vm_math_op_t mcodes[] = {MATH_ADD, MATH_SUB, MATH_MUL, MATH_DIV, MATH_MOD};
    for (int i = 0; i < 5; i++) {
        char *pos = strstr(buf, cops[i]);
        if (pos) {
            *pos = '\0';
            char *lhs = buf;
            char *rhs = pos + 2;
            trim_inplace(lhs);
            trim_inplace(rhs);
            uint8_t dst = 0;
            if (!get_or_add_var(sym, lhs, &dst)) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid variable '%.32s'", line_no, lhs);
                return false;
            }
            int32_t imm = 0;
            if (parse_strict_int32(rhs, &imm)) {
                out_ops[(*out_count)++] = (vm_op_t){OP_MATH_IMM, dst, (uint16_t)mcodes[i], imm};
                return true;
            }
            uint8_t src = 0;
            if (get_or_add_var(sym, rhs, &src)) {
                out_ops[(*out_count)++] = (vm_op_t){OP_MATH_REG, dst, (uint16_t)(((uint16_t)mcodes[i] << 8) | src), 0};
                return true;
            }
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid RHS '%s'", line_no, rhs);
            return false;
        }
    }

    // 2. Simple assignment: dst = expr
    char *eq = strchr(buf, '=');
    if (!eq || eq[1] == '=') return false;
    *eq = '\0';
    char *lhs = buf;
    char *rhs = eq + 1;
    trim_inplace(lhs);
    trim_inplace(rhs);

    uint8_t dst = 0;
    if (!get_or_add_var(sym, lhs, &dst)) {
        if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid variable '%.32s'", line_no, lhs);
        return false;
    }

    // Check binary expression on RHS: op1 (+|-|*|/|%) op2
    char *op_pos = NULL;
    vm_math_op_t mop = MATH_ADD;
    for (size_t i = 1; rhs[i] != '\0'; i++) {
        char c = rhs[i];
        if (c == '+' || c == '-' || c == '*' || c == '/' || c == '%') {
            op_pos = &rhs[i];
            if (c == '+') mop = MATH_ADD;
            else if (c == '-') mop = MATH_SUB;
            else if (c == '*') mop = MATH_MUL;
            else if (c == '/') mop = MATH_DIV;
            else mop = MATH_MOD;
            break;
        }
    }

    if (!op_pos) {
        int32_t imm = 0;
        if (parse_strict_int32(rhs, &imm)) {
            out_ops[(*out_count)++] = (vm_op_t){OP_SET_IMM, dst, 0, imm};
            return true;
        }
        uint8_t src = 0;
        if (get_or_add_var(sym, rhs, &src)) {
            out_ops[(*out_count)++] = (vm_op_t){OP_MOV, dst, src, 0};
            return true;
        }
        if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid value '%s'", line_no, rhs);
        return false;
    }

    *op_pos = '\0';
    char *a_str = rhs;
    char *b_str = op_pos + 1;
    trim_inplace(a_str);
    trim_inplace(b_str);

    int32_t a_imm = 0, b_imm = 0;
    bool a_is_imm = parse_strict_int32(a_str, &a_imm);
    bool b_is_imm = parse_strict_int32(b_str, &b_imm);

    if (a_is_imm) {
        out_ops[(*out_count)++] = (vm_op_t){OP_SET_IMM, dst, 0, a_imm};
    } else {
        uint8_t a_var = 0;
        if (!get_or_add_var(sym, a_str, &a_var)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid variable '%s'", line_no, a_str);
            return false;
        }
        if (a_var != dst) {
            out_ops[(*out_count)++] = (vm_op_t){OP_MOV, dst, a_var, 0};
        }
    }

    if (b_is_imm) {
        out_ops[(*out_count)++] = (vm_op_t){OP_MATH_IMM, dst, (uint16_t)mop, b_imm};
    } else {
        uint8_t b_var = 0;
        if (!get_or_add_var(sym, b_str, &b_var)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid variable '%s'", line_no, b_str);
            return false;
        }
        out_ops[(*out_count)++] = (vm_op_t){OP_MATH_REG, dst, (uint16_t)(((uint16_t)mop << 8) | b_var), 0};
    }
    return true;
}

static bool parse_print_stmt(const char *s, vm_symtab_t *sym, vm_op_t *out_op, int line_no, char *err_buf, size_t err_sz) {
    if (strncasecmp(s, "print", 5) != 0 || (s[5] != '\0' && !isspace((unsigned char)s[5]))) {
        return false;
    }

    char inner[128];
    snprintf(inner, sizeof(inner), "%s", s + 5);
    trim_inplace(inner);

    if (inner[0] == '\0') {
        uint8_t sidx = 0;
        if (!add_print_string(sym, "", &sidx)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Print string pool full", line_no);
            return false;
        }
        *out_op = (vm_op_t){OP_PRINT_STR, sidx, 0, 0};
        return true;
    }

    if (inner[0] == '"' || inner[0] == '\'') {
        char q = inner[0];
        char *endq = strchr(inner + 1, q);
        if (!endq) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unterminated string in print", line_no);
            return false;
        }
        *endq = '\0';
        uint8_t sidx = 0;
        if (!add_print_string(sym, inner + 1, &sidx)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Print string pool full", line_no);
            return false;
        }
        char *rest = endq + 1;
        if (*rest != '\0' && !isspace((unsigned char)*rest)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Space required after string in print", line_no);
            return false;
        }
        trim_inplace(rest);
        if (rest[0] == '\0') {
            *out_op = (vm_op_t){OP_PRINT_STR, sidx, 0, 0};
            return true;
        }
        uint8_t vidx = 0;
        if (!get_or_add_var(sym, rest, &vidx)) {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid variable '%.32s' in print", line_no, rest);
            return false;
        }
        *out_op = (vm_op_t){OP_PRINT_STR_VAR, sidx, vidx, 0};
        return true;
    }

    uint8_t vidx = 0;
    if (!get_or_add_var(sym, inner, &vidx)) {
        if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid variable '%.32s' in print", line_no, inner);
        return false;
    }
    *out_op = (vm_op_t){OP_PRINT_VAR, vidx, 0, 0};
    return true;
}

static bool compile_keyscript(const char *src, key_script_rule_t *rule, vm_symtab_t *sym, char *err_buf, size_t err_sz) {
    memset(&rule->on_init, 0, sizeof(vm_init_prog_t));
    memset(&rule->on_press, 0, sizeof(vm_prog_t));
    memset(&rule->on_release, 0, sizeof(vm_prog_t));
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

        // ตัดคอมเมนต์ (ไม่ตัด # หรือ // ที่อยู่ในเครื่องหมายคำพูด "..." / '...')
        bool in_sq = false, in_dq = false;
        for (size_t i = 0; line[i] != '\0'; i++) {
            if (line[i] == '\'' && !in_dq) in_sq = !in_sq;
            else if (line[i] == '"' && !in_sq) in_dq = !in_dq;
            else if (!in_sq && !in_dq) {
                if (line[i] == '#' || (line[i] == '/' && line[i + 1] == '/')) {
                    line[i] = '\0';
                    break;
                }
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
                if (!close_vm_blocks(cur_prog, stack, &sp, 0, false, line_no, err_buf, err_sz)) return false;
            }
            s[--slen] = '\0';
            while (slen > 0 && isspace((unsigned char)s[slen - 1])) {
                s[--slen] = '\0';
            }
            if (strcasecmp(s, "on_press") == 0 || strcasecmp(s, "press") == 0) {
                cur_prog = &rule->on_press;
            } else if (strcasecmp(s, "on_release") == 0 || strcasecmp(s, "release") == 0) {
                cur_prog = &rule->on_release;
            } else {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown event '%.32s:' (use on_press: or on_release:)", line_no, s);
                return false;
            }
            sp = 0;
            continue;
        }

        // Top-level variable initialization (e.g., i = 0) before on_press/on_release
        if (!cur_prog) {
            if (indent == 0 && strchr(s, '=') != NULL) {
                vm_op_t aops[2];
                uint8_t acnt = 0;
                if (!parse_assignment_stmt(s, sym, aops, &acnt, line_no, err_buf, err_sz)) {
                    return false;
                }
                if (rule->on_init.len + acnt > MAX_INIT_OPS) {
                    if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many top-level init statements", line_no);
                    return false;
                }
                for (uint8_t k = 0; k < acnt; k++) {
                    rule->on_init.ops[rule->on_init.len++] = aops[k];
                }
                continue;
            }
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Statement outside on_press/on_release (only variable init allowed)", line_no);
            return false;
        }

        if (strcasecmp(s, "else:") == 0 || strcasecmp(s, "else") == 0) {
            while (sp > 0 && stack[sp - 1].indent > indent) {
                sp--;
                if (!close_single_frame(cur_prog, &stack[sp], line_no, err_buf, err_sz)) return false;
            }
            if (sp == 0 || stack[sp - 1].indent != indent || stack[sp - 1].is_else || stack[sp - 1].is_while || cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: 'else:' without matching 'if'", line_no);
                return false;
            }
            if (!close_vm_blocks(cur_prog, stack, &sp, indent, true, line_no, err_buf, err_sz)) return false;
            continue;
        }

        if (strncasecmp(s, "elif ", 5) == 0 && s[slen - 1] == ':') {
            while (sp > 0 && stack[sp - 1].indent > indent) {
                sp--;
                if (!close_single_frame(cur_prog, &stack[sp], line_no, err_buf, err_sz)) return false;
            }
            if (sp == 0 || stack[sp - 1].indent != indent || stack[sp - 1].is_else || stack[sp - 1].is_while || sp >= 12 || cur_prog->len + 2 > MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: 'elif' without matching 'if'", line_no);
                return false;
            }
            if (!close_vm_blocks(cur_prog, stack, &sp, indent, true, line_no, err_buf, err_sz)) return false;
            s[slen - 1] = '\0';
            vm_op_t cond_ins;
            bool always_true = false;
            if (!parse_condition_op(s + 5, sym, &cond_ins, &always_true, line_no, err_buf, err_sz)) {
                return false;
            }
            block_frame_t frame = {0};
            frame.indent = indent;
            if (!always_true) {
                frame.patch_idx = cur_prog->len;
                frame.has_cond_patch = true;
                cur_prog->ops[cur_prog->len++] = cond_ins;
            }
            stack[sp++] = frame;
            continue;
        }

        if (!close_vm_blocks(cur_prog, stack, &sp, indent, false, line_no, err_buf, err_sz)) return false;

        if (strncasecmp(s, "if ", 3) == 0 && s[slen - 1] == ':') {
            if (sp >= 12 || cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Script nesting/length limit exceeded", line_no);
                return false;
            }
            s[slen - 1] = '\0';
            vm_op_t cond_ins;
            bool always_true = false;
            if (!parse_condition_op(s + 3, sym, &cond_ins, &always_true, line_no, err_buf, err_sz)) {
                return false;
            }
            block_frame_t frame = {0};
            frame.indent = indent;
            if (!always_true) {
                frame.patch_idx = cur_prog->len;
                frame.has_cond_patch = true;
                cur_prog->ops[cur_prog->len++] = cond_ins;
            }
            stack[sp++] = frame;
            continue;
        }

        if (strncasecmp(s, "while ", 6) == 0 && s[slen - 1] == ':') {
            if (sp >= 12 || cur_prog->len + 2 > MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Script nesting/length limit exceeded", line_no);
                return false;
            }
            s[slen - 1] = '\0';
            uint8_t loop_start = cur_prog->len;
            vm_op_t cond_ins;
            bool always_true = false;
            if (!parse_condition_op(s + 6, sym, &cond_ins, &always_true, line_no, err_buf, err_sz)) {
                return false;
            }
            block_frame_t frame = {0};
            frame.indent = indent;
            frame.is_while = true;
            frame.loop_start = loop_start;
            if (!always_true) {
                frame.patch_idx = cur_prog->len;
                frame.has_cond_patch = true;
                cur_prog->ops[cur_prog->len++] = cond_ins;
            }
            stack[sp++] = frame;
            cur_prog->has_async = true;
            continue;
        }

        if (strcasecmp(s, "break") == 0) {
            int w_idx = -1;
            for (int k = sp - 1; k >= 0; k--) {
                if (stack[k].is_while) { w_idx = k; break; }
            }
            if (w_idx < 0) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: 'break' outside while loop", line_no);
                return false;
            }
            if (cur_prog->len >= MAX_VM_OPS || stack[w_idx].break_count >= MAX_BREAKS_PER_LOOP) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions/breaks", line_no);
                return false;
            }
            stack[w_idx].break_patches[stack[w_idx].break_count++] = cur_prog->len;
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_JMP, 0, 0, 0};
            continue;
        }

        if (strcasecmp(s, "continue") == 0) {
            int w_idx = -1;
            for (int k = sp - 1; k >= 0; k--) {
                if (stack[k].is_while) { w_idx = k; break; }
            }
            if (w_idx < 0) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: 'continue' outside while loop", line_no);
                return false;
            }
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_JMP, 0, stack[w_idx].loop_start, 0};
            continue;
        }

        if (strncasecmp(s, "print", 5) == 0 && (s[5] == '\0' || isspace((unsigned char)s[5]))) {
            vm_op_t pop;
            if (!parse_print_stmt(s, sym, &pop, line_no, err_buf, err_sz)) {
                return false;
            }
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            cur_prog->ops[cur_prog->len++] = pop;
            continue;
        }

        if (strchr(s, '=') != NULL) {
            vm_op_t aops[2];
            uint8_t acnt = 0;
            if (!parse_assignment_stmt(s, sym, aops, &acnt, line_no, err_buf, err_sz)) {
                return false;
            }
            if (cur_prog->len + acnt > MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            for (uint8_t k = 0; k < acnt; k++) {
                cur_prog->ops[cur_prog->len++] = aops[k];
            }
            continue;
        }

        char cmd[24] = {0};
        char arg1[32] = {0};
        char arg2[32] = {0};
        char extra[8] = {0};
        int n = sscanf(s, "%23s %31s %31s %7s", cmd, arg1, arg2, extra);

        if (n == 2 && strcasecmp(cmd, "press") == 0) {
            uint8_t kcode = 0;
            if (!resolve_key_name(arg1, &kcode)) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, arg1);
                return false;
            }
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            if (kcode == VKEY_WHEEL_UP || kcode == VKEY_WHEEL_DOWN) {
                int8_t w = (kcode == VKEY_WHEEL_UP) ? 1 : -1;
                cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_MOUSE_WHEEL, (uint8_t)w, 0, 0};
            } else {
                cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_PRESS, kcode, 0, 0};
            }
        } else if (n == 2 && strcasecmp(cmd, "release") == 0) {
            uint8_t kcode = 0;
            if (!resolve_key_name(arg1, &kcode)) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown key '%s'", line_no, arg1);
                return false;
            }
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            if (kcode == VKEY_WHEEL_UP || kcode == VKEY_WHEEL_DOWN) {
                cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_NOP, 0, 0, 0};
            } else {
                cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_RELEASE, kcode, 0, 0};
            }
        } else if (n == 2 && (strcasecmp(cmd, "delay") == 0 || strcasecmp(cmd, "wait") == 0 || strcasecmp(cmd, "sleep") == 0)) {
            int ms = 0;
            if (!parse_strict_int(arg1, 0, 10000, &ms)) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Delay must be 0..10000 ms", line_no);
                return false;
            }
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_DELAY, 0, (uint16_t)ms, 0};
            cur_prog->has_async = true;
        } else if (n == 3 && strcasecmp(cmd, "mouse_move") == 0) {
            int dx = 0, dy = 0;
            if (!parse_strict_int(arg1, -127, 127, &dx) || !parse_strict_int(arg2, -127, 127, &dy)) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: mouse_move dx dy must be in -127..127", line_no);
                return false;
            }
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            cur_prog->ops[cur_prog->len++] = (vm_op_t){
                OP_MOUSE_MOVE,
                (uint8_t)(int8_t)dx,
                (uint16_t)(uint8_t)(int8_t)dy,
                0
            };
        } else if (n == 2 && strcasecmp(cmd, "mouse_wheel") == 0) {
            int w = 0;
            if (!parse_strict_int(arg1, -127, 127, &w)) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: mouse_wheel delta must be in -127..127", line_no);
                return false;
            }
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_MOUSE_WHEEL, (uint8_t)(int8_t)w, 0, 0};
        } else if (n == 2 && strcasecmp(cmd, "mouse_dpi") == 0) {
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            int pct = 0;
            if (parse_strict_int(arg1, 10, 500, &pct)) {
                cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_MOUSE_DPI, 0, (uint16_t)pct, 0};
            } else {
                int32_t dummy_i32 = 0;
                if (parse_strict_int32(arg1, &dummy_i32)) {
                    if (err_buf) snprintf(err_buf, err_sz, "Line %d: mouse_dpi must be in 10..500 (%%)", line_no);
                    return false;
                }
                uint8_t vidx = 0;
                if (!get_or_add_var(sym, arg1, &vidx)) {
                    if (err_buf) snprintf(err_buf, err_sz, "Line %d: Invalid mouse_dpi value or variable '%s'", line_no, arg1);
                    return false;
                }
                cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_MOUSE_DPI, 1, (uint16_t)vidx, 0};
            }
        } else if (n == 1 && (strcasecmp(cmd, "dpi_next") == 0 || strcasecmp(cmd, "dpi_prev") == 0)) {
            if (cur_prog->len >= MAX_VM_OPS) {
                if (err_buf) snprintf(err_buf, err_sz, "Line %d: Too many instructions", line_no);
                return false;
            }
            int8_t dir = (strcasecmp(cmd, "dpi_next") == 0) ? 1 : -1;
            cur_prog->ops[cur_prog->len++] = (vm_op_t){OP_DPI_STEP, (uint8_t)dir, 0, 0};
        } else {
            if (err_buf) snprintf(err_buf, err_sz, "Line %d: Unknown command '%s'", line_no, s);
            return false;
        }
    }

    if (cur_prog) {
        if (!close_vm_blocks(cur_prog, stack, &sp, 0, false, line_no, err_buf, err_sz)) return false;
    }
    return true;
}

// =========================================================================
// 2. ตัวแปรสถานะ BLE GATT HID (Pure BLE 2.4 GHz — No Wi-Fi)
// =========================================================================
static esp_hidd_dev_t *s_ble_hid_dev = NULL;
static volatile bool s_ble_connected = false;
static volatile bool s_ble_congested = false;
static bool s_ll_link_active = false;
static esp_bd_addr_t s_peer_bd_addr = {0};

// คาบเวลา BLE Connection Interval จริงจาก Link Layer (7.50ms = 7500us, 11.25ms = 11250us)
static volatile uint16_t s_conn_interval_units = 6;
static volatile uint32_t s_conn_interval_us    = 7500;
static uint32_t s_active_timer_period_us       = 0;
static uint8_t s_conn_param_retry              = 0;

// Zero-Loss Mouse Accumulator & Hybrid Periodic Hardware Pacer
static int32_t s_acc_dx = 0;
static int32_t s_acc_dy = 0;
static int32_t s_acc_wheel = 0;
static uint8_t s_last_sent_mouse_btns = 0;
static bool s_force_mouse_sync = false;
static TaskHandle_t s_ble_mouse_tx_task_handle = NULL;

#define DPI_MIN_PCT       10
#define DPI_MAX_PCT       500
#define DPI_MAX_STAGES    5
#define DPI_CFG_MAGIC     0x44504931UL

typedef struct {
    uint32_t magic;
    uint16_t scale_x_pct;
    uint16_t scale_y_pct;
    uint16_t base_dpi;
    uint8_t stage_count;
    uint8_t active_stage;
    uint16_t stages[DPI_MAX_STAGES];
} mouse_dpi_cfg_t;

static mouse_dpi_cfg_t s_dpi_cfg = {
    .magic = DPI_CFG_MAGIC,
    .scale_x_pct = 100,
    .scale_y_pct = 100,
    .base_dpi = 1600,
    .stage_count = 5,
    .active_stage = 2,
    .stages = {50, 75, 100, 150, 200}
};
static int32_t s_dpi_rem_x = 0;
static int32_t s_dpi_rem_y = 0;

static inline uint16_t clamp_dpi_pct(int32_t v) {
    if (v < DPI_MIN_PCT) return DPI_MIN_PCT;
    if (v > DPI_MAX_PCT) return DPI_MAX_PCT;
    return (uint16_t)v;
}

static inline int16_t clamp_int16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32767) return -32767;
    return (int16_t)v;
}

static void set_runtime_dpi_pct(int32_t pct_x, int32_t pct_y) {
    uint16_t cx = clamp_dpi_pct(pct_x);
    uint16_t cy = clamp_dpi_pct(pct_y);
    portENTER_CRITICAL(&s_state_mux);
    s_dpi_cfg.scale_x_pct = cx;
    s_dpi_cfg.scale_y_pct = cy;
    s_dpi_rem_x = 0;
    s_dpi_rem_y = 0;
    if (cx == cy) {
        for (uint8_t i = 0; i < s_dpi_cfg.stage_count; i++) {
            if (s_dpi_cfg.stages[i] == cx) { s_dpi_cfg.active_stage = i; break; }
        }
    }
    portEXIT_CRITICAL(&s_state_mux);
}

static uint16_t step_runtime_dpi_stage(int8_t dir, uint8_t *out_stage, uint16_t *out_eff_dpi) {
    uint16_t pct = 100, base = 1600;
    uint8_t stg = 0;
    portENTER_CRITICAL(&s_state_mux);
    uint8_t cnt = (s_dpi_cfg.stage_count >= 1 && s_dpi_cfg.stage_count <= DPI_MAX_STAGES) ? s_dpi_cfg.stage_count : 1;
    int next_idx = (int)s_dpi_cfg.active_stage + (int)dir;
    while (next_idx < 0) next_idx += cnt;
    next_idx %= cnt;
    s_dpi_cfg.active_stage = (uint8_t)next_idx;
    pct = clamp_dpi_pct(s_dpi_cfg.stages[next_idx]);
    s_dpi_cfg.scale_x_pct = pct;
    s_dpi_cfg.scale_y_pct = pct;
    s_dpi_rem_x = 0;
    s_dpi_rem_y = 0;
    stg = (uint8_t)next_idx;
    base = s_dpi_cfg.base_dpi;
    portEXIT_CRITICAL(&s_state_mux);
    if (out_stage) *out_stage = stg;
    if (out_eff_dpi) *out_eff_dpi = (uint16_t)(((uint32_t)base * pct + 50U) / 100U);
    return pct;
}

static esp_timer_handle_t s_tx_pace_timer = NULL;
static esp_timer_handle_t s_tx_retry_timer = NULL;
static volatile bool s_tx_timer_running = false;
static volatile bool s_tx_slot_ready = true;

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

// Direct GATTS Handles — ข้ามบั๊ก esp_hidd_dev_input_set ที่แอบส่ง Indication (need_confirm=true) จนค้าง 30s!
static volatile esp_gatt_if_t s_hid_gatts_if = ESP_GATT_IF_NONE;
static volatile uint16_t s_hid_conn_id = 0;
static volatile uint16_t s_kbd_val_handle = 0;
static volatile uint16_t s_kbd_cccd_handle = 0;
static volatile uint16_t s_mouse_val_handle = 0;
static volatile uint16_t s_mouse_cccd_handle = 0;
static volatile bool s_kbd_notify_en = true;
static volatile bool s_mouse_notify_en = true;

static void send_keyboard_report(uint8_t modifiers, const uint8_t *keys) {
    if (!s_ble_connected || !s_ll_link_active) return;
    uint8_t report[8] = {0};
    report[0] = modifiers;
    report[1] = 0x00;
    memcpy(&report[2], keys, 6);
    if (s_hid_gatts_if != ESP_GATT_IF_NONE && s_kbd_val_handle != 0) {
        if (!s_kbd_notify_en) return;
        esp_ble_gatts_send_indicate(s_hid_gatts_if, s_hid_conn_id, s_kbd_val_handle,
                                    sizeof(report), report, false);
        return;
    }
    if (s_ble_hid_dev) {
        esp_hidd_dev_input_set(s_ble_hid_dev, 0, REPORT_ID_KEYBOARD, report, sizeof(report));
    }
}

static esp_err_t send_mouse_report_ble(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel) {
    if (!s_ble_connected || !s_ll_link_active) return ESP_ERR_INVALID_STATE;
    uint8_t report[4] = {
        (uint8_t)(buttons & 0x1F),
        (uint8_t)dx,
        (uint8_t)dy,
        (uint8_t)wheel
    };
    if (s_hid_gatts_if != ESP_GATT_IF_NONE && s_mouse_val_handle != 0) {
        if (!s_mouse_notify_en) return ESP_OK; // Windows พักการรับชั่วคราว -> ข้ามทันทีไม่ยิง Indication!
        return esp_ble_gatts_send_indicate(s_hid_gatts_if, s_hid_conn_id, s_mouse_val_handle,
                                           sizeof(report), report, false);
    }
    if (!s_ble_hid_dev) return ESP_ERR_INVALID_STATE;
    return esp_hidd_dev_input_set(s_ble_hid_dev, 0, REPORT_ID_MOUSE, report, sizeof(report));
}

// สังเคราะห์ Keyboard HID Report 8 ไบต์จาก s_virt_bitmap แล้วส่งออก BLE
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

static void tx_pace_timer_cb(void *arg) {
    (void)arg;
    s_tx_slot_ready = true;
    if (s_ble_mouse_tx_task_handle) {
        xTaskNotifyGive(s_ble_mouse_tx_task_handle);
    }
}

static void stop_pace_timer(void) {
    if (s_tx_pace_timer && s_tx_timer_running) {
        esp_timer_stop(s_tx_pace_timer);
        s_tx_timer_running = false;
        s_active_timer_period_us = 0;
    }
    if (s_tx_retry_timer) esp_timer_stop(s_tx_retry_timer);
    s_tx_slot_ready = true;
}

static void start_or_sync_periodic_pace_timer(uint32_t period_us) {
    if (!s_tx_timer_running || s_active_timer_period_us != period_us) {
        esp_timer_stop(s_tx_pace_timer);
        esp_timer_start_periodic(s_tx_pace_timer, period_us);
        s_tx_timer_running = true;
        s_active_timer_period_us = period_us;
    }
}

static void reset_periodic_pace_phase(uint32_t period_us) {
    esp_timer_stop(s_tx_pace_timer);
    esp_timer_start_periodic(s_tx_pace_timer, period_us);
    s_tx_timer_running = true;
    s_active_timer_period_us = period_us;
}

// สะสมระยะเมาส์ (Zero-Loss Accumulator) และปลุก ble_mouse_tx_task เฉพาะเมื่อถึง Slot ส่งหรือปุ่มคลิกเปลี่ยน
static void sync_virtual_mouse_ble(int16_t dx, int16_t dy, int8_t wheel, bool force_send) {
    bool wake_tx = false;
    portENTER_CRITICAL(&s_state_mux);
    s_acc_dx += (int32_t)dx;
    s_acc_dy += (int32_t)dy;
    s_acc_wheel += (int32_t)wheel;
    if (force_send) {
        s_force_mouse_sync = true;
    }
    uint8_t buttons = (uint8_t)(s_virt_bitmap[VKEY_MOUSE_LEFT >> 3] & 0x1F);
    bool btn_immediate = (buttons != s_last_sent_mouse_btns) || s_force_mouse_sync;
    bool has_move = (s_acc_dx != 0 || s_acc_dy != 0 || s_acc_wheel != 0);
    if (btn_immediate || (has_move && s_tx_slot_ready)) {
        wake_tx = true;
    }
    portEXIT_CRITICAL(&s_state_mux);

    if (wake_tx && s_ble_mouse_tx_task_handle) {
        xTaskNotifyGive(s_ble_mouse_tx_task_handle);
    }
}

// Task ส่งรายงานเมาส์ออกทาง BLE บน Core 0 (Priority 22): ซิงค์คาบเวลาตรงกับ BLE Interval จริง + Fast Retry 1.5ms
static void ble_mouse_tx_task(void *arg) {
    (void)arg;
    while (true) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));

        portENTER_CRITICAL(&s_state_mux);
        uint8_t peek_btns = (uint8_t)(s_virt_bitmap[VKEY_MOUSE_LEFT >> 3] & 0x1F);
        bool btn_immediate_now = (peek_btns != s_last_sent_mouse_btns) || s_force_mouse_sync;
        portEXIT_CRITICAL(&s_state_mux);

        if (!s_tx_slot_ready && !btn_immediate_now) {
            continue;
        }
        if (s_ble_congested && !btn_immediate_now) {
            s_tx_slot_ready = false;
            start_or_sync_periodic_pace_timer(s_conn_interval_us);
            continue;
        }

        int32_t dx_raw = 0, dy_raw = 0, wheel_raw = 0;
        uint8_t btns = 0, prev_btns = 0;
        bool btn_changed = false, force = false;

        portENTER_CRITICAL(&s_state_mux);
        dx_raw = s_acc_dx;
        dy_raw = s_acc_dy;
        wheel_raw = s_acc_wheel;
        btns = (uint8_t)(s_virt_bitmap[VKEY_MOUSE_LEFT >> 3] & 0x1F);
        prev_btns = s_last_sent_mouse_btns;
        btn_changed = (btns != prev_btns);
        force = s_force_mouse_sync;

        if (!s_ble_connected) {
            s_acc_dx = 0;
            s_acc_dy = 0;
            s_acc_wheel = 0;
            s_last_sent_mouse_btns = btns;
            s_force_mouse_sync = false;
            portEXIT_CRITICAL(&s_state_mux);
            stop_pace_timer();
            continue;
        }

        int8_t send_dx = clamp_int8(dx_raw);
        int8_t send_dy = clamp_int8(dy_raw);
        int8_t send_wheel = clamp_int8(wheel_raw);

        if (send_dx == 0 && send_dy == 0 && send_wheel == 0 && !btn_changed && !force) {
            portEXIT_CRITICAL(&s_state_mux);
            stop_pace_timer();
            continue;
        }

        s_acc_dx -= send_dx;
        s_acc_dy -= send_dy;
        s_acc_wheel -= send_wheel;
        s_last_sent_mouse_btns = btns;
        s_force_mouse_sync = false;
        portEXIT_CRITICAL(&s_state_mux);

        s_tx_slot_ready = false;
        uint32_t cur_period_us = s_conn_interval_us;

        if (!s_tx_timer_running || btn_changed || force) {
            reset_periodic_pace_phase(cur_period_us);
        } else {
            start_or_sync_periodic_pace_timer(cur_period_us);
        }

        esp_err_t err = send_mouse_report_ble(btns, send_dx, send_dy, send_wheel);
        if (err != ESP_OK && s_ble_connected) {
            portENTER_CRITICAL(&s_state_mux);
            s_acc_dx += send_dx;
            s_acc_dy += send_dy;
            s_acc_wheel += send_wheel;
            s_last_sent_mouse_btns = prev_btns;
            if (force) {
                s_force_mouse_sync = true;
            }
            portEXIT_CRITICAL(&s_state_mux);
            esp_timer_stop(s_tx_retry_timer);
            esp_timer_start_once(s_tx_retry_timer, 1500);
        }
    }
}

static void reset_keyboard_states(void) {
    portENTER_CRITICAL(&s_state_mux);
    // ล้างเฉพาะช่วง Keyboard (Bytes 0..29) ไม่รบกวนปุ่มเมาส์ใน Byte 30
    memset(s_phys_bitmap, 0, 30);
    memset(s_virt_bitmap, 0, 30);
    portEXIT_CRITICAL(&s_state_mux);
    sync_virtual_keyboard_ble(true);
}

static void reset_mouse_states(void) {
    portENTER_CRITICAL(&s_state_mux);
    s_phys_bitmap[VKEY_MOUSE_LEFT >> 3] = 0;
    s_virt_bitmap[VKEY_MOUSE_LEFT >> 3] = 0;
    s_acc_dx = 0;
    s_acc_dy = 0;
    s_acc_wheel = 0;
    s_dpi_rem_x = 0;
    s_dpi_rem_y = 0;
    portEXIT_CRITICAL(&s_state_mux);
    sync_virtual_mouse_ble(0, 0, 0, true);
}

#define MAX_VM_SLOTS 8

typedef struct {
    bool stop_all;
    uint8_t trigger_key;
    vm_prog_t prog;
} vm_job_t;

typedef struct {
    bool active;
    uint8_t trigger_key;
    uint8_t pc;
    TickType_t wake_tick;
    vm_prog_t prog;
} vm_slot_t;

static QueueHandle_t s_vm_queue = NULL;
static vm_slot_t s_vm_slots[MAX_VM_SLOTS];

static inline int32_t vm_apply_math(int32_t a, int32_t b, uint8_t mop) {
    switch (mop) {
    case MATH_ADD: return a + b;
    case MATH_SUB: return a - b;
    case MATH_MUL: return a * b;
    case MATH_DIV: return (b != 0) ? (a / b) : 0;
    case MATH_MOD: return (b != 0) ? (a % b) : 0;
    default: return a;
    }
}

static inline bool vm_eval_cmp(int32_t a, int32_t b, uint8_t cop) {
    switch (cop) {
    case CMP_EQ: return a == b;
    case CMP_NE: return a != b;
    case CMP_LT: return a < b;
    case CMP_LE: return a <= b;
    case CMP_GT: return a > b;
    case CMP_GE: return a >= b;
    default: return false;
    }
}

// รันคำสั่ง 1 ขั้นตอนของ KeyScript VM v2 (คืนค่า ms ที่ต้องรอถ้าเจอ OP_DELAY, -1 ถ้าจบโปรแกรม, 0 ถ้าไปต่อทันที)
static int32_t vm_exec_one_op(const vm_op_t *ops, uint8_t len, uint8_t *pc_ptr, uint8_t trigger_key) {
    if (*pc_ptr >= len) return -1;
    vm_op_t ins = ops[*pc_ptr];
    switch (ins.opcode) {
    case OP_NOP:
        (*pc_ptr)++;
        return 0;
    case OP_PRESS: {
        bool changed = false;
        portENTER_CRITICAL(&s_state_mux);
        if (!bitmap_get(s_virt_bitmap, ins.arg8)) {
            bitmap_set(s_virt_bitmap, ins.arg8, true);
            changed = true;
        }
        portEXIT_CRITICAL(&s_state_mux);
        if (changed) {
            if (ins.arg8 >= VKEY_MOUSE_LEFT && ins.arg8 <= VKEY_MOUSE_FORWARD) {
                sync_virtual_mouse_ble(0, 0, 0, true);
            } else {
                sync_virtual_keyboard_ble(true);
            }
        }
        (*pc_ptr)++;
        return 0;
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
            if (ins.arg8 >= VKEY_MOUSE_LEFT && ins.arg8 <= VKEY_MOUSE_FORWARD) {
                sync_virtual_mouse_ble(0, 0, 0, true);
            } else {
                sync_virtual_keyboard_ble(true);
            }
        }
        (*pc_ptr)++;
        return 0;
    }
    case OP_DELAY:
        (*pc_ptr)++;
        return (int32_t)ins.arg16;
    case OP_JZ_PHYS: {
        bool down;
        portENTER_CRITICAL(&s_state_mux);
        down = bitmap_get(s_phys_bitmap, ins.arg8);
        portEXIT_CRITICAL(&s_state_mux);
        *pc_ptr = down ? (uint8_t)(*pc_ptr + 1) : (uint8_t)ins.arg16;
        return 0;
    }
    case OP_JNZ_PHYS: {
        bool down;
        portENTER_CRITICAL(&s_state_mux);
        down = bitmap_get(s_phys_bitmap, ins.arg8);
        portEXIT_CRITICAL(&s_state_mux);
        *pc_ptr = down ? (uint8_t)ins.arg16 : (uint8_t)(*pc_ptr + 1);
        return 0;
    }
    case OP_JZ_VIRT: {
        bool down;
        portENTER_CRITICAL(&s_state_mux);
        down = bitmap_get(s_virt_bitmap, ins.arg8);
        portEXIT_CRITICAL(&s_state_mux);
        *pc_ptr = down ? (uint8_t)(*pc_ptr + 1) : (uint8_t)ins.arg16;
        return 0;
    }
    case OP_JNZ_VIRT: {
        bool down;
        portENTER_CRITICAL(&s_state_mux);
        down = bitmap_get(s_virt_bitmap, ins.arg8);
        portEXIT_CRITICAL(&s_state_mux);
        *pc_ptr = down ? (uint8_t)ins.arg16 : (uint8_t)(*pc_ptr + 1);
        return 0;
    }
    case OP_JMP:
        *pc_ptr = (uint8_t)ins.arg16;
        return 0;
    case OP_MOUSE_MOVE: {
        int8_t dx = (int8_t)ins.arg8;
        int8_t dy = (int8_t)(uint8_t)ins.arg16;
        sync_virtual_mouse_ble(dx, dy, 0, false);
        (*pc_ptr)++;
        return 0;
    }
    case OP_MOUSE_WHEEL: {
        int8_t w = (int8_t)ins.arg8;
        sync_virtual_mouse_ble(0, 0, w, false);
        (*pc_ptr)++;
        return 0;
    }
    case OP_SET_IMM:
        if (ins.arg8 < MAX_VM_VARS) {
            portENTER_CRITICAL(&s_state_mux);
            s_vm_vars[ins.arg8] = ins.imm32;
            portEXIT_CRITICAL(&s_state_mux);
        }
        (*pc_ptr)++;
        return 0;
    case OP_MOV:
        if (ins.arg8 < MAX_VM_VARS && ins.arg16 < MAX_VM_VARS) {
            portENTER_CRITICAL(&s_state_mux);
            s_vm_vars[ins.arg8] = s_vm_vars[ins.arg16];
            portEXIT_CRITICAL(&s_state_mux);
        }
        (*pc_ptr)++;
        return 0;
    case OP_MATH_IMM:
        if (ins.arg8 < MAX_VM_VARS) {
            portENTER_CRITICAL(&s_state_mux);
            s_vm_vars[ins.arg8] = vm_apply_math(s_vm_vars[ins.arg8], ins.imm32, (uint8_t)ins.arg16);
            portEXIT_CRITICAL(&s_state_mux);
        }
        (*pc_ptr)++;
        return 0;
    case OP_MATH_REG: {
        uint8_t mop = (uint8_t)(ins.arg16 >> 8);
        uint8_t src = (uint8_t)(ins.arg16 & 0xFF);
        if (ins.arg8 < MAX_VM_VARS && src < MAX_VM_VARS) {
            portENTER_CRITICAL(&s_state_mux);
            s_vm_vars[ins.arg8] = vm_apply_math(s_vm_vars[ins.arg8], s_vm_vars[src], mop);
            portEXIT_CRITICAL(&s_state_mux);
        }
        (*pc_ptr)++;
        return 0;
    }
    case OP_CMP_IMM_JFALSE: {
        uint8_t cop = (uint8_t)(ins.arg8 >> 5);
        uint8_t vidx = (uint8_t)(ins.arg8 & 0x1F);
        int32_t v = 0;
        portENTER_CRITICAL(&s_state_mux);
        v = s_vm_vars[vidx];
        portEXIT_CRITICAL(&s_state_mux);
        *pc_ptr = vm_eval_cmp(v, ins.imm32, cop) ? (uint8_t)(*pc_ptr + 1) : (uint8_t)ins.arg16;
        return 0;
    }
    case OP_CMP_REG_JFALSE: {
        uint8_t cop = (uint8_t)(ins.arg8 >> 5);
        uint8_t v1 = (uint8_t)(ins.arg8 & 0x1F);
        uint8_t v2 = (uint8_t)(ins.imm32 & 0x1F);
        int32_t a = 0, b = 0;
        portENTER_CRITICAL(&s_state_mux);
        a = s_vm_vars[v1];
        b = s_vm_vars[v2];
        portEXIT_CRITICAL(&s_state_mux);
        *pc_ptr = vm_eval_cmp(a, b, cop) ? (uint8_t)(*pc_ptr + 1) : (uint8_t)ins.arg16;
        return 0;
    }
    case OP_PRINT_VAR: {
        int32_t v = 0;
        if (ins.arg8 < MAX_VM_VARS) {
            portENTER_CRITICAL(&s_state_mux);
            v = s_vm_vars[ins.arg8];
            portEXIT_CRITICAL(&s_state_mux);
        }
        char buf[32];
        snprintf(buf, sizeof(buf), "%ld", (long)v);
        vm_log_push(trigger_key, buf);
        (*pc_ptr)++;
        return 0;
    }
    case OP_PRINT_STR: {
        if (ins.arg8 < s_symtab.print_count) {
            vm_log_push(trigger_key, s_symtab.print_pool[ins.arg8]);
        }
        (*pc_ptr)++;
        return 0;
    }
    case OP_PRINT_STR_VAR: {
        int32_t v = 0;
        if (ins.arg16 < MAX_VM_VARS) {
            portENTER_CRITICAL(&s_state_mux);
            v = s_vm_vars[ins.arg16];
            portEXIT_CRITICAL(&s_state_mux);
        }
        char buf[64];
        const char *prefix = (ins.arg8 < s_symtab.print_count) ? s_symtab.print_pool[ins.arg8] : "";
        snprintf(buf, sizeof(buf), "%s %ld", prefix, (long)v);
        vm_log_push(trigger_key, buf);
        (*pc_ptr)++;
        return 0;
    }
    case OP_MOUSE_DPI: {
        int32_t pct = (int32_t)ins.arg16;
        if (ins.arg8 == 1) {
            pct = 100;
            if (ins.arg16 < MAX_VM_VARS) {
                portENTER_CRITICAL(&s_state_mux);
                pct = s_vm_vars[ins.arg16];
                portEXIT_CRITICAL(&s_state_mux);
            }
        }
        set_runtime_dpi_pct(pct, pct);
        (*pc_ptr)++;
        return 0;
    }
    case OP_DPI_STEP: {
        uint8_t stg = 0;
        uint16_t eff_dpi = 0;
        uint16_t pct = step_runtime_dpi_stage((int8_t)ins.arg8, &stg, &eff_dpi);
        char msg[48];
        snprintf(msg, sizeof(msg), "DPI Stage %u: %u DPI (%u%%)", (unsigned)(stg + 1U), (unsigned)eff_dpi, (unsigned)pct);
        vm_log_push(trigger_key, msg);
        (*pc_ptr)++;
        return 0;
    }
    default:
        *pc_ptr = len;
        return -1;
    }
}

static void execute_vm_sync(uint8_t trigger_key, const vm_op_t *ops, uint8_t len) {
    uint8_t pc = 0;
    uint16_t guard = 0;
    while (pc < len && guard++ < 128) {
        if (vm_exec_one_op(ops, len, &pc, trigger_key) < 0) break;
    }
}

static void dispatch_vm_prog(uint8_t trigger_key, const vm_prog_t *prog) {
    if (!prog || prog->len == 0) {
        return;
    }
    if (!prog->has_async) {
        execute_vm_sync(trigger_key, prog->ops, prog->len);
    } else if (s_vm_queue) {
        vm_job_t job;
        job.stop_all = false;
        job.trigger_key = trigger_key;
        job.prog = *prog;
        if (xQueueSend(s_vm_queue, &job, 0) != pdTRUE) {
            ESP_LOGW(TAG, "VM queue full, dropping async macro");
        }
    }
}

static void stop_all_vm_slots(void) {
    if (!s_vm_queue) return;
    vm_job_t job = {0};
    job.stop_all = true;
    xQueueSend(s_vm_queue, &job, pdMS_TO_TICKS(50));
}

static void assign_vm_slot(const vm_job_t *job, TickType_t now) {
    if (job->stop_all) {
        memset(s_vm_slots, 0, sizeof(s_vm_slots));
        return;
    }
    int slot_idx = -1;
    for (int i = 0; i < MAX_VM_SLOTS; i++) {
        if (s_vm_slots[i].active && s_vm_slots[i].trigger_key == job->trigger_key) {
            slot_idx = i;
            break;
        }
    }
    if (slot_idx < 0) {
        for (int i = 0; i < MAX_VM_SLOTS; i++) {
            if (!s_vm_slots[i].active) {
                slot_idx = i;
                break;
            }
        }
    }
    if (slot_idx < 0) slot_idx = 0;
    s_vm_slots[slot_idx].active = true;
    s_vm_slots[slot_idx].trigger_key = job->trigger_key;
    s_vm_slots[slot_idx].pc = 0;
    s_vm_slots[slot_idx].wake_tick = now;
    s_vm_slots[slot_idx].prog = job->prog;
}

static void script_worker_task(void *arg) {
    (void)arg;
    vm_job_t job;
    memset(s_vm_slots, 0, sizeof(s_vm_slots));

    while (true) {
        TickType_t now = xTaskGetTickCount();
        TickType_t wait_ticks = portMAX_DELAY;
        bool any_active = false;

        for (int i = 0; i < MAX_VM_SLOTS; i++) {
            if (!s_vm_slots[i].active) continue;
            any_active = true;
            if ((int32_t)(now - s_vm_slots[i].wake_tick) >= 0) {
                wait_ticks = 0;
                break;
            } else {
                TickType_t rem = s_vm_slots[i].wake_tick - now;
                if (rem < wait_ticks) wait_ticks = rem;
            }
        }

        if (xQueueReceive(s_vm_queue, &job, any_active ? wait_ticks : portMAX_DELAY) == pdTRUE) {
            now = xTaskGetTickCount();
            assign_vm_slot(&job, now);
            while (xQueueReceive(s_vm_queue, &job, 0) == pdTRUE) {
                assign_vm_slot(&job, now);
            }
        }

        now = xTaskGetTickCount();
        for (int i = 0; i < MAX_VM_SLOTS; i++) {
            vm_slot_t *sl = &s_vm_slots[i];
            if (!sl->active) continue;
            if ((int32_t)(now - sl->wake_tick) < 0) continue;

            uint8_t ops_budget = 64;
            while (sl->active && ops_budget-- > 0) {
                int32_t res = vm_exec_one_op(sl->prog.ops, sl->prog.len, &sl->pc, sl->trigger_key);
                if (res < 0 || sl->pc >= sl->prog.len) {
                    sl->active = false;
                    break;
                }
                if (res > 0) {
                    TickType_t dt = pdMS_TO_TICKS((uint32_t)res);
                    if (dt == 0) dt = 1;
                    sl->wake_tick = xTaskGetTickCount() + dt;
                    break;
                }
                if (ops_budget == 0) {
                    // Auto-Yield 1 tick กัน Infinite Loop ทำบอร์ดค้าง
                    sl->wake_tick = xTaskGetTickCount() + 1;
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
// 3. ระบบวิเคราะห์การกดปุ่ม Keyboard & Mouse แบบ Bitmap Diff + KeyScript Engine
// =========================================================================
static void process_keyboard_input(uint8_t modifiers, const uint8_t *keys) {
    uint8_t new_kb_phys[30] = {0};
    new_kb_phys[0xE0 >> 3] = modifiers;
    for (int i = 0; i < 6; i++) {
        if (keys[i] >= 0x04 && keys[i] <= 0xE7) {
            bitmap_set(new_kb_phys, keys[i], true);
        }
    }

    uint8_t prev_kb_phys[30];
    portENTER_CRITICAL(&s_state_mux);
    memcpy(prev_kb_phys, s_phys_bitmap, 30);
    // อัปเดตเฉพาะ Bytes 0..29 ของคีย์บอร์ด เพื่อไม่ให้เขียนทับสถานะปุ่มเมาส์ใน Byte 30
    memcpy(s_phys_bitmap, new_kb_phys, 30);
    portEXIT_CRITICAL(&s_state_mux);

    bool unscripted_changed = false;

    // 3.1 ประมวลผลขอบขาขึ้น (Release Events) ก่อนเสมอ
    for (int code = 0x04; code <= 0xE7; code++) {
        if (code > 0x65 && code < 0xE0) continue;
        bool was_down = bitmap_get(prev_kb_phys, (uint8_t)code);
        bool now_down = bitmap_get(new_kb_phys, (uint8_t)code);
        if (was_down && !now_down) {
            int r_idx = find_script_rule_index((uint8_t)code);
            if (r_idx >= 0) {
                dispatch_vm_prog((uint8_t)code, &s_script_rules[r_idx].on_release);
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
        bool was_down = bitmap_get(prev_kb_phys, (uint8_t)code);
        bool now_down = bitmap_get(new_kb_phys, (uint8_t)code);
        if (!was_down && now_down) {
            int r_idx = find_script_rule_index((uint8_t)code);
            if (r_idx >= 0) {
                dispatch_vm_prog((uint8_t)code, &s_script_rules[r_idx].on_press);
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

// Primary ADV = 31 ไบต์เป๊ะ (Flags 3B + Appearance 4B + Interval 6B + UUID128 18B) ไม่โดนตัดแหว่ง!
static esp_ble_adv_data_t s_ble_adv_data = {
    .set_scan_rsp = false,
    .include_name = false,
    .include_txpower = false,
    .min_interval = 0x0006, // ขอ 7.50 ms
    .max_interval = 0x0006, // เพดาน 7.50 ms
    .appearance = 0x03C0,   // HID Generic
    .service_uuid_len = sizeof(s_hidd_service_uuid128),
    .p_service_uuid = s_hidd_service_uuid128,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

// Scan Response = 22 ไบต์ (ส่งชื่ออุปกรณ์เต็มๆ + TX Power ให้ Windows เห็นครบถ้วน)
static esp_ble_adv_data_t s_ble_scan_rsp_data = {
    .set_scan_rsp = true,
    .include_name = true,
    .include_txpower = true,
    .appearance = 0x03C0,
};

static uint8_t s_adv_config_done = 0;
#define ADV_CONFIG_FLAG      (1 << 0)
#define SCAN_RSP_CONFIG_FLAG (1 << 1)

static esp_ble_adv_params_t s_ble_adv_params = {
    .adv_int_min = 0x20,
    .adv_int_max = 0x30,
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static esp_timer_handle_t s_conn_param_timer = NULL;
static esp_timer_handle_t s_auth_ready_timer = NULL;
static esp_timer_handle_t s_adv_restart_timer = NULL;
static volatile uint16_t s_conn_timeout_units = 400;
static volatile bool s_adv_is_running = false;
static uint8_t s_rapid_disc_streak = 0;
static int64_t s_last_connect_us = 0;

static void start_ble_advertising_safe(void) {
    if (s_ll_link_active || s_adv_is_running || s_adv_config_done != 0) return;
    s_adv_is_running = true;
    esp_ble_gap_start_advertising(&s_ble_adv_params);
}

static void adv_restart_timer_cb(void *arg) {
    (void)arg;
    start_ble_advertising_safe();
}

static void auth_ready_timer_cb(void *arg) {
    (void)arg;
    if (s_ll_link_active && !s_ble_connected) {
        s_ble_connected = true;
        ESP_LOGI(TAG, ">>> BLE Link Ready (fallback after connect) <<<");
    }
}

static void conn_param_timer_cb(void *arg) {
    (void)arg;
    if (!s_ble_connected || !s_ll_link_active) return;
    if (s_conn_interval_units <= 6 && s_conn_timeout_units >= 300) return;
    esp_ble_conn_update_params_t conn_params = {0};
    memcpy(conn_params.bda, s_peer_bd_addr, sizeof(esp_bd_addr_t));
    conn_params.min_int = 0x06; // 7.50 ms
    conn_params.max_int = (s_conn_param_retry < 2) ? 0x06 : 0x09;
    conn_params.latency = 0;
    conn_params.timeout = 400;  // 4.0s Supervision Timeout กันหลุด rsn 0x08
    s_conn_param_retry++;

    ESP_LOGI(TAG, "Requesting Fast BLE Params (try #%u: min=%.2fms, max=%.2fms, timeout=4.0s)...",
             s_conn_param_retry, conn_params.min_int * 1.25f, conn_params.max_int * 1.25f);
    esp_ble_gap_update_conn_params(&conn_params);
    if (s_conn_param_retry < 3) esp_timer_start_once(s_conn_param_timer, 2000000);
}

static uint16_t s_pending_rpt_val_hdl = 0;
static uint16_t s_pending_rpt_cccd_hdl = 0;

static void apply_ble_security_params(void) {
    // บังคับตั้งค่าหลัง esp_hidd_dev_init() เพื่อไม่ให้ esp_hid แอบเขียนทับ init_key จนขาด PENC!
    esp_ble_auth_req_t auth_req = ESP_LE_AUTH_REQ_SC_BOND;
    esp_ble_io_cap_t iocap = ESP_IO_CAP_NONE;
    uint8_t oob_support = ESP_BLE_OOB_DISABLE;
    uint8_t key_size = 16;
    uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    uint8_t rsp_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_OOB_SUPPORT, &oob_support, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(uint8_t));
}

static void custom_gatts_event_handler(esp_gatts_cb_event_t event,
                                       esp_gatt_if_t gatts_if,
                                       esp_ble_gatts_cb_param_t *param) {
    if (event == ESP_GATTS_CREAT_ATTR_TAB_EVT && param && param->add_attr_tab.status == ESP_GATT_OK) {
        if (param->add_attr_tab.svc_uuid.len == ESP_UUID_LEN_16 &&
            param->add_attr_tab.svc_uuid.uuid.uuid16 == ESP_GATT_UUID_HID_SVC) {
            s_hid_gatts_if = gatts_if;
            uint16_t n = param->add_attr_tab.num_handle;
            const uint16_t *hdls = param->add_attr_tab.handles;
            for (uint16_t i = 2; i < n; i++) {
                uint16_t len = 0;
                const uint8_t *val = NULL;
                if (esp_ble_gatts_get_attr_value(hdls[i], &len, &val) == ESP_OK && len == 2 && val && val[1] == 0x01) {
                    if (val[0] == REPORT_ID_KEYBOARD && s_kbd_val_handle == 0) {
                        s_kbd_val_handle = hdls[i - 2];
                        s_kbd_cccd_handle = hdls[i - 1];
                    } else if (val[0] == REPORT_ID_MOUSE && s_mouse_val_handle == 0) {
                        s_mouse_val_handle = hdls[i - 2];
                        s_mouse_cccd_handle = hdls[i - 1];
                    }
                }
            }
            ESP_LOGI(TAG, "Direct GATTS HID Handles Ready (if=%d): KBD=%u(cccd=%u), MOUSE=%u(cccd=%u)",
                     gatts_if, s_kbd_val_handle, s_kbd_cccd_handle, s_mouse_val_handle, s_mouse_cccd_handle);
        }
    } else if (event == ESP_GATTS_ADD_CHAR_EVT && param && param->add_char.status == ESP_GATT_OK) {
        if (param->add_char.char_uuid.len == ESP_UUID_LEN_16 &&
            param->add_char.char_uuid.uuid.uuid16 == ESP_GATT_UUID_HID_REPORT) {
            s_hid_gatts_if = gatts_if;
            s_pending_rpt_val_hdl = param->add_char.attr_handle;
            s_pending_rpt_cccd_hdl = 0;
        }
    } else if (event == ESP_GATTS_ADD_CHAR_DESCR_EVT && param && param->add_char_descr.status == ESP_GATT_OK) {
        if (s_pending_rpt_val_hdl != 0 && param->add_char_descr.descr_uuid.len == ESP_UUID_LEN_16) {
            uint16_t duuid = param->add_char_descr.descr_uuid.uuid.uuid16;
            if (duuid == ESP_GATT_UUID_CHAR_CLIENT_CONFIG) {
                s_pending_rpt_cccd_hdl = param->add_char_descr.attr_handle;
            } else if (duuid == ESP_GATT_UUID_RPT_REF_DESCR) {
                uint16_t len = 0;
                const uint8_t *val = NULL;
                if (esp_ble_gatts_get_attr_value(param->add_char_descr.attr_handle, &len, &val) == ESP_OK &&
                    len == 2 && val && val[1] == 0x01) {
                    if (val[0] == REPORT_ID_KEYBOARD) {
                        s_kbd_val_handle = s_pending_rpt_val_hdl;
                        s_kbd_cccd_handle = s_pending_rpt_cccd_hdl;
                    } else if (val[0] == REPORT_ID_MOUSE) {
                        s_mouse_val_handle = s_pending_rpt_val_hdl;
                        s_mouse_cccd_handle = s_pending_rpt_cccd_hdl;
                    }
                }
                s_pending_rpt_val_hdl = 0;
            }
        }
    } else if (event == ESP_GATTS_WRITE_EVT && param && param->write.len >= 1) {
        if (s_mouse_cccd_handle != 0 && param->write.handle == s_mouse_cccd_handle) {
            s_mouse_notify_en = (param->write.value[0] & 0x01U) != 0;
            ESP_LOGI(TAG, "Mouse CCCD Updated: notify=%d", s_mouse_notify_en);
        } else if (s_kbd_cccd_handle != 0 && param->write.handle == s_kbd_cccd_handle) {
            s_kbd_notify_en = (param->write.value[0] & 0x01U) != 0;
            ESP_LOGI(TAG, "Keyboard CCCD Updated: notify=%d", s_kbd_notify_en);
        }
    }

    if (event == ESP_GATTS_CONNECT_EVT && param) {
        if (gatts_if == s_hid_gatts_if || s_hid_gatts_if == ESP_GATT_IF_NONE) {
            s_hid_conn_id = param->connect.conn_id;
        }
        if (!s_ll_link_active) {
            s_ll_link_active = true;
            s_kbd_notify_en = true;
            s_mouse_notify_en = true;
            s_adv_is_running = false;
            s_last_connect_us = esp_timer_get_time();
            if (s_adv_restart_timer) esp_timer_stop(s_adv_restart_timer);
            memcpy(s_peer_bd_addr, param->connect.remote_bda, sizeof(esp_bd_addr_t));
            s_ble_congested = false;
            s_conn_param_retry = 0;
            s_conn_timeout_units = param->connect.conn_params.timeout;
            if (param->connect.conn_params.interval >= 6) {
                s_conn_interval_units = param->connect.conn_params.interval;
                s_conn_interval_us = (uint32_t)s_conn_interval_units * 1250U;
                ESP_LOGI(TAG, "Initial BLE Interval: %.2f ms (%.1f Hz, timeout=%.2f s)",
                         s_conn_interval_units * 1.25f, 1000000.0f / (float)s_conn_interval_us,
                         s_conn_timeout_units * 0.01f);
            }
            if (s_auth_ready_timer) {
                esp_timer_stop(s_auth_ready_timer);
                esp_timer_start_once(s_auth_ready_timer, 600000);
            }
        }
    } else if (event == ESP_GATTS_CONGEST_EVT && param) {
        s_ble_congested = param->congest.congested;
        if (!s_ble_congested && s_ble_mouse_tx_task_handle) {
            xTaskNotifyGive(s_ble_mouse_tx_task_handle);
        }
    } else if (event == ESP_GATTS_DISCONNECT_EVT && param) {
        if (s_ll_link_active) {
            s_ll_link_active = false;
            s_ble_connected = false;
            s_ble_congested = false;
            if (s_conn_param_timer) esp_timer_stop(s_conn_param_timer);
            if (s_auth_ready_timer) esp_timer_stop(s_auth_ready_timer);
            stop_pace_timer();
            portENTER_CRITICAL(&s_state_mux);
            s_acc_dx = 0; s_acc_dy = 0; s_acc_wheel = 0;
            s_dpi_rem_x = 0; s_dpi_rem_y = 0;
            portEXIT_CRITICAL(&s_state_mux);
            int64_t up_ms = (esp_timer_get_time() - s_last_connect_us) / 1000LL;
            s_rapid_disc_streak = (up_ms < 800) ? (uint8_t)((s_rapid_disc_streak < 10) ? s_rapid_disc_streak + 1 : 10) : 0;
            uint64_t backoff_us = (s_rapid_disc_streak >= 3) ? 1200000ULL : 60000ULL;
            ESP_LOGW(TAG, "BLE Disconnected (reason=0x%02x, up=%lldms) -> Restarting ADV in %llums%s",
                     param->disconnect.reason, (long long)up_ms, (unsigned long long)(backoff_us / 1000ULL),
                     (s_rapid_disc_streak >= 3) ? " [Key mismatch? Remove Device on Windows & Re-pair]" : "");
            if (s_adv_restart_timer) {
                esp_timer_stop(s_adv_restart_timer);
                esp_timer_start_once(s_adv_restart_timer, backoff_us);
            } else {
                start_ble_advertising_safe();
            }
        }
    }

    esp_hidd_gatts_event_handler(event, gatts_if, param);
}

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        s_adv_config_done &= (uint8_t)(~ADV_CONFIG_FLAG);
        if (s_adv_config_done == 0) start_ble_advertising_safe();
        break;
    case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT:
        s_adv_config_done &= (uint8_t)(~SCAN_RSP_CONFIG_FLAG);
        if (s_adv_config_done == 0) start_ble_advertising_safe();
        break;
    case ESP_GAP_BLE_SEC_REQ_EVT:
        esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
        break;
    case ESP_GAP_BLE_AUTH_CMPL_EVT:
        if (s_auth_ready_timer) esp_timer_stop(s_auth_ready_timer);
        if (param->ble_security.auth_cmpl.success) {
            memcpy(s_peer_bd_addr, param->ble_security.auth_cmpl.bd_addr, sizeof(esp_bd_addr_t));
            s_ble_connected = true;
            s_rapid_disc_streak = 0;
            ESP_LOGI(TAG, ">>> BLE Encrypted & Bonded Ready! (key_present=%d, auth_mode=0x%x) <<<",
                     param->ble_security.auth_cmpl.key_present,
                     param->ble_security.auth_cmpl.auth_mode);
            if (s_conn_param_timer && (s_conn_interval_units > 6 || s_conn_timeout_units < 300)) {
                esp_timer_stop(s_conn_param_timer);
                esp_timer_start_once(s_conn_param_timer, 1200000);
            }
        } else {
            s_ble_connected = false;
            ESP_LOGW(TAG, "BLE Auth Failed (reason=0x%x) - กรุณากด Remove Device บน Windows แล้วจับคู่ใหม่",
                     param->ble_security.auth_cmpl.fail_reason);
        }
        break;
    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
        if (param->update_conn_params.status == ESP_BT_STATUS_SUCCESS &&
            param->update_conn_params.conn_int >= 6) {
            s_conn_interval_units = param->update_conn_params.conn_int;
            s_conn_interval_us = (uint32_t)s_conn_interval_units * 1250U;
            s_conn_timeout_units = param->update_conn_params.timeout;
        }
        ESP_LOGI(TAG, ">>> BLE Connection Interval ปัจจุบัน: %.2f ms (%.1f Hz, timeout=%.2f s, status=%d) <<<",
                 s_conn_interval_units * 1.25f,
                 1000000.0f / (float)s_conn_interval_us,
                 s_conn_timeout_units * 0.01f,
                 param->update_conn_params.status);
        if (s_conn_interval_units <= 6 && s_conn_timeout_units >= 300 && s_conn_param_timer) {
            esp_timer_stop(s_conn_param_timer);
        }
        break;
    default:
        break;
    }
}

static void ble_hidd_event_callback(void *handler_args, esp_event_base_t base, int32_t id, void *event_data) {
    (void)handler_args;
    (void)base;
    (void)event_data;
    esp_hidd_event_t event = (esp_hidd_event_t)id;
    switch (event) {
    case ESP_HIDD_START_EVENT:
        apply_ble_security_params();
        ESP_LOGI(TAG, "BLE HID Started (SC_BOND + PENC/LENC locked), Advertising as '%s'...", s_ble_hid_config.device_name);
        s_adv_is_running = false;
        s_adv_config_done = ADV_CONFIG_FLAG | SCAN_RSP_CONFIG_FLAG;
        esp_ble_gap_config_adv_data(&s_ble_adv_data);
        esp_ble_gap_config_adv_data(&s_ble_scan_rsp_data);
        break;
    case ESP_HIDD_CONNECT_EVENT:
        ESP_LOGI(TAG, ">>> GATT HID Connected (waiting ~3ms for LTK encryption)... <<<");
        break;
    case ESP_HIDD_DISCONNECT_EVENT:
        break;
    default:
        break;
    }
}

static void init_ble_hid(void) {
    const esp_timer_create_args_t conn_timer_args = {
        .callback = &conn_param_timer_cb,
        .name = "ble_conn_param"
    };
    ESP_ERROR_CHECK(esp_timer_create(&conn_timer_args, &s_conn_param_timer));

    const esp_timer_create_args_t pace_timer_args = {
        .callback = &tx_pace_timer_cb,
        .name = "ble_tx_pace"
    };
    ESP_ERROR_CHECK(esp_timer_create(&pace_timer_args, &s_tx_pace_timer));

    const esp_timer_create_args_t retry_timer_args = {
        .callback = &tx_pace_timer_cb,
        .name = "ble_tx_retry"
    };
    ESP_ERROR_CHECK(esp_timer_create(&retry_timer_args, &s_tx_retry_timer));

    const esp_timer_create_args_t auth_timer_args = {
        .callback = &auth_ready_timer_cb,
        .name = "ble_auth_rdy"
    };
    ESP_ERROR_CHECK(esp_timer_create(&auth_timer_args, &s_auth_ready_timer));

    const esp_timer_create_args_t adv_timer_args = {
        .callback = &adv_restart_timer_cb,
        .name = "ble_adv_rst"
    };
    ESP_ERROR_CHECK(esp_timer_create(&adv_timer_args, &s_adv_restart_timer));

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    // ดันกำลังส่ง BLE สูงสุด (+9 dBm) ลดโอกาสแพ็กเก็ตตกหล่นและ Retransmit บนคลื่น 2.4GHz
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, ESP_PWR_LVL_P9);
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P9);
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_CONN_HDL0, ESP_PWR_LVL_P9);

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));
    ESP_ERROR_CHECK(esp_ble_gap_set_device_name(s_ble_hid_config.device_name));

    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(custom_gatts_event_handler));
    ESP_ERROR_CHECK(esp_hidd_dev_init(&s_ble_hid_config, ESP_HID_TRANSPORT_BLE, ble_hidd_event_callback, &s_ble_hid_dev));
    apply_ble_security_params();
}

// =========================================================================
// 5. การจัดการ NVS Flash และโปรโตคอลตั้งค่าผ่าน UART0
// =========================================================================
#define NVS_NAMESPACE     "remap_cfg"
#define NVS_KEY_JSON_OLD  "scripts_v1"
#define NVS_KEY_BLOB      "scripts_b1"
#define NVS_KEY_DPI_CFG   "dpi_cfg_v1"
#define MAX_NVS_PAYLOAD   12288

static esp_err_t save_dpi_cfg_to_nvs(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    mouse_dpi_cfg_t snap;
    portENTER_CRITICAL(&s_state_mux);
    snap = s_dpi_cfg;
    portEXIT_CRITICAL(&s_state_mux);
    snap.magic = DPI_CFG_MAGIC;
    err = nvs_set_blob(handle, NVS_KEY_DPI_CFG, &snap, sizeof(snap));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

static bool load_dpi_cfg_from_nvs(void) {
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) return false;
    mouse_dpi_cfg_t tmp = {0};
    size_t sz = sizeof(tmp);
    esp_err_t err = nvs_get_blob(handle, NVS_KEY_DPI_CFG, &tmp, &sz);
    nvs_close(handle);
    if (err != ESP_OK || sz != sizeof(tmp) || tmp.magic != DPI_CFG_MAGIC) return false;
    if (tmp.stage_count < 1 || tmp.stage_count > DPI_MAX_STAGES) tmp.stage_count = 5;
    if (tmp.active_stage >= tmp.stage_count) tmp.active_stage = 0;
    if (tmp.base_dpi < 100 || tmp.base_dpi > 32000) tmp.base_dpi = 1600;
    tmp.scale_x_pct = clamp_dpi_pct(tmp.scale_x_pct);
    tmp.scale_y_pct = clamp_dpi_pct(tmp.scale_y_pct);
    for (uint8_t i = 0; i < tmp.stage_count; i++) tmp.stages[i] = clamp_dpi_pct(tmp.stages[i]);
    portENTER_CRITICAL(&s_state_mux);
    s_dpi_cfg = tmp;
    s_dpi_rem_x = 0;
    s_dpi_rem_y = 0;
    portEXIT_CRITICAL(&s_state_mux);
    return true;
}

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

    // 2-Pass Compilation: ใช้ Heap เพียง ~3.2 KB แทน ~54 KB เพื่อป้องกัน OOM บน ESP32-S3
    key_script_rule_t *tmp_rule = (key_script_rule_t *)calloc(1, sizeof(key_script_rule_t));
    vm_symtab_t *staging_sym = (vm_symtab_t *)calloc(1, sizeof(vm_symtab_t));
    if (!tmp_rule || !staging_sym) {
        free(tmp_rule);
        free(staging_sym);
        cJSON_Delete(root);
        if (err_buf) snprintf(err_buf, err_sz, "Out of memory during compilation");
        return false;
    }

    // Pass 1: ตรวจสอบไวยากรณ์และขอบเขตข้อมูลทั้งหมดก่อนเขียนทับของเดิม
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
            free(tmp_rule);
            free(staging_sym);
            cJSON_Delete(root);
            return false;
        }

        if (strlen(j_scr->valuestring) >= MAX_SCRIPT_TEXT_LEN) {
            if (err_buf) snprintf(err_buf, err_sz, "[Key %s] Script exceeds %d bytes", get_key_display_name(kcode), MAX_SCRIPT_TEXT_LEN - 1);
            free(tmp_rule);
            free(staging_sym);
            cJSON_Delete(root);
            return false;
        }

        memset(tmp_rule, 0, sizeof(*tmp_rule));
        tmp_rule->trigger_key = kcode;
        char comp_err[128] = {0};
        if (!compile_keyscript(j_scr->valuestring, tmp_rule, staging_sym, comp_err, sizeof(comp_err))) {
            if (err_buf) snprintf(err_buf, err_sz, "[Key %s] %s", get_key_display_name(kcode), comp_err);
            free(tmp_rule);
            free(staging_sym);
            cJSON_Delete(root);
            return false;
        }
    }

    free(tmp_rule);
    free(staging_sym);

    // Pass 2: ผ่านการตรวจสอบทั้งหมดแล้ว -> หยุด VM ชั่วคราวแล้วคอมไพล์ลง s_script_rules โดยตรง
    stop_all_vm_slots();
    portENTER_CRITICAL(&s_state_mux);
    s_rules_count = 0;
    memset(s_virt_bitmap, 0, sizeof(s_virt_bitmap));
    portEXIT_CRITICAL(&s_state_mux);

    memset(s_script_rules, 0, sizeof(s_script_rules));
    memset(&s_symtab, 0, sizeof(s_symtab));
    memset(s_vm_vars, 0, sizeof(s_vm_vars));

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
        resolve_key_name(key_token, &kcode);

        int target_slot = -1;
        for (uint8_t ex = 0; ex < valid_count; ex++) {
            if (s_script_rules[ex].trigger_key == kcode) {
                target_slot = (int)ex;
                break;
            }
        }
        if (target_slot < 0) {
            target_slot = (int)valid_count++;
        }

        key_script_rule_t *rule = &s_script_rules[target_slot];
        memset(rule, 0, sizeof(*rule));
        rule->trigger_key = kcode;
        rule->active = true;
        snprintf(rule->script, sizeof(rule->script), "%s", j_scr->valuestring);
        compile_keyscript(rule->script, rule, &s_symtab, NULL, 0);
    }

    portENTER_CRITICAL(&s_state_mux);
    s_rules_count = valid_count;
    portEXIT_CRITICAL(&s_state_mux);

    // รันบล็อกประกาศค่าเริ่มต้นตัวแปรด้านบนสุด (เช่น i = 0) ของทุกสคริปต์ 1 ครั้ง
    for (uint8_t r = 0; r < s_rules_count; r++) {
        if (s_script_rules[r].on_init.len > 0) {
            execute_vm_sync(s_script_rules[r].trigger_key, s_script_rules[r].on_init.ops, s_script_rules[r].on_init.len);
        }
    }

    sync_virtual_keyboard_ble(true);
    sync_virtual_mouse_ble(0, 0, 0, true);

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

// =========================================================================
// 6. โปรโตคอล UART0 (16 KB RX Buffer) สำหรับตั้งค่าสคริปต์และ Push @PRINT:
// =========================================================================
#define UART_PROTO_PORT       UART_NUM_0
#define UART_PROTO_RX_BUF     16384
#define UART_PROTO_TX_BUF     4096
#define UART_PROTO_LINE_MAX   (MAX_NVS_PAYLOAD + 512)

static void uart_send_prefixed_json(const char *prefix, cJSON *obj) {
    char *json_str = cJSON_PrintUnformatted(obj);
    if (!json_str) return;
    if (s_uart_tx_mux) xSemaphoreTake(s_uart_tx_mux, portMAX_DELAY);
    uart_write_bytes(UART_PROTO_PORT, prefix, strlen(prefix));
    uart_write_bytes(UART_PROTO_PORT, json_str, strlen(json_str));
    uart_write_bytes(UART_PROTO_PORT, "\n", 1);
    if (s_uart_tx_mux) xSemaphoreGive(s_uart_tx_mux);
    free(json_str);
}

static void uart_send_error_rsp(const char *cmd_name, const char *err_msg) {
    cJSON *rsp = cJSON_CreateObject();
    cJSON_AddBoolToObject(rsp, "ok", false);
    cJSON_AddStringToObject(rsp, "cmd", cmd_name ? cmd_name : "unknown");
    cJSON_AddStringToObject(rsp, "err", err_msg ? err_msg : "error");
    uart_send_prefixed_json("@RSP:", rsp);
    cJSON_Delete(rsp);
}

static void uart_handle_cmd_get(void) {
    cJSON *rsp = cJSON_CreateObject();
    cJSON_AddBoolToObject(rsp, "ok", true);
    cJSON_AddStringToObject(rsp, "cmd", "get");
    cJSON *arr = cJSON_AddArrayToObject(rsp, "rules");
    for (int i = 0; i < s_rules_count; i++) {
        cJSON *item = cJSON_CreateObject();
        char trg_str[8];
        snprintf(trg_str, sizeof(trg_str), "%02X", s_script_rules[i].trigger_key);
        cJSON_AddStringToObject(item, "trigger", trg_str);
        cJSON_AddStringToObject(item, "key", get_key_display_name(s_script_rules[i].trigger_key));
        cJSON_AddStringToObject(item, "script", s_script_rules[i].script);
        cJSON_AddItemToArray(arr, item);
    }
    uart_send_prefixed_json("@RSP:", rsp);
    cJSON_Delete(rsp);
}

static void append_dpi_fields_to_json(cJSON *obj) {
    mouse_dpi_cfg_t snap;
    portENTER_CRITICAL(&s_state_mux);
    snap = s_dpi_cfg;
    portEXIT_CRITICAL(&s_state_mux);
    uint32_t eff_x = ((uint32_t)snap.base_dpi * snap.scale_x_pct + 50U) / 100U;
    uint32_t eff_y = ((uint32_t)snap.base_dpi * snap.scale_y_pct + 50U) / 100U;
    cJSON_AddNumberToObject(obj, "dpi_scale_pct", snap.scale_x_pct);
    cJSON_AddNumberToObject(obj, "dpi_scale_x_pct", snap.scale_x_pct);
    cJSON_AddNumberToObject(obj, "dpi_scale_y_pct", snap.scale_y_pct);
    cJSON_AddNumberToObject(obj, "base_dpi", snap.base_dpi);
    cJSON_AddNumberToObject(obj, "effective_dpi", (double)eff_x);
    cJSON_AddNumberToObject(obj, "effective_dpi_y", (double)eff_y);
    cJSON_AddNumberToObject(obj, "active_stage", snap.active_stage);
    cJSON *st_arr = cJSON_AddArrayToObject(obj, "stages");
    for (uint8_t i = 0; i < snap.stage_count && i < DPI_MAX_STAGES; i++) {
        cJSON_AddItemToArray(st_arr, cJSON_CreateNumber(snap.stages[i]));
    }
}

static void uart_handle_cmd_get_dpi(void) {
    cJSON *rsp = cJSON_CreateObject();
    cJSON_AddBoolToObject(rsp, "ok", true);
    cJSON_AddStringToObject(rsp, "cmd", "get_dpi");
    append_dpi_fields_to_json(rsp);
    uart_send_prefixed_json("@RSP:", rsp);
    cJSON_Delete(rsp);
}

static void uart_handle_cmd_set_dpi(const char *payload) {
    if (!payload || payload[0] == '\0') {
        uart_send_error_rsp("set_dpi", "Empty SET_DPI payload");
        return;
    }
    bool save_nvs = true;
    int simple_pct = 0;
    if (parse_strict_int(payload, DPI_MIN_PCT, DPI_MAX_PCT, &simple_pct)) {
        set_runtime_dpi_pct(simple_pct, simple_pct);
    } else {
        cJSON *root = cJSON_Parse(payload);
        if (!cJSON_IsObject(root)) {
            cJSON_Delete(root);
            uart_send_error_rsp("set_dpi", "SET_DPI expects integer 10..500 or JSON object");
            return;
        }
        mouse_dpi_cfg_t next_cfg;
        portENTER_CRITICAL(&s_state_mux);
        next_cfg = s_dpi_cfg;
        portEXIT_CRITICAL(&s_state_mux);

        cJSON *j_base = cJSON_GetObjectItem(root, "base_dpi");
        if (cJSON_IsNumber(j_base) && j_base->valueint >= 100 && j_base->valueint <= 32000) {
            next_cfg.base_dpi = (uint16_t)j_base->valueint;
        }
        cJSON *j_stages = cJSON_GetObjectItem(root, "stages");
        if (cJSON_IsArray(j_stages)) {
            int n = cJSON_GetArraySize(j_stages);
            if (n >= 1 && n <= DPI_MAX_STAGES) {
                next_cfg.stage_count = (uint8_t)n;
                for (int i = 0; i < n; i++) {
                    cJSON *it = cJSON_GetArrayItem(j_stages, i);
                    if (cJSON_IsNumber(it)) next_cfg.stages[i] = clamp_dpi_pct(it->valueint);
                }
            }
        }
        cJSON *j_act = cJSON_GetObjectItem(root, "active_stage");
        bool stage_selected = false;
        if (cJSON_IsNumber(j_act) && j_act->valueint >= 0 && j_act->valueint < next_cfg.stage_count) {
            next_cfg.active_stage = (uint8_t)j_act->valueint;
            stage_selected = true;
        }
        cJSON *j_scale = cJSON_GetObjectItem(root, "scale_pct");
        cJSON *j_sx = cJSON_GetObjectItem(root, "scale_x_pct");
        cJSON *j_sy = cJSON_GetObjectItem(root, "scale_y_pct");
        if (cJSON_IsNumber(j_scale)) {
            uint16_t sp = clamp_dpi_pct(j_scale->valueint);
            next_cfg.scale_x_pct = sp;
            next_cfg.scale_y_pct = sp;
        } else if (stage_selected) {
            uint16_t sp = clamp_dpi_pct(next_cfg.stages[next_cfg.active_stage]);
            next_cfg.scale_x_pct = sp;
            next_cfg.scale_y_pct = sp;
        }
        if (cJSON_IsNumber(j_sx)) next_cfg.scale_x_pct = clamp_dpi_pct(j_sx->valueint);
        if (cJSON_IsNumber(j_sy)) next_cfg.scale_y_pct = clamp_dpi_pct(j_sy->valueint);

        if (next_cfg.active_stage >= next_cfg.stage_count) next_cfg.active_stage = 0;
        if (next_cfg.scale_x_pct == next_cfg.scale_y_pct) {
            for (uint8_t i = 0; i < next_cfg.stage_count; i++) {
                if (next_cfg.stages[i] == next_cfg.scale_x_pct) { next_cfg.active_stage = i; break; }
            }
        }
        cJSON *j_save = cJSON_GetObjectItem(root, "save");
        if (cJSON_IsBool(j_save)) save_nvs = cJSON_IsTrue(j_save);
        cJSON_Delete(root);

        portENTER_CRITICAL(&s_state_mux);
        s_dpi_cfg = next_cfg;
        s_dpi_rem_x = 0;
        s_dpi_rem_y = 0;
        portEXIT_CRITICAL(&s_state_mux);
    }

    if (save_nvs) {
        esp_err_t err = save_dpi_cfg_to_nvs();
        if (err != ESP_OK) {
            char msg[96];
            snprintf(msg, sizeof(msg), "DPI NVS save failed: %s", esp_err_to_name(err));
            uart_send_error_rsp("set_dpi", msg);
            return;
        }
    }
    cJSON *rsp = cJSON_CreateObject();
    cJSON_AddBoolToObject(rsp, "ok", true);
    cJSON_AddStringToObject(rsp, "cmd", "set_dpi");
    cJSON_AddBoolToObject(rsp, "saved", save_nvs);
    append_dpi_fields_to_json(rsp);
    uart_send_prefixed_json("@RSP:", rsp);
    cJSON_Delete(rsp);
}

static void uart_handle_cmd_status(void) {
    cJSON *rsp = cJSON_CreateObject();
    cJSON_AddBoolToObject(rsp, "ok", true);
    cJSON_AddStringToObject(rsp, "cmd", "status");
    cJSON_AddBoolToObject(rsp, "ble_connected", s_ble_connected);
    cJSON_AddNumberToObject(rsp, "rules_count", s_rules_count);
    cJSON_AddNumberToObject(rsp, "max_rules", MAX_SCRIPT_RULES);
    cJSON_AddNumberToObject(rsp, "max_nvs_bytes", MAX_NVS_PAYLOAD);
    cJSON_AddNumberToObject(rsp, "free_heap", (double)esp_get_free_heap_size());
    append_dpi_fields_to_json(rsp);
    uart_send_prefixed_json("@RSP:", rsp);
    cJSON_Delete(rsp);
}

static void uart_handle_cmd_save(const char *json_payload) {
    if (!json_payload || json_payload[0] == '\0') {
        uart_send_error_rsp("save", "Empty JSON payload");
        return;
    }
    size_t in_len = strlen(json_payload);
    if (in_len > MAX_NVS_PAYLOAD) {
        uart_send_error_rsp("save", "Payload exceeds 12KB limit");
        return;
    }

    char err_msg[160] = {0};
    if (!apply_rules_from_json(json_payload, err_msg, sizeof(err_msg))) {
        uart_send_error_rsp("save", err_msg[0] ? err_msg : "Invalid script or JSON");
        return;
    }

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
        uart_send_error_rsp("save", "Failed to serialize JSON");
        return;
    }

    size_t clean_len = strlen(clean_json);
    if (clean_len > MAX_NVS_PAYLOAD) {
        free(clean_json);
        uart_send_error_rsp("save", "Serialized rules exceed 12KB NVS limit");
        return;
    }

    esp_err_t nvs_err = save_rules_json_to_nvs(clean_json);
    free(clean_json);
    if (nvs_err != ESP_OK) {
        char nvs_msg[96];
        snprintf(nvs_msg, sizeof(nvs_msg), "NVS save failed: %s", esp_err_to_name(nvs_err));
        uart_send_error_rsp("save", nvs_msg);
        return;
    }

    cJSON *rsp = cJSON_CreateObject();
    cJSON_AddBoolToObject(rsp, "ok", true);
    cJSON_AddStringToObject(rsp, "cmd", "save");
    cJSON_AddNumberToObject(rsp, "rules_count", s_rules_count);
    cJSON_AddNumberToObject(rsp, "bytes", (double)clean_len);
    uart_send_prefixed_json("@RSP:", rsp);
    cJSON_Delete(rsp);
}

static void uart_handle_line(char *line) {
    if (strncmp(line, "@CMD:", 5) != 0) return;
    char *cmd = line + 5;
    while (*cmd == ' ' || *cmd == '\t') cmd++;

    if (strcasecmp(cmd, "GET") == 0) {
        uart_handle_cmd_get();
    } else if (strcasecmp(cmd, "STATUS") == 0) {
        uart_handle_cmd_status();
    } else if (strcasecmp(cmd, "CLEAR_LOGS") == 0) {
        vm_log_clear();
        cJSON *rsp = cJSON_CreateObject();
        cJSON_AddBoolToObject(rsp, "ok", true);
        cJSON_AddStringToObject(rsp, "cmd", "clear_logs");
        uart_send_prefixed_json("@RSP:", rsp);
        cJSON_Delete(rsp);
    } else if (strcasecmp(cmd, "GET_DPI") == 0) {
        uart_handle_cmd_get_dpi();
    } else if (strncasecmp(cmd, "SET_DPI ", 8) == 0) {
        char *payload = cmd + 8;
        while (*payload == ' ' || *payload == '\t') payload++;
        uart_handle_cmd_set_dpi(payload);
    } else if (strncasecmp(cmd, "SAVE ", 5) == 0) {
        char *payload = cmd + 5;
        while (*payload == ' ' || *payload == '\t') payload++;
        uart_handle_cmd_save(payload);
    } else {
        uart_send_error_rsp("unknown", "Unknown @CMD verb (use GET, SAVE, STATUS, GET_DPI, SET_DPI, CLEAR_LOGS)");
    }
}

static void uart_print_task(void *arg) {
    (void)arg;
    vm_log_entry_t entry;
    while (true) {
        if (xQueueReceive(s_uart_print_queue, &entry, portMAX_DELAY) == pdTRUE) {
            cJSON *obj = cJSON_CreateObject();
            cJSON_AddNumberToObject(obj, "seq", (double)entry.seq);
            cJSON_AddNumberToObject(obj, "ts", (double)entry.ts_ms);
            cJSON_AddStringToObject(obj, "key", get_key_display_name(entry.key_code));
            cJSON_AddStringToObject(obj, "msg", entry.msg);
            uart_send_prefixed_json("@PRINT:", obj);
            cJSON_Delete(obj);
        }
    }
}

// Dual-Mode Binary Fast-Path (0xAA 0x55) + @CMD Text Engine (921600 bps)
#define BIN_MAGIC_0           0xAA
#define BIN_MAGIC_1           0x55
#define BIN_MAX_PAYLOAD       240

#define BIN_OP_MOUSE_MOVE     0x01 // [01][dx_lo][dx_hi][dy_lo][dy_hi] (5B)
#define BIN_OP_MOUSE_WHEEL    0x02 // [02][wheel_i8]                   (2B)
#define BIN_OP_MOUSE_MOV_WHL  0x03 // [03][dx_lo][dx_hi][dy_lo][dy_hi][wheel_i8] (6B)
#define BIN_OP_KEY_PRESS      0x04 // [04][vcode]                      (2B)
#define BIN_OP_KEY_RELEASE    0x05 // [05][vcode]                      (2B)
#define BIN_OP_SET_VAR        0x06 // [06][var_idx][b0][b1][b2][b3]    (6B)
#define BIN_OP_RELEASE_ALL    0x07 // [07]                             (1B)
#define BIN_OP_SET_DPI        0x08 // [08][pct_lo][pct_hi]             (3B)

static QueueHandle_t s_uart_evt_queue = NULL;
static QueueHandle_t s_uart_cmd_queue = NULL;

static void execute_binary_frame(const uint8_t *payload, uint8_t len) {
    int32_t sum_dx = 0, sum_dy = 0, sum_wheel = 0;
    bool kbd_changed = false;
    bool mouse_btn_changed = false;
    bool panic_reset = false;

    portENTER_CRITICAL(&s_state_mux);
    size_t i = 0;
    while (i < len) {
        uint8_t op = payload[i++];
        switch (op) {
        case BIN_OP_MOUSE_MOVE:
            if (i + 4 <= len) {
                int16_t dx = (int16_t)((uint16_t)payload[i] | ((uint16_t)payload[i + 1] << 8));
                int16_t dy = (int16_t)((uint16_t)payload[i + 2] | ((uint16_t)payload[i + 3] << 8));
                sum_dx += dx;
                sum_dy += dy;
                i += 4;
            } else { i = len; }
            break;
        case BIN_OP_MOUSE_WHEEL:
            if (i + 1 <= len) {
                sum_wheel += (int8_t)payload[i++];
            } else { i = len; }
            break;
        case BIN_OP_MOUSE_MOV_WHL:
            if (i + 5 <= len) {
                int16_t dx = (int16_t)((uint16_t)payload[i] | ((uint16_t)payload[i + 1] << 8));
                int16_t dy = (int16_t)((uint16_t)payload[i + 2] | ((uint16_t)payload[i + 3] << 8));
                int8_t w = (int8_t)payload[i + 4];
                sum_dx += dx;
                sum_dy += dy;
                sum_wheel += w;
                i += 5;
            } else { i = len; }
            break;
        case BIN_OP_KEY_PRESS:
            if (i + 1 <= len) {
                uint8_t kc = payload[i++];
                if (kc == VKEY_WHEEL_UP) {
                    sum_wheel += 1;
                } else if (kc == VKEY_WHEEL_DOWN) {
                    sum_wheel -= 1;
                } else if (!bitmap_get(s_virt_bitmap, kc)) {
                    bitmap_set(s_virt_bitmap, kc, true);
                    if (kc >= VKEY_MOUSE_LEFT && kc <= VKEY_MOUSE_FORWARD) mouse_btn_changed = true;
                    else kbd_changed = true;
                }
            } else { i = len; }
            break;
        case BIN_OP_KEY_RELEASE:
            if (i + 1 <= len) {
                uint8_t kc = payload[i++];
                if (kc != VKEY_WHEEL_UP && kc != VKEY_WHEEL_DOWN && bitmap_get(s_virt_bitmap, kc)) {
                    bitmap_set(s_virt_bitmap, kc, false);
                    if (kc >= VKEY_MOUSE_LEFT && kc <= VKEY_MOUSE_FORWARD) mouse_btn_changed = true;
                    else kbd_changed = true;
                }
            } else { i = len; }
            break;
        case BIN_OP_SET_VAR:
            if (i + 5 <= len) {
                uint8_t vidx = payload[i];
                uint32_t uval = (uint32_t)payload[i + 1] |
                                ((uint32_t)payload[i + 2] << 8) |
                                ((uint32_t)payload[i + 3] << 16) |
                                ((uint32_t)payload[i + 4] << 24);
                if (vidx < MAX_VM_VARS) {
                    s_vm_vars[vidx] = (int32_t)uval;
                }
                i += 5;
            } else { i = len; }
            break;
        case BIN_OP_RELEASE_ALL:
            memset(s_virt_bitmap, 0, sizeof(s_virt_bitmap));
            s_acc_dx = 0;
            s_acc_dy = 0;
            s_acc_wheel = 0;
            s_dpi_rem_x = 0;
            s_dpi_rem_y = 0;
            sum_dx = 0;
            sum_dy = 0;
            sum_wheel = 0;
            kbd_changed = true;
            mouse_btn_changed = true;
            panic_reset = true;
            break;
        case BIN_OP_SET_DPI:
            if (i + 2 <= len) {
                uint16_t raw_pct = (uint16_t)payload[i] | ((uint16_t)payload[i + 1] << 8);
                uint16_t cp = clamp_dpi_pct((int32_t)raw_pct);
                s_dpi_cfg.scale_x_pct = cp;
                s_dpi_cfg.scale_y_pct = cp;
                s_dpi_rem_x = 0;
                s_dpi_rem_y = 0;
                i += 2;
            } else { i = len; }
            break;
        default:
            i = len; // Unknown opcode -> abort remainder of frame safely
            break;
        }
    }

    bool wake_mouse_tx = false;
    if (sum_dx != 0 || sum_dy != 0 || sum_wheel != 0) {
        s_acc_dx += sum_dx;
        s_acc_dy += sum_dy;
        s_acc_wheel += sum_wheel;
        if (s_tx_slot_ready) {
            wake_mouse_tx = true;
        }
    }
    if (mouse_btn_changed || panic_reset) {
        s_force_mouse_sync = true;
        wake_mouse_tx = true;
    }
    portEXIT_CRITICAL(&s_state_mux);

    if (kbd_changed) {
        sync_virtual_keyboard_ble(panic_reset);
    }
    if (wake_mouse_tx && s_ble_mouse_tx_task_handle) {
        xTaskNotifyGive(s_ble_mouse_tx_task_handle);
    }
}

static void uart_cmd_worker_task(void *arg) {
    (void)arg;
    char *cmd_ptr = NULL;
    while (true) {
        if (xQueueReceive(s_uart_cmd_queue, &cmd_ptr, portMAX_DELAY) == pdTRUE && cmd_ptr) {
            uart_handle_line(cmd_ptr);
            free(cmd_ptr);
        }
    }
}

typedef enum {
    RX_MODE_TEXT = 0,
    RX_MODE_BIN_MAGIC1,
    RX_MODE_BIN_LEN,
    RX_MODE_BIN_PAYLOAD,
    RX_MODE_BIN_CHK
} uart_rx_state_t;

static void uart_rx_task(void *arg) {
    (void)arg;
    uart_event_t event;
    uint8_t *rx_chunk = (uint8_t *)malloc(1024);
    char *line_buf = (char *)malloc(UART_PROTO_LINE_MAX);
    uint8_t bin_buf[BIN_MAX_PAYLOAD];
    assert(rx_chunk != NULL && line_buf != NULL);

    uart_rx_state_t state = RX_MODE_TEXT;
    uint8_t bin_len = 0, bin_pos = 0, bin_xor = 0;
    size_t line_pos = 0;
    bool line_overflow = false;

    while (true) {
        if (xQueueReceive(s_uart_evt_queue, &event, portMAX_DELAY) != pdTRUE) continue;

        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
            uart_flush_input(UART_PROTO_PORT);
            xQueueReset(s_uart_evt_queue);
            state = RX_MODE_TEXT;
            line_pos = 0;
            line_overflow = false;
            continue;
        }
        if (event.type != UART_DATA) continue;

        size_t buffered = 0;
        uart_get_buffered_data_len(UART_PROTO_PORT, &buffered);
        while (buffered > 0) {
            size_t to_read = (buffered > 1024) ? 1024 : buffered;
            int n = uart_read_bytes(UART_PROTO_PORT, rx_chunk, to_read, 0);
            if (n <= 0) break;
            buffered -= (size_t)n;

            for (int i = 0; i < n; i++) {
                uint8_t b = rx_chunk[i];
                switch (state) {
                case RX_MODE_TEXT:
                    if (b == BIN_MAGIC_0 && line_pos == 0) {
                        state = RX_MODE_BIN_MAGIC1;
                    } else if (b == '\r') {
                        // ignore CR
                    } else if (b == '\n') {
                        if (!line_overflow && line_pos > 0) {
                            line_buf[line_pos] = '\0';
                            if (strncmp(line_buf, "@CMD:", 5) == 0) {
                                char *copy = strdup(line_buf);
                                if (copy && xQueueSend(s_uart_cmd_queue, &copy, 0) != pdTRUE) {
                                    free(copy);
                                    uart_send_error_rsp("busy", "UART command queue busy");
                                }
                            }
                        } else if (line_overflow) {
                            uart_send_error_rsp("parse", "UART command line too long");
                        }
                        line_pos = 0;
                        line_overflow = false;
                    } else if (!line_overflow) {
                        if (line_pos < UART_PROTO_LINE_MAX - 1) {
                            line_buf[line_pos++] = (char)b;
                        } else {
                            line_overflow = true;
                        }
                    }
                    break;

                case RX_MODE_BIN_MAGIC1:
                    if (b == BIN_MAGIC_1) {
                        state = RX_MODE_BIN_LEN;
                    } else if (b == BIN_MAGIC_0) {
                        state = RX_MODE_BIN_MAGIC1;
                    } else {
                        state = RX_MODE_TEXT;
                        if (b != '\r' && b != '\n') {
                            line_buf[0] = (char)b;
                            line_pos = 1;
                        }
                    }
                    break;

                case RX_MODE_BIN_LEN:
                    if (b >= 1 && b <= BIN_MAX_PAYLOAD) {
                        bin_len = b;
                        bin_pos = 0;
                        bin_xor = b;
                        state = RX_MODE_BIN_PAYLOAD;
                    } else {
                        state = RX_MODE_TEXT;
                    }
                    break;

                case RX_MODE_BIN_PAYLOAD:
                    bin_buf[bin_pos++] = b;
                    bin_xor ^= b;
                    if (bin_pos >= bin_len) {
                        state = RX_MODE_BIN_CHK;
                    }
                    break;

                case RX_MODE_BIN_CHK:
                    if (b == bin_xor) {
                        execute_binary_frame(bin_buf, bin_len);
                    }
                    state = RX_MODE_TEXT;
                    break;
                }
            }
            uart_get_buffered_data_len(UART_PROTO_PORT, &buffered);
        }
    }
}

static void init_uart_protocol(void) {
    s_uart_tx_mux = xSemaphoreCreateMutex();
    s_uart_print_queue = xQueueCreate(32, sizeof(vm_log_entry_t));
    s_uart_cmd_queue = xQueueCreate(4, sizeof(char *));
    assert(s_uart_tx_mux != NULL && s_uart_print_queue != NULL && s_uart_cmd_queue != NULL);

    if (uart_is_driver_installed(UART_PROTO_PORT)) {
        uart_driver_delete(UART_PROTO_PORT);
    }
    ESP_ERROR_CHECK(uart_driver_install(UART_PROTO_PORT, UART_PROTO_RX_BUF, UART_PROTO_TX_BUF, 32, &s_uart_evt_queue, 0));
    uart_set_baudrate(UART_PROTO_PORT, 921600);
    uart_set_rx_full_threshold(UART_PROTO_PORT, 64);
    uart_set_rx_timeout(UART_PROTO_PORT, 2);

    xTaskCreatePinnedToCore(uart_rx_task, "uart_rx_fast", 4096, NULL, 17, NULL, 0);
    xTaskCreatePinnedToCore(uart_cmd_worker_task, "uart_cmd", 6144, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(uart_print_task, "uart_print", 3072, NULL, 4, NULL, 0);
    ESP_LOGI(TAG, "UART0 921600 Ready: Binary Fast-Path (0xAA 0x55) + @CMD/@RSP/@PRINT");
}

// =========================================================================
// 7. ฟังก์ชันฝั่ง USB Host (แยกไปรันบน Core 1 ไม่ชนกับ Wi-Fi/BLE บน Core 0)
// =========================================================================
// สถานะ Auto-Detect รูปแบบแพ็กเก็ต USB Mouse (0 = รอตรวจจับ, 1 = ไม่มี Report ID, 2 = มี Report ID)
typedef enum {
    USB_ID_UNKNOWN = 0,
    USB_ID_NONE    = 1,
    USB_ID_PRESENT = 2,
} usb_report_id_mode_t;

static usb_report_id_mode_t s_usb_id_mode = USB_ID_UNKNOWN;
static uint8_t s_usb_locked_rid = 0;
static uint8_t s_usb_cand_rid = 0;
static uint8_t s_usb_cand_streak = 0;

static inline void reset_usb_mouse_autodetect(void) {
    s_usb_id_mode = USB_ID_UNKNOWN;
    s_usb_locked_rid = 0;
    s_usb_cand_rid = 0;
    s_usb_cand_streak = 0;
}

static void process_mouse_report(const uint8_t *const data, const size_t length) {
    if (length < 3) return;

    // มาตรฐาน USB HID 1.11 (6.2.2.7): Report ID 0x00 ไม่มีอยู่จริง
    // หากพบ data[0] == 0x00 แปลว่าเมาส์ตัวนี้ไม่มี Report ID นำหน้าแน่นอน 100%
    if (s_usb_id_mode == USB_ID_UNKNOWN) {
        if (data[0] == 0x00 || length <= 4) {
            s_usb_id_mode = USB_ID_NONE;
            ESP_LOGI(TAG, "Auto-Detected USB Mouse Format: No Report ID (len=%u)", (unsigned)length);
        } else if (length >= 6 && data[0] >= 0x01 && data[0] <= 0x09) {
            bool has_xyw = false;
            for (size_t i = 2; i < length && i < 7; i++) {
                if (data[i] != 0) {
                    has_xyw = true;
                    break;
                }
            }
            if (has_xyw && data[1] == 0x00) {
                s_usb_cand_streak = (s_usb_cand_rid == data[0]) ? (s_usb_cand_streak + 1) : 1;
                s_usb_cand_rid = data[0];
                if (s_usb_cand_streak >= 2) {
                    s_usb_id_mode = USB_ID_PRESENT;
                    s_usb_locked_rid = data[0];
                    ESP_LOGI(TAG, "Auto-Detected USB Mouse Format: Report ID=0x%02X (len=%u)",
                             s_usb_locked_rid, (unsigned)length);
                }
            } else if (!has_xyw && data[1] != 0x00) {
                s_usb_id_mode = USB_ID_PRESENT;
                s_usb_locked_rid = data[0];
                ESP_LOGI(TAG, "Auto-Detected USB Mouse Format: Report ID=0x%02X (len=%u)",
                         s_usb_locked_rid, (unsigned)length);
            }
        } else {
            s_usb_id_mode = USB_ID_NONE;
        }
    } else if (s_usb_id_mode == USB_ID_PRESENT && data[0] == 0x00) {
        s_usb_id_mode = USB_ID_NONE;
    }

    uint8_t buttons = 0;
    int16_t dx = 0, dy = 0;
    int8_t wheel = 0;

    if (s_usb_id_mode == USB_ID_PRESENT) {
        if (data[0] != s_usb_locked_rid) {
            return;
        }
        const uint8_t *p = &data[1];
        size_t plen = length - 1;
        buttons = (uint8_t)(p[0] & 0x1F);
        if (plen == 3) {
            dx = (int8_t)p[1];
            dy = (int8_t)p[2];
        } else if (plen == 4 || plen == 5) {
            dx = (int8_t)p[1];
            dy = (int8_t)p[2];
            wheel = (int8_t)p[3];
        } else if (plen >= 6) {
            dx = (int16_t)((uint16_t)p[1] | ((uint16_t)p[2] << 8));
            dy = (int16_t)((uint16_t)p[3] | ((uint16_t)p[4] << 8));
            wheel = (int8_t)p[5];
        }
    } else {
        if (s_usb_id_mode == USB_ID_UNKNOWN) {
            bool has_xyw = false;
            for (size_t i = 2; i < length && i < 7; i++) {
                if (data[i] != 0) { has_xyw = true; break; }
            }
            buttons = has_xyw ? 0 : (uint8_t)(data[0] & 0x1F);
        } else {
            buttons = (uint8_t)(data[0] & 0x1F);
        }

        if (length == 3) {
            dx = (int8_t)data[1];
            dy = (int8_t)data[2];
        } else if (length == 4 || length == 5) {
            dx = (int8_t)data[1];
            dy = (int8_t)data[2];
            wheel = (int8_t)data[3];
        } else if (length == 6 || length == 7) {
            dx = (int16_t)((uint16_t)data[1] | ((uint16_t)data[2] << 8));
            dy = (int16_t)((uint16_t)data[3] | ((uint16_t)data[4] << 8));
            wheel = (int8_t)data[5];
        } else {
            dx = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
            dy = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));
            wheel = (int8_t)data[6];
        }
    }

    uint8_t prev_buttons = 0;
    portENTER_CRITICAL(&s_state_mux);
    prev_buttons = (uint8_t)(s_phys_bitmap[VKEY_MOUSE_LEFT >> 3] & 0x1F);
    s_phys_bitmap[VKEY_MOUSE_LEFT >> 3] = buttons;
    portEXIT_CRITICAL(&s_state_mux);

    bool unscripted_btn_changed = false;

    // 1. ตรวจจับขอบขาขึ้น (Release) ของปุ่มเมาส์ทั้ง 5 ปุ่ม (0xF0..0xF4)
    for (uint8_t b = 0; b < 5; b++) {
        uint8_t mask = (uint8_t)(1U << b);
        if ((prev_buttons & mask) && !(buttons & mask)) {
            uint8_t vcode = (uint8_t)(VKEY_MOUSE_LEFT + b);
            int r_idx = find_script_rule_index(vcode);
            if (r_idx >= 0) {
                dispatch_vm_prog(vcode, &s_script_rules[r_idx].on_release);
            } else {
                portENTER_CRITICAL(&s_state_mux);
                bitmap_set(s_virt_bitmap, vcode, false);
                portEXIT_CRITICAL(&s_state_mux);
                unscripted_btn_changed = true;
            }
        }
    }

    // 2. ตรวจจับขอบขาลง (Press) ของปุ่มเมาส์ทั้ง 5 ปุ่ม (0xF0..0xF4)
    for (uint8_t b = 0; b < 5; b++) {
        uint8_t mask = (uint8_t)(1U << b);
        if (!(prev_buttons & mask) && (buttons & mask)) {
            uint8_t vcode = (uint8_t)(VKEY_MOUSE_LEFT + b);
            int r_idx = find_script_rule_index(vcode);
            if (r_idx >= 0) {
                dispatch_vm_prog(vcode, &s_script_rules[r_idx].on_press);
            } else {
                portENTER_CRITICAL(&s_state_mux);
                bitmap_set(s_virt_bitmap, vcode, true);
                portEXIT_CRITICAL(&s_state_mux);
                unscripted_btn_changed = true;
            }
        }
    }

    // 3. ตรวจจับการหมุนลูกกลิ้ง WheelUp (0xF5) / WheelDown (0xF6)
    int8_t out_wheel = wheel;
    if (wheel > 0) {
        int r_up = find_script_rule_index(VKEY_WHEEL_UP);
        if (r_up >= 0) {
            out_wheel = 0;
            int steps = (wheel > 8) ? 8 : (int)wheel;
            for (int s = 0; s < steps; s++) {
                dispatch_vm_prog(VKEY_WHEEL_UP, &s_script_rules[r_up].on_press);
                dispatch_vm_prog(VKEY_WHEEL_UP, &s_script_rules[r_up].on_release);
            }
        }
    } else if (wheel < 0) {
        int r_dn = find_script_rule_index(VKEY_WHEEL_DOWN);
        if (r_dn >= 0) {
            out_wheel = 0;
            int steps = (-wheel > 8) ? 8 : (int)(-wheel);
            for (int s = 0; s < steps; s++) {
                dispatch_vm_prog(VKEY_WHEEL_DOWN, &s_script_rules[r_dn].on_press);
                dispatch_vm_prog(VKEY_WHEEL_DOWN, &s_script_rules[r_dn].on_release);
            }
        }
    }

    // 4. คำนวณ Sub-Pixel Fixed-Point DPI Scaling เฉพาะระยะเมาส์จริงจาก USB (ไม่กระทบสคริปต์ mouse_move)
    int16_t scaled_dx = 0, scaled_dy = 0;
    if (dx != 0 || dy != 0) {
        portENTER_CRITICAL(&s_state_mux);
        int32_t tot_x = (int32_t)dx * (int32_t)s_dpi_cfg.scale_x_pct + s_dpi_rem_x;
        int32_t tot_y = (int32_t)dy * (int32_t)s_dpi_cfg.scale_y_pct + s_dpi_rem_y;
        scaled_dx = clamp_int16(tot_x / 100);
        scaled_dy = clamp_int16(tot_y / 100);
        s_dpi_rem_x = tot_x % 100;
        s_dpi_rem_y = tot_y % 100;
        portEXIT_CRITICAL(&s_state_mux);
    }

    // 5. ส่งการขยับเมาส์ (scaled_dx, scaled_dy) ลูกกลิ้งที่เหลือ และปุ่มเมาส์ที่ไม่ได้ผูกสคริปต์ออกทาง BLE
    if (scaled_dx != 0 || scaled_dy != 0 || out_wheel != 0 || unscripted_btn_changed) {
        sync_virtual_mouse_ble(scaled_dx, scaled_dy, out_wheel, false);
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
#if LOG_HID_PACKETS
                ESP_LOGI(TAG, "[KBD len=%u] Mod:0x%02X | Keys: %02X %02X %02X %02X %02X %02X | BLE:%d",
                         (unsigned)data_length, modifiers,
                         pressed_keys[0], pressed_keys[1], pressed_keys[2],
                         pressed_keys[3], pressed_keys[4], pressed_keys[5],
                         s_ble_connected);
#endif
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
        } else if (dev_params.proto == HID_PROTOCOL_MOUSE) {
            reset_usb_mouse_autodetect();
            reset_mouse_states();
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

        if (dev_params.proto == HID_PROTOCOL_MOUSE) {
            reset_usb_mouse_autodetect();
        }
        ESP_LOGI(TAG, "USB HID Device Connected! Proto: %d (1=Kbd, 2=Mouse)", dev_params.proto);
        if (hid_host_device_open(hid_device_handle, &dev_config) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to open HID device (Proto %d)", dev_params.proto);
            return;
        }

        // บังคับ Boot Protocol เฉพาะคีย์บอร์ดเท่านั้น! ปล่อยให้เมาส์ทำงานใน Native 16-bit Mode เพื่อความสมูทสูงสุดและไม่ติด Control Timeout
        if (dev_params.proto == HID_PROTOCOL_KEYBOARD && dev_params.sub_class == HID_SUBCLASS_BOOT_INTERFACE) {
            esp_err_t err = hid_class_request_set_protocol(hid_device_handle, HID_REPORT_PROTOCOL_BOOT);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Set boot protocol skipped (0x%x)", err);
            } else {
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

    // 1. เริ่มต้นโปรโตคอล UART0 (16 KB RX Buffer) สำหรับตั้งค่าสคริปต์และ Push @PRINT:
    init_uart_protocol();

    // 2. เริ่มต้น BLE HID (Official esp_hidd) และ Task ส่งเมาส์ความหน่วงต่ำบน Core 0
    init_ble_hid();
    // ตั้ง Priority 18 ให้ต่ำกว่า HCI(21)/BTU(20)/BTC(19) บน Core 0 เพื่อไม่ให้แย่งคิว Bluedroid จนหลุด rsn 0x08
    xTaskCreatePinnedToCore(ble_mouse_tx_task, "ble_mouse_tx", 4096, NULL, 18, &s_ble_mouse_tx_task_handle, 0);

    // 3. สร้าง Task ดูแลระบบ USB Host บน Core 1 (แยกขาดจาก Wi-Fi/BLE บน Core 0)
    BaseType_t task_created = xTaskCreatePinnedToCore(
        usb_lib_task, "usb_events", 4096, xTaskGetCurrentTaskHandle(), 23, NULL, 1
    );
    assert(task_created == pdTRUE);
    ulTaskNotifyTake(false, pdMS_TO_TICKS(1000));

    // 4. ติดตั้ง USB HID Host Driver บน Core 1
    const hid_host_driver_config_t hid_host_driver_config = {
        .create_background_task = true,
        .task_priority = 22,
        .stack_size = 4096,
        .core_id = 1,
        .callback = hid_host_device_callback,
        .callback_arg = NULL
    };
    ESP_ERROR_CHECK(hid_host_install(&hid_host_driver_config));

    // 5. โหลดค่า DPI เมาส์และ KeyScript จาก NVS Flash
    if (load_dpi_cfg_from_nvs()) {
        ESP_LOGI(TAG, "Loaded Mouse DPI Config: %u%% (Base %u DPI, Stage %u/%u)",
                 (unsigned)s_dpi_cfg.scale_x_pct, (unsigned)s_dpi_cfg.base_dpi,
                 (unsigned)(s_dpi_cfg.active_stage + 1U), (unsigned)s_dpi_cfg.stage_count);
    } else {
        ESP_LOGI(TAG, "Using default Mouse DPI Config: 100%% (Base 1600 DPI)");
    }
    if (load_rules_from_nvs()) {
        ESP_LOGI(TAG, "Loaded %u KeyScript rule(s) from NVS Flash", s_rules_count);
    } else {
        ESP_LOGI(TAG, "No saved KeyScript rules in NVS (all keys in default mode)");
        s_rules_count = 0;
    }

    ESP_LOGI(TAG, "HID Descriptor Registry Length: %d", (int)sizeof(hid_report_map));
    ESP_LOGI(TAG, "================================================");
    ESP_LOGI(TAG, "SYSTEM STARTED: Pure BLE HID + UART0 Config Ready (No Wi-Fi)");
    ESP_LOGI(TAG, "================================================");
}
