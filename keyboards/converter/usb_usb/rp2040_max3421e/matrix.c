#include <stdint.h>
#include <stdbool.h>

#include "quantum.h"
#include "matrix.h"
#include "timer.h"
#include "led.h"
#include "host.h"

#include "drivers/usb_host/max3421e.h"

// --- Keycode <-> virtual matrix mapping copied from converter/usb_usb ---
static const uint8_t hidindex[144] PROGMEM = {
  0x29,0x68,0x69,0x6A,0x6B,0x6C,0x6D,0x6E,0x6F,0x70,0x71,0x72,0x73,0x3A,0x3B,0x3C,
  0x3D,0x3E,0x3F,0x40,0x41,0x42,0x43,0x44,0x45,0x46,0x47,0x48,0x81,0x80,0x7F,0x66,
  0x75,0x35,0x1E,0x1F,0x20,0x21,0x22,0x23,0x24,0x25,0x26,0x27,0x2D,0x2E,0x89,0x2A,
  0x49,0x4A,0x4B,0x53,0x54,0x55,0x56,0x78,0x79,0x2B,0x14,0x1A,0x08,0x15,0x17,0x1C,
  0x18,0x0C,0x12,0x13,0x2F,0x30,0x31,0x4C,0x4D,0x4E,0x5F,0x60,0x61,0x57,0x76,0x7A,
  0x39,0x04,0x16,0x07,0x09,0x0A,0x0B,0x0D,0x0E,0x0F,0x33,0x34,0x32,0x28,0x5C,0x5D,
  0x5E,0x85,0x77,0x7C,0x64,0x1D,0x1B,0x06,0x19,0x05,0x11,0x10,0x36,0x37,0x38,0x87,
  0x52,0x59,0x5A,0x5B,0x67,0x74,0x7D,0x8B,0x91,0x2C,0x90,0x8A,0x88,0x65,0x50,0x51,
  0xE0,0xE1,0xE2,0xE3,0xE4,0xE5,0xE6,0xE7,0x4F,0x62,0x63,0x58,0x7E,0x7B,0x00,0x00
};

#define XBAD 0xFF
static const uint8_t matrixindex[256] PROGMEM = {
  XBAD,XBAD,XBAD,XBAD,0x51,0x69,0x67,0x53,0x3C,0x54,0x55,0x56,0x41,0x57,0x58,0x59,
  0x6B,0x6A,0x42,0x43,0x3A,0x3D,0x52,0x3E,0x40,0x68,0x3B,0x66,0x3F,0x65,0x22,0x23,
  0x24,0x25,0x26,0x27,0x28,0x29,0x2A,0x2B,0x5D,0x00,0x2F,0x39,0x79,0x2C,0x2D,0x44,
  0x45,0x46,0x5C,0x5A,0x5B,0x21,0x6C,0x6D,0x6E,0x50,0x0D,0x0E,0x0F,0x10,0x11,0x12,
  0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1A,0x1B,0x30,0x31,0x32,0x47,0x48,0x49,0x88,
  0x7E,0x7F,0x70,0x33,0x34,0x35,0x36,0x4D,0x8B,0x71,0x72,0x73,0x5E,0x5F,0x60,0x4A,
  0x4B,0x4C,0x89,0x8A,0x64,0x7D,0x1F,0x74,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,
  0x09,0x0A,0x0B,0x0C,0x75,0x20,0x4E,0x62,0x37,0x38,0x4F,0x8D,0x63,0x76,0x8C,0x1E,
  0x1D,0x1C,XBAD,XBAD,XBAD,0x61,XBAD,0x6F,0x7C,0x2E,0x7B,0x77,XBAD,XBAD,XBAD,XBAD,
  0x7A,0x78,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,
  XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,
  XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,
  XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,
  XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,
  0x80,0x81,0x82,0x83,0x84,0x85,0x86,0x87,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,
  XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,XBAD,
};

#define ROW_MASK 0xF0
#define COL_MASK 0x0F
#define ROW(code)      ((pgm_read_byte(&matrixindex[(code)]) & ROW_MASK) >> 4)
#define COL(code)      (pgm_read_byte(&matrixindex[(code)]) & COL_MASK)
#define ROW_BITS(code) (1 << COL(code))
#define IS_ANY(code)   (pgm_read_byte(&matrixindex[(code)]) != XBAD)

typedef struct {
    uint8_t mods;
    uint8_t reserved;
    uint8_t keys[6];
} boot_report_t;

static volatile uint16_t last_report_ts = 0;
static volatile boot_report_t last_report;
static bool matrix_is_mod = false;

static void on_boot_report(const uint8_t rep[8]) {
    const boot_report_t *r = (const boot_report_t *)rep;
    last_report = *r;
    last_report_ts++;
}

// Very small USB descriptor parser helpers
typedef struct {
    uint8_t bLength;
    uint8_t bDescriptorType;
    uint8_t bcdUSB_lo;
    uint8_t bcdUSB_hi;
    uint8_t bDeviceClass;
    uint8_t bDeviceSubClass;
    uint8_t bDeviceProtocol;
    uint8_t bMaxPacketSize0;
    uint8_t idVendor_lo;
    uint8_t idVendor_hi;
    uint8_t idProduct_lo;
    uint8_t idProduct_hi;
    uint8_t bcdDevice_lo;
    uint8_t bcdDevice_hi;
    uint8_t iManufacturer;
    uint8_t iProduct;
    uint8_t iSerialNumber;
    uint8_t bNumConfigurations;
} usb_device_desc_t;

static bool enumerate_hid_boot_kbd(uint8_t *out_addr, uint8_t *out_ep, uint8_t *out_mps) {
    // Step 1: read first 8 bytes of device descriptor to get MPS0
    uint8_t setup_get_dev_8[8] = {0x80, 6, 0, 1, 0, 0, 8, 0};
    uint8_t buf[64] = {0};
    uint16_t len = 8;
    if (!max3421e_control_transfer(0, setup_get_dev_8, NULL, 0, buf, &len)) return false;
    uint8_t mps0 = buf[7];

    // Address = 1
    uint8_t setup_set_addr[8] = {0x00, 5, 1, 0, 0, 0, 0, 0};
    if (!max3421e_control_transfer(0, setup_set_addr, NULL, 0, NULL, NULL)) return false;
    wait_ms(10);

    // Full device descriptor
    len = sizeof(usb_device_desc_t);
    uint8_t setup_get_dev_full[8] = {0x80, 6, 0, 1, 0, 0, len, 0};
    if (!max3421e_control_transfer(1, setup_get_dev_full, NULL, 0, buf, &len)) return false;

    // Get config descriptor header (first 9 bytes)
    uint8_t setup_get_cfg_9[8] = {0x80, 6, 0, 2, 0, 0, 9, 0};
    len = 9;
    if (!max3421e_control_transfer(1, setup_get_cfg_9, NULL, 0, buf, &len)) return false;
    uint16_t wTotalLength = buf[2] | (buf[3] << 8);
    if (wTotalLength > sizeof(buf)) wTotalLength = sizeof(buf);

    // Read full config into buf
    uint8_t setup_get_cfg_full[8] = {0x80, 6, 0, 2, 0, 0, (uint8_t)wTotalLength, (uint8_t)(wTotalLength >> 8)};
    len = wTotalLength;
    if (!max3421e_control_transfer(1, setup_get_cfg_full, NULL, 0, buf, &len)) return false;

    // Parse for HID interface with boot protocol keyboard and interrupt IN endpoint
    uint8_t ep_addr = 0, ep_mps = 8;
    uint8_t addr = 1;
    uint16_t idx = 0;
    uint8_t intf_class = 0, intf_proto = 0;
    while (idx + 2 <= len) {
        uint8_t dl = buf[idx];
        uint8_t dt = buf[idx + 1];
        if (dl == 0) break;
        if (dt == 4 /* interface */) {
            intf_class = buf[idx + 5];
            intf_proto = buf[idx + 7];
        } else if (dt == 5 /* endpoint */ && intf_class == 3 && (intf_proto == 1 || intf_proto == 0)) {
            uint8_t adr = buf[idx + 2];
            uint8_t attrs = buf[idx + 3];
            uint8_t mps = buf[idx + 4];
            if ((adr & 0x80) && (attrs & 0x03) == 3) { // IN interrupt
                ep_addr = adr & 0x0F;
                ep_mps = mps;
                break;
            }
        }
        idx += dl;
    }
    if (!ep_addr) return false;

    // Set configuration 1
    uint8_t setup_set_cfg[8] = {0x00, 9, 1, 0, 0, 0, 0, 0};
    if (!max3421e_control_transfer(addr, setup_set_cfg, NULL, 0, NULL, NULL)) return false;

    // HID Set Protocol (boot)
    uint8_t setup_set_proto_boot[8] = {0x21, 0x0B, 0, 0, 0, 0, 0, 0};
    (void)max3421e_control_transfer(addr, setup_set_proto_boot, NULL, 0, NULL, NULL);

    *out_addr = addr;
    *out_ep = ep_addr;
    *out_mps = ep_mps;
    return true;
}

static report_keyboard_t local_keyboard_report;

void matrix_init(void) {
    // Configure pins (defaults; override in keymap if needed)
    // Example defaults for Pico + MAX3421E shield (adjust by user):
    extern pin_t max3421e_pin_cs;
    extern pin_t max3421e_pin_int;
    extern pin_t max3421e_pin_rst;
    max3421e_pin_cs = GP13;
    max3421e_pin_int = GP14;
    max3421e_pin_rst = GP15;

    max3421e_init();

    uint8_t addr = 0, ep = 0, mps = 8;
    if (enumerate_hid_boot_kbd(&addr, &ep, &mps)) {
        max_hid_bootkbd_open(addr, ep, mps, on_boot_report);
    }

    matrix_init_kb();
}

static void or_report_to_local(const boot_report_t *r) {
    local_keyboard_report = (report_keyboard_t){0};
    // mods
    local_keyboard_report.mods = r->mods;
    // 6KRO keys
    for (uint8_t i = 0; i < 6; i++) {
        uint8_t code = r->keys[i];
        if (IS_ANY(code)) {
            for (uint8_t j = 0; j < KEYBOARD_REPORT_KEYS; j++) {
                if (!local_keyboard_report.keys[j]) {
                    local_keyboard_report.keys[j] = code;
                    break;
                }
            }
        }
    }
}

uint8_t matrix_scan(void) {
    static uint16_t seen_ts = 0;
    max3421e_task();
    max_hid_bootkbd_poll();
    if (seen_ts != last_report_ts) {
        seen_ts = last_report_ts;
        or_report_to_local(&last_report);
        matrix_is_mod = true;
    }
    matrix_scan_kb();
    return matrix_is_mod;
}

bool matrix_is_on(uint8_t row, uint8_t col) {
    uint8_t code = pgm_read_byte(&hidindex[((row << 4) | col)]);
    if (!IS_ANY(code)) return false;
    if (IS_MODIFIER_KEYCODE(code)) {
        return (local_keyboard_report.mods & ROW_BITS(code)) != 0;
    }
    for (uint8_t i = 0; i < KEYBOARD_REPORT_KEYS; i++) {
        if (local_keyboard_report.keys[i] == code) return true;
    }
    return false;
}

matrix_row_t matrix_get_row(uint8_t row) {
    uint16_t row_bits = 0;
    uint8_t code0 = pgm_read_byte(&hidindex[((row << 4) | 0)]);
    if (IS_MODIFIER_KEYCODE(code0) && local_keyboard_report.mods) {
        row_bits |= local_keyboard_report.mods;
    }
    for (uint8_t i = 0; i < KEYBOARD_REPORT_KEYS; i++) {
        uint8_t code = local_keyboard_report.keys[i];
        if (IS_ANY(code) && row == ROW(code)) {
            row_bits |= ROW_BITS(code);
        }
    }
    return row_bits;
}

void led_set(uint8_t usb_led) {
    // TODO: implement LED output via HID Set_Report if needed
    led_update_kb((led_t){.raw = usb_led});
}

