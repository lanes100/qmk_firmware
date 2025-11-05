#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "gpio.h"
#include "spi_master.h"
#include "timer.h"
#include "wait.h"

// Minimal MAX3421E register definitions used for HID Boot keyboard hosting

// Core registers
#define MAX_REG_REV            0x90
#define MAX_REG_IOPINS         0x92
#define MAX_REG_USBIRQ         0x68
#define MAX_REG_USBIEN         0x69
#define MAX_REG_USBCTL         0x78
#define MAX_REG_CPUCTL         0x80
#define MAX_REG_MODE           0xD8
#define MAX_REG_HIRQ           0xC8
#define MAX_REG_HIEN           0xD0
#define MAX_REG_HCTL           0xE8
#define MAX_REG_HXFR           0xF0
#define MAX_REG_HRSL           0xF8

// Peripheral control / endpoint registers
#define MAX_REG_PERADDR        0xE0
#define MAX_REG_SOFIRQ         0x64
#define MAX_REG_HSUDFIFO       0x20
#define MAX_REG_HCTL_SNDTOG0   0x40
#define MAX_REG_HCTL_RCVTOG0   0x10

// MODE bits
#define MAX_MODE_HOST          0x01
#define MAX_MODE_SOFTCONN      0x04
#define MAX_MODE_DMPULLDN      0x10
#define MAX_MODE_DPPULLDN      0x20

// HCTL bits
#define MAX_HCTL_BUSRST        0x01
#define MAX_HCTL_FRMRST        0x02
#define MAX_HCTL_SAMPLEBUS     0x04
#define MAX_HCTL_SNDTOG1       0x20

// HIRQ bits
#define MAX_HIRQ_BUSEVENT      0x01
#define MAX_HIRQ_RWU           0x02
#define MAX_HIRQ_CONDET        0x20
#define MAX_HIRQ_FRAME         0x40
#define MAX_HIRQ_HXFRDNIRQ     0x80

// HRSL bits / result
#define MAX_HRSL_RESULT_MASK   0x0F

// HXFR tokens
#define MAX_TOKEN_SETUP        0x10
#define MAX_TOKEN_IN           0x00
#define MAX_TOKEN_OUT          0x20

// Driver configuration (to be defined in keyboard/config.h)
#ifndef MAX3421E_SPI_DRIVER
#    define MAX3421E_SPI_DRIVER SPI_DRIVER
#endif

// Board pins (must be provided by target)
extern pin_t max3421e_pin_cs;
extern pin_t max3421e_pin_int;
extern pin_t max3421e_pin_rst; // optional; set to NO_PIN if unused
extern pin_t max3421e_pin_vbus_en; // optional

bool max3421e_init(void);
void max3421e_task(void);

// Basic transfers
bool max3421e_control_transfer(uint8_t addr,
                               const uint8_t *setup_pkt,
                               const uint8_t *out_data,
                               uint16_t out_len,
                               uint8_t *in_buf,
                               uint16_t *in_len);

// HID boot keyboard
typedef void (*max_hid_boot_cb_t)(const uint8_t report[8]);
bool max_hid_bootkbd_open(uint8_t addr, uint8_t ep, uint8_t maxpkt, max_hid_boot_cb_t cb);
void max_hid_bootkbd_poll(void);

