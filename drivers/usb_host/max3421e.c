#include "max3421e.h"
#include "quantum.h"

// Pull in additional register/bit definitions mirroring USB Host Shield lib
#define rRCVFIFO    0x08
#define rSNDFIFO    0x10
#define rSUDFIFO    0x20
#define rRCVBC      0x30
#define rSNDBC      0x38
#define rUSBIRQ     0x68
#define bmOSCOKIRQ  0x01
#define rUSBIEN     0x70
#define rUSBCTL     0x78
#define bmCHIPRES   0x20
#define rPINCTL     0x88
#define bmFDUPSPI   0x10
#define bmINTLEVEL  0x08
#define rIOPINS1    0xA0
#define rIOPINS2    0xA8
#define rHIRQ       0xC8
#define bmRCVDAVIRQ 0x04
#define bmHXFRDNIRQ 0x80
#define bmCONDETIRQ 0x20
#define bmFRAMEIRQ  0x40
#define rHIEN       0xD0
#define bmCONDETIE  0x20
#define bmHXFRDNIE  0x80
#define bmFRAMEIE   0x40
#define rMODE       0xD8
#define bmHOST      0x01
#define bmSOFKAENAB 0x08
#define bmDMPULLDN  0x40
#define bmDPPULLDN  0x80
#define rPERADDR    0xE0
#define rHCTL       0xE8
#define bmBUSRST    0x01
#define bmRCVTOG0   0x10
#define bmRCVTOG1   0x20
#define bmSNDTOG0   0x40
#define bmSNDTOG1   0x80
#define rHXFR       0xF0
#define tokSETUP    0x10
#define tokIN       0x00
#define tokOUT      0x20
#define rHRSL       0xF8
#define bmRCVTOGRD  0x10
#define bmSNDTOGRD  0x20

#ifndef MAX3421E_SPI_CLOCK_DIV
#    define MAX3421E_SPI_CLOCK_DIV 2 /* platform-specific: fast but safe default */
#endif

// External pins provided by target
pin_t max3421e_pin_cs = NO_PIN;
pin_t max3421e_pin_int = NO_PIN;
pin_t max3421e_pin_rst = NO_PIN;
pin_t max3421e_pin_vbus_en = NO_PIN;

static inline void max_spi_begin(void) {
    spi_start(max3421e_pin_cs, false /* MSB first */, 0 /* mode 0 */, MAX3421E_SPI_CLOCK_DIV);
}

static inline void max_spi_end(void) { spi_stop(); }

static inline void max_reg_write(uint8_t reg, uint8_t val) {
    max_spi_begin();
    spi_write(reg | 0x02);
    spi_write(val);
    max_spi_end();
}

static inline uint8_t max_reg_read(uint8_t reg) {
    max_spi_begin();
    spi_write(reg);
    uint8_t v = spi_read();
    max_spi_end();
    return v;
}

static inline void max_bytes_write(uint8_t reg, const uint8_t *data, uint8_t n) {
    max_spi_begin();
    spi_write(reg | 0x02);
    spi_transmit(data, n);
    max_spi_end();
}

static inline void max_bytes_read(uint8_t reg, uint8_t *data, uint8_t n) {
    max_spi_begin();
    spi_write(reg);
    spi_receive(data, n);
    max_spi_end();
}

static void max_reset_chip(void) {
    max_reg_write(rUSBCTL, bmCHIPRES);
    max_reg_write(rUSBCTL, 0);
    // Wait for oscillator OK
    for (uint32_t i = 0; i < 10000; ++i) {
        if (max_reg_read(rUSBIRQ) & bmOSCOKIRQ) break;
        wait_us(10);
    }
}

static void max_power_up(void) {
    // Configure SPI and INT polarity
    max_reg_write(rPINCTL, bmFDUPSPI | bmINTLEVEL);
    // Enable GPX=SOF if needed later
}

static void max_set_host_mode(void) {
    uint8_t mode = bmHOST | bmDMPULLDN | bmDPPULLDN | bmSOFKAENAB;
    max_reg_write(rMODE, mode);
}

static void max_bus_reset(void) {
    max_reg_write(rHCTL, bmBUSRST);
    // Wait for bus reset to complete (BUSRST bit clears)
    for (uint32_t i = 0; i < 5000; ++i) {
        if ((max_reg_read(rHCTL) & bmBUSRST) == 0) break;
        wait_us(20);
    }
}

bool max3421e_init(void) {
    // Pins
    if (max3421e_pin_cs == NO_PIN || max3421e_pin_int == NO_PIN) {
        return false;
    }

    // Setup GPIO
    setPinOutput(max3421e_pin_cs);
    writePinHigh(max3421e_pin_cs);
    setPinInput(max3421e_pin_int);
    if (max3421e_pin_rst != NO_PIN) {
        setPinOutput(max3421e_pin_rst);
        writePinLow(max3421e_pin_rst);
        wait_ms(5);
        writePinHigh(max3421e_pin_rst);
    }
    if (max3421e_pin_vbus_en != NO_PIN) {
        setPinOutput(max3421e_pin_vbus_en);
        writePinHigh(max3421e_pin_vbus_en); // enable VBUS via switch if active high
    }

    spi_init();

    max_reset_chip();
    max_power_up();
    max_set_host_mode();

    // Enable interrupts: connection and transfer done; frame optional
    max_reg_write(rHIEN, bmCONDETIE | bmHXFRDNIE);
    // Clear pending
    max_reg_write(rHIRQ, 0xFF);

    // Bus reset to start fresh
    max_bus_reset();

    return true;
}

// Simple dispatcher for a token, wait for completion, return HRSL result (0 = success)
static uint8_t max_dispatch(uint8_t token_ep) {
    max_reg_write(rHXFR, token_ep);
    // Wait for HXFRDNIRQ
    uint32_t t0 = timer_read32();
    while (!(max_reg_read(rHIRQ) & bmHXFRDNIRQ)) {
        if (timer_elapsed32(t0) > 100) return 0xFF; // timeout
    }
    max_reg_write(rHIRQ, bmHXFRDNIRQ);
    return (max_reg_read(rHRSL) & 0x0F);
}

// Device 0 control endpoint transaction helpers
static uint8_t ctrl_write_setup_and_data(const uint8_t *setup, const uint8_t *data, uint16_t len) {
    // Write setup pkt to SUDFIFO
    max_bytes_write(rSUDFIFO, setup, 8);
    uint8_t rc = max_dispatch(tokSETUP | 0); // EP0
    if (rc) return rc;

    if (data && len) {
        // OUT data stage in chunks
        const uint8_t *p = data;
        while (len) {
            uint8_t chunk = (len > 64) ? 64 : (uint8_t)len;
            // Load SNDFIFO
            max_bytes_write(rSNDFIFO, p, chunk);
            max_reg_write(rSNDBC, chunk);
            rc = max_dispatch(tokOUT | 0);
            if (rc) return rc;
            p += chunk;
            len -= chunk;
        }
    }
    return 0;
}

static uint8_t ctrl_read_setup_and_in(const uint8_t *setup, uint8_t *buf, uint16_t *inout_len) {
    max_bytes_write(rSUDFIFO, setup, 8);
    uint8_t rc = max_dispatch(tokSETUP | 0);
    if (rc) return rc;

    uint16_t total = *inout_len;
    uint16_t got = 0;
    // For IN stage, ensure receive toggle starts at DATA1 per lib behavior
    max_reg_write(rHCTL, bmRCVTOG1);

    while (got < total) {
        rc = max_dispatch(tokIN | 0);
        if (rc) return rc;
        // Check if data available
        if (!(max_reg_read(rHIRQ) & bmRCVDAVIRQ)) break;
        uint8_t cnt = max_reg_read(rRCVBC);
        if (cnt == 0) {
            max_reg_write(rHIRQ, bmRCVDAVIRQ);
            break;
        }
        uint8_t read = cnt;
        if (read > (total - got)) read = (uint8_t)(total - got);
        max_bytes_read(rRCVFIFO, buf + got, read);
        got += read;
        // Free buffer
        max_reg_write(rHIRQ, bmRCVDAVIRQ);
        if (cnt < 64) break; // short packet
    }
    *inout_len = got;
    return 0;
}

bool max3421e_control_transfer(uint8_t addr, const uint8_t *setup_pkt, const uint8_t *out_data, uint16_t out_len, uint8_t *in_buf, uint16_t *in_len) {
    // Set device address context and speed bits if needed (no hubs supported here)
    max_reg_write(rPERADDR, addr);

    uint8_t rc;
    if (in_buf && in_len && *in_len) {
        rc = ctrl_read_setup_and_in(setup_pkt, in_buf, in_len);
        if (rc) return false;
        // Status OUT
        rc = max_dispatch(tokOUT | 0);
        if (rc) return false;
    } else {
        rc = ctrl_write_setup_and_data(setup_pkt, out_data, out_len);
        if (rc) return false;
        // Status IN
        rc = max_dispatch(tokIN | 0);
        if (rc) return false;
    }
    return true;
}

// --- Minimal HID Boot Keyboard ---

typedef struct {
    uint8_t addr;
    uint8_t ep_in;
    uint8_t maxpkt;
    max_hid_boot_cb_t cb;
    uint8_t rcv_toggle; // 0/1
} hid_kbd_t;

static hid_kbd_t g_kbd = {0};

bool max_hid_bootkbd_open(uint8_t addr, uint8_t ep, uint8_t maxpkt, max_hid_boot_cb_t cb) {
    g_kbd.addr = addr;
    g_kbd.ep_in = ep;
    g_kbd.maxpkt = maxpkt ? maxpkt : 8;
    g_kbd.cb = cb;
    g_kbd.rcv_toggle = 1;
    return true;
}

void max_hid_bootkbd_poll(void) {
    if (!g_kbd.addr || !g_kbd.cb) return;
    // Select device
    max_reg_write(rPERADDR, g_kbd.addr);
    // Set RCV toggle
    max_reg_write(rHCTL, g_kbd.rcv_toggle ? bmRCVTOG1 : bmRCVTOG0);
    // IN transaction on ep
    uint8_t rc = max_dispatch(tokIN | (g_kbd.ep_in & 0x0F));
    if (rc) return;
    if (!(max_reg_read(rHIRQ) & bmRCVDAVIRQ)) return;
    uint8_t cnt = max_reg_read(rRCVBC);
    uint8_t buf[8] = {0};
    if (cnt >= 8) {
        max_bytes_read(rRCVFIFO, buf, 8);
    } else if (cnt) {
        uint8_t tmp[8] = {0};
        max_bytes_read(rRCVFIFO, tmp, cnt);
        for (uint8_t i = 0; i < cnt && i < 8; ++i) buf[i] = tmp[i];
    }
    max_reg_write(rHIRQ, bmRCVDAVIRQ);
    // Update toggle based on HRSL
    g_kbd.rcv_toggle = (max_reg_read(rHRSL) & bmRCVTOGRD) ? 1 : 0;
    g_kbd.cb(buf);
}

// Placeholder task: for now, just clear connection and frame IRQs if they fire
void max3421e_task(void) {
    uint8_t hirq = max_reg_read(rHIRQ);
    if (hirq) {
        max_reg_write(rHIRQ, hirq); // ack all pending
    }
}

