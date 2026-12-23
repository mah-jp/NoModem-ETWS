/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Copyright (C) 2026 Masahiko Ohkubo (mah-jp). Created on 2026-12-23. */
/* Dynamic LTE Signal & SNR Waveform Meter (v3) for M5Stack Unit OLED (SH1107, 128x64, I2C 0x3C)
 * on Seeed Studio XIAO ESP32S3 Plus (D4=GPIO5, D5=GPIO6; auto-detects SDA/SCL polarity).
 * Uses zero-overhead software open-drain I2C + PSRAM framebuffer so internal DRAM stays free for LTE SDR. */

#include "oled_meter.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "sdr_os.h"
#include "soc/gpio_num.h"

#define OLED_I2C_ADDR    0x3C
#define OLED_PIN_D4      GPIO_NUM_5 /* XIAO D4 (default SDA) */
#define OLED_PIN_D5      GPIO_NUM_6 /* XIAO D5 (default SCL) */

#define OLED_W           128
#define OLED_H           64
#define SH1107_COL_OFF   32 /* M5UnitOLED: 64px glass centered at col 32..95 */
#define HIST_LEN         64
#define HOLD_MAX_MISSES  2

static gpio_num_t g_sda = OLED_PIN_D4;
static gpio_num_t g_scl = OLED_PIN_D5;
static bool g_ready;
static bool g_flip;
static bool g_need_reinit;

/* Allocated in PSRAM (~1.4 KB) to keep internal DRAM free for cell_scan */
struct oled_state {
    uint8_t fb[OLED_H][OLED_W / 8];
    float hist[HIST_LEN];
    uint8_t hist_valid[HIST_LEN]; /* 0: none, 1: HOLD (1px), 2: live lock (2px) */
    int hist_count;
    float peak_snr;
    int last_pci;
    float last_snr;
    float last_sig;
    float last_cfo;
    int consec_misses;
    int tick;
};
static struct oled_state *g_st;

/* ---- Ribbon-cable safe open-drain software I2C (~75-80 kHz, 0 B heap) ---- */
static void scl_high_wait(void)
{
    gpio_set_level(g_scl, 1);
    for (int i = 0; i < 50; i++) {
        if (gpio_get_level(g_scl) != 0) break;
        esp_rom_delay_us(1);
    }
    esp_rom_delay_us(5);
}

static void scl_low_hold(void)
{
    gpio_set_level(g_scl, 0);
    esp_rom_delay_us(3);
}

static void bb_i2c_setup(gpio_num_t sda, gpio_num_t scl)
{
    g_sda = sda;
    g_scl = scl;
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << sda) | (1ULL << scl),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    gpio_set_level(g_sda, 1);
    gpio_set_level(g_scl, 1);
    esp_rom_delay_us(200);
}

static void bb_start(void)
{
    gpio_set_level(g_sda, 1);
    scl_high_wait();
    esp_rom_delay_us(5);
    gpio_set_level(g_sda, 0);
    esp_rom_delay_us(5);
    scl_low_hold();
}

static void bb_stop(void)
{
    scl_low_hold();
    gpio_set_level(g_sda, 0);
    esp_rom_delay_us(4);
    scl_high_wait();
    gpio_set_level(g_sda, 1);
    esp_rom_delay_us(5);
}

static void bb_bus_recover(void)
{
    gpio_set_level(g_sda, 1);
    esp_rom_delay_us(5);
    for (int i = 0; i < 9; i++) {
        scl_low_hold();
        scl_high_wait();
    }
    bb_stop();
    esp_rom_delay_us(100);
}

static bool bb_write_byte(uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(g_sda, (b >> i) & 1U);
        esp_rom_delay_us(4);
        scl_high_wait();
        scl_low_hold();
    }
    gpio_set_level(g_sda, 1); /* release SDA for ACK */
    esp_rom_delay_us(4);
    scl_high_wait();
    bool ack = (gpio_get_level(g_sda) == 0);
    scl_low_hold();
    return ack;
}

static bool bb_probe(gpio_num_t sda, gpio_num_t scl, uint8_t addr)
{
    bb_i2c_setup(sda, scl);
    bb_bus_recover();
    bb_start();
    bool ack = bb_write_byte((uint8_t)(addr << 1));
    bb_stop();
    return ack;
}

static bool bb_send(uint8_t ctrl, const uint8_t *data, size_t n)
{
    bool ok = false;
    bb_start();
    if (bb_write_byte((uint8_t)(OLED_I2C_ADDR << 1)) && bb_write_byte(ctrl)) {
        ok = true;
        for (size_t i = 0; i < n; i++) {
            if (!bb_write_byte(data[i])) {
                ok = false;
                break;
            }
        }
    }
    bb_stop();
    return ok;
}

static bool sh1107_clear_all_ram(void)
{
    uint8_t zeros[64];
    memset(zeros, 0, sizeof(zeros));
    for (int page = 0; page < 16; page++) {
        const uint8_t addr0[3] = { (uint8_t)(0xB0 | page), 0x00, 0x10 };
        if (!bb_send(0x00, addr0, sizeof(addr0))) return false;
        if (!bb_send(0x40, zeros, sizeof(zeros))) return false;

        const uint8_t addr1[3] = { (uint8_t)(0xB0 | page), 0x00, 0x14 }; /* col 64 */
        if (!bb_send(0x00, addr1, sizeof(addr1))) return false;
        if (!bb_send(0x40, zeros, sizeof(zeros))) return false;
    }
    return true;
}

static bool sh1107_full_init(void)
{
    static const uint8_t init_off_seq[] = {
        0xAE,       /* display off */
        0x40,       /* legacy start line 0 */
        0xEE,       /* end read-modify-write if stuck */
        0x20,       /* page addressing mode */
        0xDC, 0x00, /* SH1107 display start line 0 */
        0xD5, 0x50, /* display clock divide */
        0xA8, 0x7F, /* multiplex ratio 128 */
        0xD3, 0x00, /* display offset 0 */
        0xAD, 0x8B, /* built-in DC-DC on (must only be sent while 0xAE) */
        0xA0,       /* segment remap normal */
        0xC0,       /* COM scan direction normal */
        0xD9, 0x20, /* pre-charge/dis-charge period */
        0xDB, 0x35, /* VCOMH deselect level */
        0xA4,       /* resume to RAM content display */
        0xA6,       /* normal display (not inverted) */
        0x81, 0xDF, /* high contrast */
        0xDA, 0x12, /* alternative COM pin config (prevents row-interleave garble) */
    };
    static const uint8_t disp_on[] = { 0xAF };

    if (!bb_send(0x00, init_off_seq, sizeof(init_off_seq))) return false;
    sdr_sleep_ms(20);
    if (!sh1107_clear_all_ram()) return false;
    return bb_send(0x00, disp_on, sizeof(disp_on));
}

/* Compact 5x7 ASCII font (0x20..0x7E) in flash (const) */
static const uint8_t font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */
    {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* dquote */
    {0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */
    {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&' */
    {0x00,0x05,0x03,0x00,0x00}, /* squote */
    {0x00,0x1C,0x22,0x41,0x00}, /* '(' */
    {0x00,0x41,0x22,0x1C,0x00}, /* ')' */
    {0x14,0x08,0x3E,0x08,0x14}, /* '*' */
    {0x08,0x08,0x3E,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ',' */
    {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */
    {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
    {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */
    {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */
    {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
    {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */
    {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */
    {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x08,0x14,0x22,0x41,0x00}, /* '<' */
    {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>' */
    {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* '@' */
    {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
    {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
    {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
    {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
    {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
    {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
    {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
    {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
    {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
    {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
    {0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */
    {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */
    {0x00,0x7F,0x41,0x41,0x00}, /* '[' */
    {0x02,0x04,0x08,0x10,0x20}, /* bslash */
    {0x00,0x41,0x41,0x7F,0x00}, /* ']' */
    {0x04,0x02,0x01,0x02,0x04}, /* '^' */
    {0x40,0x40,0x40,0x40,0x40}, /* '_' */
    {0x00,0x01,0x02,0x04,0x00}, /* '`' */
    {0x20,0x54,0x54,0x54,0x78}, /* 'a' */
    {0x7F,0x48,0x44,0x44,0x38}, /* 'b' */
    {0x38,0x44,0x44,0x44,0x20}, /* 'c' */
    {0x38,0x44,0x44,0x48,0x7F}, /* 'd' */
    {0x38,0x54,0x54,0x54,0x18}, /* 'e' */
    {0x08,0x7E,0x09,0x01,0x02}, /* 'f' */
    {0x0C,0x52,0x52,0x52,0x3E}, /* 'g' */
    {0x7F,0x08,0x04,0x04,0x78}, /* 'h' */
    {0x00,0x44,0x7D,0x40,0x00}, /* 'i' */
    {0x20,0x40,0x44,0x3D,0x00}, /* 'j' */
    {0x7F,0x10,0x28,0x44,0x00}, /* 'k' */
    {0x00,0x41,0x7F,0x40,0x00}, /* 'l' */
    {0x7C,0x04,0x18,0x04,0x78}, /* 'm' */
    {0x7C,0x08,0x04,0x04,0x78}, /* 'n' */
    {0x38,0x44,0x44,0x44,0x38}, /* 'o' */
    {0x7C,0x14,0x14,0x14,0x08}, /* 'p' */
    {0x08,0x14,0x14,0x18,0x7C}, /* 'q' */
    {0x7C,0x08,0x04,0x04,0x08}, /* 'r' */
    {0x48,0x54,0x54,0x54,0x20}, /* 's' */
    {0x04,0x3F,0x44,0x40,0x20}, /* 't' */
    {0x3C,0x40,0x40,0x20,0x7C}, /* 'u' */
    {0x1C,0x20,0x40,0x20,0x1C}, /* 'v' */
    {0x3C,0x40,0x30,0x40,0x3C}, /* 'w' */
    {0x44,0x28,0x10,0x28,0x44}, /* 'x' */
    {0x0C,0x50,0x50,0x50,0x3C}, /* 'y' */
    {0x44,0x64,0x54,0x4C,0x44}, /* 'z' */
    {0x00,0x08,0x36,0x41,0x00}, /* '{' */
    {0x00,0x00,0x7F,0x00,0x00}, /* '|' */
    {0x00,0x41,0x36,0x08,0x00}, /* '}' */
    {0x10,0x08,0x08,0x10,0x08}, /* '~' */
};

static void fb_clear(void) { memset(g_st->fb, 0, sizeof(g_st->fb)); }

static inline void px(int x, int y, bool on)
{
    if ((unsigned)x >= OLED_W || (unsigned)y >= OLED_H) return;
    if (on) g_st->fb[y][x >> 3] |= (uint8_t)(1U << (x & 7));
    else    g_st->fb[y][x >> 3] &= (uint8_t)~(1U << (x & 7));
}

static inline bool get_px(int x, int y)
{
    if ((unsigned)x >= OLED_W || (unsigned)y >= OLED_H) return false;
    return (g_st->fb[y][x >> 3] >> (x & 7)) & 1U;
}

static void fill_rect(int x, int y, int w, int h, bool on)
{
    for (int j = y; j < y + h; j++)
        for (int i = x; i < x + w; i++) px(i, j, on);
}

static void draw_rect(int x, int y, int w, int h, bool on)
{
    for (int i = x; i < x + w; i++) {
        px(i, y, on);
        px(i, y + h - 1, on);
    }
    for (int j = y; j < y + h; j++) {
        px(x, j, on);
        px(x + w - 1, j, on);
    }
}

static void draw_char(int x, int y, char c, int scale, bool on)
{
    if (c < 32 || c > 126) c = '?';
    const uint8_t *g = font5x7[c - 32];
    for (int col = 0; col < 5; col++) {
        uint8_t bits = g[col];
        for (int row = 0; row < 7; row++) {
            if (bits & (1U << row)) {
                if (scale == 1) px(x + col, y + row, on);
                else fill_rect(x + col * scale, y + row * scale, scale, scale, on);
            }
        }
    }
}

static void draw_str(int x, int y, const char *s, int scale, bool on)
{
    for (; *s; s++, x += 6 * scale) draw_char(x, y, *s, scale, on);
}

static void draw_str_right(int right_x, int y, const char *s, int scale, bool on)
{
    int w = (int)strlen(s) * 6 * scale - scale;
    draw_str(right_x - w, y, s, scale, on);
}

static void oled_flush(void)
{
    if (!g_ready || !g_st) return;

    if (g_need_reinit) {
        bb_bus_recover();
        if (!sh1107_full_init()) return;
        g_need_reinit = false;
    } else {
        /* Non-blanking register refresh (no 0xAE / 0xAD here so display never blinks) */
        static const uint8_t sync_seq[] = {
            0xEE, 0x20, 0x40, 0xDC, 0x00, 0xD3, 0x00, 0xA8, 0x7F,
            0xA0, 0xC0, 0xA4, 0xA6, 0x81, 0xDF, 0xDA, 0x12, 0xAF,
        };
        if (!bb_send(0x00, sync_seq, sizeof(sync_seq))) {
            g_need_reinit = true;
            return;
        }
    }

    uint8_t rowbuf[64];
    for (int page = 0; page < 16; page++) {
        const uint8_t set_addr[3] = {
            (uint8_t)(0xB0 | page),
            (uint8_t)(0x00 | (SH1107_COL_OFF & 0x0F)),
            (uint8_t)(0x10 | (SH1107_COL_OFF >> 4)),
        };
        if (!bb_send(0x00, set_addr, sizeof(set_addr))) {
            g_need_reinit = true;
            return;
        }
        for (int nx = 0; nx < 64; nx++) {
            uint8_t byte = 0;
            for (int b = 0; b < 8; b++) {
                int lx, ly;
                if (!g_flip) {
                    lx = page * 8 + b;
                    ly = 63 - nx;
                } else {
                    lx = 127 - (page * 8 + b);
                    ly = nx;
                }
                if (get_px(lx, ly)) byte |= (uint8_t)(1U << b);
            }
            rowbuf[nx] = byte;
        }
        if (!bb_send(0x40, rowbuf, sizeof(rowbuf))) {
            g_need_reinit = true;
            return;
        }
    }
}

static const char *band_label(int32_t khz)
{
    if (khz >= 1805000 && khz <= 1880000) return "B3";
    if (khz >= 2110000 && khz <= 2170000) return "B1";
    if (khz >= 2496000 && khz <= 2690000) return "B41";
    if (khz >= 1930000 && khz <= 1990000) return "B2";
    if (khz >= 2300000 && khz <= 2400000) return "B40";
    return "LTE";
}

void oled_meter_init(void)
{
    /* Wait for USB-C / power-bank plug-in bounce, LDO, and SH1107 RC reset to settle */
    sdr_sleep_ms(250);

    bool found = false;
    for (int attempt = 0; attempt < 4 && !found; attempt++) {
        if (attempt > 0) sdr_sleep_ms(60);
        if (bb_probe(OLED_PIN_D4, OLED_PIN_D5, OLED_I2C_ADDR)) {
            found = true;
        } else if (bb_probe(OLED_PIN_D5, OLED_PIN_D4, OLED_I2C_ADDR)) {
            found = true;
            sdr_console_printf("oled: detected swapped SDA/SCL (auto-adapted: SDA=D5/GPIO6, SCL=D4/GPIO5)\n");
        }
    }
    if (!found) {
        sdr_console_printf("oled: SH1107 not found at 0x%02X on D4(GPIO5)/D5(GPIO6) - check 5V, GND, D4, D5 wiring\n",
                           OLED_I2C_ADDR);
        return;
    }

    sdr_sleep_ms(50);

    g_st = heap_caps_calloc(1, sizeof(*g_st), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!g_st) g_st = calloc(1, sizeof(*g_st));
    if (!g_st) {
        sdr_console_printf("oled: out of memory for framebuffer\n");
        return;
    }
    g_st->peak_snr = -99.0f;
    g_st->last_pci = -1;
    g_st->last_sig = -99.0f;

    if (!sh1107_full_init()) {
        sdr_sleep_ms(50);
        bb_bus_recover();
        if (!sh1107_full_init()) {
            sdr_console_printf("oled: SH1107 init NACK at 0x%02X (will retry on flush)\n", OLED_I2C_ADDR);
            g_need_reinit = true;
            g_ready = true;
            return;
        }
    }
    g_need_reinit = false;
    g_ready = true;
    fb_clear();
    oled_flush();
    sdr_console_printf("oled: SH1107 v3 ready at 0x%02X (SDA=GPIO%d, SCL=GPIO%d)\n",
                       OLED_I2C_ADDR, (int)g_sda, (int)g_scl);
}

bool oled_meter_ready(void) { return g_ready; }

void oled_meter_toggle_flip(void)
{
    g_flip = !g_flip;
    oled_flush();
    sdr_console_printf("oled: flip=%d\n", (int)g_flip);
}

void oled_meter_test_pattern(void)
{
    if (!g_ready || !g_st) return;
    fb_clear();
    draw_rect(0, 0, OLED_W, OLED_H, true);
    draw_str(10, 10, "SH1107 128x64 OK", 1, true);
    draw_str(10, 26, "XIAO ESP32S3", 1, true);
    draw_str(10, 42, "NoModem RX-ONLY", 1, true);
    oled_flush();
}

void oled_meter_splash(int32_t xtal_ppb, bool xtal_stored, const char *status)
{
    if (!g_ready || !g_st) return;
    fb_clear();
    fill_rect(0, 0, OLED_W, 11, true);
    draw_str(4, 2, "NoModem LTE METER", 1, false);
    draw_str(4, 16, "ESP32-S3 SDR RX-ONLY", 1, true);
    char line[40];
    snprintf(line, sizeof(line), "XTAL: %+ld ppb%s", (long)xtal_ppb, xtal_stored ? "" : "?");
    draw_str(4, 30, line, 1, true);
    draw_rect(0, 44, OLED_W, 1, true);
    draw_str(4, 50, status ? status : "READY", 1, true);
    oled_flush();
}

void oled_meter_scan_progress(int32_t khz, int cells_found, int pct)
{
    if (!g_ready || !g_st) return;
    fb_clear();
    fill_rect(0, 0, OLED_W, 10, true);
    draw_str(3, 2, "LTE CELL SCAN", 1, false);
    char right[20];
    snprintf(right, sizeof(right), "%d FOUND", cells_found);
    draw_str_right(125, 2, right, 1, false);

    char freq[28];
    snprintf(freq, sizeof(freq), "%ld.%ld", (long)(khz / 1000), (long)((khz % 1000) / 100));
    draw_str(4, 16, freq, 2, true);
    draw_str(80, 23, "MHz", 1, true);

    draw_rect(0, 38, OLED_W, 9, true);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    int fill = (124 * pct) / 100;
    if (fill > 0) fill_rect(2, 40, fill, 5, true);

    char sub[32];
    snprintf(sub, sizeof(sub), "BAND:%s  %3d%%", band_label(khz), pct);
    draw_str(4, 54, sub, 1, true);
    oled_flush();
}

void oled_meter_scan_done(int cells_found, int32_t best_khz, int best_pci, float best_snr)
{
    if (!g_ready || !g_st) return;
    fb_clear();
    fill_rect(0, 0, OLED_W, 10, true);
    draw_str(3, 2, "SCAN COMPLETE", 1, false);
    char buf[40];
    snprintf(buf, sizeof(buf), "%d CELLS", cells_found);
    draw_str_right(125, 2, buf, 1, false);
    if (cells_found > 0 && best_khz > 0) {
        snprintf(buf, sizeof(buf), "%s %ld.%ldMHz", band_label(best_khz),
                 (long)(best_khz / 1000), (long)((best_khz % 1000) / 100));
        draw_str(4, 18, buf, 1, true);
        snprintf(buf, sizeof(buf), "PCI:%d  SNR:%.1fdB", best_pci, best_snr);
        draw_str(4, 34, buf, 1, true);
    } else {
        draw_str(4, 26, "NO CELLS FOUND", 1, true);
    }
    draw_str(4, 52, "CMD: lock <MHz>", 1, true);
    oled_flush();
}

void oled_meter_lock_reset(int32_t khz)
{
    (void)khz;
    if (!g_st) return;
    memset(g_st->hist, 0, sizeof(g_st->hist));
    memset(g_st->hist_valid, 0, sizeof(g_st->hist_valid));
    g_st->hist_count = 0;
    g_st->peak_snr = -99.0f;
    g_st->last_pci = -1;
    g_st->last_snr = 0.0f;
    g_st->last_sig = -99.0f;
    g_st->last_cfo = 0.0f;
    g_st->consec_misses = 0;
    g_st->tick = 0;
}

void oled_meter_lock_update(int32_t khz, int pci, float signal_db, float snr_db, float offset_hz,
                            int32_t xtal_ppb, bool locked)
{
    if (!g_ready || !g_st) return;
    g_st->tick++;

    bool hold = false;
    bool show_val = locked;
    float d_snr = snr_db;
    float d_sig = signal_db;
    float d_cfo = offset_hz;
    uint8_t hstate = 0;

    if (locked) {
        g_st->consec_misses = 0;
        g_st->last_pci = pci;
        g_st->last_snr = snr_db;
        g_st->last_sig = signal_db;
        g_st->last_cfo = offset_hz;
        if (snr_db > g_st->peak_snr) g_st->peak_snr = snr_db;
        hstate = 2;
    } else {
        g_st->consec_misses++;
        if (g_st->last_pci >= 0 && g_st->consec_misses <= HOLD_MAX_MISSES) {
            hold = true;
            show_val = true;
            d_snr = g_st->last_snr;
            d_sig = g_st->last_sig;
            d_cfo = g_st->last_cfo;
            hstate = 1;
        }
    }

    if (g_st->hist_count < HIST_LEN) {
        g_st->hist[g_st->hist_count] = d_snr;
        g_st->hist_valid[g_st->hist_count] = hstate;
        g_st->hist_count++;
    } else {
        memmove(g_st->hist, g_st->hist + 1, (HIST_LEN - 1) * sizeof(g_st->hist[0]));
        memmove(g_st->hist_valid, g_st->hist_valid + 1, (HIST_LEN - 1) * sizeof(g_st->hist_valid[0]));
        g_st->hist[HIST_LEN - 1] = d_snr;
        g_st->hist_valid[HIST_LEN - 1] = hstate;
    }

    fb_clear();

    /* 1. Inverted Header Bar (y=0..9) */
    fill_rect(0, 0, OLED_W, 10, true);
    char hdr_l[28], hdr_r[20];
    snprintf(hdr_l, sizeof(hdr_l), "%s %ld.%ldM", band_label(khz),
             (long)(khz / 1000), (long)((khz % 1000) / 100));
    draw_str(2, 2, hdr_l, 1, false);
    if (locked) snprintf(hdr_r, sizeof(hdr_r), "PCI%d", pci);
    else if (hold) snprintf(hdr_r, sizeof(hdr_r), "HOLD");
    else if (g_st->last_pci >= 0) snprintf(hdr_r, sizeof(hdr_r), "LOST");
    else snprintf(hdr_r, sizeof(hdr_r), "SRCH%c", (g_st->tick & 1) ? '.' : ' ');
    draw_str_right(126, 2, hdr_r, 1, false);

    /* 2. Giant SNR + Signal / Peak block (y=12..27) */
    char big[16], side1[24], side2[20];
    if (show_val) {
        if (d_snr >= 10.0f || d_snr <= -10.0f) snprintf(big, sizeof(big), "%.1f", d_snr);
        else snprintf(big, sizeof(big), " %.1f", d_snr);
        draw_str(1, 13, big, 2, true);
        draw_str(51, 13, "SNR", 1, true);
        draw_str(51, 21, "dB", 1, true);
        snprintf(side1, sizeof(side1), "%5.1fdB", d_sig);
    } else {
        draw_str(1, 13, "----", 2, true);
        draw_str(51, 13, "SNR", 1, true);
        draw_str(51, 21, "dB", 1, true);
        snprintf(side1, sizeof(side1), "NO CELL");
    }
    for (int y = 12; y <= 27; y += 2) px(73, y, true);
    draw_str_right(127, 13, side1, 1, true);
    if (g_st->peak_snr > -50.0f) snprintf(side2, sizeof(side2), "PK %4.1f", g_st->peak_snr);
    else snprintf(side2, sizeof(side2), "PK ----");
    draw_str_right(127, 21, side2, 1, true);

    /* 3. Segmented VFD-style Bar Meter (y=30..36) */
    draw_rect(0, 30, OLED_W, 7, true);
    const int nseg = 24;
    int lit = 0;
    if (show_val) {
        float norm = d_snr / 20.0f;
        if (norm < 0.0f) norm = 0.0f;
        if (norm > 1.0f) norm = 1.0f;
        lit = (int)(norm * nseg + 0.5f);
    }
    for (int i = 0; i < lit; i++) {
        fill_rect(3 + i * 5, 32, 4, 3, true);
    }
    if (g_st->peak_snr > 0.0f) {
        float pnorm = g_st->peak_snr / 20.0f;
        if (pnorm > 1.0f) pnorm = 1.0f;
        int px_peak = 3 + (int)(pnorm * (nseg * 5 - 2));
        if (px_peak > 125) px_peak = 125;
        for (int y = 31; y <= 35; y++) px(px_peak, y, true);
    }

    /* 4. Live Scrolling SNR Area Waveform Graph (y=39..54, 16px tall, 64 samples x 2px) */
    for (int x = 0; x < OLED_W; x += 4) px(x, 46, true);
    for (int x = 0; x < OLED_W; x++) px(x, 54, true);
    int start_x = OLED_W - g_st->hist_count * 2;
    for (int i = 0; i < g_st->hist_count; i++) {
        if (!g_st->hist_valid[i]) continue;
        float v = g_st->hist[i];
        if (v < 0.0f) v = 0.0f;
        if (v > 20.0f) v = 20.0f;
        int h = (int)(v * 15.0f / 20.0f + 0.5f);
        if (h < 1) h = 1;
        int gx = start_x + i * 2;
        int w = (g_st->hist_valid[i] == 2) ? 2 : 1;
        fill_rect(gx, 54 - h, w, h, true);
    }

    /* 5. Footer: Live Offset & Crystal ppb (y=57..63) */
    char foot_l[24], foot_r[20];
    if (show_val) snprintf(foot_l, sizeof(foot_l), "O:%+.0fHz", d_cfo);
    else snprintf(foot_l, sizeof(foot_l), "RX-ONLY");
    snprintf(foot_r, sizeof(foot_r), "%+ldp", (long)xtal_ppb);
    draw_str(1, 57, foot_l, 1, true);
    draw_str_right(127, 57, foot_r, 1, true);

    oled_flush();
}
