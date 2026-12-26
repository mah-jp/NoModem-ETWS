/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Copyright (C) 2026 Masahiko Ohkubo (mah-jp). Created on 2026-12-23. */
/* Modified on 2026-12-24: Added ETWS alert UI, compact 5x7 Katakana font, mutex synchronization,
 * and host framebuffer backend (#ifdef ESP_PLATFORM). */
/* Modified on 2026-12-25: Added explicit base-screen state machine so clearing an alert restores
 * shell/lock/scan/test views instead of dead-black, JST local timestamp support, expanded Kanji
 * dictionary, removed dead duplicates, and reused shared etws_utf8_next_cp(). */
/* Dynamic LTE Signal & SNR Waveform Meter (v3) for M5Stack Unit OLED (SH1107, 128x64, I2C 0x3C)
 * on Seeed Studio XIAO ESP32S3 Plus (D4=GPIO5, D5=GPIO6; auto-detects SDA/SCL polarity).
 * Uses zero-overhead software open-drain I2C + PSRAM framebuffer so internal DRAM stays free for LTE SDR. */

#include "oled_meter.h"
#include "oled_font_jp.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "sdr_os.h"
#include "soc/gpio_num.h"
#else
#include <pthread.h>
#define sdr_console_printf(...) ((void)0)
#endif

#define OLED_I2C_ADDR    0x3C
#define OLED_W           128
#define OLED_H           64
#define SH1107_COL_OFF   32 /* M5UnitOLED: 64px glass centered at col 32..95 */
#define HIST_LEN         64
#define HOLD_MAX_MISSES  2

#ifdef ESP_PLATFORM
#define OLED_PIN_D4      GPIO_NUM_5 /* XIAO D4 (default SDA) */
#define OLED_PIN_D5      GPIO_NUM_6 /* XIAO D5 (default SCL) */
static gpio_num_t g_sda = OLED_PIN_D4;
static gpio_num_t g_scl = OLED_PIN_D5;
static SDR_MUTEX_DEFINE(g_oled_mutex);
static inline void oled_lock(void)   { sdr_mutex_lock(&g_oled_mutex); }
static inline void oled_unlock(void) { sdr_mutex_unlock(&g_oled_mutex); }
#else
static pthread_mutex_t g_oled_mutex = PTHREAD_MUTEX_INITIALIZER;
static inline void oled_lock(void)   { (void)pthread_mutex_lock(&g_oled_mutex); }
static inline void oled_unlock(void) { (void)pthread_mutex_unlock(&g_oled_mutex); }
#endif

static bool g_ready;
static bool g_flip;
static bool g_need_reinit;
static int16_t g_tz_offset_min = 540; /* default JST (+09:00) */

typedef enum {
    OLED_BASE_NONE = 0,
    OLED_BASE_SPLASH,
    OLED_BASE_TEST,
    OLED_BASE_SCAN_PROGRESS,
    OLED_BASE_SCAN_DONE,
    OLED_BASE_LOCK,
} oled_base_mode_t;

/* Allocated in PSRAM (~2 KB) to keep internal DRAM free for cell_scan */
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

    /* Base-screen cache so clearing an alert restores the active view cleanly. */
    oled_base_mode_t base_mode;
    int32_t splash_ppb;
    bool splash_stored;
    char splash_status[48];

    int32_t scan_khz;
    int scan_cells;
    int scan_pct;
    int atom_status; /* -1: ATOM:--, 0: hidden, 1: ATOM:OK */

    int done_cells;
    int32_t done_best_khz;
    int done_best_pci;
    float done_best_snr;

    int32_t lock_khz;
    int lock_pci;
    float lock_d_sig;
    float lock_d_snr;
    float lock_d_cfo;
    int32_t lock_ppb;
    bool lock_locked;
    bool lock_hold;
    bool lock_show_val;
    bool lock_has_frame;

    bool alert_active;
    bool alert_muted;
    int alert_flash_tick;
    etws_alert_t alert;
    char api_status[32];
};
static struct oled_state *g_st;

#ifdef ESP_PLATFORM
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
#endif /* ESP_PLATFORM */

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

static void draw_glyph5x7(int x, int y, const uint8_t g[5], int scale, bool on)
{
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

static void draw_char(int x, int y, char c, int scale, bool on)
{
    if (c < 32 || c > 126) c = '?';
    draw_glyph5x7(x, y, font5x7[c - 32], scale, on);
}

static void draw_u16_glyph(int x, int y, uint16_t code, bool on)
{
    if (code >= 0xFF61U && code <= 0xFF9FU) {
        draw_glyph5x7(x, y, font5x7_kana[code - 0xFF61U], 1, on);
    } else if (code >= 0x20U && code <= 0x7EU) {
        draw_char(x, y, (char)code, 1, on);
    } else {
        draw_char(x, y, '?', 1, on);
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

/* ---- UTF-8 -> normalized 5x7 glyph stream (ASCII + Half-Width Katakana) ---- */

static size_t normalize_text_to_glyphs(const char *utf8, uint16_t *glyphs, size_t cap, bool *had_unknown_cjk)
{
    size_t pos = 0;
    bool unk = false;
    const char *p = utf8 ? utf8 : "";
    while (*p && pos < cap) {
        size_t matched = match_disaster_kanji_emit(p, glyphs, &pos, cap);
        if (matched > 0U) {
            p += matched;
            continue;
        }
        uint32_t cp = 0;
        size_t adv = etws_utf8_next_cp(p, &cp);
        if (adv == 0U) break;
        p += adv;

        if (cp == '\r') continue;
        if (cp == '\n' || cp == '\t') {
            glyphs[pos++] = ' ';
            continue;
        }
        if (cp >= 0x20U && cp <= 0x7EU) {
            glyphs[pos++] = (uint16_t)cp;
        } else if (cp == 0x3000U) {
            glyphs[pos++] = ' ';
        } else if (cp == 0x3001U) {
            glyphs[pos++] = 0xFF64U; /* ､ */
        } else if (cp == 0x3002U) {
            glyphs[pos++] = 0xFF61U; /* ｡ */
        } else if (cp == 0x300CU) {
            glyphs[pos++] = 0xFF62U; /* ｢ */
        } else if (cp == 0x300DU) {
            glyphs[pos++] = 0xFF63U; /* ｣ */
        } else if (cp == 0x3010U) {
            glyphs[pos++] = '[';     /* 【 */
        } else if (cp == 0x3011U) {
            glyphs[pos++] = ']';     /* 】 */
        } else if (cp == 0x301CU || cp == 0xFF5EU) {
            glyphs[pos++] = '~';     /* 〜 / ～ */
        } else if (cp == 0x30FBU) {
            glyphs[pos++] = 0xFF65U; /* ･ */
        } else if (cp == 0x30FCU) {
            glyphs[pos++] = 0xFF70U; /* ｰ */
        } else if (cp >= 0xFF01U && cp <= 0xFF5EU) {
            glyphs[pos++] = (uint16_t)(cp - 0xFF01U + 0x21U);
        } else if (cp >= 0xFF61U && cp <= 0xFF9FU) {
            glyphs[pos++] = (uint16_t)cp;
        } else {
            /* Fold Hiragana (3041..3096) -> Katakana (30A1..30F6). */
            if (cp >= 0x3041U && cp <= 0x3096U) cp += 0x60U;
            uint16_t base = 0, mark = 0;
            if (full_kana_to_hw(cp, &base, &mark)) {
                glyphs[pos++] = base;
                if (mark != 0U && pos < cap) glyphs[pos++] = mark;
            } else {
                unk = true;
                glyphs[pos++] = '*';
            }
        }
    }
    if (had_unknown_cjk) *had_unknown_cjk = unk;
    return pos;
}

static inline bool is_kana_combining_mark(uint16_t code)
{
    return code == 0xFF9EU || code == 0xFF9FU;
}

static void draw_wrapped_alert_text(const etws_alert_t *alert)
{
    uint16_t glyphs[128];
    bool had_unk = false;
    size_t n = 0;
    if (alert->text_utf8[0] != '\0') {
        n = normalize_text_to_glyphs(alert->text_utf8, glyphs, sizeof(glyphs) / sizeof(glyphs[0]), &had_unk);
    }
    if (n == 0U) {
        const char *fallback = alert->has_primary && !alert->has_secondary
                                   ? "PRIMARY ALERT (WAIT)"
                                   : etws_category_name(alert->category);
        n = normalize_text_to_glyphs(fallback, glyphs, sizeof(glyphs) / sizeof(glyphs[0]), NULL);
    } else if (had_unk && n < 56U) {
        const char *tag = " [JP]";
        for (size_t i = 0; tag[i] && n < sizeof(glyphs) / sizeof(glyphs[0]); i++) {
            glyphs[n++] = (uint16_t)tag[i];
        }
    }

    const int line_y[3] = { 22, 31, 40 };
    const size_t max_cols = 20U;
    size_t idx = 0;
    for (int line = 0; line < 3 && idx < n; line++) {
        while (idx < n && glyphs[idx] == ' ') idx++;
        if (idx >= n) break;
        size_t rem = n - idx;
        size_t take = rem > max_cols ? max_cols : rem;
        if (rem > max_cols) {
            for (size_t k = take; k > 0U; k--) {
                if (glyphs[idx + k - 1U] == ' ') {
                    take = k - 1U;
                    break;
                }
            }
            if (take == 0U) take = max_cols;
            if (take > 1U && idx + take < n && is_kana_combining_mark(glyphs[idx + take])) {
                take--;
            }
        }
        bool truncated = false;
        if (line == 2) {
            size_t peek = idx + take;
            while (peek < n && glyphs[peek] == ' ') peek++;
            if (peek < n) {
                truncated = true;
                if (take > max_cols - 2U) take = max_cols - 2U;
                if (take > 1U && idx + take < n && is_kana_combining_mark(glyphs[idx + take])) {
                    take--;
                }
            }
        }
        int x = 2;
        for (size_t c = 0; c < take; c++) {
            draw_u16_glyph(x, line_y[line], glyphs[idx + c], true);
            x += 6;
        }
        if (truncated) {
            draw_u16_glyph(x, line_y[line], '.', true);
            x += 6;
            draw_u16_glyph(x, line_y[line], '.', true);
        }
        idx += take;
    }
}

static void oled_flush_unlocked(void)
{
    if (!g_ready || !g_st) return;

#ifdef ESP_PLATFORM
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
#else
    (void)get_px;
#endif
}

static void ensure_host_init_unlocked(void)
{
#ifndef ESP_PLATFORM
    if (!g_st) {
        g_st = calloc(1, sizeof(*g_st));
        if (!g_st) return;
        g_st->peak_snr = -99.0f;
        g_st->last_pci = -1;
        g_st->last_sig = -99.0f;
    }
    g_ready = true;
#endif
}

static const char *alert_banner_text(const etws_alert_t *alert)
{
    if (alert->is_test || alert->category == ETWS_CAT_TEST) return "[ETWS TEST]";
    switch (alert->category) {
    case ETWS_CAT_EARTHQUAKE:         return "!! EARTHQUAKE !!";
    case ETWS_CAT_TSUNAMI:            return "!! TSUNAMI !!";
    case ETWS_CAT_EARTHQUAKE_TSUNAMI: return "!! EQ+TSUNAMI !!";
    case ETWS_CAT_OTHER_JALERT:
    case ETWS_CAT_CMAS:
    default:                          return "!! J-ALERT !!";
    }
}

static void render_alert_unlocked(void)
{
    if (!g_ready || !g_st || !g_st->alert_active) return;
    const etws_alert_t *a = &g_st->alert;

    fb_clear();

    /* 1. Flashing/inverted banner (y=0..10) */
    bool inverted = (g_st->alert_flash_tick & 1) == 0;
    if (inverted) {
        fill_rect(0, 0, OLED_W, 11, true);
    } else {
        draw_rect(0, 0, OLED_W, 11, true);
    }
    draw_str(2, 2, alert_banner_text(a), 1, !inverted);
    if (a->simulated) {
        draw_str_right(126, 2, "SIM", 1, !inverted);
    }

    /* 2. Message ID / Serial + Mute state (y=13..19, 2px gap from banner & body) */
    char meta_l[24];
    snprintf(meta_l, sizeof(meta_l), "ID:%04X SN:%04X",
             (unsigned)a->message_id, (unsigned)a->serial_number);
    draw_str(2, 13, meta_l, 1, true);
    draw_str_right(126, 13, g_st->alert_muted ? "MUTED" : "ALARM", 1, true);

    /* 3. 3 wrapped lines of 5x7 text (y=22..46) */
    draw_wrapped_alert_text(a);

    /* 4. Bottom status bar (y=51..63): separator + HH:MM (local TZ) + API:... */
    for (int x = 0; x < OLED_W; x++) px(x, 51, true);
    char time_buf[12];
    if (a->rx_unix_ms > 0) {
        int64_t local_sec = (a->rx_unix_ms / 1000) + (int64_t)g_tz_offset_min * 60;
        int64_t day_sec = local_sec % 86400;
        if (day_sec < 0) day_sec += 86400;
        unsigned hh = (unsigned)(day_sec / 3600);
        unsigned mm = (unsigned)((day_sec % 3600) / 60);
        snprintf(time_buf, sizeof(time_buf), "%02u:%02u", hh, mm);
    } else {
        snprintf(time_buf, sizeof(time_buf), "--:--");
    }
    draw_str(2, 54, time_buf, 1, true);

    char api_buf[24];
    const char *st = g_st->api_status[0] ? g_st->api_status : "IDLE";
    if (strncmp(st, "API:", 4) == 0 || strncmp(st, "UART:", 5) == 0) {
        snprintf(api_buf, sizeof(api_buf), "%.15s", st);
    } else {
        snprintf(api_buf, sizeof(api_buf), "API:%.11s", st);
    }
    draw_str_right(126, 54, api_buf, 1, true);

    oled_flush_unlocked();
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

static void render_base_unlocked(void);

void oled_meter_init_host(void)
{
    oled_lock();
    if (!g_st) {
        g_st = calloc(1, sizeof(*g_st));
    } else {
        memset(g_st, 0, sizeof(*g_st));
    }
    g_flip = false;
    g_tz_offset_min = 540;
    g_need_reinit = false;
    if (g_st) {
        g_st->peak_snr = -99.0f;
        g_st->last_pci = -1;
        g_st->last_sig = -99.0f;
        g_st->base_mode = OLED_BASE_NONE;
        g_ready = true;
    } else {
        g_ready = false;
    }
    oled_unlock();
}

void oled_meter_init(void)
{
#ifndef ESP_PLATFORM
    oled_meter_init_host();
#else
    /* Wait for USB-C / power-bank plug-in bounce, LDO, and SH1107 RC reset to settle */
    sdr_sleep_ms(250);

    oled_lock();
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
        oled_unlock();
        sdr_console_printf("oled: SH1107 not found at 0x%02X on D4(GPIO5)/D5(GPIO6) - check 5V, GND, D4, D5 wiring\n",
                           OLED_I2C_ADDR);
        return;
    }

    sdr_sleep_ms(50);

    g_st = heap_caps_calloc(1, sizeof(*g_st), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!g_st) g_st = calloc(1, sizeof(*g_st));
    if (!g_st) {
        oled_unlock();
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
            g_need_reinit = true;
            g_ready = true;
            oled_unlock();
            sdr_console_printf("oled: SH1107 init NACK at 0x%02X (will retry on flush)\n", OLED_I2C_ADDR);
            return;
        }
    }
    g_need_reinit = false;
    g_ready = true;
    fb_clear();
    oled_flush_unlocked();
    oled_unlock();
    sdr_console_printf("oled: SH1107 v3 ready at 0x%02X (SDA=GPIO%d, SCL=GPIO%d)\n",
                       OLED_I2C_ADDR, (int)g_sda, (int)g_scl);
#endif
}

bool oled_meter_ready(void)
{
    oled_lock();
    bool r = g_ready;
    oled_unlock();
    return r;
}

void oled_meter_toggle_flip(void)
{
    oled_lock();
    g_flip = !g_flip;
    oled_flush_unlocked();
    bool fl = g_flip;
    oled_unlock();
    (void)fl;
    sdr_console_printf("oled: flip=%d\n", (int)fl);
}

void oled_meter_test_pattern(void)
{
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_ready || !g_st) {
        oled_unlock();
        return;
    }
    g_st->base_mode = OLED_BASE_TEST;
    if (!g_st->alert_active) {
        render_base_unlocked();
    }
    oled_unlock();
}

void oled_meter_splash(int32_t xtal_ppb, bool xtal_stored, const char *status)
{
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_ready || !g_st) {
        oled_unlock();
        return;
    }
    g_st->base_mode = OLED_BASE_SPLASH;
    g_st->splash_ppb = xtal_ppb;
    g_st->splash_stored = xtal_stored;
    snprintf(g_st->splash_status, sizeof(g_st->splash_status), "%s", status ? status : "READY");
    if (!g_st->alert_active) {
        render_base_unlocked();
    }
    oled_unlock();
}

void oled_meter_scan_progress(int32_t khz, int cells_found, int pct)
{
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_ready || !g_st) {
        oled_unlock();
        return;
    }
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    g_st->base_mode = OLED_BASE_SCAN_PROGRESS;
    g_st->scan_khz = khz;
    g_st->scan_cells = cells_found;
    g_st->scan_pct = pct;
    if (!g_st->alert_active) {
        render_base_unlocked();
    }
    oled_unlock();
}

void oled_meter_scan_done(int cells_found, int32_t best_khz, int best_pci, float best_snr)
{
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_ready || !g_st) {
        oled_unlock();
        return;
    }
    g_st->base_mode = OLED_BASE_SCAN_DONE;
    g_st->done_cells = cells_found;
    g_st->done_best_khz = best_khz;
    g_st->done_best_pci = best_pci;
    g_st->done_best_snr = best_snr;
    if (!g_st->alert_active) {
        render_base_unlocked();
    }
    oled_unlock();
}

void oled_meter_lock_reset(int32_t khz)
{
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_st) {
        oled_unlock();
        return;
    }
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
    g_st->base_mode = OLED_BASE_LOCK;
    g_st->lock_khz = khz;
    g_st->lock_pci = -1;
    g_st->lock_d_sig = -99.0f;
    g_st->lock_d_snr = 0.0f;
    g_st->lock_d_cfo = 0.0f;
    g_st->lock_ppb = 0;
    g_st->lock_locked = false;
    g_st->lock_hold = false;
    g_st->lock_show_val = false;
    g_st->lock_has_frame = false;
    oled_unlock();
}

static void render_base_unlocked(void)
{
    if (!g_ready || !g_st) return;

    fb_clear();
    switch (g_st->base_mode) {
    case OLED_BASE_TEST:
        draw_rect(0, 0, OLED_W, OLED_H, true);
        draw_str(10, 10, "SH1107 128x64 OK", 1, true);
        draw_str(10, 26, "XIAO ESP32S3", 1, true);
        draw_str(10, 42, "NoModem RX-ONLY", 1, true);
        break;

    case OLED_BASE_SPLASH: {
        fill_rect(0, 0, OLED_W, 11, true);
        draw_str(4, 2, "NoModem LTE METER", 1, false);
        draw_str(4, 16, "ESP32-S3 SDR RX-ONLY", 1, true);
        char line[40];
        snprintf(line, sizeof(line), "XTAL: %+ld ppb%s",
                 (long)g_st->splash_ppb, g_st->splash_stored ? "" : "?");
        draw_str(4, 30, line, 1, true);
        draw_rect(0, 44, OLED_W, 1, true);
        char st_fit[21];
        const char *st_src = g_st->splash_status[0] ? g_st->splash_status : "READY";
        snprintf(st_fit, sizeof(st_fit), "%.20s", st_src);
        draw_str(4, 50, st_fit, 1, true);
        break;
    }

    case OLED_BASE_SCAN_PROGRESS: {
        fill_rect(0, 0, OLED_W, 11, true);
        draw_str(3, 2, "CELL SCAN", 1, false);
        char right[20];
        snprintf(right, sizeof(right), "%d FOUND", g_st->scan_cells);
        draw_str_right(125, 2, right, 1, false);

        char freq[28];
        snprintf(freq, sizeof(freq), "%ld.%ld",
                 (long)(g_st->scan_khz / 1000), (long)((g_st->scan_khz % 1000) / 100));
        draw_str(4, 16, freq, 2, true);
        draw_str(80, 23, "MHz", 1, true);

        draw_rect(0, 38, OLED_W, 9, true);
        int fill = (124 * g_st->scan_pct) / 100;
        if (fill > 0) fill_rect(2, 40, fill, 5, true);

        char sub[32];
        if (g_st->atom_status != 0) {
            snprintf(sub, sizeof(sub), "%s %3d%%", band_label(g_st->scan_khz), g_st->scan_pct);
            draw_str(3, 54, sub, 1, true);
            draw_str_right(125, 54, g_st->atom_status > 0 ? "ATOM:OK" : "ATOM:--", 1, true);
        } else {
            snprintf(sub, sizeof(sub), "BAND:%s  %3d%%", band_label(g_st->scan_khz), g_st->scan_pct);
            draw_str(4, 54, sub, 1, true);
        }
        break;
    }

    case OLED_BASE_SCAN_DONE: {
        fill_rect(0, 0, OLED_W, 11, true);
        draw_str(3, 2, "SCAN DONE", 1, false);
        char buf[40];
        snprintf(buf, sizeof(buf), "%d CELLS", g_st->done_cells);
        draw_str_right(125, 2, buf, 1, false);
        if (g_st->done_cells > 0 && g_st->done_best_khz > 0) {
            snprintf(buf, sizeof(buf), "%s %ld.%ldMHz", band_label(g_st->done_best_khz),
                     (long)(g_st->done_best_khz / 1000), (long)((g_st->done_best_khz % 1000) / 100));
            draw_str(4, 18, buf, 1, true);
            snprintf(buf, sizeof(buf), "PCI:%d  SNR:%.1fdB", g_st->done_best_pci, g_st->done_best_snr);
            draw_str(4, 34, buf, 1, true);
        } else {
            draw_str(4, 26, "NO CELLS FOUND", 1, true);
        }
        draw_str(4, 52, "CMD: lock <MHz>", 1, true);
        break;
    }

    case OLED_BASE_LOCK: {
        const int32_t khz = g_st->lock_khz;
        const bool show_val = g_st->lock_has_frame && g_st->lock_show_val;
        const bool locked = g_st->lock_has_frame && g_st->lock_locked;
        const bool hold = g_st->lock_has_frame && g_st->lock_hold;
        const float d_snr = g_st->lock_d_snr;
        const float d_sig = g_st->lock_d_sig;
        const float d_cfo = g_st->lock_d_cfo;

        /* 1. Inverted Header Bar (y=0..10) */
        fill_rect(0, 0, OLED_W, 11, true);
        char hdr_l[28], hdr_r[20];
        snprintf(hdr_l, sizeof(hdr_l), "%s %ld.%ldM", band_label(khz),
                 (long)(khz / 1000), (long)((khz % 1000) / 100));
        draw_str(2, 2, hdr_l, 1, false);
        if (locked) snprintf(hdr_r, sizeof(hdr_r), "PCI%d", g_st->lock_pci);
        else if (hold) snprintf(hdr_r, sizeof(hdr_r), "HOLD");
        else if (g_st->last_pci >= 0) snprintf(hdr_r, sizeof(hdr_r), "LOST");
        else snprintf(hdr_r, sizeof(hdr_r), "SRCH%c", (g_st->tick & 1) ? '.' : ' ');
        draw_str_right(126, 2, hdr_r, 1, false);

        /* 2. Giant SNR + Signal / Peak block (y=13..27, 2px gap below header) */
        char big[16], side1[24], side2[20];
        if (show_val) {
            if (d_snr >= 99.95f) {
                snprintf(big, sizeof(big), "%4.0f", d_snr >= 999.0f ? 999.0f : d_snr);
            } else if (d_snr <= -9.95f) {
                snprintf(big, sizeof(big), "%4.0f", d_snr <= -99.0f ? -99.0f : d_snr);
            } else if (d_snr >= 9.95f || d_snr < 0.0f) {
                snprintf(big, sizeof(big), "%.1f", d_snr);
            } else {
                snprintf(big, sizeof(big), " %.1f", d_snr);
            }
            draw_str(2, 13, big, 2, true);
            draw_str(51, 13, "SNR", 1, true);
            draw_str(51, 21, "dB", 1, true);
            snprintf(side1, sizeof(side1), "%5.1fdB", d_sig);
        } else {
            draw_str(2, 13, "----", 2, true);
            draw_str(51, 13, "SNR", 1, true);
            draw_str(51, 21, "dB", 1, true);
            snprintf(side1, sizeof(side1), g_st->lock_has_frame ? "NO CELL" : "SEARCH");
        }
        for (int y = 13; y <= 27; y += 2) px(73, y, true);
        draw_str_right(126, 13, side1, 1, true);
        if (g_st->peak_snr > -50.0f) snprintf(side2, sizeof(side2), "PK %4.1f", g_st->peak_snr);
        else snprintf(side2, sizeof(side2), "PK ----");
        draw_str_right(126, 21, side2, 1, true);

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

        /* 4. Live Scrolling SNR Area Waveform Graph (y=39..52, 14px tall, 64 samples x 2px) */
        for (int x = 0; x < OLED_W; x += 4) px(x, 45, true);
        for (int x = 0; x < OLED_W; x++) px(x, 52, true);
        int start_x = OLED_W - g_st->hist_count * 2;
        for (int i = 0; i < g_st->hist_count; i++) {
            if (!g_st->hist_valid[i]) continue;
            float v = g_st->hist[i];
            if (v < 0.0f) v = 0.0f;
            if (v > 20.0f) v = 20.0f;
            int h = (int)(v * 13.0f / 20.0f + 0.5f);
            if (h < 1) h = 1;
            int gx = start_x + i * 2;
            int w = (g_st->hist_valid[i] == 2) ? 2 : 1;
            fill_rect(gx, 52 - h, w, h, true);
        }

        /* 5. Footer: Live Offset & Crystal ppb (y=55..61, 2px gap & 2px bottom margin) */
        char foot_l[24], foot_r[20];
        if (show_val) snprintf(foot_l, sizeof(foot_l), "O:%+.0fHz", d_cfo);
        else snprintf(foot_l, sizeof(foot_l), "RX-ONLY");
        snprintf(foot_r, sizeof(foot_r), "%+ldp", (long)g_st->lock_ppb);
        draw_str(2, 55, foot_l, 1, true);
        draw_str_right(126, 55, foot_r, 1, true);
        break;
    }

    case OLED_BASE_NONE:
    default:
        break;
    }

    oled_flush_unlocked();
}

void oled_meter_lock_update(int32_t khz, int pci, float signal_db, float snr_db, float offset_hz,
                            int32_t xtal_ppb, bool locked)
{
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_ready || !g_st) {
        oled_unlock();
        return;
    }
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

    g_st->base_mode = OLED_BASE_LOCK;
    g_st->lock_khz = khz;
    g_st->lock_pci = pci;
    g_st->lock_d_sig = d_sig;
    g_st->lock_d_snr = d_snr;
    g_st->lock_d_cfo = d_cfo;
    g_st->lock_ppb = xtal_ppb;
    g_st->lock_locked = locked;
    g_st->lock_hold = hold;
    g_st->lock_show_val = show_val;
    g_st->lock_has_frame = true;

    /* Do NOT overwrite active ETWS alert screen with normal LTE meter; keep banner flashing. */
    if (g_st->alert_active) {
        g_st->alert_flash_tick++;
        render_alert_unlocked();
        oled_unlock();
        return;
    }

    render_base_unlocked();
    oled_unlock();
}

void oled_meter_etws_alert(const etws_alert_t *alert, bool muted, const char *api_status)
{
    if (!alert) return;
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_ready || !g_st) {
        oled_unlock();
        return;
    }
    g_st->alert_active = true;
    g_st->alert_muted = muted;
    g_st->alert_flash_tick = 0;
    g_st->alert = *alert;
    if (api_status) {
        snprintf(g_st->api_status, sizeof(g_st->api_status), "%s", api_status);
    } else if (g_st->api_status[0] == '\0') {
        snprintf(g_st->api_status, sizeof(g_st->api_status), "PENDING");
    }
    render_alert_unlocked();
    oled_unlock();
}

void oled_meter_etws_update_api_status(const char *api_status)
{
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_ready || !g_st) {
        oled_unlock();
        return;
    }
    snprintf(g_st->api_status, sizeof(g_st->api_status), "%s", api_status ? api_status : "IDLE");
    if (g_st->alert_active) {
        render_alert_unlocked();
    }
    oled_unlock();
}

void oled_meter_etws_set_muted(bool muted)
{
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_ready || !g_st || g_st->alert_muted == muted) {
        oled_unlock();
        return;
    }
    g_st->alert_muted = muted;
    if (g_st->alert_active) {
        render_alert_unlocked();
    }
    oled_unlock();
}

void oled_meter_etws_clear(void)
{
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_st) {
        oled_unlock();
        return;
    }
    g_st->alert_active = false;
    g_st->alert_muted = false;
    g_st->alert_flash_tick = 0;
    g_st->api_status[0] = '\0';
    render_base_unlocked();
    oled_unlock();
}

void oled_meter_set_tz_offset_min(int16_t tz_offset_min)
{
    if (tz_offset_min < -720) tz_offset_min = -720;
    if (tz_offset_min > 840) tz_offset_min = 840;
    oled_lock();
    g_tz_offset_min = tz_offset_min;
    if (g_ready && g_st && g_st->alert_active) {
        render_alert_unlocked();
    }
    oled_unlock();
}

void oled_meter_set_atom_status(int status)
{
    int norm = (status > 0) ? 1 : ((status < 0) ? -1 : 0);
    oled_lock();
    ensure_host_init_unlocked();
    if (!g_st) {
        oled_unlock();
        return;
    }
    g_st->atom_status = norm;
    if (g_ready && !g_st->alert_active && g_st->base_mode == OLED_BASE_SCAN_PROGRESS) {
        render_base_unlocked();
    }
    oled_unlock();
}

bool oled_meter_is_alert_active(void)
{
    oled_lock();
    bool active = g_st ? g_st->alert_active : false;
    oled_unlock();
    return active;
}

bool oled_meter_has_unknown_glyphs(const char *utf8)
{
    if (!utf8 || utf8[0] == '\0') return false;
    uint16_t glyphs[256];
    bool had_unk = false;
    (void)normalize_text_to_glyphs(utf8, glyphs, sizeof(glyphs) / sizeof(glyphs[0]), &had_unk);
    return had_unk;
}

void oled_meter_get_fb(uint8_t out_fb[64][16])
{
    if (!out_fb) return;
    oled_lock();
    ensure_host_init_unlocked();
    if (g_st) {
        memcpy(out_fb, g_st->fb, sizeof(g_st->fb));
    } else {
        memset(out_fb, 0, OLED_H * (OLED_W / 8));
    }
    oled_unlock();
}
