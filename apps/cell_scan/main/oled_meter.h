/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Copyright (C) 2026 Masahiko Ohkubo (mah-jp). Created on 2026-12-23. */
/* Modified on 2026-12-24: Added ETWS alert UI, thread-safe locking, and host framebuffer backend. */
/* Modified on 2026-12-25: Added explicit base-screen restoration after alert clear and timezone offset API. */
#ifndef OLED_METER_H
#define OLED_METER_H

#include <stdbool.h>
#include <stdint.h>

#include "etws_decode.h"

/* Default auto-lock frequency on boot (kHz) when powered standalone; 0 disables auto-lock. */
#ifndef OLED_AUTOLOCK_KHZ
#define OLED_AUTOLOCK_KHZ 2550600
#endif

#ifdef __cplusplus
extern "C" {
#endif

void oled_meter_init(void);
void oled_meter_init_host(void);
bool oled_meter_ready(void);
void oled_meter_toggle_flip(void);
void oled_meter_test_pattern(void);

void oled_meter_splash(int32_t xtal_ppb, bool xtal_stored, const char *status);
void oled_meter_scan_progress(int32_t khz, int cells_found, int pct);
void oled_meter_scan_done(int cells_found, int32_t best_khz, int best_pci, float best_snr);

void oled_meter_lock_reset(int32_t khz);
void oled_meter_lock_update(int32_t khz, int pci, float signal_db, float snr_db, float offset_hz,
                            int32_t xtal_ppb, bool locked);

/* ETWS alert overlay (thread-safe across Core 0 & Core 1). */
void oled_meter_etws_alert(const etws_alert_t *alert, bool muted, const char *api_status);
void oled_meter_etws_update_api_status(const char *api_status);
void oled_meter_etws_set_muted(bool muted);
void oled_meter_etws_clear(void);
void oled_meter_set_tz_offset_min(int16_t tz_offset_min);
void oled_meter_set_atom_status(int status);
bool oled_meter_is_alert_active(void);
bool oled_meter_has_unknown_glyphs(const char *utf8);
void oled_meter_get_fb(uint8_t out_fb[64][16]);

#ifdef __cplusplus
}
#endif

#endif
