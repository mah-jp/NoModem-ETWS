/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Copyright (C) 2026 Masahiko Ohkubo (mah-jp). Created on 2026-12-23. */
#ifndef OLED_METER_H
#define OLED_METER_H

#include <stdbool.h>
#include <stdint.h>

/* Default auto-lock frequency on boot (kHz) when powered standalone; 0 disables auto-lock. */
#ifndef OLED_AUTOLOCK_KHZ
#define OLED_AUTOLOCK_KHZ 2550600
#endif

void oled_meter_init(void);
bool oled_meter_ready(void);
void oled_meter_toggle_flip(void);
void oled_meter_test_pattern(void);

void oled_meter_splash(int32_t xtal_ppb, bool xtal_stored, const char *status);
void oled_meter_scan_progress(int32_t khz, int cells_found, int pct);
void oled_meter_scan_done(int cells_found, int32_t best_khz, int best_pci, float best_snr);

void oled_meter_lock_reset(int32_t khz);
void oled_meter_lock_update(int32_t khz, int pci, float signal_db, float snr_db, float offset_hz,
                            int32_t xtal_ppb, bool locked);

#endif
