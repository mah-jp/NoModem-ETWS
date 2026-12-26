/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Japanese major LTE band metadata, adaptive autoscan ordering, cell ranking, and boot target resolution. */
#ifndef AUTOSCAN_H_
#define AUTOSCAN_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "etws_config.h"
#include "scan.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	uint8_t     band;
	const char *name;        /* e.g. "B41 (JP AXGP/WiMAX2+)" */
	bool        tdd;
	bool        hw_supported;
	int32_t     dl_lo_khz;   /* 3GPP / JP allocation start */
	int32_t     dl_hi_khz;   /* 3GPP / JP allocation end */
	int32_t     scan_lo_khz; /* Clipped tunable scan start (0 if unsupported) */
	int32_t     scan_hi_khz; /* Clipped tunable scan end (0 if unsupported) */
	const char *note;        /* Carriers / HW constraint reason */
} jp_lte_band_t;

/* Return static flash-rodata table of Japanese major LTE bands (supported and HW-excluded). */
const jp_lte_band_t *autoscan_jp_bands(size_t *count_out);

/* Populate tunable JP scan ranges in adaptive order:
 *   !xtal_calibrated: B1 -> B3 -> B41 (FDD first to calibrate crystal before wide TDD sweep)
 *    xtal_calibrated: B41 -> B1 -> B3 (2.4 GHz antenna-matched B41 first)
 * band_ids may be NULL. Returns number of ranges written (up to max_ranges). */
size_t autoscan_jp_scan_ranges(bool xtal_calibrated, int32_t ranges[][2],
                               uint8_t band_ids[], size_t max_ranges);

/* True iff cell has tunable frequency, valid PCI (0..503), and finite RF metrics. */
bool autoscan_cell_is_valid(const struct cell *c);

/* Deterministic cell ranking comparator:
 * > 0 if a outranks b, < 0 if b outranks a, 0 if equal.
 * Tiers: (1) valid > invalid, (2) normal-CP+MIB > normal-CP > ext-CP,
 * (3) higher signal_db (eps 0.05), (4) higher snr_db (eps 0.05), (5) lower khz, lower pci. */
int autoscan_cell_compare(const struct cell *a, const struct cell *b);

/* Select best valid cell from cells[0..n-1]. Returns 0 or -ENOENT if none valid. */
int autoscan_select_best_cell(const struct cell *cells, int n, int *best_idx_out);

/* Determine effective LTE band number (preferring SIB1 band, JP B41 2545..2645 MHz, or band lookup). */
uint8_t autoscan_effective_band(const struct cell *c);

typedef struct {
	int (*scan_ranges)(const int32_t (*ranges)[2], int nranges, int shifts,
	                   struct cell *out, int max, void *ctx, bool *cancelled_out);
	int (*save_prefs)(const etws_lock_prefs_t *prefs, void *ctx);
	void *ctx;
} autoscan_ops_t;

typedef enum {
	AUTOSCAN_RES_SELECTED = 0,   /* >=1 cell found, saved & selected */
	AUTOSCAN_RES_FALLBACK_SAVED, /* 0 cells (or scan error), fell back to prior saved_khz */
	AUTOSCAN_RES_FALLBACK_FIXED, /* 0 cells (or scan error), fell back to fixed_khz */
	AUTOSCAN_RES_NO_TARGET,      /* 0 cells (or scan error) and no fallback */
	AUTOSCAN_RES_CANCELLED,      /* aborted by user input */
} autoscan_result_t;

typedef struct {
	autoscan_result_t result;
	int cells_found;    /* >= 0 on scan success; 0 if scan_ranges failed */
	int best_idx;
	struct cell best_cell;
	int32_t lock_khz;
	int16_t lock_pci;
	bool prefs_updated;
	int save_err;
	int scan_err;
} autoscan_outcome_t;

typedef enum {
	AUTOSCAN_BOOT_SHELL = 0,
	AUTOSCAN_BOOT_FIXED,
	AUTOSCAN_BOOT_AUTOSCAN,
} autoscan_boot_action_t;

/* Execute JP band autoscan via injectable ops, rank cells, update/persist prefs, or fall back cleanly. */
int autoscan_execute(const autoscan_ops_t *ops, bool xtal_calibrated, int shifts,
                     struct cell *cell_buf, int max_cells,
                     etws_lock_prefs_t *prefs, autoscan_outcome_t *outcome);

/* Decide boot behavior from monitor_enable and persisted lock preferences. */
autoscan_boot_action_t autoscan_resolve_boot_target(bool monitor_enable,
                                                    const etws_lock_prefs_t *prefs,
                                                    int32_t *out_khz, int *out_pci);

/* Resolve fallback lock target from persisted lock preferences (saved_khz -> fixed_khz -> none).
 * Returns AUTOSCAN_RES_FALLBACK_SAVED, AUTOSCAN_RES_FALLBACK_FIXED, or AUTOSCAN_RES_NO_TARGET. */
autoscan_result_t autoscan_resolve_fallback_target(const etws_lock_prefs_t *prefs,
                                                   int32_t *out_khz, int16_t *out_pci);

#ifdef __cplusplus
}
#endif

#endif /* AUTOSCAN_H_ */
