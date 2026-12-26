/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Japanese major LTE band metadata, adaptive autoscan ordering, cell ranking, and boot target resolution. */
#include "autoscan.h"

#include <errno.h>
#include <math.h>
#include <string.h>

/* Placed in flash .rodata (0 B internal DRAM). */
static const jp_lte_band_t k_jp_bands[] = {
	{
		.band = 41,
		.name = "B41 (JP AXGP/WiMAX2+)",
		.tdd = true,
		.hw_supported = true,
		.dl_lo_khz = 2545000,
		.dl_hi_khz = 2645000,
		.scan_lo_khz = 2545000,
		.scan_hi_khz = 2645000,
		.note = "SoftBank/WCP AXGP, UQ/au WiMAX 2+ (JP BWA 2545-2645 MHz; Direct VCO; TDD, no XTAL cal)",
	},
	{
		.band = 1,
		.name = "B1 (IMT 2.1GHz)",
		.tdd = false,
		.hw_supported = true,
		.dl_lo_khz = 2110000,
		.dl_hi_khz = 2170000,
		.scan_lo_khz = 2110000,
		.scan_hi_khz = 2170000,
		.note = "NTT Docomo (2110-2130), SoftBank (2130-2150), au/KDDI (2150-2170); 5/6 LO divider; FDD calibrates xtal_ok",
	},
	{
		.band = 3,
		.name = "B3/B9 (1.8GHz upper)",
		.tdd = false,
		.hw_supported = true,
		.dl_lo_khz = 1805000,
		.dl_hi_khz = 1880000,
		.scan_lo_khz = 1840000,
		.scan_hi_khz = 1880000,
		.note = "SoftBank (1844.9-1859.9), NTT Docomo (1860-1880); partial via 5/6 LO divider (1842+ MHz qualified Plan B VCO)",
	},
	{
		.band = 3,
		.name = "B3 (1.8GHz lower <1840MHz)",
		.tdd = false,
		.hw_supported = false,
		.dl_lo_khz = 1805000,
		.dl_hi_khz = 1839900,
		.scan_lo_khz = 0,
		.scan_hi_khz = 0,
		.note = "au/KDDI (1805-1825), Rakuten Mobile (1825-1845, center ~1835.0); IMPOSSIBLE below 1840 MHz VCO+divider floor",
	},
	{
		.band = 8,
		.name = "B8 (900MHz)",
		.tdd = false,
		.hw_supported = false,
		.dl_lo_khz = 925000,
		.dl_hi_khz = 960000,
		.scan_lo_khz = 0,
		.scan_hi_khz = 0,
		.note = "SoftBank; IMPOSSIBLE: sub-1 GHz below ESP32-S3 2.4 GHz RF front-end & 1840 MHz PLL floor",
	},
	{
		.band = 18,
		.name = "B18 (800MHz)",
		.tdd = false,
		.hw_supported = false,
		.dl_lo_khz = 860000,
		.dl_hi_khz = 875000,
		.scan_lo_khz = 0,
		.scan_hi_khz = 0,
		.note = "au/KDDI; IMPOSSIBLE: sub-1 GHz below ESP32-S3 1840 MHz PLL/RF floor",
	},
	{
		.band = 19,
		.name = "B19 (800MHz)",
		.tdd = false,
		.hw_supported = false,
		.dl_lo_khz = 875000,
		.dl_hi_khz = 890000,
		.scan_lo_khz = 0,
		.scan_hi_khz = 0,
		.note = "NTT Docomo; IMPOSSIBLE: sub-1 GHz below ESP32-S3 1840 MHz PLL/RF floor",
	},
	{
		.band = 26,
		.name = "B26 (800MHz)",
		.tdd = false,
		.hw_supported = false,
		.dl_lo_khz = 859000,
		.dl_hi_khz = 894000,
		.scan_lo_khz = 0,
		.scan_hi_khz = 0,
		.note = "au/KDDI; IMPOSSIBLE: sub-1 GHz below ESP32-S3 1840 MHz PLL/RF floor",
	},
	{
		.band = 28,
		.name = "B28 (700MHz APT)",
		.tdd = false,
		.hw_supported = false,
		.dl_lo_khz = 758000,
		.dl_hi_khz = 803000,
		.scan_lo_khz = 0,
		.scan_hi_khz = 0,
		.note = "Docomo, au, SoftBank, Rakuten; IMPOSSIBLE: sub-1 GHz below ESP32-S3 1840 MHz PLL/RF floor",
	},
	{
		.band = 11,
		.name = "B11 (1.5GHz lower)",
		.tdd = false,
		.hw_supported = false,
		.dl_lo_khz = 1475900,
		.dl_hi_khz = 1495900,
		.scan_lo_khz = 0,
		.scan_hi_khz = 0,
		.note = "au/SoftBank; IMPOSSIBLE: 1.5 GHz below ESP32-S3 1840 MHz 5/6 LO divider floor",
	},
	{
		.band = 21,
		.name = "B21 (1.5GHz upper)",
		.tdd = false,
		.hw_supported = false,
		.dl_lo_khz = 1495900,
		.dl_hi_khz = 1510900,
		.scan_lo_khz = 0,
		.scan_hi_khz = 0,
		.note = "NTT Docomo; IMPOSSIBLE: 1.5 GHz below ESP32-S3 1840 MHz 5/6 LO divider floor",
	},
	{
		.band = 42,
		.name = "B42 (3.5GHz TDD)",
		.tdd = true,
		.hw_supported = false,
		.dl_lo_khz = 3400000,
		.dl_hi_khz = 3600000,
		.scan_lo_khz = 0,
		.scan_hi_khz = 0,
		.note = "Docomo, au, SoftBank; IMPOSSIBLE: 3.5 GHz above ESP32-S3 Wi-Fi VCO upper limit (~2690-2780 MHz)",
	},
};

/* Fallback band table matching TS 36.101 / bands.c so autoscan.c links cleanly even without bands.c. */
static uint8_t fallback_band_lookup(int32_t khz, bool tdd)
{
	static const struct {
		uint8_t band;
		uint16_t lo, hi;
		bool tdd;
	} lte_bands[] = {
		{3, 18050, 18800, false}, {2, 19300, 19900, false}, {25, 19300, 19950, false},
		{70, 19950, 20200, false}, {1, 21100, 21700, false}, {4, 21100, 21550, false},
		{66, 21100, 22000, false}, {23, 21800, 22000, false},
		{30, 23500, 23600, false}, {7, 26200, 26900, false},
		{9, 18449, 18799, false}, {10, 21100, 21700, false}, {65, 21100, 22000, false},
		{69, 25700, 26200, false},
		{38, 25700, 26200, true}, {40, 23000, 24000, true}, {41, 24960, 26900, true},
		{33, 19000, 19200, true}, {34, 20100, 20250, true}, {35, 18500, 19100, true},
		{36, 19300, 19900, true}, {37, 19100, 19300, true}, {39, 18800, 19200, true},
		{53, 24835, 24950, true},
	};
	for (size_t i = 0; i < sizeof(lte_bands) / sizeof(lte_bands[0]); i++) {
		if (lte_bands[i].tdd == tdd &&
		    khz >= (int32_t)lte_bands[i].lo * 100 &&
		    khz <= (int32_t)lte_bands[i].hi * 100) {
			return lte_bands[i].band;
		}
	}
	return 0;
}

const jp_lte_band_t *autoscan_jp_bands(size_t *count_out)
{
	if (count_out) *count_out = sizeof(k_jp_bands) / sizeof(k_jp_bands[0]);
	return k_jp_bands;
}

size_t autoscan_jp_scan_ranges(bool xtal_calibrated, int32_t ranges[][2],
                               uint8_t band_ids[], size_t max_ranges)
{
	if (!ranges || max_ranges == 0U) return 0U;

	static const struct {
		uint8_t band;
		int32_t lo_khz;
		int32_t hi_khz;
	} fdd_first[3] = {
		{1,  2110000, 2170000},
		{3,  1840000, 1880000},
		{41, 2545000, 2645000},
	}, b41_first[3] = {
		{41, 2545000, 2645000},
		{1,  2110000, 2170000},
		{3,  1840000, 1880000},
	};

	const size_t n = max_ranges < 3U ? max_ranges : 3U;
	for (size_t i = 0; i < n; i++) {
		uint8_t b = xtal_calibrated ? b41_first[i].band : fdd_first[i].band;
		ranges[i][0] = xtal_calibrated ? b41_first[i].lo_khz : fdd_first[i].lo_khz;
		ranges[i][1] = xtal_calibrated ? b41_first[i].hi_khz : fdd_first[i].hi_khz;
		if (band_ids) band_ids[i] = b;
	}
	return n;
}

bool autoscan_cell_is_valid(const struct cell *c)
{
	if (!c) return false;
	if (c->khz < ETWS_LOCK_KHZ_MIN || c->khz > ETWS_LOCK_KHZ_MAX) return false;
	if (c->pci < 0 || c->pci > 503) return false;
	if (!isfinite(c->signal_db) || !isfinite(c->snr_db)) return false;
	return true;
}

static int cell_cp_mib_tier(const struct cell *c)
{
	const bool normal_cp = (c->layout == CS_FDD_NORMAL || c->layout == CS_TDD_NORMAL);
	if (!normal_cp) return 1;
	return (c->nprb > 0) ? 3 : 2;
}

int autoscan_cell_compare(const struct cell *a, const struct cell *b)
{
	const bool va = autoscan_cell_is_valid(a);
	const bool vb = autoscan_cell_is_valid(b);
	if (va != vb) return va ? 1 : -1;
	if (!va && !vb) return 0;

	const int ta = cell_cp_mib_tier(a);
	const int tb = cell_cp_mib_tier(b);
	if (ta != tb) return (ta > tb) ? 1 : -1;

	const float sig_diff = a->signal_db - b->signal_db;
	if (fabsf(sig_diff) >= 0.05f) {
		return (sig_diff > 0.0f) ? 1 : -1;
	}

	const float snr_diff = a->snr_db - b->snr_db;
	if (fabsf(snr_diff) >= 0.05f) {
		return (snr_diff > 0.0f) ? 1 : -1;
	}

	if (a->khz != b->khz) return (a->khz < b->khz) ? 1 : -1;
	if (a->pci != b->pci) return (a->pci < b->pci) ? 1 : -1;
	return 0;
}

int autoscan_select_best_cell(const struct cell *cells, int n, int *best_idx_out)
{
	if (!cells || n <= 0) return -ENOENT;

	int best = -1;
	for (int i = 0; i < n; i++) {
		if (!autoscan_cell_is_valid(&cells[i])) continue;
		if (best < 0 || autoscan_cell_compare(&cells[i], &cells[best]) > 0) {
			best = i;
		}
	}
	if (best < 0) return -ENOENT;
	if (best_idx_out) *best_idx_out = best;
	return 0;
}

uint8_t autoscan_effective_band(const struct cell *c)
{
	if (!c) return 0;
	if (c->sib1 && c->si.band > 0 && c->si.band < 64) {
		return (uint8_t)c->si.band;
	}
	if (c->khz >= 2545000 && c->khz <= 2645000) {
		return 41;
	}
	if (c->band > 0 && c->band < 255) {
		return (uint8_t)c->band;
	}
	return fallback_band_lookup(c->khz, c->layout >= CS_TDD_NORMAL);
}

int autoscan_execute(const autoscan_ops_t *ops, bool xtal_calibrated, int shifts,
                     struct cell *cell_buf, int max_cells,
                     etws_lock_prefs_t *prefs, autoscan_outcome_t *outcome)
{
	if (outcome) {
		memset(outcome, 0, sizeof(*outcome));
		outcome->best_idx = -1;
		outcome->lock_pci = -1;
		outcome->best_cell.pci = -1;
	}
	if (!ops || !ops->scan_ranges || !cell_buf || max_cells <= 0 || !prefs || !outcome) {
		return -EINVAL;
	}

	int32_t ranges[3][2];
	uint8_t band_ids[3];
	const size_t nranges = autoscan_jp_scan_ranges(xtal_calibrated, ranges, band_ids, 3U);

	bool cancelled = false;
	int n = ops->scan_ranges((const int32_t (*)[2])ranges, (int)nranges, shifts,
	                         cell_buf, max_cells, ops->ctx, &cancelled);

	if (cancelled) {
		outcome->result = AUTOSCAN_RES_CANCELLED;
		outcome->cells_found = 0;
		return 0;
	}

	if (n < 0) {
		outcome->scan_err = n;
		outcome->cells_found = 0;
	} else {
		if (n > max_cells) n = max_cells;
		outcome->cells_found = n;

		int best_idx = -1;
		if (autoscan_select_best_cell(cell_buf, n, &best_idx) == 0) {
			const struct cell *best = &cell_buf[best_idx];
			outcome->result = AUTOSCAN_RES_SELECTED;
			outcome->best_idx = best_idx;
			outcome->best_cell = *best;
			outcome->lock_khz = best->khz;
			outcome->lock_pci = -1;

			prefs->has_saved = true;
			prefs->saved_khz = best->khz;
			prefs->saved_pci = (int16_t)best->pci;
			prefs->saved_band = autoscan_effective_band(best);
			prefs->saved_signal_db = best->signal_db;
			prefs->saved_snr_db = best->snr_db;
			prefs->scan_count++;
			etws_lock_prefs_sanitize(prefs);
			outcome->prefs_updated = true;

			if (ops->save_prefs) {
				outcome->save_err = ops->save_prefs(prefs, ops->ctx);
			}
			return 0;
		}
	}

	/* 0 cells, no valid cells, or scan error: preserve saved_* and walk fallback chain. */
	outcome->result = autoscan_resolve_fallback_target(prefs, &outcome->lock_khz, &outcome->lock_pci);
	return 0;
}

autoscan_result_t autoscan_resolve_fallback_target(const etws_lock_prefs_t *prefs,
                                                   int32_t *out_khz, int16_t *out_pci)
{
	if (out_khz) *out_khz = 0;
	if (out_pci) *out_pci = -1;
	if (!prefs) return AUTOSCAN_RES_NO_TARGET;

	if (prefs->has_saved &&
	    prefs->saved_khz >= ETWS_LOCK_KHZ_MIN &&
	    prefs->saved_khz <= ETWS_LOCK_KHZ_MAX) {
		if (out_khz) *out_khz = prefs->saved_khz;
		if (out_pci) *out_pci = -1;
		return AUTOSCAN_RES_FALLBACK_SAVED;
	}
	if (prefs->fixed_khz >= ETWS_LOCK_KHZ_MIN &&
	    prefs->fixed_khz <= ETWS_LOCK_KHZ_MAX) {
		if (out_khz) *out_khz = prefs->fixed_khz;
		if (out_pci) {
			*out_pci = (prefs->fixed_pci >= 0 && prefs->fixed_pci <= 503)
			           ? prefs->fixed_pci : -1;
		}
		return AUTOSCAN_RES_FALLBACK_FIXED;
	}
	return AUTOSCAN_RES_NO_TARGET;
}

autoscan_boot_action_t autoscan_resolve_boot_target(bool monitor_enable,
                                                    const etws_lock_prefs_t *prefs,
                                                    int32_t *out_khz, int *out_pci)
{
	if (out_khz) *out_khz = 0;
	if (out_pci) *out_pci = -1;
	if (!monitor_enable || !prefs) return AUTOSCAN_BOOT_SHELL;

	if (prefs->mode == ETWS_LOCK_MODE_FIXED) {
		if (prefs->fixed_khz < ETWS_LOCK_KHZ_MIN || prefs->fixed_khz > ETWS_LOCK_KHZ_MAX) {
			return AUTOSCAN_BOOT_SHELL;
		}
		if (out_khz) *out_khz = prefs->fixed_khz;
		if (out_pci) {
			*out_pci = (prefs->fixed_pci >= 0 && prefs->fixed_pci <= 503)
			           ? (int)prefs->fixed_pci : -1;
		}
		return AUTOSCAN_BOOT_FIXED;
	}

	return AUTOSCAN_BOOT_AUTOSCAN;
}
