/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * Independent black-box acceptance & regression tests for JP LTE Auto Scan & Fixed Lock:
 *   1. JP band coverage & hardware constraints (R3)
 *   2. Strongest cell selection, CP/MIB tiers, NaN/Inf/bounds & effective band
 *   3. Power-on autoscan -> select -> persist -> lock -> multi-location update (R1)
 *   4. Zero-cell / scan-error fallback & cancel safety
 *   5. Fixed-frequency lock mode switching, sanitize, reset & NVS isolation (R2)
 *   6. OLED meter integration under autoscan & fixed flows
 */
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "autoscan.h"
#include "etws_config.h"
#include "oled_meter.h"
#include "test_assert.h"

static struct cell make_cell(int32_t khz, int pci, enum cs_layout layout, int nprb,
                             float signal_db, float snr_db)
{
	struct cell c;
	memset(&c, 0, sizeof(c));
	c.khz = khz;
	c.pci = pci;
	c.layout = layout;
	c.nprb = nprb;
	c.signal_db = signal_db;
	c.snr_db = snr_db;
	return c;
}

static bool fb_px(const uint8_t fb[64][16], int x, int y)
{
	if ((unsigned)x >= 128U || (unsigned)y >= 64U) return false;
	return ((fb[y][x >> 3] >> (x & 7)) & 1U) != 0U;
}

static size_t count_lit_pixels_rect(const uint8_t fb[64][16], int x_lo, int x_hi, int y_lo, int y_hi)
{
	size_t lit = 0;
	for (int y = y_lo; y <= y_hi; y++) {
		for (int x = x_lo; x <= x_hi; x++) {
			if (fb_px(fb, x, y)) lit++;
		}
	}
	return lit;
}

/* ---- 1. JP Band Coverage & Hardware Constraints (R3) ---- */
static void test_jp_band_coverage_and_constraints(void)
{
	size_t count = 0;
	const jp_lte_band_t *bands = autoscan_jp_bands(&count);
	TEST_CHECK(bands != NULL);
	TEST_CHECK(count >= 12U);
	TEST_CHECK(autoscan_jp_bands(NULL) == bands);

	bool seen_b41 = false;
	bool seen_b1 = false;
	bool seen_b3_upper = false;
	bool seen_b3_lower = false;
	bool seen_b8 = false;
	bool seen_b18 = false;
	bool seen_b19 = false;
	bool seen_b26 = false;
	bool seen_b28 = false;
	bool seen_b11 = false;
	bool seen_b21 = false;
	bool seen_b42 = false;

	for (size_t i = 0; i < count; i++) {
		const jp_lte_band_t *b = &bands[i];
		TEST_CHECK(b->name != NULL && b->name[0] != '\0');
		TEST_CHECK(b->note != NULL && b->note[0] != '\0');
		TEST_CHECK(b->dl_lo_khz > 0 && b->dl_hi_khz >= b->dl_lo_khz);

		if (b->band == 41 && b->hw_supported) {
			seen_b41 = true;
			TEST_CHECK(b->tdd);
			TEST_EQ_INT(b->scan_lo_khz, 2545000);
			TEST_EQ_INT(b->scan_hi_khz, 2645000);
		} else if (b->band == 1 && b->hw_supported) {
			seen_b1 = true;
			TEST_CHECK(!b->tdd);
			TEST_EQ_INT(b->scan_lo_khz, 2110000);
			TEST_EQ_INT(b->scan_hi_khz, 2170000);
		} else if (b->band == 3 && b->hw_supported) {
			seen_b3_upper = true;
			TEST_CHECK(!b->tdd);
			TEST_EQ_INT(b->scan_lo_khz, 1840000);
			TEST_EQ_INT(b->scan_hi_khz, 1880000);
			TEST_CONTAINS(b->note, "SoftBank");
			TEST_CONTAINS(b->note, "Docomo");
		} else {
			TEST_CHECK(!b->hw_supported);
			TEST_EQ_INT(b->scan_lo_khz, 0);
			TEST_EQ_INT(b->scan_hi_khz, 0);
			if (b->band == 3) {
				seen_b3_lower = true;
				TEST_CHECK(b->dl_hi_khz < 1840000);
				TEST_CONTAINS(b->note, "1835");
			} else if (b->band == 8) {
				seen_b8 = true;
			} else if (b->band == 18) {
				seen_b18 = true;
			} else if (b->band == 19) {
				seen_b19 = true;
			} else if (b->band == 26) {
				seen_b26 = true;
			} else if (b->band == 28) {
				seen_b28 = true;
			} else if (b->band == 11) {
				seen_b11 = true;
			} else if (b->band == 21) {
				seen_b21 = true;
			} else if (b->band == 42) {
				seen_b42 = true;
				TEST_CHECK(b->tdd);
			}
		}
	}

	TEST_CHECK(seen_b41 && seen_b1 && seen_b3_upper && seen_b3_lower);
	TEST_CHECK(seen_b8 && seen_b18 && seen_b19 && seen_b26 && seen_b28);
	TEST_CHECK(seen_b11 && seen_b21 && seen_b42);

	/* Crystal-uncalibrated order: FDD first (B1 -> B3 -> B41) */
	int32_t ranges[3][2] = {{0}};
	uint8_t band_ids[3] = {0};
	size_t n = autoscan_jp_scan_ranges(false, ranges, band_ids, 3U);
	TEST_EQ_U32((uint32_t)n, 3U);
	TEST_EQ_INT(band_ids[0], 1);
	TEST_EQ_INT(ranges[0][0], 2110000);
	TEST_EQ_INT(ranges[0][1], 2170000);
	TEST_EQ_INT(band_ids[1], 3);
	TEST_EQ_INT(ranges[1][0], 1840000);
	TEST_EQ_INT(ranges[1][1], 1880000);
	TEST_EQ_INT(band_ids[2], 41);
	TEST_EQ_INT(ranges[2][0], 2545000);
	TEST_EQ_INT(ranges[2][1], 2645000);

	/* Crystal-calibrated order: B41 -> B1 -> B3 */
	n = autoscan_jp_scan_ranges(true, ranges, band_ids, 3U);
	TEST_EQ_U32((uint32_t)n, 3U);
	TEST_EQ_INT(band_ids[0], 41);
	TEST_EQ_INT(ranges[0][0], 2545000);
	TEST_EQ_INT(ranges[0][1], 2645000);
	TEST_EQ_INT(band_ids[1], 1);
	TEST_EQ_INT(ranges[1][0], 2110000);
	TEST_EQ_INT(ranges[1][1], 2170000);
	TEST_EQ_INT(band_ids[2], 3);
	TEST_EQ_INT(ranges[2][0], 1840000);
	TEST_EQ_INT(ranges[2][1], 1880000);

	/* Boundary parameters */
	TEST_EQ_U32((uint32_t)autoscan_jp_scan_ranges(false, NULL, band_ids, 3U), 0U);
	TEST_EQ_U32((uint32_t)autoscan_jp_scan_ranges(false, ranges, NULL, 0U), 0U);
	TEST_EQ_U32((uint32_t)autoscan_jp_scan_ranges(false, ranges, NULL, 2U), 2U);
}

/* ---- 2. Strongest Cell Selection & Edge Cases ---- */
static void test_cell_selection_and_edge_cases(void)
{
	/* Validity checks */
	struct cell valid = make_cell(2550600, 331, CS_TDD_NORMAL, 100, -45.0f, 12.0f);
	TEST_CHECK(autoscan_cell_is_valid(&valid));
	TEST_CHECK(!autoscan_cell_is_valid(NULL));

	struct cell bad_lo = valid; bad_lo.khz = 1839900;
	struct cell bad_hi = valid; bad_hi.khz = 2780100;
	struct cell bad_pci_neg = valid; bad_pci_neg.pci = -1;
	struct cell bad_pci_hi = valid; bad_pci_hi.pci = 504;
	struct cell bad_nan_sig = valid; bad_nan_sig.signal_db = NAN;
	struct cell bad_inf_snr = valid; bad_inf_snr.snr_db = INFINITY;
	struct cell bad_ninf_sig = valid; bad_ninf_sig.signal_db = -INFINITY;
	TEST_CHECK(!autoscan_cell_is_valid(&bad_lo));
	TEST_CHECK(!autoscan_cell_is_valid(&bad_hi));
	TEST_CHECK(!autoscan_cell_is_valid(&bad_pci_neg));
	TEST_CHECK(!autoscan_cell_is_valid(&bad_pci_hi));
	TEST_CHECK(!autoscan_cell_is_valid(&bad_nan_sig));
	TEST_CHECK(!autoscan_cell_is_valid(&bad_inf_snr));
	TEST_CHECK(!autoscan_cell_is_valid(&bad_ninf_sig));

	/* CP & MIB tier precedence over signal_db */
	struct cell norm_mib = make_cell(2550600, 10, CS_TDD_NORMAL, 100, -55.0f, 6.0f);
	struct cell norm_nomib = make_cell(2140000, 20, CS_FDD_NORMAL, 0, -15.0f, 20.0f);
	struct cell ext_mib = make_cell(2110000, 30, CS_FDD_EXT, 100, -10.0f, 25.0f);
	TEST_CHECK(autoscan_cell_compare(&norm_mib, &norm_nomib) > 0);
	TEST_CHECK(autoscan_cell_compare(&norm_nomib, &norm_mib) < 0);
	TEST_CHECK(autoscan_cell_compare(&norm_nomib, &ext_mib) > 0);
	TEST_CHECK(autoscan_cell_compare(&norm_mib, &ext_mib) > 0);
	TEST_CHECK(autoscan_cell_compare(&norm_mib, &bad_nan_sig) > 0);
	TEST_CHECK(autoscan_cell_compare(&bad_nan_sig, &bad_inf_snr) == 0);

	/* Primary signal_db ranking */
	struct cell sig_hi = make_cell(2550600, 50, CS_TDD_NORMAL, 100, -40.0f, 8.0f);
	struct cell sig_lo = make_cell(2140000, 10, CS_FDD_NORMAL, 100, -40.2f, 18.0f);
	TEST_CHECK(autoscan_cell_compare(&sig_hi, &sig_lo) > 0);

	/* SNR tie-break when signal_db within 0.05 dB */
	struct cell snr_hi = make_cell(2550600, 50, CS_TDD_NORMAL, 100, -40.03f, 15.0f);
	struct cell snr_lo = make_cell(2140000, 10, CS_FDD_NORMAL, 100, -40.00f, 12.0f);
	TEST_CHECK(autoscan_cell_compare(&snr_hi, &snr_lo) > 0);

	/* Deterministic lower khz then lower pci tie-break */
	struct cell tie_khz_lo = make_cell(1860000, 99, CS_FDD_NORMAL, 100, -40.00f, 12.01f);
	struct cell tie_khz_hi = make_cell(2140000, 10, CS_FDD_NORMAL, 100, -40.02f, 12.02f);
	TEST_CHECK(autoscan_cell_compare(&tie_khz_lo, &tie_khz_hi) > 0);

	struct cell tie_pci_lo = make_cell(2140000, 5, CS_FDD_NORMAL, 100, -40.00f, 12.00f);
	struct cell tie_pci_hi = make_cell(2140000, 6, CS_FDD_NORMAL, 100, -40.00f, 12.00f);
	TEST_CHECK(autoscan_cell_compare(&tie_pci_lo, &tie_pci_hi) > 0);
	TEST_EQ_INT(autoscan_cell_compare(&tie_pci_lo, &tie_pci_lo), 0);

	/* Selection ignores invalid cells even with extreme signal_db */
	struct cell pool[5] = {
		bad_nan_sig,
		ext_mib,
		norm_nomib,
		norm_mib,
		make_cell(2140000, 42, CS_FDD_NORMAL, 100, -42.0f, 11.0f),
	};
	pool[0].signal_db = NAN;
	int best_idx = -1;
	TEST_EQ_INT(autoscan_select_best_cell(pool, 5, &best_idx), 0);
	TEST_EQ_INT(best_idx, 4);

	struct cell all_bad[2] = {bad_lo, bad_inf_snr};
	TEST_EQ_INT(autoscan_select_best_cell(all_bad, 2, &best_idx), -ENOENT);
	TEST_EQ_INT(autoscan_select_best_cell(pool, 0, &best_idx), -ENOENT);
	TEST_EQ_INT(autoscan_select_best_cell(NULL, 3, &best_idx), -ENOENT);

	/* Effective band mapping (JP B41 overlap at 2595 MHz & SIB1 override) */
	struct cell b41_2595 = make_cell(2595000, 10, CS_TDD_NORMAL, 100, -50.0f, 10.0f);
	TEST_EQ_INT(autoscan_effective_band(&b41_2595), 41);

	struct cell b1_cell = make_cell(2140000, 11, CS_FDD_NORMAL, 100, -50.0f, 10.0f);
	TEST_EQ_INT(autoscan_effective_band(&b1_cell), 1);

	struct cell b3_cell = make_cell(1860000, 12, CS_FDD_NORMAL, 100, -50.0f, 10.0f);
	TEST_EQ_INT(autoscan_effective_band(&b3_cell), 3);

	struct cell sib1_override = make_cell(1850000, 13, CS_FDD_NORMAL, 100, -50.0f, 10.0f);
	sib1_override.sib1 = true;
	sib1_override.si.band = 9;
	TEST_EQ_INT(autoscan_effective_band(&sib1_override), 9);

	TEST_EQ_INT(autoscan_effective_band(NULL), 0);
}

/* ---- Mock autoscan harness ---- */
typedef struct {
	int scan_calls;
	int save_calls;
	int last_nranges;
	int32_t last_ranges[4][2];
	int last_shifts;
	int return_rc;
	bool cancel_scan;
	int save_return_rc;
	const struct cell *mock_cells;
	int mock_count;
} mock_autoscan_ctx_t;

static int mock_scan_ranges(const int32_t (*ranges)[2], int nranges, int shifts,
                            struct cell *out, int max, void *ctx, bool *cancelled_out)
{
	mock_autoscan_ctx_t *m = (mock_autoscan_ctx_t *)ctx;
	m->scan_calls++;
	m->last_nranges = nranges;
	m->last_shifts = shifts;
	for (int i = 0; i < nranges && i < 4; i++) {
		m->last_ranges[i][0] = ranges[i][0];
		m->last_ranges[i][1] = ranges[i][1];
	}
	if (m->cancel_scan) {
		if (cancelled_out) *cancelled_out = true;
		return 0;
	}
	if (cancelled_out) *cancelled_out = false;
	if (m->return_rc < 0) return m->return_rc;
	int n = m->mock_count < max ? m->mock_count : max;
	for (int i = 0; i < n; i++) out[i] = m->mock_cells[i];
	return n;
}

static int mock_save_prefs(const etws_lock_prefs_t *prefs, void *ctx)
{
	mock_autoscan_ctx_t *m = (mock_autoscan_ctx_t *)ctx;
	m->save_calls++;
	if (m->save_return_rc != 0) return m->save_return_rc;
	return etws_lock_prefs_save(prefs);
}

/* ---- 3. Power-On Auto Scan -> Update -> Persist -> Multi-Location Update (R1) ---- */
static void test_autoscan_boot_persist_and_multilocation(void)
{
	TEST_EQ_INT(etws_config_erase_nvs(), 0);

	etws_lock_prefs_t prefs;
	etws_lock_prefs_init_defaults(&prefs);
	TEST_EQ_INT(etws_lock_prefs_load(&prefs), -ENOENT);
	TEST_EQ_INT(prefs.mode, ETWS_LOCK_MODE_AUTOSCAN);
	TEST_EQ_INT(prefs.fixed_khz, 2550600);
	TEST_CHECK(!prefs.has_saved);

	int32_t target_khz = 0;
	int target_pci = -1;
	TEST_EQ_INT(autoscan_resolve_boot_target(true, &prefs, &target_khz, &target_pci),
	            AUTOSCAN_BOOT_AUTOSCAN);

	/* Boot 1 (Location A): Band 41 2550.6 MHz strongest */
	const struct cell loc_a_cells[] = {
		make_cell(2140000, 101, CS_FDD_NORMAL, 100, -58.0f, 9.0f),
		make_cell(1860000, 202, CS_FDD_NORMAL, 50, -61.0f, 8.0f),
		make_cell(2550600, 331, CS_TDD_NORMAL, 100, -41.5f, 14.2f),
		make_cell(2595000, 400, CS_TDD_NORMAL, 0, -25.0f, 19.0f), /* no MIB */
	};
	mock_autoscan_ctx_t m = {
		.mock_cells = loc_a_cells,
		.mock_count = 4,
	};
	autoscan_ops_t ops = {
		.scan_ranges = mock_scan_ranges,
		.save_prefs = mock_save_prefs,
		.ctx = &m,
	};
	struct cell buf[SCAN_CELLS_MAX];
	autoscan_outcome_t outcome;

	TEST_EQ_INT(autoscan_execute(&ops, false, CS_SHIFTS_WIDE, buf, SCAN_CELLS_MAX,
	                             &prefs, &outcome), 0);
	TEST_EQ_INT(m.scan_calls, 1);
	TEST_EQ_INT(m.save_calls, 1);
	TEST_EQ_INT(m.last_nranges, 3);
	TEST_EQ_INT(m.last_ranges[0][0], 2110000); /* !xtal_calibrated => FDD first */
	TEST_EQ_INT(outcome.result, AUTOSCAN_RES_SELECTED);
	TEST_EQ_INT(outcome.cells_found, 4);
	TEST_EQ_INT(outcome.lock_khz, 2550600);
	TEST_EQ_INT(outcome.lock_pci, -1);
	TEST_EQ_INT(outcome.best_cell.pci, 331);
	TEST_CHECK(outcome.prefs_updated);
	TEST_EQ_INT(outcome.save_err, 0);

	/* Simulated reboot: reload from NVS into fresh struct */
	etws_lock_prefs_t rebooted;
	memset(&rebooted, 0xAA, sizeof(rebooted));
	etws_lock_prefs_init_defaults(&rebooted);
	TEST_EQ_INT(etws_lock_prefs_load(&rebooted), 0);
	TEST_CHECK(rebooted.has_saved);
	TEST_EQ_INT(rebooted.saved_khz, 2550600);
	TEST_EQ_INT(rebooted.saved_pci, 331);
	TEST_EQ_INT(rebooted.saved_band, 41);
	TEST_EQ_U32(rebooted.scan_count, 1U);
	TEST_EQ_INT(rebooted.mode, ETWS_LOCK_MODE_AUTOSCAN);

	/* Boot 2 (Location B): xtal calibrated (B41 first), Band 1 2140.0 MHz strongest */
	const struct cell loc_b_cells[] = {
		make_cell(2550600, 331, CS_TDD_NORMAL, 100, -63.0f, 5.5f),
		make_cell(2140000, 77, CS_FDD_NORMAL, 100, -37.2f, 16.4f),
		make_cell(1860000, 15, CS_FDD_NORMAL, 100, -49.0f, 11.0f),
	};
	m.mock_cells = loc_b_cells;
	m.mock_count = 3;
	TEST_EQ_INT(autoscan_execute(&ops, true, 3, buf, SCAN_CELLS_MAX,
	                             &rebooted, &outcome), 0);
	TEST_EQ_INT(m.last_ranges[0][0], 2545000); /* xtal_calibrated => B41 first */
	TEST_EQ_INT(outcome.result, AUTOSCAN_RES_SELECTED);
	TEST_EQ_INT(outcome.lock_khz, 2140000);
	TEST_EQ_INT(outcome.best_cell.pci, 77);

	etws_lock_prefs_t rebooted2;
	etws_lock_prefs_init_defaults(&rebooted2);
	TEST_EQ_INT(etws_lock_prefs_load(&rebooted2), 0);
	TEST_EQ_INT(rebooted2.saved_khz, 2140000);
	TEST_EQ_INT(rebooted2.saved_pci, 77);
	TEST_EQ_INT(rebooted2.saved_band, 1);
	TEST_CHECK(fabsf(rebooted2.saved_signal_db - (-37.2f)) < 0.01f);
	TEST_CHECK(fabsf(rebooted2.saved_snr_db - 16.4f) < 0.01f);
	TEST_EQ_U32(rebooted2.scan_count, 2U);

	/* Boot 3 (Location C): Band 3 1860.0 MHz strongest + save_prefs error (-EIO) */
	const struct cell loc_c_cells[] = {
		make_cell(1860000, 12, CS_FDD_NORMAL, 100, -39.0f, 13.0f),
	};
	m.mock_cells = loc_c_cells;
	m.mock_count = 1;
	m.save_return_rc = -EIO;
	TEST_EQ_INT(autoscan_execute(&ops, true, 3, buf, SCAN_CELLS_MAX,
	                             &rebooted2, &outcome), 0);
	TEST_EQ_INT(outcome.result, AUTOSCAN_RES_SELECTED);
	TEST_EQ_INT(outcome.save_err, -EIO);
	TEST_EQ_INT(outcome.lock_khz, 1860000);
	TEST_EQ_INT(rebooted2.saved_band, 3);
	TEST_EQ_U32(rebooted2.scan_count, 3U);

	/* Invalid arguments rejected cleanly */
	TEST_EQ_INT(autoscan_execute(NULL, false, 3, buf, 1, &rebooted2, &outcome), -EINVAL);
}

/* ---- 4. Zero-Cell / Scan-Error Fallback & Cancel Safety ---- */
static void test_fallback_and_cancel_safety(void)
{
	TEST_EQ_INT(etws_config_erase_nvs(), 0);

	/* Case A: With prior saved target in NVS */
	etws_lock_prefs_t prefs;
	etws_lock_prefs_init_defaults(&prefs);
	prefs.has_saved = true;
	prefs.saved_khz = 2140000;
	prefs.saved_pci = 77;
	prefs.saved_band = 1;
	prefs.scan_count = 2U;
	TEST_EQ_INT(etws_lock_prefs_save(&prefs), 0);

	mock_autoscan_ctx_t m = {0};
	autoscan_ops_t ops = {
		.scan_ranges = mock_scan_ranges,
		.save_prefs = mock_save_prefs,
		.ctx = &m,
	};
	struct cell buf[SCAN_CELLS_MAX];
	autoscan_outcome_t outcome;

	/* 0 cells found preserves saved target and falls back */
	m.mock_count = 0;
	TEST_EQ_INT(autoscan_execute(&ops, true, 3, buf, SCAN_CELLS_MAX, &prefs, &outcome), 0);
	TEST_EQ_INT(outcome.result, AUTOSCAN_RES_FALLBACK_SAVED);
	TEST_EQ_INT(outcome.lock_khz, 2140000);
	TEST_CHECK(!outcome.prefs_updated);
	TEST_EQ_INT(m.save_calls, 0);

	/* Negative scan_ranges error (-EIO) preserves saved target */
	m.return_rc = -EIO;
	TEST_EQ_INT(autoscan_execute(&ops, true, 3, buf, SCAN_CELLS_MAX, &prefs, &outcome), 0);
	TEST_EQ_INT(outcome.result, AUTOSCAN_RES_FALLBACK_SAVED);
	TEST_EQ_INT(outcome.scan_err, -EIO);
	TEST_EQ_INT(outcome.lock_khz, 2140000);
	TEST_EQ_INT(m.save_calls, 0);

	etws_lock_prefs_t check_nvs;
	etws_lock_prefs_init_defaults(&check_nvs);
	TEST_EQ_INT(etws_lock_prefs_load(&check_nvs), 0);
	TEST_EQ_INT(check_nvs.saved_khz, 2140000);
	TEST_EQ_U32(check_nvs.scan_count, 2U);

	/* User cancel returns AUTOSCAN_RES_CANCELLED without mutating prefs or NVS */
	m.return_rc = 0;
	m.cancel_scan = true;
	TEST_EQ_INT(autoscan_execute(&ops, true, 3, buf, SCAN_CELLS_MAX, &prefs, &outcome), 0);
	TEST_EQ_INT(outcome.result, AUTOSCAN_RES_CANCELLED);
	TEST_CHECK(!outcome.prefs_updated);
	TEST_EQ_INT(m.save_calls, 0);
	TEST_EQ_INT(prefs.saved_khz, 2140000);
	TEST_EQ_U32(prefs.scan_count, 2U);

	/* Fallback target resolver after cancel uses saved_khz (saved -> fixed -> none) */
	int32_t fb_khz = 0;
	int16_t fb_pci = 0;
	TEST_EQ_INT(autoscan_resolve_fallback_target(&prefs, &fb_khz, &fb_pci),
	            AUTOSCAN_RES_FALLBACK_SAVED);
	TEST_EQ_INT(fb_khz, 2140000);
	TEST_EQ_INT(fb_pci, -1);

	/* Invalid saved_khz falls through to fixed_khz (valid PCI preserved, invalid PCI -> -1) */
	etws_lock_prefs_t bad_saved = prefs;
	bad_saved.saved_khz = 1000000;
	bad_saved.fixed_khz = 2550600;
	bad_saved.fixed_pci = 331;
	TEST_EQ_INT(autoscan_resolve_fallback_target(&bad_saved, &fb_khz, &fb_pci),
	            AUTOSCAN_RES_FALLBACK_FIXED);
	TEST_EQ_INT(fb_khz, 2550600);
	TEST_EQ_INT(fb_pci, 331);
	bad_saved.fixed_pci = 999;
	TEST_EQ_INT(autoscan_resolve_fallback_target(&bad_saved, &fb_khz, &fb_pci),
	            AUTOSCAN_RES_FALLBACK_FIXED);
	TEST_EQ_INT(fb_pci, -1);

	/* NULL pointers handled safely */
	TEST_EQ_INT(autoscan_resolve_fallback_target(NULL, &fb_khz, &fb_pci), AUTOSCAN_RES_NO_TARGET);
	TEST_EQ_INT(fb_khz, 0);
	TEST_EQ_INT(fb_pci, -1);
	TEST_EQ_INT(autoscan_resolve_fallback_target(&prefs, NULL, NULL), AUTOSCAN_RES_FALLBACK_SAVED);

	/* Case B: No prior saved target -> falls back to fixed_khz (2550.6 MHz) */
	TEST_EQ_INT(etws_config_erase_nvs(), 0);
	etws_lock_prefs_init_defaults(&prefs);
	m.cancel_scan = false;
	m.mock_count = 0;
	m.return_rc = 0;
	TEST_EQ_INT(autoscan_execute(&ops, false, CS_SHIFTS_WIDE, buf, SCAN_CELLS_MAX,
	                             &prefs, &outcome), 0);
	TEST_EQ_INT(outcome.result, AUTOSCAN_RES_FALLBACK_FIXED);
	TEST_EQ_INT(outcome.lock_khz, 2550600);
	TEST_EQ_INT(outcome.lock_pci, -1);

	/* Case C: No prior saved target and fixed_khz == 0 -> AUTOSCAN_RES_NO_TARGET */
	prefs.fixed_khz = 0;
	m.return_rc = -EIO;
	TEST_EQ_INT(autoscan_execute(&ops, false, CS_SHIFTS_WIDE, buf, SCAN_CELLS_MAX,
	                             &prefs, &outcome), 0);
	TEST_EQ_INT(outcome.result, AUTOSCAN_RES_NO_TARGET);
	TEST_EQ_INT(outcome.scan_err, -EIO);
	TEST_EQ_INT(outcome.lock_khz, 0);
	TEST_EQ_INT(outcome.lock_pci, -1);
}

/* ---- 5. Fixed-Frequency Lock Mode (R2) & NVS Isolation ---- */
static void test_fixed_mode_and_nvs_isolation(void)
{
	TEST_EQ_INT(etws_config_erase_nvs(), 0);

	/* Save existing ETWS cfg v1 blob alongside lock_prefs */
	etws_config_t cfg;
	etws_config_init_defaults(&cfg);
	snprintf(cfg.wifi_ssid, sizeof(cfg.wifi_ssid), "jp_etws_ap");
	snprintf(cfg.api_bearer, sizeof(cfg.api_bearer), "tok_secret_9988");
	TEST_EQ_INT(etws_config_save_nvs(&cfg), 0);

	/* Switch to FIXED mode at default 2550.6 MHz */
	etws_lock_prefs_t prefs;
	etws_lock_prefs_init_defaults(&prefs);
	prefs.mode = ETWS_LOCK_MODE_FIXED;
	prefs.fixed_khz = 2550600;
	prefs.fixed_pci = -1;
	TEST_EQ_INT(etws_lock_prefs_save(&prefs), 0);

	etws_lock_prefs_t loaded;
	etws_lock_prefs_init_defaults(&loaded);
	TEST_EQ_INT(etws_lock_prefs_load(&loaded), 0);
	TEST_EQ_INT(loaded.mode, ETWS_LOCK_MODE_FIXED);
	TEST_EQ_STR(etws_lock_mode_name(loaded.mode), "fixed");

	int32_t khz = 0;
	int pci = -1;
	TEST_EQ_INT(autoscan_resolve_boot_target(true, &loaded, &khz, &pci), AUTOSCAN_BOOT_FIXED);
	TEST_EQ_INT(khz, 2550600);
	TEST_EQ_INT(pci, -1);

	/* Custom fixed frequency 2140.0 MHz + PCI 120 */
	loaded.fixed_khz = 2140000;
	loaded.fixed_pci = 120;
	TEST_EQ_INT(etws_lock_prefs_save(&loaded), 0);
	etws_lock_prefs_init_defaults(&loaded);
	TEST_EQ_INT(etws_lock_prefs_load(&loaded), 0);
	TEST_EQ_INT(autoscan_resolve_boot_target(true, &loaded, &khz, &pci), AUTOSCAN_BOOT_FIXED);
	TEST_EQ_INT(khz, 2140000);
	TEST_EQ_INT(pci, 120);

	char summary[256];
	TEST_CHECK(etws_lock_prefs_format_summary(&loaded, summary, sizeof(summary)) > 0);
	TEST_CONTAINS(summary, "mode=fixed");
	TEST_CONTAINS(summary, "2140.0MHz(pci=120)");

	/* fixed_khz = 0 -> shell mode and fixed_pci sanitized to -1 */
	loaded.fixed_khz = 0;
	loaded.fixed_pci = 120;
	TEST_EQ_INT(etws_lock_prefs_save(&loaded), 0);
	TEST_EQ_INT(etws_lock_prefs_load(&loaded), 0);
	TEST_EQ_INT(loaded.fixed_pci, -1);
	TEST_EQ_INT(autoscan_resolve_boot_target(true, &loaded, &khz, &pci), AUTOSCAN_BOOT_SHELL);
	TEST_EQ_INT(khz, 0);
	TEST_EQ_INT(autoscan_resolve_boot_target(false, &loaded, &khz, &pci), AUTOSCAN_BOOT_SHELL);

	/* Toggle back to AUTOSCAN */
	loaded.mode = ETWS_LOCK_MODE_AUTOSCAN;
	loaded.fixed_khz = 2550600;
	TEST_EQ_INT(etws_lock_prefs_save(&loaded), 0);
	etws_lock_prefs_init_defaults(&loaded);
	TEST_EQ_INT(etws_lock_prefs_load(&loaded), 0);
	TEST_EQ_INT(loaded.mode, ETWS_LOCK_MODE_AUTOSCAN);
	TEST_EQ_STR(etws_lock_mode_name(loaded.mode), "autoscan");
	TEST_EQ_INT(autoscan_resolve_boot_target(true, &loaded, &khz, &pci),
	            AUTOSCAN_BOOT_AUTOSCAN);

	/* Sanitize bounds & NaN/Inf handling */
	etws_lock_prefs_t dirty = {
		.mode = (etws_lock_mode_t)99,
		.fixed_khz = 1200000,
		.fixed_pci = 999,
		.has_saved = true,
		.saved_khz = 3500000,
		.saved_pci = 50,
		.saved_band = 42,
		.saved_signal_db = NAN,
		.saved_snr_db = INFINITY,
		.scan_count = 4U,
	};
	etws_lock_prefs_sanitize(&dirty);
	TEST_EQ_INT(dirty.mode, ETWS_LOCK_MODE_AUTOSCAN);
	TEST_EQ_INT(dirty.fixed_khz, 2550600);
	TEST_EQ_INT(dirty.fixed_pci, -1);
	TEST_CHECK(!dirty.has_saved);
	TEST_EQ_INT(dirty.saved_khz, 0);
	TEST_EQ_INT(dirty.saved_pci, -1);
	TEST_EQ_INT(dirty.saved_band, 0);
	TEST_CHECK(isfinite(dirty.saved_signal_db));
	TEST_CHECK(isfinite(dirty.saved_snr_db));

	/* etws_lock_prefs_reset() clears lock_prefs only, preserving "cfg" v1 */
	TEST_EQ_INT(etws_lock_prefs_reset(), 0);
	TEST_EQ_INT(etws_lock_prefs_load(&loaded), -ENOENT);

	/* Corrupt magic/version returns -EBADMSG and preserves caller's existing struct */
	etws_lock_prefs_t sentinel = loaded;
	sentinel.fixed_khz = 2140000;
	etws_lock_prefs_host_corrupt_for_test(0xBAD00001U, 1U);
	TEST_EQ_INT(etws_lock_prefs_load(&sentinel), -EBADMSG);
	TEST_EQ_INT(sentinel.fixed_khz, 2140000);
	etws_lock_prefs_host_corrupt_for_test(0x4C4F434BU, 99U); /* valid magic, wrong version */
	TEST_EQ_INT(etws_lock_prefs_load(&sentinel), -EBADMSG);
	TEST_EQ_INT(sentinel.fixed_khz, 2140000);
	TEST_EQ_INT(etws_lock_prefs_reset(), 0);

	etws_config_t cfg_reloaded;
	etws_config_init_defaults(&cfg_reloaded);
	TEST_EQ_INT(etws_config_load_nvs(&cfg_reloaded), 0);
	TEST_EQ_STR(cfg_reloaded.wifi_ssid, "jp_etws_ap");
}

/* ---- 6. OLED Meter Integration ---- */
static void test_oled_autoscan_and_fixed_integration(void)
{
	oled_meter_init_host();
	TEST_CHECK(oled_meter_ready());

	uint8_t fb_splash_auto[64][16];
	uint8_t fb_splash_xtal[64][16];
	uint8_t fb_prog0[64][16];
	uint8_t fb_prog50[64][16];
	uint8_t fb_prog100[64][16];
	uint8_t fb_atom_ok[64][16];
	uint8_t fb_atom_ng[64][16];
	uint8_t fb_done_empty[64][16];
	uint8_t fb_done_b41[64][16];
	uint8_t fb_done_b1[64][16];
	uint8_t fb_lock_auto[64][16];
	uint8_t fb_splash_fixed[64][16];
	uint8_t fb_lock_fixed[64][16];

	/* Splash layout invariants & region isolation:
	 * header y=0..10, divider y=44 (128 px), xtal y=30..36, status y=50..56 */
	oled_meter_splash(0, false, "AUTO SCAN JP LTE");
	oled_meter_get_fb(fb_splash_auto);
	TEST_CHECK(fb_px(fb_splash_auto, 0, 0) && fb_px(fb_splash_auto, 0, 10));
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_splash_auto, 0, 127, 11, 15), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_splash_auto, 0, 127, 44, 44), 128U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_splash_auto, 0, 127, 45, 49), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_splash_auto, 0, 127, 57, 63), 0U);

	/* Changing only xtal_ppb/stored updates y=30..36 while preserving header & status rows */
	oled_meter_splash(500, true, "AUTO SCAN JP LTE");
	oled_meter_get_fb(fb_splash_xtal);
	TEST_CHECK(memcmp(&fb_splash_xtal[0][0], &fb_splash_auto[0][0], 29 * 16) == 0);
	TEST_CHECK(memcmp(&fb_splash_xtal[30][0], &fb_splash_auto[30][0], 7 * 16) != 0);
	TEST_CHECK(memcmp(&fb_splash_xtal[50][0], &fb_splash_auto[50][0], 7 * 16) == 0);

	/* SCAN_PROGRESS bar fill pixels (x=2..125, y=40..44) strictly monotonic: 0% < 50% < 100% */
	oled_meter_scan_progress(2140000, 0, 0);
	oled_meter_get_fb(fb_prog0);
	oled_meter_scan_progress(2140000, 1, 50);
	oled_meter_get_fb(fb_prog50);
	oled_meter_scan_progress(2550600, 2, 100);
	oled_meter_get_fb(fb_prog100);

	size_t fill0 = count_lit_pixels_rect(fb_prog0, 2, 125, 40, 44);
	size_t fill50 = count_lit_pixels_rect(fb_prog50, 2, 125, 40, 44);
	size_t fill100 = count_lit_pixels_rect(fb_prog100, 2, 125, 40, 44);
	TEST_EQ_U32((uint32_t)fill0, 0U);
	TEST_EQ_U32((uint32_t)fill50, 310U);
	TEST_EQ_U32((uint32_t)fill100, 620U);
	TEST_CHECK(fill0 < fill50 && fill50 < fill100);
	/* 2140.0 vs 2550.6 frequency readout differs in hero area (y=16..29) */
	TEST_CHECK(memcmp(&fb_prog50[16][0], &fb_prog100[16][0], 14 * 16) != 0);

	/* ATOM:OK vs ATOM:-- vs hidden (0) distinct bottom-right pixels (x=84..125, y=54..60) */
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_prog50, 84, 125, 54, 60), 0U);
	oled_meter_set_atom_status(1);
	oled_meter_scan_progress(2140000, 1, 50);
	oled_meter_get_fb(fb_atom_ok);
	oled_meter_set_atom_status(-1);
	oled_meter_scan_progress(2140000, 1, 50);
	oled_meter_get_fb(fb_atom_ng);
	TEST_CHECK(count_lit_pixels_rect(fb_atom_ok, 84, 125, 54, 60) > 25U);
	TEST_CHECK(count_lit_pixels_rect(fb_atom_ng, 84, 125, 54, 60) > 25U);
	TEST_CHECK(memcmp(&fb_atom_ok[54][10], &fb_atom_ng[54][10], 7 * 6) != 0);
	oled_meter_set_atom_status(0);

	/* SCAN_DONE renders NO CELLS FOUND when empty vs distinct winner freq/band/PCI */
	oled_meter_scan_done(0, 0, -1, 0.0f);
	oled_meter_get_fb(fb_done_empty);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_done_empty, 4, 123, 18, 24), 0U);
	TEST_CHECK(count_lit_pixels_rect(fb_done_empty, 4, 123, 26, 32) > 30U);

	oled_meter_scan_done(2, 2550600, 331, 14.5f);
	oled_meter_get_fb(fb_done_b41);
	oled_meter_scan_done(1, 2140000, 77, 11.2f);
	oled_meter_get_fb(fb_done_b1);
	TEST_CHECK(count_lit_pixels_rect(fb_done_b41, 4, 123, 18, 24) > 30U);
	TEST_CHECK(count_lit_pixels_rect(fb_done_b41, 4, 123, 34, 40) > 30U);
	TEST_CHECK(memcmp(&fb_done_b41[18][0], &fb_done_b1[18][0], 7 * 16) != 0);
	TEST_CHECK(memcmp(&fb_done_b41[34][0], &fb_done_b1[34][0], 7 * 16) != 0);

	/* Header bar pixel-gap regression check: 2-digit cell count (cells = 10) keeps >= 22 px
	 * separation in x=56..77, y=2..8 (all 22*7=154 pixels remain inverted-bar solid; 0 glyph pixels). */
	uint8_t fb_hdr10[64][16];
	oled_meter_scan_progress(2550600, 10, 75);
	oled_meter_get_fb(fb_hdr10);
	TEST_CHECK(count_lit_pixels_rect(fb_hdr10, 3, 55, 2, 8) < 53U * 7U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_hdr10, 56, 77, 2, 8), 22U * 7U);
	TEST_CHECK(count_lit_pixels_rect(fb_hdr10, 78, 124, 2, 8) < 47U * 7U);

	oled_meter_scan_done(10, 2550600, 331, 14.5f);
	oled_meter_get_fb(fb_hdr10);
	TEST_CHECK(count_lit_pixels_rect(fb_hdr10, 3, 55, 2, 8) < 53U * 7U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_hdr10, 56, 77, 2, 8), 22U * 7U);
	TEST_CHECK(count_lit_pixels_rect(fb_hdr10, 78, 124, 2, 8) < 47U * 7U);

	/* LOCK meter exact 5-tier geometry & content diffs:
	 * header y=0..10, 2px gap y=11..12, hero y=13..27, VFD bar y=30..36,
	 * 2px gap y=37..38, waveform y=39..52, 2px gap y=53..54, footer y=55..61, bottom margin y=62..63 */
	oled_meter_lock_reset(2550600);
	oled_meter_lock_update(2550600, 331, -42.0f, 15.0f, 120.0f, 500, true);
	oled_meter_get_fb(fb_lock_auto);
	TEST_CHECK(fb_px(fb_lock_auto, 0, 0) && fb_px(fb_lock_auto, 0, 10));
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_lock_auto, 0, 127, 11, 12), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_lock_auto, 0, 127, 28, 29), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_lock_auto, 0, 127, 37, 38), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_lock_auto, 0, 127, 52, 52), 128U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_lock_auto, 0, 127, 53, 54), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_lock_auto, 0, 127, 62, 63), 0U);
	/* 15.0 dB / 20.0 dB * 24 segs = 18 lit VFD segments (18 * 4 * 3 = 216 px) inside y=32..34 */
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_lock_auto, 3, 92, 32, 34), 216U);

	/* Fixed-frequency flow: status differs in y=50..56 only; LOCK differs in header, hero, and footer */
	oled_meter_splash(500, true, "AUTO LOCK 2140.0M");
	oled_meter_get_fb(fb_splash_fixed);
	TEST_CHECK(memcmp(&fb_splash_fixed[0][0], &fb_splash_xtal[0][0], 45 * 16) == 0);
	TEST_CHECK(memcmp(&fb_splash_fixed[50][0], &fb_splash_xtal[50][0], 7 * 16) != 0);

	oled_meter_lock_reset(2140000);
	oled_meter_lock_update(2140000, 120, -48.0f, 10.0f, -45.0f, -500, true);
	oled_meter_get_fb(fb_lock_fixed);
	TEST_CHECK(memcmp(&fb_lock_fixed[0][0], &fb_lock_auto[0][0], 11 * 16) != 0);
	TEST_CHECK(memcmp(&fb_lock_fixed[13][0], &fb_lock_auto[13][0], 14 * 16) != 0);
	TEST_CHECK(memcmp(&fb_lock_fixed[55][0], &fb_lock_auto[55][0], 7 * 16) != 0);
	/* 10.0 dB -> 12 lit VFD segments (144 px in x=3..61) + 3 px peak marker at x=62 = 147 px */
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_lock_fixed, 3, 62, 32, 34), 147U);
	TEST_CHECK(fb_px(fb_lock_fixed, 62, 31) && fb_px(fb_lock_fixed, 62, 35));
}

int main(void)
{
	test_jp_band_coverage_and_constraints();
	test_cell_selection_and_edge_cases();
	test_autoscan_boot_persist_and_multilocation();
	test_fallback_and_cancel_safety();
	test_fixed_mode_and_nvs_isolation();
	test_oled_autoscan_and_fixed_integration();
	puts("JP LTE autoscan, fixed lock, NVS persistence, and OLED integration tests passed");
	return 0;
}
