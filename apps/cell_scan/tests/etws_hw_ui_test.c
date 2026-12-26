/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * Independent black-box acceptance & regression tests for M2:
 *   - etws_sim (all 5 presets: UPER Paging + SIB10 + multi-segment SIB11 -> etws_engine_t)
 *   - oled_meter (host framebuffer, normal meter vs ETWS alert lock-out, status/mute, clear)
 *   - buzzer_u132 (mock HAL PWM transitions, dual-tone, mute, max_sec cutoff, test auto-stop)
 *   - etws_button (40ms debounce, short press <1000ms, long press >=2000ms single-shot)
 */
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "buzzer_u132.h"
#include "etws_button.h"
#include "etws_decode.h"
#include "etws_sim.h"
#include "oled_meter.h"
#include "test_assert.h"

/* ---- etws_sim probe ---- */
typedef struct {
	int primary_calls;
	int secondary_calls;
	etws_alert_t last_primary;
	etws_alert_t last_secondary;
} sim_probe_t;

static void on_sim_primary(const etws_alert_t *a, void *u)
{
	sim_probe_t *p = (sim_probe_t *)u;
	p->primary_calls++;
	p->last_primary = *a;
}

static void on_sim_secondary(const etws_alert_t *a, void *u)
{
	sim_probe_t *p = (sim_probe_t *)u;
	p->secondary_calls++;
	p->last_secondary = *a;
}

static void test_sim_presets(void)
{
	const struct {
		etws_sim_preset_t preset;
		const char *name;
		etws_category_t expected_cat;
		bool expected_test;
	} cases[] = {
		{ETWS_SIM_EARTHQUAKE, "eq",        ETWS_CAT_EARTHQUAKE,         false},
		{ETWS_SIM_TSUNAMI,    "tsunami",   ETWS_CAT_TSUNAMI,            false},
		{ETWS_SIM_EQ_TSUNAMI, "eqtsunami", ETWS_CAT_EARTHQUAKE_TSUNAMI, false},
		{ETWS_SIM_TEST,       "test",      ETWS_CAT_TEST,               true},
		{ETWS_SIM_JALERT,     "jalert",    ETWS_CAT_OTHER_JALERT,       false},
	};

	etws_sim_preset_t parsed = ETWS_SIM_EARTHQUAKE;
	TEST_CHECK(!etws_sim_from_name("invalid_preset", &parsed));
	TEST_CHECK(!etws_sim_from_name(NULL, &parsed));

	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		TEST_CHECK(etws_sim_from_name(cases[i].name, &parsed));
		TEST_CHECK(parsed == cases[i].preset);
		TEST_CHECK(etws_sim_preset_name(cases[i].preset) != NULL);

		/* 1. Build PDUs and verify real UPER decoding for Paging, SIB10, SIB11 */
		etws_sim_pdus_t pdus;
		TEST_CHECK(etws_sim_build_pdus(cases[i].preset, (uint16_t)(0x1000U + i), &pdus) == 0);
		TEST_CHECK(pdus.paging_len > 0 && pdus.sib10_len > 0 && pdus.sib11_count >= 1U);

		etws_paging_t pg;
		TEST_CHECK(etws_decode_paging(pdus.paging_pdu, pdus.paging_len, &pg) == 0);
		TEST_CHECK(pg.valid && pg.etws_indication);

		etws_si_result_t si10;
		TEST_CHECK(etws_decode_system_information(pdus.sib10_pdu, pdus.sib10_len, &si10) == 0);
		TEST_CHECK(si10.has_sib10);

		sim_probe_t probe = {0};
		etws_engine_t eng;
		etws_engine_init(&eng, on_sim_primary, on_sim_secondary, &probe);

		TEST_CHECK(etws_engine_feed_si(&eng, pdus.sib10_pdu, pdus.sib10_len,
					       1000, 1790000000000LL, true) == 1);
		for (size_t s = 0; s < pdus.sib11_count; s++) {
			int rc = etws_engine_feed_si(&eng, pdus.sib11_pdus[s], pdus.sib11_lens[s],
						     1000 + (int64_t)s * 10, 1790000000000LL, true);
			TEST_CHECK(rc >= 0);
		}
		TEST_CHECK(probe.primary_calls == 1 && probe.secondary_calls == 1);
		TEST_CHECK(probe.last_secondary.category == cases[i].expected_cat);
		TEST_CHECK(probe.last_secondary.is_test == cases[i].expected_test);
		TEST_CHECK(probe.last_secondary.simulated);
		TEST_CHECK(probe.last_secondary.has_primary && probe.last_secondary.has_secondary);
		TEST_CHECK(strlen(probe.last_secondary.text_utf8) > 0);

		/* 2. Verify etws_sim_inject repeated calls auto-increment serial and fire */
		sim_probe_t inj_probe = {0};
		etws_engine_t inj_eng;
		etws_engine_init(&inj_eng, on_sim_primary, on_sim_secondary, &inj_probe);
		TEST_CHECK(etws_sim_inject(cases[i].preset, &inj_eng, 2000, 1790000001000LL) >= 2);
		TEST_CHECK(etws_sim_inject(cases[i].preset, &inj_eng, 3000, 1790000002000LL) >= 2);
		TEST_CHECK(inj_probe.primary_calls == 2 && inj_probe.secondary_calls == 2);
		TEST_CHECK(inj_probe.last_secondary.category == cases[i].expected_cat);
	}

	/* 3. Verify 8k+7 GSM-7 septet CBS round-trip (7-char and 15-char, CR-padded, no trailing '@') */
	const char *gsm7_edge_cases[] = {"1234567", "123456789012345"};
	for (size_t c = 0; c < sizeof(gsm7_edge_cases) / sizeof(gsm7_edge_cases[0]); c++) {
		const char *src = gsm7_edge_cases[c];
		size_t septets = strlen(src);
		uint8_t cbs[84] = {0};
		cbs[0] = 1U;
		uint8_t *p = &cbs[1];
		for (size_t k = 0; k < septets; k++) {
			size_t bit = k * 7U;
			size_t bidx = bit >> 3;
			unsigned shift = (unsigned)(bit & 7U);
			uint8_t v = (uint8_t)(src[k] & 0x7FU);
			p[bidx] |= (uint8_t)(v << shift);
			if (shift > 1U) p[bidx + 1U] |= (uint8_t)(v >> (8U - shift));
		}
		size_t packed = (septets * 7U + 7U) / 8U;
		p[packed - 1U] |= (uint8_t)(0x0DU << 1); /* TS 23.038 7-bit CR padding */
		p[82] = (uint8_t)packed;

		char out[64];
		int n = etws_decode_cbs_text(cbs, sizeof(cbs), 0x00, out, sizeof(out));
		TEST_EQ_INT(n, (int)septets);
		TEST_EQ_STR(out, src);
	}
}

/* ---- oled_meter host framebuffer checks ---- */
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

static size_t count_lit_pixels(const uint8_t fb[64][16], int y_lo, int y_hi)
{
	size_t lit = 0;
	for (int y = y_lo; y <= y_hi; y++) {
		for (int b = 0; b < 16; b++) {
			uint8_t v = fb[y][b];
			while (v) {
				lit += (size_t)(v & 1U);
				v >>= 1;
			}
		}
	}
	return lit;
}

static void test_oled_alert_ui(void)
{
	oled_meter_init_host();
	TEST_CHECK(oled_meter_ready());
	TEST_CHECK(!oled_meter_is_alert_active());

	oled_meter_lock_reset(2550600);
	oled_meter_lock_update(2550600, 123, -82.5f, 14.0f, 120.0f, 500, true);

	uint8_t fb_normal[64][16], fb_alert[64][16], fb_after_lock[64][16];
	uint8_t fb_api[64][16], fb_muted[64][16], fb_restored[64][16];

	oled_meter_get_fb(fb_normal);
	TEST_CHECK(count_lit_pixels(fb_normal, 0, 63) > 20U);

	etws_alert_t alert = {
		.message_id = 0x1100,
		.serial_number = 0xC001,
		.category = ETWS_CAT_EARTHQUAKE,
		.has_primary = true,
		.has_secondary = true,
		.simulated = true,
		.rx_unix_ms = 1790000000000LL,
	};
	snprintf(alert.text_utf8, sizeof(alert.text_utf8), "緊急地震速報 東京");

	oled_meter_etws_alert(&alert, false, "API:WAIT");
	TEST_CHECK(oled_meter_is_alert_active());
	oled_meter_get_fb(fb_alert);
	TEST_CHECK(memcmp(fb_alert, fb_normal, sizeof(fb_alert)) != 0);
	/* Banner, ID row, Japanese text body, and bottom status row all draw pixels. */
	TEST_CHECK(count_lit_pixels(fb_alert, 0, 10) > 10U);
	TEST_CHECK(count_lit_pixels(fb_alert, 22, 49) > 10U);
	TEST_CHECK(count_lit_pixels(fb_alert, 52, 63) > 5U);

	/* Normal lock update MUST NOT overwrite active alert screen (only banner y=0..10 flashes). */
	oled_meter_lock_update(2550600, 123, -70.0f, 20.0f, 50.0f, 500, true);
	oled_meter_get_fb(fb_after_lock);
	TEST_CHECK(oled_meter_is_alert_active());
	TEST_CHECK(memcmp(&fb_after_lock[11][0], &fb_alert[11][0], (64 - 11) * 16) == 0);
	TEST_CHECK(memcmp(fb_after_lock, fb_alert, sizeof(fb_alert)) != 0); /* banner inverted/flashed */
	oled_meter_lock_update(2550600, 123, -70.0f, 20.0f, 50.0f, 500, true);
	oled_meter_get_fb(fb_after_lock);
	TEST_CHECK(memcmp(fb_after_lock, fb_alert, sizeof(fb_alert)) == 0); /* banner flashed back */

	/* Dynamic API status & mute updates reflect in framebuffer; "OK" auto-prefixes "API:OK". */
	oled_meter_etws_update_api_status("API:OK");
	oled_meter_get_fb(fb_api);
	TEST_CHECK(memcmp(fb_api, fb_alert, sizeof(fb_api)) != 0);

	uint8_t fb_auto_prefix[64][16];
	oled_meter_etws_update_api_status("OK");
	oled_meter_get_fb(fb_auto_prefix);
	TEST_CHECK(memcmp(fb_auto_prefix, fb_api, sizeof(fb_api)) == 0);

	/* set_muted idempotence and toggling */
	oled_meter_etws_set_muted(true);
	oled_meter_get_fb(fb_muted);
	TEST_CHECK(memcmp(fb_muted, fb_api, sizeof(fb_muted)) != 0);
	uint8_t fb_muted_again[64][16];
	oled_meter_etws_set_muted(true);
	oled_meter_get_fb(fb_muted_again);
	TEST_CHECK(memcmp(fb_muted_again, fb_muted, sizeof(fb_muted)) == 0);
	oled_meter_etws_set_muted(false);
	oled_meter_get_fb(fb_muted_again);
	TEST_CHECK(memcmp(fb_muted_again, fb_api, sizeof(fb_api)) == 0);
	oled_meter_etws_set_muted(true);

	/* Clearing alert restores normal LTE meter rendering. */
	oled_meter_etws_clear();
	TEST_CHECK(!oled_meter_is_alert_active());
	oled_meter_lock_update(2550600, 123, -82.5f, 14.0f, 120.0f, 500, true);
	oled_meter_get_fb(fb_restored);
	TEST_CHECK(memcmp(fb_restored, fb_muted, sizeof(fb_restored)) != 0);
	TEST_CHECK(count_lit_pixels(fb_restored, 0, 63) > 20U);

	/* Base-screen restoration after alert clear (NO dead-black OLED in any mode!). */
	uint8_t fb_base[64][16], fb_cleared[64][16];

	/* (a) SHELL splash mode */
	oled_meter_init_host();
	oled_meter_splash(-2718, true, "SHELL MODE (lte>)");
	oled_meter_get_fb(fb_base);
	TEST_CHECK(count_lit_pixels(fb_base, 0, 63) > 40U);
	oled_meter_etws_alert(&alert, false, "UART:TX");
	oled_meter_etws_clear();
	TEST_CHECK(!oled_meter_is_alert_active());
	oled_meter_get_fb(fb_cleared);
	TEST_CHECK(memcmp(fb_cleared, fb_base, sizeof(fb_base)) == 0);

	/* (b) LOCK meter mode restores exact cached frame without incrementing history */
	oled_meter_init_host();
	oled_meter_lock_reset(2550600);
	oled_meter_lock_update(2550600, 331, -41.9f, 5.8f, -3831.0f, -2718, true);
	oled_meter_get_fb(fb_base);
	oled_meter_etws_alert(&alert, false, "UART:TX");
	oled_meter_etws_clear();
	oled_meter_get_fb(fb_cleared);
	TEST_CHECK(memcmp(fb_cleared, fb_base, sizeof(fb_base)) == 0);

	/* (c) SCAN_PROGRESS & SCAN_DONE & TEST pattern modes */
	oled_meter_scan_progress(2142400, 2, 55);
	oled_meter_get_fb(fb_base);
	oled_meter_etws_alert(&alert, false, "UART:TX");
	oled_meter_etws_clear();
	oled_meter_get_fb(fb_cleared);
	TEST_CHECK(memcmp(fb_cleared, fb_base, sizeof(fb_base)) == 0);

	/* (c2) ATOM Lite link indicator on scan progress bottom-right survives alert + clear */
	uint8_t fb_atom_ok[64][16], fb_atom_ng[64][16];
	oled_meter_set_atom_status(1);
	oled_meter_get_fb(fb_atom_ok);
	TEST_CHECK(memcmp(&fb_atom_ok[52][0], &fb_base[52][0], (64 - 52) * 16) != 0);
	oled_meter_set_atom_status(-1);
	oled_meter_get_fb(fb_atom_ng);
	TEST_CHECK(memcmp(&fb_atom_ng[52][0], &fb_atom_ok[52][0], (64 - 52) * 16) != 0);
	oled_meter_etws_alert(&alert, false, "UART:TX");
	oled_meter_etws_clear();
	oled_meter_get_fb(fb_cleared);
	TEST_CHECK(memcmp(fb_cleared, fb_atom_ng, sizeof(fb_atom_ng)) == 0);
	oled_meter_set_atom_status(0);

	oled_meter_scan_done(3, 2550600, 331, 8.6f);
	oled_meter_get_fb(fb_base);
	oled_meter_etws_alert(&alert, false, "UART:TX");
	oled_meter_etws_clear();
	oled_meter_get_fb(fb_cleared);
	TEST_CHECK(memcmp(fb_cleared, fb_base, sizeof(fb_base)) == 0);

	oled_meter_test_pattern();
	oled_meter_get_fb(fb_base);
	oled_meter_etws_alert(&alert, false, "UART:TX");
	oled_meter_etws_clear();
	oled_meter_get_fb(fb_cleared);
	TEST_CHECK(memcmp(fb_cleared, fb_base, sizeof(fb_base)) == 0);

	/* (d) JST (+540 min) vs UTC (0 min) bottom-bar timestamp differs visually */
	uint8_t fb_jst[64][16], fb_utc[64][16];
	oled_meter_set_tz_offset_min(540);
	oled_meter_etws_alert(&alert, false, "UART:TX");
	oled_meter_get_fb(fb_jst);
	oled_meter_set_tz_offset_min(0);
	oled_meter_get_fb(fb_utc);
	TEST_CHECK(memcmp(&fb_jst[52][0], &fb_utc[52][0], (64 - 52) * 16) != 0);
	oled_meter_set_tz_offset_min(540);

	/* (e) Official JMA/FDMA phrases & all 47 prefectures convert with zero unknown glyphs */
	const char *official_msgs[] = {
		"北海道青森岩手宮城秋田山形福島茨城栃木群馬埼玉千葉東京神奈川",
		"新潟富山石川福井山梨長野岐阜静岡愛知三重滋賀京都大阪兵庫奈良和歌山",
		"鳥取島根岡山広島山口徳島香川愛媛高知福岡佐賀長崎熊本大分宮崎鹿児島沖縄",
		"緊急地震速報 兵庫県南東部で地震発生。強い揺れに備えてください（気象庁）",
		"淡路島付近 紀伊水道 茨城県南部 能登半島沖 日向灘 十勝沖",
		"【大津波警報】兵庫県瀬戸内海沿岸に大津波警報を発表しました。直ちに海岸や川から離れ、高いところへ避難してください。",
		"【ミサイル発射】北朝鮮からミサイルが発射された模様です。頑丈な建物や地下に避難して下さい。",
	};
	for (size_t i = 0; i < sizeof(official_msgs) / sizeof(official_msgs[0]); i++) {
		TEST_CHECK(!oled_meter_has_unknown_glyphs(official_msgs[i]));
	}
	TEST_CHECK(oled_meter_has_unknown_glyphs("薔薇"));

	etws_alert_t jp_alert = alert;
	snprintf(jp_alert.text_utf8, sizeof(jp_alert.text_utf8), "神戸 大阪 津波警報 避難指示");
	oled_meter_etws_alert(&jp_alert, false, "UART:TX");
	uint8_t fb_jp[64][16];
	oled_meter_get_fb(fb_jp);
	TEST_CHECK(count_lit_pixels(fb_jp, 22, 49) > 30U);

	/* (f) UART:TX renders without redundant "API:" prefix */
	TEST_CHECK(count_lit_pixels_rect(fb_jp, 62, 83, 54, 60) == 0U);
	TEST_CHECK(count_lit_pixels_rect(fb_jp, 86, 127, 54, 60) > 20U);

	/* (g) Small ヵ/ヶ/ゕ/ゖ convert cleanly without unknown glyphs */
	TEST_CHECK(!oled_meter_has_unknown_glyphs("ヶヵゖゕ"));

	/* (h) All 63 half-width Katakana glyphs (U+FF61..U+FF9F) render non-empty at x=2..6 */
	uint8_t fb_g[64][16];
	for (uint32_t cp = 0xFF61U; cp <= 0xFF9FU; cp++) {
		etws_alert_t ga = alert;
		ga.text_utf8[0] = (char)(0xE0U | (cp >> 12));
		ga.text_utf8[1] = (char)(0x80U | ((cp >> 6) & 0x3FU));
		ga.text_utf8[2] = (char)(0x80U | (cp & 0x3FU));
		ga.text_utf8[3] = '\0';
		oled_meter_etws_alert(&ga, false, "UART:TX");
		oled_meter_get_fb(fb_g);
		TEST_CHECK(count_lit_pixels_rect(fb_g, 2, 6, 22, 28) > 0U);
	}

	/* (i) Exact geometry regression checks on previously broken Katakana glyphs (x=2..6) */
	uint8_t fb_a[64][16], fb_b[64][16];
	etws_alert_t ga = alert;

	/* ｮ: top rows empty, 3 horizontal bars at y=24,26,28 across x=3..6 */
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBD\xAE");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_a);
	TEST_CHECK(count_lit_pixels_rect(fb_a, 2, 6, 22, 23) == 0U);
	for (int x = 3; x <= 6; x++) {
		TEST_CHECK(fb_px(fb_a, x, 24));
		TEST_CHECK(fb_px(fb_a, x, 26));
		TEST_CHECK(fb_px(fb_a, x, 28));
	}

	/* ﾖ: 3 horizontal bars at y=22,25,28 across x=2..6 */
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBE\x96");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_a);
	for (int x = 2; x <= 6; x++) {
		TEST_CHECK(fb_px(fb_a, x, 22));
		TEST_CHECK(fb_px(fb_a, x, 25));
		TEST_CHECK(fb_px(fb_a, x, 28));
	}

	/* ｼ vs ﾝ */
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBD\xBC");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_a);
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBE\x9D");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_b);
	TEST_CHECK(memcmp(fb_a, fb_b, sizeof(fb_a)) != 0);
	TEST_CHECK(fb_px(fb_a, 2, 22) && fb_px(fb_a, 2, 24));
	TEST_CHECK(!fb_px(fb_b, 2, 22) && fb_px(fb_b, 2, 23));

	/* ﾂ vs ｿ */
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBE\x82");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_a);
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBD\xBF");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_b);
	TEST_CHECK(memcmp(fb_a, fb_b, sizeof(fb_a)) != 0);
	TEST_CHECK(fb_px(fb_a, 2, 23) && fb_px(fb_a, 4, 23) && fb_px(fb_a, 6, 23));
	TEST_CHECK(!fb_px(fb_b, 4, 23));

	/* ﾐ: 3 horizontal strokes present */
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBE\x90");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_a);
	TEST_CHECK(fb_px(fb_a, 3, 22) && fb_px(fb_a, 3, 24) && fb_px(fb_a, 3, 26));

	/* ﾕ vs ｺ */
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBE\x95");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_a);
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBD\xBA");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_b);
	TEST_CHECK(memcmp(fb_a, fb_b, sizeof(fb_a)) != 0);
	TEST_CHECK(!fb_px(fb_a, 6, 24) && fb_px(fb_a, 6, 28));
	TEST_CHECK(fb_px(fb_b, 6, 24));

	/* ｹ vs ｸ */
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBD\xB9");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_a);
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBD\xB8");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_b);
	TEST_CHECK(memcmp(fb_a, fb_b, sizeof(fb_a)) != 0);
	TEST_CHECK(fb_px(fb_a, 5, 25) && !fb_px(fb_a, 6, 25));
	TEST_CHECK(fb_px(fb_b, 6, 24));

	/* ﾊ: center column x=4 is clear for all rows y=22..28 */
	snprintf(ga.text_utf8, sizeof(ga.text_utf8), "\xEF\xBE\x8A");
	oled_meter_etws_alert(&ga, false, "UART:TX");
	oled_meter_get_fb(fb_a);
	TEST_CHECK(count_lit_pixels_rect(fb_a, 4, 4, 22, 28) == 0U);
}

static void test_oled_layout_boundaries_and_lock_states(void)
{
	/* 1. Longest category banners ("!! EARTHQUAKE !!", "!! EQ+TSUNAMI !!") + "SIM" badge:
	 *    must keep >= 2 px horizontal gap inside y=0..10. */
	const etws_category_t long_cats[] = {ETWS_CAT_EARTHQUAKE, ETWS_CAT_EARTHQUAKE_TSUNAMI};
	for (size_t i = 0; i < sizeof(long_cats) / sizeof(long_cats[0]); i++) {
		oled_meter_init_host();
		etws_alert_t a = {
			.message_id = 0x1100U,
			.serial_number = 0x5501U,
			.category = long_cats[i],
			.has_primary = true,
			.has_secondary = true,
			.simulated = true,
		};
		snprintf(a.text_utf8, sizeof(a.text_utf8), "TEST");
		oled_meter_etws_alert(&a, false, "UART:TX");
		/* Advance 1 flash tick so banner is non-inverted (dark background, lit text) */
		oled_meter_lock_update(2550600, 100, -45.0f, 12.0f, 0.0f, 0, true);
		uint8_t fb[64][16];
		oled_meter_get_fb(fb);
		TEST_CHECK(count_lit_pixels_rect(fb, 2, 96, 2, 8) > 30U);
		TEST_CHECK(count_lit_pixels_rect(fb, 109, 125, 2, 8) > 15U);
		TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb, 97, 108, 2, 8), 0U);
	}

	/* 2. Combining dakuten/handakuten (ｶﾞ, ﾊﾟ) at column 19 (max_cols=20, x=2) must NOT orphan mark onto next line */
	const char *dakuten_cases[] = {
		"ABCDEFGHIJKLMNOPQRS\xEF\xBD\xB6\xEF\xBE\x9E", /* 19 ASCII + half-width ｶﾞ */
		"ABCDEFGHIJKLMNOPQRSガ",                       /* 19 ASCII + full-width ガ */
		"ABCDEFGHIJKLMNOPQRSパ",                       /* 19 ASCII + full-width パ */
	};
	for (size_t i = 0; i < sizeof(dakuten_cases) / sizeof(dakuten_cases[0]); i++) {
		oled_meter_init_host();
		etws_alert_t a = {
			.message_id = 0x1100U,
			.serial_number = 0x5510U,
			.category = ETWS_CAT_EARTHQUAKE,
			.has_primary = true,
			.has_secondary = true,
		};
		snprintf(a.text_utf8, sizeof(a.text_utf8), "%s", dakuten_cases[i]);
		oled_meter_etws_alert(&a, false, "UART:TX");
		uint8_t fb[64][16];
		oled_meter_get_fb(fb);
		/* Column 19 on line 1 (x=116..120, y=22..28) and right margin (x=122..127) left empty;
		 * base kana + mark moved together to line 2 cols 0..1 (x=2..6 and x=8..12) */
		TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb, 116, 127, 22, 28), 0U);
		TEST_CHECK(count_lit_pixels_rect(fb, 2, 6, 31, 37) > 0U);
		TEST_CHECK(count_lit_pixels_rect(fb, 8, 12, 31, 37) > 0U);
	}

	/* Line 2 -> Line 3 wrap: 20 + 19 = 39 ASCII + ﾊﾟ moves both ﾊ and ﾟ onto line 3 */
	oled_meter_init_host();
	etws_alert_t wrap3 = {
		.message_id = 0x1100U,
		.serial_number = 0x5515U,
		.category = ETWS_CAT_EARTHQUAKE,
		.has_primary = true,
		.has_secondary = true,
	};
	snprintf(wrap3.text_utf8, sizeof(wrap3.text_utf8),
		 "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA\xEF\xBE\x8A\xEF\xBE\x9F");
	oled_meter_etws_alert(&wrap3, false, "UART:TX");
	uint8_t fb_w3[64][16];
	oled_meter_get_fb(fb_w3);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_w3, 116, 127, 31, 37), 0U);
	TEST_CHECK(count_lit_pixels_rect(fb_w3, 2, 6, 40, 46) > 0U);
	TEST_CHECK(count_lit_pixels_rect(fb_w3, 8, 12, 40, 46) > 0U);

	/* 3. > 60-glyph alert text renders ".." ellipsis on line 3 (cols 18..19), 2px margins, and never bleeds into y=51 separator */
	oled_meter_init_host();
	etws_alert_t long_msg = {
		.message_id = 0x1100U,
		.serial_number = 0x5520U,
		.category = ETWS_CAT_EARTHQUAKE,
		.has_primary = true,
		.has_secondary = true,
	};
	memset(long_msg.text_utf8, 'A', 70);
	long_msg.text_utf8[70] = '\0';
	oled_meter_etws_alert(&long_msg, false, "UART:TX");
	uint8_t fb_long[64][16];
	oled_meter_get_fb(fb_long);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_long, 0, 1, 22, 46), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_long, 122, 127, 22, 46), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_long, 0, 127, 47, 50), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_long, 0, 127, 51, 51), 128U);
	/* Col 17 (x=104..108) is 'A' (lit in y=40..44), cols 18..19 (x=110..114, 116..120) are ".." (dark y=40..44, lit y=45..46) */
	TEST_CHECK(count_lit_pixels_rect(fb_long, 104, 108, 40, 44) > 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_long, 110, 114, 40, 44), 0U);
	TEST_CHECK(count_lit_pixels_rect(fb_long, 110, 114, 45, 46) > 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_long, 116, 120, 40, 44), 0U);
	TEST_CHECK(count_lit_pixels_rect(fb_long, 116, 120, 45, 46) > 0U);

	/* 3b. Empty-text fallbacks, unknown-Kanji " [JP]" tag, and rx_unix_ms == 0 ("--:--") */
	oled_meter_init_host();
	etws_alert_t pri_wait = {
		.message_id = 0x1100U,
		.serial_number = 0x5521U,
		.category = ETWS_CAT_EARTHQUAKE,
		.has_primary = true,
		.has_secondary = false,
		.rx_unix_ms = 0,
	};
	oled_meter_etws_alert(&pri_wait, false, "UART:TX");
	uint8_t fb_wait[64][16], fb_ref[64][16];
	oled_meter_get_fb(fb_wait);
	/* rx_unix_ms == 0 renders "--:--" on bottom-left (row y=54 dark, '-' stroke at y=57, differs from valid timestamp) */
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_wait, 2, 30, 54, 54), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_wait, 2, 30, 57, 57), 20U);
	etws_alert_t with_ts = pri_wait;
	with_ts.rx_unix_ms = 1790000000000LL;
	oled_meter_etws_alert(&with_ts, false, "UART:TX");
	oled_meter_get_fb(fb_ref);
	TEST_CHECK(memcmp(&fb_wait[54][0], &fb_ref[54][0], 7 * 5) != 0);
	etws_alert_t pri_explicit = pri_wait;
	snprintf(pri_explicit.text_utf8, sizeof(pri_explicit.text_utf8), "PRIMARY ALERT (WAIT)");
	oled_meter_etws_alert(&pri_explicit, false, "UART:TX");
	oled_meter_get_fb(fb_ref);
	TEST_CHECK(memcmp(fb_wait, fb_ref, sizeof(fb_wait)) == 0);

	etws_alert_t sec_empty = pri_wait;
	sec_empty.has_secondary = true;
	sec_empty.category = ETWS_CAT_TSUNAMI;
	oled_meter_etws_alert(&sec_empty, false, "UART:TX");
	oled_meter_get_fb(fb_wait);
	etws_alert_t sec_explicit = sec_empty;
	snprintf(sec_explicit.text_utf8, sizeof(sec_explicit.text_utf8), "TSUNAMI");
	oled_meter_etws_alert(&sec_explicit, false, "UART:TX");
	oled_meter_get_fb(fb_ref);
	TEST_CHECK(memcmp(fb_wait, fb_ref, sizeof(fb_wait)) == 0);

	etws_alert_t unk_kanji = pri_wait;
	unk_kanji.has_secondary = true;
	snprintf(unk_kanji.text_utf8, sizeof(unk_kanji.text_utf8), "薔薇");
	oled_meter_etws_alert(&unk_kanji, false, "UART:TX");
	oled_meter_get_fb(fb_wait);
	etws_alert_t unk_explicit = unk_kanji;
	snprintf(unk_explicit.text_utf8, sizeof(unk_explicit.text_utf8), "** [JP]");
	oled_meter_etws_alert(&unk_explicit, false, "UART:TX");
	oled_meter_get_fb(fb_ref);
	TEST_CHECK(memcmp(fb_wait, fb_ref, sizeof(fb_wait)) == 0);

	/* 4. Long splash_status (25 chars) clips cleanly to 20 chars within x=4..122, zero spill in x=126..127 */
	oled_meter_init_host();
	oled_meter_splash(-500, true, "ERR:pusch_arena_init(-12)");
	uint8_t fb_sp_long[64][16], fb_sp_fit[64][16];
	oled_meter_get_fb(fb_sp_long);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_sp_long, 123, 127, 50, 63), 0U);
	oled_meter_splash(-500, true, "ERR:pusch_arena_init");
	oled_meter_get_fb(fb_sp_fit);
	TEST_CHECK(memcmp(fb_sp_long, fb_sp_fit, sizeof(fb_sp_long)) == 0);

	/* 5. LOCK meter HOLD (1-2 misses) -> LOST (3rd miss) -> LOCK recovery, 1px vs 2px bars,
	 *    11px header (y=0..10), y=39..52 waveform, y=55..61 footer (y=62..63 2px bottom margin) */
	oled_meter_toggle_flip();
	oled_meter_init_host();
	TEST_CHECK(oled_meter_ready());
	TEST_CHECK(!oled_meter_is_alert_active());

	oled_meter_lock_reset(2550600);
	uint8_t fb_l1[64][16], fb_h1[64][16], fb_h2[64][16], fb_lost[64][16], fb_rec[64][16];

	/* Frame 1: LOCKED -> header PCI123 (y=0..10), 2px waveform bar (y=39..51 at x=126..127), footer y=55..61 */
	oled_meter_lock_update(2550600, 123, -45.0f, 20.0f, 10.0f, 100, true);
	oled_meter_get_fb(fb_l1);
	TEST_CHECK(fb_px(fb_l1, 0, 10));  /* 11 px header bar (y=0..10) */
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_l1, 0, 127, 11, 12), 0U);
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_l1, 0, 127, 52, 52), 128U); /* waveform baseline at y=52 */
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_l1, 0, 127, 53, 54), 0U);   /* 2px gap above footer */
	TEST_CHECK(count_lit_pixels_rect(fb_l1, 2, 125, 55, 61) > 20U);           /* footer y=55..61 */
	TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_l1, 0, 127, 62, 63), 0U);   /* 2px bottom margin */
	TEST_CHECK(fb_px(fb_l1, 126, 42) && fb_px(fb_l1, 127, 42));

	/* Frame 2: Miss 1 -> HOLD (header changes from PCI123, hero held, 1px bar at x=126, 2px bar shifted to x=124..125) */
	oled_meter_lock_update(2550600, -1, -99.0f, 0.0f, 0.0f, 100, false);
	oled_meter_get_fb(fb_h1);
	TEST_CHECK(memcmp(&fb_h1[2][12], &fb_l1[2][12], 7 * 4) != 0);
	TEST_CHECK(memcmp(&fb_h1[13][0], &fb_l1[13][0], 14 * 7) == 0);
	TEST_CHECK(fb_px(fb_h1, 124, 42) && fb_px(fb_h1, 125, 42));
	TEST_CHECK(fb_px(fb_h1, 126, 42) && !fb_px(fb_h1, 127, 42));

	/* Frame 3: Miss 2 -> still HOLD (header matches HOLD, hero held) */
	oled_meter_lock_update(2550600, -1, -99.0f, 0.0f, 0.0f, 100, false);
	oled_meter_get_fb(fb_h2);
	TEST_CHECK(memcmp(&fb_h2[2][12], &fb_h1[2][12], 7 * 4) == 0);
	TEST_CHECK(memcmp(&fb_h2[13][0], &fb_l1[13][0], 14 * 7) == 0);

	/* Frame 4: Miss 3 -> LOST (header changes from HOLD, hero shows "----", newest waveform slot blank) */
	oled_meter_lock_update(2550600, -1, -99.0f, 0.0f, 0.0f, 100, false);
	oled_meter_get_fb(fb_lost);
	TEST_CHECK(memcmp(&fb_lost[2][12], &fb_h2[2][12], 7 * 4) != 0);
	TEST_CHECK(memcmp(&fb_lost[13][0], &fb_h2[13][0], 14 * 7) != 0);
	TEST_CHECK(!fb_px(fb_lost, 126, 42) && !fb_px(fb_lost, 127, 42));

	/* Frame 5: Recovery -> LOCKED (header matches PCI123, hero matches LOCKED, newest waveform bar 2px wide) */
	oled_meter_lock_update(2550600, 123, -45.0f, 20.0f, 10.0f, 100, true);
	oled_meter_get_fb(fb_rec);
	TEST_CHECK(memcmp(&fb_rec[2][12], &fb_l1[2][12], 7 * 4) == 0);
	TEST_CHECK(memcmp(&fb_rec[13][0], &fb_l1[13][0], 14 * 7) == 0);
	TEST_CHECK(fb_px(fb_rec, 126, 42) && fb_px(fb_rec, 127, 42));

	/* 6. Extreme LOCK SNR values (-10.0f, -10.5f, -99.9f, 100.0f) must NOT collide with "SNR"/"dB" at x=51 */
	const float extreme_snrs[] = {-10.0f, -10.5f, -99.9f, 100.0f};
	for (size_t i = 0; i < sizeof(extreme_snrs) / sizeof(extreme_snrs[0]); i++) {
		oled_meter_init_host();
		oled_meter_lock_reset(2550600);
		oled_meter_lock_update(2550600, 123, -45.0f, extreme_snrs[i], 0.0f, 0, true);
		uint8_t fb_snr[64][16];
		oled_meter_get_fb(fb_snr);
		TEST_CHECK(count_lit_pixels_rect(fb_snr, 2, 47, 13, 26) > 30U);
		TEST_EQ_U32((uint32_t)count_lit_pixels_rect(fb_snr, 48, 50, 13, 27), 0U);
		TEST_CHECK(count_lit_pixels_rect(fb_snr, 51, 68, 13, 27) > 15U);
	}
}

/* ---- buzzer_u132 mock HAL checks ---- */
typedef struct {
	bool is_stop;
	uint32_t freq_hz;
	uint32_t duty_permille;
} buzzer_ev_t;

typedef struct {
	buzzer_ev_t ev[256];
	size_t count;
} buzzer_log_t;

static void mock_pwm_set(uint32_t freq_hz, uint32_t duty_permille, void *ctx)
{
	buzzer_log_t *log = (buzzer_log_t *)ctx;
	if (log->count < 256U) {
		log->ev[log->count++] = (buzzer_ev_t){false, freq_hz, duty_permille};
	}
}

static void mock_pwm_stop_low(void *ctx)
{
	buzzer_log_t *log = (buzzer_log_t *)ctx;
	if (log->count < 256U) {
		log->ev[log->count++] = (buzzer_ev_t){true, 0, 0};
	}
}

static bool log_has_freq(const buzzer_log_t *log, uint32_t freq_hz)
{
	for (size_t i = 0; i < log->count; i++) {
		if (!log->ev[i].is_stop && log->ev[i].freq_hz == freq_hz && log->ev[i].duty_permille > 0U) {
			return true;
		}
	}
	return false;
}

static bool log_has_stop(const buzzer_log_t *log)
{
	for (size_t i = 0; i < log->count; i++) {
		if (log->ev[i].is_stop) return true;
	}
	return false;
}

static void test_buzzer_driver(void)
{
	buzzer_log_t log = {0};
	buzzer_hal_t hal = {
		.pwm_set = mock_pwm_set,
		.pwm_stop_low = mock_pwm_stop_low,
		.ctx = &log,
	};

	/* Init forces SIG LOW and selects mild default volume 3/10 (duty 25) + ascending chime style */
	buzzer_u132_init(&hal, 30);
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_EQ_U32(buzzer_u132_elapsed_ms(), 0U);
	TEST_CHECK(buzzer_u132_get_volume() == 3U);
	TEST_CHECK(buzzer_u132_get_style() == BUZZER_STYLE_CHIME);
	TEST_EQ_STR(buzzer_u132_style_name(BUZZER_STYLE_CHIME), "chime");
	TEST_EQ_STR(buzzer_u132_style_name(BUZZER_STYLE_BEEP), "beep");
	TEST_CHECK(log.count >= 1U && log.ev[log.count - 1U].is_stop);

	/* 1. EARTHQUAKE default style (original ascending quartal chime) at mild default vol 3 */
	log.count = 0;
	buzzer_u132_trigger(ETWS_CAT_EARTHQUAKE, false);
	TEST_CHECK(buzzer_u132_is_active());
	/* tick_ms(0) must be a no-op */
	size_t before_zero_cnt = log.count;
	buzzer_u132_tick_ms(0);
	TEST_EQ_U32((uint32_t)log.count, (uint32_t)before_zero_cnt);
	TEST_EQ_U32(buzzer_u132_elapsed_ms(), 0U);

	for (int i = 0; i < 30; i++) buzzer_u132_tick_ms(50);
	TEST_EQ_U32(buzzer_u132_elapsed_ms(), 1500U);
	TEST_CHECK(log_has_freq(&log, 880U));
	TEST_CHECK(log_has_freq(&log, 1175U));
	TEST_CHECK(log_has_freq(&log, 1319U));
	TEST_CHECK(log_has_freq(&log, 1760U));
	TEST_CHECK(log_has_freq(&log, 988U));
	TEST_CHECK(log_has_freq(&log, 1480U));
	TEST_CHECK(log_has_freq(&log, 1976U));
	TEST_CHECK(log_has_stop(&log));
	for (size_t i = 0; i < log.count; i++) {
		if (!log.ev[i].is_stop) TEST_EQ_U32(log.ev[i].duty_permille, 25U);
	}

	buzzer_u132_mute();
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_CHECK(log.count >= 1U && log.ev[log.count - 1U].is_stop);

	/* 1a. EARTHQUAKE_TSUNAMI chime vs beep, plus OTHER_JALERT / CMAS, plus multi-step tick_ms */
	log.count = 0;
	TEST_EQ_INT(buzzer_u132_set_style(BUZZER_STYLE_CHIME), 0);
	buzzer_u132_trigger(ETWS_CAT_EARTHQUAKE_TSUNAMI, false);
	TEST_CHECK(buzzer_u132_is_active());
	/* Single large tick_ms(300) advances cleanly across multiple 60 ms steps */
	buzzer_u132_tick_ms(300);
	buzzer_u132_tick_ms(500);
	TEST_EQ_U32(buzzer_u132_elapsed_ms(), 800U);
	TEST_CHECK(log_has_freq(&log, 1047U));
	TEST_CHECK(log_has_freq(&log, 1568U));
	TEST_CHECK(log_has_freq(&log, 2349U));
	buzzer_u132_mute();

	TEST_EQ_INT(buzzer_u132_set_style(BUZZER_STYLE_BEEP), 0);
	log.count = 0;
	buzzer_u132_trigger(ETWS_CAT_EARTHQUAKE_TSUNAMI, false);
	TEST_CHECK(log_has_freq(&log, 4000U));
	buzzer_u132_mute();

	log.count = 0;
	buzzer_u132_trigger(ETWS_CAT_OTHER_JALERT, false);
	for (int i = 0; i < 10; i++) buzzer_u132_tick_ms(100);
	TEST_CHECK(log_has_freq(&log, 4000U));
	TEST_CHECK(log_has_stop(&log));
	buzzer_u132_mute();

	log.count = 0;
	buzzer_u132_trigger(ETWS_CAT_CMAS, false);
	for (int i = 0; i < 10; i++) buzzer_u132_tick_ms(100);
	TEST_CHECK(log_has_freq(&log, 4000U));
	buzzer_u132_mute();

	/* 1b. Volume validation & scaling (1 -> duty 5, 10 -> duty 500) + beep style */
	TEST_CHECK(buzzer_u132_set_volume(0U) < 0);
	TEST_CHECK(buzzer_u132_set_volume(11U) < 0);
	TEST_EQ_INT(buzzer_u132_set_volume(1U), 0);
	TEST_EQ_U32(buzzer_u132_get_volume(), 1U);
	log.count = 0;
	TEST_EQ_INT(buzzer_u132_set_style(BUZZER_STYLE_BEEP), 0);
	buzzer_u132_trigger(ETWS_CAT_EARTHQUAKE, false);
	for (int i = 0; i < 12; i++) buzzer_u132_tick_ms(50);
	TEST_CHECK(log_has_freq(&log, 4000U));
	TEST_CHECK(!log.ev[0].is_stop && log.ev[0].duty_permille == 5U);
	TEST_EQ_INT(buzzer_u132_set_volume(10U), 0);
	log.count = 0;
	buzzer_u132_trigger(ETWS_CAT_EARTHQUAKE, false);
	TEST_CHECK(!log.ev[0].is_stop && log.ev[0].duty_permille == 500U);
	buzzer_u132_mute();

	/* 1c. 1-shot preview auto-stops cleanly for all presets */
	TEST_CHECK(buzzer_u132_preview(NULL) < 0);
	TEST_CHECK(buzzer_u132_preview("nonexistent") < 0);
	const char *presets[] = {"chime", "eqtsunami", "tsunami", "jalert", "beep", "test"};
	for (size_t p = 0; p < sizeof(presets) / sizeof(presets[0]); p++) {
		log.count = 0;
		TEST_EQ_INT(buzzer_u132_preview(presets[p]), 0);
		TEST_CHECK(buzzer_u132_is_active());
		for (int i = 0; i < 40; i++) buzzer_u132_tick_ms(50);
		TEST_CHECK(!buzzer_u132_is_active());
		TEST_CHECK(log.count >= 1U && log.ev[log.count - 1U].is_stop);
	}

	/* 2. TSUNAMI: dual-tone 3500 / 2800 Hz + max_sec safety cutoff */
	buzzer_u132_init(&hal, 2); /* 2-second safety cap */
	log.count = 0;
	buzzer_u132_trigger(ETWS_CAT_TSUNAMI, false);
	TEST_CHECK(buzzer_u132_is_active());
	for (int i = 0; i < 50; i++) {
		buzzer_u132_tick_ms(50); /* 2500 ms total > 2000 ms cap */
	}
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_CHECK(log_has_freq(&log, 3500U));
	TEST_CHECK(log_has_freq(&log, 2800U));
	TEST_CHECK(log.ev[log.count - 1U].is_stop);

	/* 2b. max_sec == 0 falls back to BUZZER_U132_DEFAULT_MAX_SEC (30 s) */
	buzzer_u132_init(&hal, 0);
	log.count = 0;
	buzzer_u132_trigger(ETWS_CAT_TSUNAMI, false);
	for (int i = 0; i < 29; i++) {
		buzzer_u132_tick_ms(1000);
		log.count = 0; /* keep mock ring bounded */
	}
	TEST_CHECK(buzzer_u132_is_active());
	TEST_EQ_U32(buzzer_u132_elapsed_ms(), 29000U);
	buzzer_u132_tick_ms(1000);
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_EQ_U32(buzzer_u132_elapsed_ms(), 30000U);
	TEST_CHECK(log.count >= 1U && log.ev[log.count - 1U].is_stop);

	/* 3. TEST: 2x 2000 Hz beeps -> auto-stops cleanly */
	buzzer_u132_init(&hal, 30);
	log.count = 0;
	buzzer_u132_trigger(ETWS_CAT_TEST, true);
	TEST_CHECK(buzzer_u132_is_active());
	for (int i = 0; i < 20; i++) buzzer_u132_tick_ms(50);
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_CHECK(log_has_freq(&log, 2000U));
	TEST_CHECK(log.ev[log.count - 1U].is_stop);

	/* 4. Live mid-tone volume change updates active PWM duty immediately */
	buzzer_u132_init(&hal, 30);
	TEST_EQ_INT(buzzer_u132_set_volume(2U), 0); /* duty 12 */
	log.count = 0;
	buzzer_u132_trigger(ETWS_CAT_EARTHQUAKE, false);
	TEST_EQ_U32(log.ev[0].duty_permille, 12U);
	TEST_EQ_INT(buzzer_u132_set_volume(8U), 0); /* duty 275 */
	TEST_EQ_U32(log.ev[log.count - 1U].duty_permille, 275U);

	buzzer_u132_deinit();
	TEST_CHECK(log.ev[log.count - 1U].is_stop);
	TEST_EQ_U32(buzzer_u132_elapsed_ms(), 0U);
}

static void test_buzzer_scan_cues(void)
{
	buzzer_log_t log = {0};
	buzzer_hal_t hal = {
		.pwm_set = mock_pwm_set,
		.pwm_stop_low = mock_pwm_stop_low,
		.ctx = &log,
	};

	/* Uninitialized guard */
	TEST_EQ_INT(buzzer_u132_play_cue(BUZZER_CUE_SCAN_START), -ENODEV);
	TEST_EQ_INT(buzzer_u132_play_cue((buzzer_cue_t)99), -EINVAL);

	buzzer_u132_init(&hal, 30);
	TEST_EQ_INT(buzzer_u132_play_cue((buzzer_cue_t)99), -EINVAL);

	/* 1. SCAN_START at default vol=3 -> single 1568 Hz @ 13 permille, 60 ms */
	log.count = 0;
	TEST_EQ_INT(buzzer_u132_play_cue(BUZZER_CUE_SCAN_START), 0);
	TEST_CHECK(buzzer_u132_is_active());
	buzzer_u132_tick_ms(20);
	buzzer_u132_tick_ms(20);
	TEST_CHECK(buzzer_u132_is_active());
	buzzer_u132_tick_ms(20);
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_EQ_INT((int)log.count, 2);
	TEST_CHECK(!log.ev[0].is_stop);
	TEST_EQ_U32(log.ev[0].freq_hz, 1568U);
	TEST_EQ_U32(log.ev[0].duty_permille, 13U);
	TEST_CHECK(log.ev[1].is_stop);

	/* 2. SCAN_DONE at default vol=3 -> exact [set(1568,13), stop, set(2093,13), stop] over 200 ms */
	log.count = 0;
	TEST_EQ_INT(buzzer_u132_play_cue(BUZZER_CUE_SCAN_DONE), 0);
	TEST_CHECK(buzzer_u132_is_active());
	for (int i = 0; i < 9; i++) buzzer_u132_tick_ms(20); /* 180 ms */
	TEST_CHECK(buzzer_u132_is_active());
	buzzer_u132_tick_ms(20); /* 200 ms */
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_EQ_INT((int)log.count, 4);
	TEST_CHECK(!log.ev[0].is_stop);
	TEST_EQ_U32(log.ev[0].freq_hz, 1568U);
	TEST_EQ_U32(log.ev[0].duty_permille, 13U);
	TEST_CHECK(log.ev[1].is_stop);
	TEST_CHECK(!log.ev[2].is_stop);
	TEST_EQ_U32(log.ev[2].freq_hz, 2093U);
	TEST_EQ_U32(log.ev[2].duty_permille, 13U);
	TEST_CHECK(log.ev[3].is_stop);

	/* 3. Volume scaling on SCAN_START (vol=1 -> 3 permille, vol=10 -> 250 permille) */
	TEST_EQ_INT(buzzer_u132_set_volume(1U), 0);
	log.count = 0;
	TEST_EQ_INT(buzzer_u132_play_cue(BUZZER_CUE_SCAN_START), 0);
	TEST_CHECK(!log.ev[0].is_stop);
	TEST_EQ_U32(log.ev[0].duty_permille, 3U);
	buzzer_u132_mute();

	TEST_EQ_INT(buzzer_u132_set_volume(10U), 0);
	log.count = 0;
	TEST_EQ_INT(buzzer_u132_play_cue(BUZZER_CUE_SCAN_START), 0);
	TEST_CHECK(!log.ev[0].is_stop);
	TEST_EQ_U32(log.ev[0].duty_permille, 250U);
	buzzer_u132_mute();

	/* 4. Emergency alarm priority guard: continuous ETWS alarm must not be interrupted */
	TEST_EQ_INT(buzzer_u132_set_volume(3U), 0);
	log.count = 0;
	buzzer_u132_trigger(ETWS_CAT_EARTHQUAKE, false);
	TEST_CHECK(buzzer_u132_is_active());
	size_t alarm_ev_count = log.count;
	TEST_EQ_INT(buzzer_u132_play_cue(BUZZER_CUE_SCAN_START), -EBUSY);
	TEST_EQ_INT(buzzer_u132_play_cue(BUZZER_CUE_SCAN_DONE), -EBUSY);
	TEST_CHECK(buzzer_u132_is_active());
	TEST_EQ_INT((int)log.count, (int)alarm_ev_count);
	buzzer_u132_mute();
	TEST_EQ_INT(buzzer_u132_play_cue(BUZZER_CUE_SCAN_START), 0);
	buzzer_u132_mute();

	/* 5. Preview presets "scan_start" and "scan_done" auto-stop cleanly to LOW */
	log.count = 0;
	TEST_EQ_INT(buzzer_u132_preview("scan_start"), 0);
	for (int i = 0; i < 10; i++) buzzer_u132_tick_ms(20);
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_CHECK(log_has_freq(&log, 1568U));
	TEST_CHECK(log.count >= 1U && log.ev[log.count - 1U].is_stop);

	log.count = 0;
	TEST_EQ_INT(buzzer_u132_preview("scan_done"), 0);
	for (int i = 0; i < 15; i++) buzzer_u132_tick_ms(20);
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_CHECK(log_has_freq(&log, 1568U));
	TEST_CHECK(log_has_freq(&log, 2093U));
	TEST_CHECK(log.count >= 1U && log.ev[log.count - 1U].is_stop);

	buzzer_u132_deinit();
	TEST_CHECK(log.ev[log.count - 1U].is_stop);
}

/* ---- etws_button debounce, short & long press checks ---- */
static void test_button(void)
{
	/* NULL guards */
	TEST_EQ_INT(etws_button_poll(NULL, true, 0), ETWS_BTN_NONE);
	TEST_CHECK(!etws_remote_ack_step(NULL, true, false));

	etws_button_t btn;
	etws_button_init(&btn);

	/* Idle high */
	TEST_EQ_INT(etws_button_poll(&btn, false, 0), ETWS_BTN_NONE);

	/* Short glitch < 40 ms ignored */
	TEST_EQ_INT(etws_button_poll(&btn, true, 10), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 35), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 45), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 100), ETWS_BTN_NONE);

	/* Valid short press (~200 ms) emits ETWS_BTN_SHORT once upon debounced release */
	TEST_EQ_INT(etws_button_poll(&btn, true, 200), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 245), ETWS_BTN_NONE); /* stable pressed */
	TEST_EQ_INT(etws_button_poll(&btn, true, 400), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 410), ETWS_BTN_NONE); /* bouncing release */
	TEST_EQ_INT(etws_button_poll(&btn, false, 455), ETWS_BTN_SHORT);
	TEST_EQ_INT(etws_button_poll(&btn, false, 500), ETWS_BTN_NONE);

	/* Long press >= 2000 ms emits ETWS_BTN_LONG exactly once; release does NOT emit SHORT */
	TEST_EQ_INT(etws_button_poll(&btn, true, 1000), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 1050), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 2900), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 3100), ETWS_BTN_LONG);
	TEST_EQ_INT(etws_button_poll(&btn, true, 3500), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 3600), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 3660), ETWS_BTN_NONE);

	/* Dead-zone press (1000..1999 ms) emits neither SHORT nor LONG */
	TEST_EQ_INT(etws_button_poll(&btn, true, 5000), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 5050), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 6450), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 6500), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 6560), ETWS_BTN_NONE);

	/* Post-long-press 1500 ms guard: chatter/re-touch after 3.5 s hold emits NO SHORT */
	TEST_EQ_INT(etws_button_poll(&btn, true, 10000), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 10050), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 12050), ETWS_BTN_LONG);
	TEST_EQ_INT(etws_button_poll(&btn, true, 13500), ETWS_BTN_NONE); /* held 3.5 s total */
	TEST_EQ_INT(etws_button_poll(&btn, false, 13550), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 13600), ETWS_BTN_NONE); /* guard until 15100 */

	/* Immediate bounce/re-touch wholly inside guard -> ignored */
	TEST_EQ_INT(etws_button_poll(&btn, true, 13700), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 13750), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 13850), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 13900), ETWS_BTN_NONE);

	/* Re-touch starting inside guard (15000 < 15100) and releasing past guard (15250) -> ignored */
	TEST_EQ_INT(etws_button_poll(&btn, true, 14950), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 15000), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 15200), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 15250), ETWS_BTN_NONE);

	/* Clean short press after guard expires -> ETWS_BTN_SHORT */
	TEST_EQ_INT(etws_button_poll(&btn, true, 15400), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, true, 15450), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 15600), ETWS_BTN_NONE);
	TEST_EQ_INT(etws_button_poll(&btn, false, 15650), ETWS_BTN_SHORT);
}

static void test_remote_ack_input(void)
{
	/* Booting with pin stuck LOW must latch cleanly without false trigger. */
	etws_remote_ack_t stuck;
	etws_remote_ack_reset(&stuck);
	TEST_CHECK(!etws_remote_ack_step(&stuck, true, false));
	TEST_CHECK(!etws_remote_ack_step(&stuck, true, false));
	TEST_CHECK(!etws_remote_ack_step(&stuck, true, false));
	TEST_CHECK(!etws_remote_ack_step(&stuck, false, false)); /* now armed (seen HIGH) */
	TEST_CHECK(!etws_remote_ack_step(&stuck, false, false));

	/* Booting with pin HIGH: ignore 20 ms glitch, fire once on 2x20 ms LOW ticks. */
	buzzer_log_t log = {0};
	buzzer_hal_t hal = {
		.pwm_set = mock_pwm_set,
		.pwm_stop_low = mock_pwm_stop_low,
		.ctx = &log,
	};
	buzzer_u132_init(&hal, 30);
	oled_meter_init_host();
	oled_meter_lock_reset(2142400);
	oled_meter_lock_update(2142400, 84, -39.8f, 10.9f, -4000.0f, -2718, true);
	uint8_t fb_base[64][16], fb_after[64][16];
	oled_meter_get_fb(fb_base);

	etws_alert_t alert = {
		.message_id = 0x1100,
		.serial_number = 0x4001,
		.category = ETWS_CAT_EARTHQUAKE,
		.has_primary = true,
		.has_secondary = true,
		.simulated = true,
	};
	snprintf(alert.text_utf8, sizeof(alert.text_utf8), "緊急地震速報");
	oled_meter_etws_alert(&alert, false, "UART:TX");
	buzzer_u132_trigger(ETWS_CAT_EARTHQUAKE, false);
	TEST_CHECK(oled_meter_is_alert_active());
	TEST_CHECK(buzzer_u132_is_active());

	etws_remote_ack_t rack;
	etws_remote_ack_reset(&rack);
	TEST_CHECK(!etws_remote_ack_step(&rack, false, false)); /* boot idle HIGH */
	TEST_CHECK(!etws_remote_ack_step(&rack, true, false));  /* single 20 ms glitch */
	TEST_CHECK(!etws_remote_ack_step(&rack, false, false)); /* cleared */

	/* 500 ms LOW pulse sampled every 20 ms fires once on 2nd tick */
	TEST_CHECK(!etws_remote_ack_step(&rack, true, false));
	bool fired = etws_remote_ack_step(&rack, true, false);
	TEST_CHECK(fired);
	if (fired) {
		buzzer_u132_mute();
		oled_meter_etws_clear();
	}
	TEST_CHECK(!buzzer_u132_is_active());
	TEST_CHECK(!oled_meter_is_alert_active());
	oled_meter_get_fb(fb_after);
	TEST_CHECK(memcmp(fb_after, fb_base, sizeof(fb_base)) == 0);
	TEST_CHECK(log.count >= 1U && log.ev[log.count - 1U].is_stop);

	/* Remaining hold must NOT re-trigger. */
	for (int i = 0; i < 20; i++) {
		TEST_CHECK(!etws_remote_ack_step(&rack, true, false));
	}
	/* Return HIGH rearms. */
	TEST_CHECK(!etws_remote_ack_step(&rack, false, false));

	/* Suppressed 120 ms PONG pulse must NOT trigger ACK even across 6 LOW ticks. */
	for (int i = 0; i < 6; i++) {
		TEST_CHECK(!etws_remote_ack_step(&rack, true, true));
	}
	TEST_CHECK(!etws_remote_ack_step(&rack, false, true));
	TEST_CHECK(!etws_remote_ack_step(&rack, false, false));

	/* Subsequent real ACK pulse fires cleanly again. */
	TEST_CHECK(!etws_remote_ack_step(&rack, true, false));
	TEST_CHECK(etws_remote_ack_step(&rack, true, false));
	buzzer_u132_deinit();
}

int main(void)
{
	test_sim_presets();
	test_oled_alert_ui();
	test_oled_layout_boundaries_and_lock_states();
	test_buzzer_driver();
	test_buzzer_scan_cues();
	test_button();
	test_remote_ack_input();
	puts("ETWS sim presets, OLED alert UI, buzzer_u132 HAL, and button checks passed");
	return 0;
}
