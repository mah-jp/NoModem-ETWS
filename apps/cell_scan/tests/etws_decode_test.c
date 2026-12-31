/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * Independent black-box acceptance & regression tests for M1:
 *   - etws_decode_paging (3GPP TS 36.331 PCCH-Message UPER)
 *   - sib1_cell (SIB10/SIB11/SIB12/SIB16 schedules, si_value_tag, tdd_config)
 *   - etws_decode_system_information (SIB10, SIB11, SIB12-r9, SIB16-v1130 skip)
 *   - etws_decode_cbs_text (CBS 82-byte page unwrap, UCS-2 UTF-16BE, GSM-7, UTF-8)
 *   - etws_engine_t (deduplication, primary->secondary update, OOO reassembly, timeout)
 *   - etws_clock_* (SIB16/SNTP/Manual UTC clock)
 */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "etws_decode.h"
#include "etws_rx.h"
#include "scan.h"
#include "test_assert.h"

static size_t unhex(const char *hex, uint8_t *out, size_t cap)
{
	size_t slen = strlen(hex);
	TEST_CHECK(slen % 2 == 0);
	size_t n = slen / 2;
	TEST_CHECK(n <= cap);
	for (size_t i = 0; i < n; i++) {
		unsigned b = 0;
		TEST_CHECK(sscanf(hex + 2 * i, "%2x", &b) == 1);
		out[i] = (uint8_t)b;
	}
	return n;
}

static void test_paging_vectors(void)
{
	uint8_t buf[64];
	etws_paging_t p;

	/*
	 * Vector P1: etws-Indication only
	 *   bit 0:    PCCH-MessageType c1 = 0
	 *   bits 1-4: Paging opt bitmap = 0(list), 0(sysInfoMod), 1(etws-Ind), 0(v890)
	 *   bits 5-7: pad 000 -> 0x10
	 */
	size_t len = unhex("10", buf, sizeof(buf));
	TEST_CHECK(etws_decode_paging(buf, len, &p) == 0);
	TEST_CHECK(p.valid && !p.system_info_modification);
	TEST_CHECK(p.etws_indication && !p.cmas_indication);

	/*
	 * Vector P2: PagingRecordList (s-TMSI + 15-digit IMSI) + sysInfoMod + etws-Ind
	 *   bit 0:    c1 = 0
	 *   bits 1-4: opt = 1110 (list=1, sysInfoMod=1, etws=1, v890=0)
	 *   bits 5-8: N-1 = 0001 (2 records)
	 *   rec 0:    ext=0, ueId ext=0, choice=0(s-TMSI), mmec=0xA5, m-tmsi=0x12345678, cn=ps(0)
	 *   rec 1:    ext=0, ueId ext=0, choice=1(imsi), len=15-6=9(1001),
	 *             digits 440101234567890 (60b), cn=cs(1)
	 *   pad 1b -> 0x708a5123456781944010123456789080
	 */
	len = unhex("708a5123456781944010123456789080", buf, sizeof(buf));
	TEST_CHECK(etws_decode_paging(buf, len, &p) == 0);
	TEST_CHECK(p.valid && p.system_info_modification);
	TEST_CHECK(p.etws_indication && !p.cmas_indication);

	/*
	 * Vector P3: Paging-v890-IEs (lateNonCriticalExtension=0xDEAD) +
	 *            Paging-v920-IEs (cmas-Indication-r9=true)
	 *   bit 0:    c1 = 0
	 *   bits 1-4: opt = 0001 (has_v890=1)
	 *   bits 5-6: v890 opt = 11 (lateExt=1, v920=1)
	 *   bits 7-14: lateExt len = 2
	 *   bits 15-30: 0xDEAD
	 *   bits 31-32: v920 opt = 10 (cmas=1, v1130=0) -> 0e05bd5b00
	 */
	len = unhex("0e05bd5b00", buf, sizeof(buf));
	TEST_CHECK(etws_decode_paging(buf, len, &p) == 0);
	TEST_CHECK(p.valid && !p.system_info_modification);
	TEST_CHECK(!p.etws_indication && p.cmas_indication);

	/*
	 * Vector P4: PagingRecordList (s-TMSI + 15-digit IMSI) +
	 *            Paging-v890-IEs (lateExt=0, v920=1) +
	 *            Paging-v920-IEs (cmas-Indication-r9=true, v1130=0)
	 *   -> 488a51234567819440101234567890b0
	 */
	len = unhex("488a51234567819440101234567890b0", buf, sizeof(buf));
	TEST_CHECK(etws_decode_paging(buf, len, &p) == 0);
	TEST_CHECK(p.valid && !p.system_info_modification);
	TEST_CHECK(!p.etws_indication && p.cmas_indication);

	/*
	 * Vector P5: subscriber-only PagingRecordList (s-TMSI + 15-digit IMSI),
	 *            no sysInfoMod, no etws-Indication, no v890 extension
	 *   -> 408a5123456781944010123456789080
	 */
	len = unhex("408a5123456781944010123456789080", buf, sizeof(buf));
	TEST_CHECK(etws_decode_paging(buf, len, &p) == 0);
	TEST_CHECK(p.valid && !p.system_info_modification);
	TEST_CHECK(!p.etws_indication && !p.cmas_indication);

	/* Negative / malformed / truncated Paging PDUs */
	TEST_CHECK(etws_decode_paging(NULL, 1, &p) < 0);
	TEST_CHECK(etws_decode_paging(buf, 0, &p) < 0);
	TEST_CHECK(etws_decode_paging(buf, 1, &p) < 0); /* 1 byte "0e" lacks v890 payload */

	uint8_t msg_ext[1] = {0x80}; /* PCCH-MessageType messageClassExtension (1) */
	TEST_CHECK(etws_decode_paging(msg_ext, sizeof(msg_ext), &p) < 0);

	/* Truncated P2 at every prefix length < 16 bytes (when records aren't finished) */
	len = unhex("708a5123456781944010123456789080", buf, sizeof(buf));
	for (size_t prefix = 0; prefix < len; prefix++) {
		TEST_CHECK(etws_decode_paging(buf, prefix, &p) < 0);
	}

	/* Truncated P3 prefixes */
	len = unhex("0e05bd5b00", buf, sizeof(buf));
	for (size_t prefix = 0; prefix < len; prefix++) {
		TEST_CHECK(etws_decode_paging(buf, prefix, &p) < 0);
	}

	/* Truncated P4 prefixes */
	len = unhex("488a51234567819440101234567890b0", buf, sizeof(buf));
	for (size_t prefix = 0; prefix < len; prefix++) {
		TEST_CHECK(etws_decode_paging(buf, prefix, &p) < 0);
	}
}

static void test_sib1_schedules(void)
{
	uint8_t buf[64];
	struct sib1_info info;

	/*
	 * FDD SIB1:
	 *   PLMN 440-10, TAC 0x1234, cellId 0x1234567, band 1,
	 *   SI0 (rf8 = 80ms):  sibType10 (7)
	 *   SI1 (rf16 = 160ms): sibType11 (8), sibType12-v920 (9)
	 *   SI2 (rf32 = 320ms): sibType16-v1130 (13)
	 *   si-WindowLength = ms20 (5), systemInfoValueTag = 19
	 */
	size_t len = unhex("405100211234123456780001009c8909416d98", buf, sizeof(buf));
	TEST_CHECK(sib1_cell(buf, (int)len, &info) == 0);
	TEST_CHECK(!info.tdd && info.tdd_config == -1 && info.band == 1);
	TEST_CHECK(info.si_value_tag == 19);
	TEST_CHECK(info.has_sib10 && info.sib10_schedule.period_ms == 80 &&
	       info.sib10_schedule.start_ms == 0 && info.sib10_schedule.window_ms == 20);
	TEST_CHECK(info.has_sib11 && info.sib11_schedule.period_ms == 160 &&
	       info.sib11_schedule.start_ms == 20 && info.sib11_schedule.window_ms == 20);
	TEST_CHECK(info.has_sib12 && info.sib12_schedule.period_ms == 160 &&
	       info.sib12_schedule.start_ms == 20 && info.sib12_schedule.window_ms == 20);
	TEST_CHECK(info.utc_schedule_result == SIB16_FOUND);
	TEST_CHECK(info.utc_schedule.period_ms == 320 && info.utc_schedule.start_ms == 40 &&
	       info.utc_schedule.window_ms == 20 && info.utc_schedule.tdd_config == -1);

	/*
	 * TDD SIB1:
	 *   PLMN 440-20, band 41, tdd-Config (subframeAssignment=1, ssf=7),
	 *   SI0 (rf16 = 160ms): sibType10 (7), sibType11 (8)
	 *   SI1 (rf32 = 320ms): sibType16-v1130 (13)
	 *   si-WindowLength = ms5 (2), systemInfoValueTag = 5
	 */
	len = unhex("50510041abcd0abcdef80280911d082d2e8a", buf, sizeof(buf));
	TEST_CHECK(sib1_cell(buf, (int)len, &info) == 0);
	TEST_CHECK(info.tdd && info.tdd_config == 1 && info.band == 41);
	TEST_CHECK(info.si_value_tag == 5);
	TEST_CHECK(info.has_sib10 && info.sib10_schedule.period_ms == 160 &&
	       info.sib10_schedule.start_ms == 0 && info.sib10_schedule.window_ms == 5 &&
	       info.sib10_schedule.tdd_config == 1);
	TEST_CHECK(info.has_sib11 && info.sib11_schedule.period_ms == 160 &&
	       info.sib11_schedule.start_ms == 0 && info.sib11_schedule.window_ms == 5);
	TEST_CHECK(!info.has_sib12);
	TEST_CHECK(info.utc_schedule_result == SIB16_FOUND);
	TEST_CHECK(info.utc_schedule.period_ms == 320 && info.utc_schedule.start_ms == 5 &&
	       info.utc_schedule.tdd_config == 1);
}

static void test_system_information_vectors(void)
{
	uint8_t buf[128];
	etws_si_result_t si;

	/* Table-driven SIB10 category & flag checks */
	const struct {
		const char *hex;
		uint16_t msg_id;
		uint16_t serial;
		uint8_t wt_code;
		bool emerg;
		bool popup;
		bool has_dummy;
		etws_category_t cat;
		bool is_test;
	} sib10_cases[] = {
		/*
		 * BCCH c1(0) systemInfo(0) r8(0) nonCritExt(0), count-1=0(5b),
		 * choice ext=0, sib10=8(4b), sib10 ext=0, has_dummy=0,
		 * msgId=0x1100, serial=0xC012, warningType=0x0180
		 */
		{"00201100c0120180", 0x1100, 0xC012, 0, true, true, false, ETWS_CAT_EARTHQUAKE, false},
		{"0020110100100280", 0x1101, 0x0010, 1, false, true, false, ETWS_CAT_TSUNAMI, false},
		{"0020110200200580", 0x1102, 0x0020, 2, true, true, false, ETWS_CAT_EARTHQUAKE_TSUNAMI, false},
		{"0020110400300800", 0x1104, 0x0030, 4, false, false, false, ETWS_CAT_OTHER_JALERT, false},
		{"0020a00000400000", 0xA000, 0x0040, 0, false, false, false, ETWS_CAT_OTHER_JALERT, false},
		/*
		 * Test alert 0x1103 with 50-byte dummy (0xA5 * 50)
		 */
		{"0021110300010600"
		 "a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5"
		 "a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5",
		 0x1103, 0x0001, 3, false, false, true, ETWS_CAT_TEST, true},
	};

	for (size_t i = 0; i < sizeof(sib10_cases) / sizeof(sib10_cases[0]); i++) {
		size_t len = unhex(sib10_cases[i].hex, buf, sizeof(buf));
		TEST_CHECK(etws_decode_system_information(buf, len, &si) == 0);
		TEST_CHECK(si.has_sib10 && !si.has_sib11 && !si.has_sib12);
		TEST_CHECK(si.sib10.message_id == sib10_cases[i].msg_id);
		TEST_CHECK(si.sib10.serial_number == sib10_cases[i].serial);
		TEST_CHECK(si.sib10.warning_type_code == sib10_cases[i].wt_code);
		TEST_CHECK(si.sib10.emergency_user_alert == sib10_cases[i].emerg);
		TEST_CHECK(si.sib10.popup == sib10_cases[i].popup);
		TEST_CHECK(si.sib10.has_dummy == sib10_cases[i].has_dummy);
		TEST_CHECK(etws_classify(si.sib10.message_id, true, si.sib10.warning_type_code) == sib10_cases[i].cat);
		TEST_CHECK(etws_is_test_message(si.sib10.message_id, true, si.sib10.warning_type_code) == sib10_cases[i].is_test);
	}

	/*
	 * SIB11 single-segment UCS-2 (DCS 0x48): "緊急地震速報"
	 *   c1(0) sysInfo(0) r8(0) noExt(0) count-1=0(5b)
	 *   ext=0, sib11=9(4b), sib11 ext=0, has_dcs=1
	 *   msgId=0x1100, serial=0xC012, lastSeg=1, segNum=0, len=12, UTF-16BE, dcs=0x48
	 */
	size_t len = unhex("00251100c0128018fb94c04aae612e0f203eb06290", buf, sizeof(buf));
	TEST_CHECK(etws_decode_system_information(buf, len, &si) == 0);
	TEST_CHECK(si.has_sib11 && !si.has_sib10);
	TEST_CHECK(si.sib11.message_id == 0x1100 && si.sib11.serial_number == 0xC012);
	TEST_CHECK(si.sib11.is_last_segment && si.sib11.segment_number == 0);
	TEST_CHECK(si.sib11.has_dcs && si.sib11.dcs == 0x48);
	char text[ETWS_TEXT_MAX];
	int tlen = etws_decode_cbs_text(si.sib11.segment_data, si.sib11.segment_len,
					si.sib11.dcs, text, sizeof(text));
	TEST_CHECK(tlen > 0);
	TEST_EQ_STR(text, "緊急地震速報");

	/*
	 * SIB11 GSM 7-bit (DCS 0x00): "ALERT TEST"
	 */
	len = unhex("002511030002801282cca2940aa316a65400", buf, sizeof(buf));
	TEST_CHECK(etws_decode_system_information(buf, len, &si) == 0);
	TEST_CHECK(si.has_sib11 && si.sib11.message_id == 0x1103 && si.sib11.dcs == 0x00);
	tlen = etws_decode_cbs_text(si.sib11.segment_data, si.sib11.segment_len,
				    si.sib11.dcs, text, sizeof(text));
	TEST_CHECK(tlen > 0);
	TEST_EQ_STR(text, "ALERT TEST");

	/*
	 * SIB16-v1130 (ext index 4, skipped) + SIB12-r9 (ext index 0, open type,
	 * 2 root optionality bits has_dcs=1 + has_lateNonCriticalExtension=1,
	 * message="CMAS Alert", dcs=0x44, lateExt=0xCAFE)
	 */
	len = unhex("00c2028021004000400ab111240018014869a82a64082d8cae4e8880595fc000",
		    buf, sizeof(buf));
	TEST_CHECK(etws_decode_system_information(buf, len, &si) == 0);
	TEST_CHECK(si.has_sib12 && !si.has_sib10 && !si.has_sib11);
	TEST_CHECK(si.sib12.message_id == 0x1112 && si.sib12.serial_number == 0x4001);
	TEST_CHECK(si.sib12.is_last_segment && si.sib12.segment_number == 0);
	TEST_CHECK(si.sib12.has_dcs && si.sib12.dcs == 0x44);
	tlen = etws_decode_cbs_text(si.sib12.segment_data, si.sib12.segment_len,
				    si.sib12.dcs, text, sizeof(text));
	TEST_CHECK(tlen > 0);
	TEST_EQ_STR(text, "CMAS Alert");

	/* 8-bit DCS 0x44 UTF-8 validation: reject overlong/surrogates/>U+10FFFF, keep valid boundaries */
	const uint8_t bad_utf8[] = {
		0xE0, 0x80, 0x80,             /* overlong 3-byte -> ??? */
		0xF0, 0x80, 0x80, 0x80,       /* overlong 4-byte -> ???? */
		0xED, 0xA0, 0x80,             /* surrogate U+D800 -> ??? */
		0xF4, 0x90, 0x80, 0x80,       /* > U+10FFFF -> ???? */
	};
	tlen = etws_decode_cbs_text(bad_utf8, sizeof(bad_utf8), 0x44, text, sizeof(text));
	TEST_EQ_INT(tlen, 14);
	TEST_EQ_STR(text, "??????????????");

	const uint8_t good_utf8[] = {
		0xE0, 0xA0, 0x80,             /* U+0800 */
		0xED, 0x9F, 0xBF,             /* U+D7FF */
		0xF0, 0x90, 0x80, 0x80,       /* U+10000 */
		0xF4, 0x8F, 0xBF, 0xBF,       /* U+10FFFF */
	};
	tlen = etws_decode_cbs_text(good_utf8, sizeof(good_utf8), 0x44, text, sizeof(text));
	TEST_EQ_INT(tlen, (int)sizeof(good_utf8));
	TEST_CHECK(memcmp(text, good_utf8, sizeof(good_utf8)) == 0);

	/* Truncated / corrupt SystemInformation PDUs rejected cleanly */
	TEST_CHECK(etws_decode_system_information(NULL, 4, &si) < 0);
	TEST_CHECK(etws_decode_system_information(buf, 0, &si) < 0);
	for (size_t prefix = 0; prefix < len; prefix++) {
		/* Any prefix shorter than the full SIB16+SIB12 PDU must fail before/during SIB12 */
		if (prefix < 11) TEST_CHECK(etws_decode_system_information(buf, prefix, &si) < 0);
	}
	uint8_t wrong_choice[2] = {0x40, 0x00}; /* BCCH c1 SIB1 instead of SystemInformation */
	TEST_CHECK(etws_decode_system_information(wrong_choice, sizeof(wrong_choice), &si) < 0);
}

typedef struct {
	int primary_calls;
	int secondary_calls;
	etws_alert_t last_primary;
	etws_alert_t last_secondary;
} eng_probe_t;

static void on_primary(const etws_alert_t *a, void *u)
{
	eng_probe_t *p = (eng_probe_t *)u;
	p->primary_calls++;
	p->last_primary = *a;
}

static void on_secondary(const etws_alert_t *a, void *u)
{
	eng_probe_t *p = (eng_probe_t *)u;
	p->secondary_calls++;
	p->last_secondary = *a;
}

static void test_engine_dedup_reassembly_timeout(void)
{
	uint8_t sib10_pdu[16], seg0_pdu[128], seg1_pdu[128];
	size_t l10 = unhex("00201100c0200180", sib10_pdu, sizeof(sib10_pdu));
	/* 2-segment CBS 82-byte page ("緊急地震速報テスト" UTF-16BE, DCS 0x11) */
	size_t lseg0 = unhex(
		"00251100c020006402fb94c04aae612e0f203eb062618c61726190"
		"0000000000000000000000000000000000000000000000000000000000000022",
		seg0_pdu, sizeof(seg0_pdu));
	size_t lseg1 = unhex(
		"00251100c020824400000000000000000000000000000000000000"
		"00000000000000000000000000002422",
		seg1_pdu, sizeof(seg1_pdu));

	eng_probe_t probe = {0};
	etws_engine_t eng;
	etws_engine_init(&eng, on_primary, on_secondary, &probe);

	/* 1. Primary SIB10 triggers on_primary_alert */
	TEST_EQ_INT(etws_engine_feed_si(&eng, sib10_pdu, l10, 1000, 1790000000000LL, false), 1);
	TEST_CHECK(probe.primary_calls == 1 && probe.secondary_calls == 0);
	TEST_CHECK(probe.last_primary.has_primary && !probe.last_primary.has_secondary);

	/* 2. Duplicate SIB10 (same message_id + serial_number) suppressed */
	TEST_EQ_INT(etws_engine_feed_si(&eng, sib10_pdu, l10, 1200, 1790000000200LL, false), 0);
	TEST_CHECK(probe.primary_calls == 1 && eng.dup_dropped_count == 1);

	/* 3. Out-of-order SIB11 (seg1 first, then seg0) completes CBS text WITHOUT re-firing primary */
	TEST_EQ_INT(etws_engine_feed_si(&eng, seg1_pdu, lseg1, 1300, 1790000000300LL, false), 0);
	TEST_CHECK(probe.secondary_calls == 0);
	TEST_EQ_INT(etws_engine_feed_si(&eng, seg0_pdu, lseg0, 1400, 1790000000400LL, false), 1);
	TEST_CHECK(probe.primary_calls == 1 && probe.secondary_calls == 1);
	TEST_CHECK(probe.last_secondary.has_primary && probe.last_secondary.has_secondary);
	TEST_EQ_STR(probe.last_secondary.text_utf8, "緊急地震速報テスト");

	/* 4. Duplicate SIB11 segment after completion also dropped */
	TEST_EQ_INT(etws_engine_feed_si(&eng, seg0_pdu, lseg0, 1500, 1790000000500LL, false), 0);
	TEST_EQ_INT(probe.secondary_calls, 1);

	/* 5. Incremented update number in serial_number (0xC021) is accepted as new alert */
	uint8_t sib10_upd[16];
	size_t l10u = unhex("00201100c0210180", sib10_upd, sizeof(sib10_upd));
	TEST_EQ_INT(etws_engine_feed_si(&eng, sib10_upd, l10u, 2000, 1790000001000LL, false), 1);
	TEST_EQ_INT(probe.primary_calls, 2);

	/* 6. Missing-segment timeout cleanup: feed only seg1 of 0xC030 */
	etws_sib11_segment_t orphan = {
		.message_id = 0x1100,
		.serial_number = 0xC030,
		.is_last_segment = true,
		.segment_number = 1,
		.has_dcs = true,
		.dcs = 0x44,
		.segment_len = 4,
		.segment_data = {'T', 'E', 'S', 'T'},
	};
	TEST_EQ_INT(etws_engine_feed_segment(&eng, &orphan, false, 10000, 0, false), 0);
	TEST_CHECK(eng.reasm.active && eng.reasm.serial_number == 0xC030);

	/* After ETWS_REASSEMBLY_TIMEOUT_MS, new single-segment 0xC031 replaces stale slot cleanly */
	etws_sib11_segment_t fresh = {
		.message_id = 0x1100,
		.serial_number = 0xC031,
		.is_last_segment = true,
		.segment_number = 0,
		.has_dcs = true,
		.dcs = 0x44,
		.segment_len = 2,
		.segment_data = {'O', 'K'},
	};
	TEST_EQ_INT(etws_engine_feed_segment(&eng, &fresh, false,
					     10000 + ETWS_REASSEMBLY_TIMEOUT_MS + 100, 0, false), 1);
	TEST_EQ_INT(probe.secondary_calls, 2);
	TEST_EQ_STR(probe.last_secondary.text_utf8, "OK");
}

static void test_clock(void)
{
	etws_clock_clear();
	TEST_CHECK(!etws_clock_is_valid());
	TEST_EQ_I64(etws_clock_now_unix_ms(), 0);
	TEST_EQ_INT(etws_clock_source(), ETWS_CLOCK_NONE);
	TEST_EQ_STR(etws_clock_source_name(), "NONE");

	etws_clock_set_sib16(1790000000000LL);
	TEST_CHECK(etws_clock_is_valid());
	TEST_EQ_INT(etws_clock_source(), ETWS_CLOCK_SIB16);
	TEST_CHECK(etws_clock_now_unix_ms() >= 1790000000000LL);
	TEST_EQ_STR(etws_clock_source_name(), "SIB16");

	etws_clock_set_sntp(1790000010000LL);
	TEST_EQ_INT(etws_clock_source(), ETWS_CLOCK_SNTP);
	TEST_CHECK(etws_clock_now_unix_ms() >= 1790000010000LL);
	TEST_EQ_STR(etws_clock_source_name(), "SNTP");

	etws_clock_set_manual(1790000020000LL);
	TEST_EQ_INT(etws_clock_source(), ETWS_CLOCK_MANUAL);
	TEST_CHECK(etws_clock_now_unix_ms() >= 1790000020000LL);
	TEST_EQ_STR(etws_clock_source_name(), "MANUAL");

	etws_clock_clear();
	TEST_CHECK(!etws_clock_is_valid());
	TEST_EQ_I64(etws_clock_now_unix_ms(), 0);
}

static void test_dedup_wraparound_and_max_segments(void)
{
	/* 1. 16-entry dedup ring full wraparound & eviction: 17th entry evicts 1st */
	eng_probe_t probe = {0};
	etws_engine_t eng;
	etws_engine_init(&eng, on_primary, on_secondary, &probe);

	for (uint16_t i = 0; i < ETWS_DEDUP_CAP; i++) {
		etws_sib10_t s = {
			.message_id = 0x1100U,
			.serial_number = (uint16_t)(0x5000U + i),
			.warning_type_code = 0U,
		};
		TEST_EQ_INT(etws_engine_feed_sib10(&eng, &s, 100 + i, 0, false), 1);
	}
	TEST_EQ_U32(probe.primary_calls, ETWS_DEDUP_CAP);

	/* Oldest (0x5000) is still in ring -> duplicate dropped */
	etws_sib10_t first = {.message_id = 0x1100U, .serial_number = 0x5000U};
	TEST_EQ_INT(etws_engine_feed_sib10(&eng, &first, 200, 0, false), 0);

	/* 17th unique serial evicts 0x5000 */
	etws_sib10_t s17 = {.message_id = 0x1100U, .serial_number = (uint16_t)(0x5000U + ETWS_DEDUP_CAP)};
	TEST_EQ_INT(etws_engine_feed_sib10(&eng, &s17, 201, 0, false), 1);
	TEST_EQ_INT(etws_engine_feed_sib10(&eng, &first, 202, 0, false), 1);

	/* 2. 16-segment max out-of-order reassembly */
	etws_engine_reset(&eng);
	memset(&probe, 0, sizeof(probe));
	for (int idx = (int)ETWS_MAX_SEGMENTS - 1; idx >= 0; idx--) {
		etws_sib11_segment_t seg = {
			.message_id = 0x1100U,
			.serial_number = 0x6001U,
			.is_last_segment = (idx == (int)ETWS_MAX_SEGMENTS - 1),
			.segment_number = (uint8_t)idx,
			.has_dcs = (idx == 0),
			.dcs = 0x44U,
			.segment_len = 2U,
		};
		seg.segment_data[0] = (uint8_t)('A' + idx);
		seg.segment_data[1] = (uint8_t)('a' + idx);
		int rc = etws_engine_feed_segment(&eng, &seg, false, 1000, 0, false);
		TEST_EQ_INT(rc, idx == 0 ? 1 : 0);
	}
	TEST_EQ_U32(probe.secondary_calls, 1U);
	TEST_EQ_STR(probe.last_secondary.text_utf8, "AaBbCcDdEeFfGgHhIiJjKkLlMmNnOoPp");

	/* 3. Reassembly > ETWS_MAX_REASSEMBLED_BYTES (2048 B) returns -EFBIG and resets slot */
	for (uint8_t idx = 0; idx < 9U; idx++) {
		etws_sib11_segment_t big = {
			.message_id = 0x1100U,
			.serial_number = 0x6002U,
			.is_last_segment = (idx == 8U),
			.segment_number = idx,
			.has_dcs = (idx == 0U),
			.dcs = 0x44U,
			.segment_len = ETWS_MAX_SEGMENT_BYTES,
		};
		memset(big.segment_data, 'X', sizeof(big.segment_data));
		int rc = etws_engine_feed_segment(&eng, &big, false, 2000, 0, false);
		if (idx < 8U) {
			TEST_EQ_INT(rc, 0);
		} else {
			TEST_EQ_INT(rc, -EFBIG);
			TEST_CHECK(!eng.reasm.active);
		}
	}
}

static void test_utf8_helper_sfn_projection_sib1_dup_and_strerror(void)
{
	/* 1. Shared etws_utf8_next_cp RFC 3629 boundaries */
	uint32_t cp = 0;
	TEST_EQ_INT(etws_utf8_next_cp("", &cp), 0);
	TEST_EQ_INT(etws_utf8_next_cp("Z", &cp), 1);
	TEST_EQ_U32(cp, 'Z');
	TEST_EQ_INT(etws_utf8_next_cp("\xE6\x9D\xB1", &cp), 3); /* 東 U+6771 */
	TEST_EQ_U32(cp, 0x6771U);
	TEST_EQ_INT(etws_utf8_next_cp("\xF0\x9F\x9A\xA8", &cp), 4); /* 🚨 U+1F6A8 */
	TEST_EQ_U32(cp, 0x1F6A8U);
	TEST_EQ_INT(etws_utf8_next_cp("\xC0\xAF", &cp), 1); /* overlong 2-byte */
	TEST_EQ_U32(cp, 0xFFFDU);
	TEST_EQ_INT(etws_utf8_next_cp("\xED\xA0\x80", &cp), 1); /* surrogate U+D800 */
	TEST_EQ_U32(cp, 0xFFFDU);
	TEST_EQ_INT(etws_utf8_next_cp("\xF4\x90\x80\x80", &cp), 1); /* > U+10FFFF */
	TEST_EQ_U32(cp, 0xFFFDU);

	/* 2. etws_rx_project_sfn across crystal offsets & 1023->0 wrap & >30s stale */
	const uint64_t t0 = 100000000ULL;
	uint16_t sfn = 0;
	/* Exact 5 frames forward at 0 ppb */
	TEST_CHECK(etws_rx_project_sfn(t0, 1021U, t0 + 5ULL * 2400000ULL, 0, &sfn));
	TEST_EQ_U32(sfn, 2U); /* wraps 1021 + 5 = 1026 mod 1024 */
	/* Crystal drift +50000 ppb (+50 ppm) over 1000 frames (10 s) */
	uint64_t dt_pos = (uint64_t)(1000.0 * 2400000.0 * (1.0 + 50000e-9) + 0.5);
	TEST_CHECK(etws_rx_project_sfn(t0, 100U, t0 + dt_pos, 50000, &sfn));
	TEST_EQ_U32(sfn, (100U + 1000U) & 1023U);
	/* Crystal drift -50000 ppb (-50 ppm) over 500 frames (5 s) */
	uint64_t dt_neg = (uint64_t)(500.0 * 2400000.0 * (1.0 - 50000e-9) + 0.5);
	TEST_CHECK(etws_rx_project_sfn(t0, 200U, t0 + dt_neg, -50000, &sfn));
	TEST_EQ_U32(sfn, 700U);
	/* > 30 s elapsed -> rejected */
	TEST_CHECK(!etws_rx_project_sfn(t0, 0U, t0 + 3001ULL * 2400000ULL, 0, &sfn));
	/* > 5 ms before anchor -> rejected */
	TEST_CHECK(!etws_rx_project_sfn(t0, 0U, t0 - 1500000ULL, 0, &sfn));

	/* 3. etws_rx_is_watch_active */
	etws_rx_ctx_t ctx;
	etws_rx_init(&ctx, NULL);
	TEST_CHECK(!etws_rx_is_watch_active(&ctx, 1000));
	ctx.sib10_watch_until_ms = 5000;
	TEST_CHECK(etws_rx_is_watch_active(&ctx, 4999));
	TEST_CHECK(!etws_rx_is_watch_active(&ctx, 5000));
	ctx.sib12_watch_until_ms = 8000;
	TEST_CHECK(etws_rx_is_watch_active(&ctx, 7999));
	TEST_CHECK(!etws_rx_is_watch_active(&ctx, 8000));

	/* 4. Duplicate sibType10 in SIB1 schedulingInfoList rejected.
	 * Copy exact valid FDD SIB1 bytes (SI0: rf8 sib10; SI1: rf16 sib11,sib12; SI2: rf32 sib16)
	 * and patch SI1's first SIB-Type (1000=sib11) -> 0111=sib10.
	 * Verify bit offset deterministically from valid hex bytes "405100211234123456780001009c8909416d98". */
	uint8_t sib1_valid[64];
	size_t slen = unhex("405100211234123456780001009c8909416d98", sib1_valid, sizeof(sib1_valid));
	struct sib1_info info;
	TEST_EQ_INT(sib1_cell(sib1_valid, (int)slen, &info), 0);
	TEST_CHECK(info.has_sib10 && info.has_sib11 && info.has_sib12);

	/* Compute exact bit position of SI1's sib_type==8 by scanning after schedulingInfoList start:
	 * From test_sib1_schedules: 0001009c8909416d98 -> check bit 117..120 (must hold 1000 = 8).
	 * Use an explicit Python-verified bit walker matching sib1.c? Even simpler:
	 * scan for SI0 (000 00001 0 0111 = 0x0027) followed immediately by SI1 (001 00010 0 1000 = 0x0448). */
	uint8_t sib1_dup[64];
	memcpy(sib1_dup, sib1_valid, slen);
	bool patched = false;
	for (size_t pos = 64; pos + 26 <= slen * 8U; pos++) {
		unsigned w0 = 0, w1 = 0;
		for (size_t k = 0; k < 13; k++) {
			size_t i0 = pos + k, i1 = pos + 13 + k;
			w0 = (w0 << 1) | ((sib1_dup[i0 >> 3] >> (7U - (i0 & 7U))) & 1U);
			w1 = (w1 << 1) | ((sib1_dup[i1 >> 3] >> (7U - (i1 & 7U))) & 1U);
		}
		if (w0 == 0x0027U && w1 == 0x0448U) {
			/* Patch w1's low 4 bits (pos+22..pos+25) from 1000 (8) to 0111 (7) */
			size_t b_hi = pos + 22;
			size_t b1 = pos + 23, b2 = pos + 24, b3 = pos + 25;
			sib1_dup[b_hi >> 3] &= (uint8_t)~(1U << (7U - (b_hi & 7U)));
			sib1_dup[b1 >> 3]   |= (uint8_t)(1U << (7U - (b1 & 7U)));
			sib1_dup[b2 >> 3]   |= (uint8_t)(1U << (7U - (b2 & 7U)));
			sib1_dup[b3 >> 3]   |= (uint8_t)(1U << (7U - (b3 & 7U)));
			patched = true;
			break;
		}
	}
	TEST_CHECK(patched);
	TEST_EQ_INT(sib1_cell(sib1_dup, (int)slen, &info), 0);
	TEST_CHECK(!info.has_sib10 && !info.has_sib11 && !info.has_sib12);

	/* 5. etws_strerror returns concrete non-empty reasons */
	TEST_EQ_STR(etws_strerror(0), "ok");
	TEST_CONTAINS(etws_strerror(-ENOMEM), "memory");
	TEST_CONTAINS(etws_strerror(-EINVAL), "invalid");
	TEST_CONTAINS(etws_strerror(-EIO), "I/O");
	TEST_CONTAINS(etws_strerror(-ENODEV), "not ready");
	TEST_CONTAINS(etws_strerror(-ETIMEDOUT), "timed out");
	TEST_CONTAINS(etws_strerror(-ECONNREFUSED), "refused");
	TEST_CONTAINS(etws_strerror(-999), "unknown");
}

/* ---- Minimal UPER bit-writer for constructing multi-SIB / duplicate-SIB PDUs ---- */
typedef struct {
	uint8_t *buf;
	size_t cap;
	size_t bit_pos;
} test_bitw_t;

static void bw_put(test_bitw_t *bw, uint64_t val, unsigned nbits)
{
	for (unsigned i = 0; i < nbits; i++) {
		size_t b = bw->bit_pos++;
		TEST_CHECK((b >> 3) < bw->cap);
		if (val & (UINT64_C(1) << (nbits - 1U - i))) {
			bw->buf[b >> 3] |= (uint8_t)(1U << (7U - (b & 7U)));
		}
	}
}

static size_t bw_finish_bytes(test_bitw_t *bw)
{
	return (bw->bit_pos + 7U) / 8U;
}

static void bw_write_sib10(test_bitw_t *bw, uint16_t msg_id, uint16_t serial, uint8_t wt0, uint8_t wt1)
{
	bw_put(bw, 0, 1); /* ext = 0 */
	bw_put(bw, 0, 1); /* has_dummy = 0 */
	bw_put(bw, msg_id, 16);
	bw_put(bw, serial, 16);
	bw_put(bw, wt0, 8);
	bw_put(bw, wt1, 8);
}

static void bw_write_sib11_or_12(test_bitw_t *bw, bool is_sib12, uint16_t msg_id, uint16_t serial,
				  bool is_last, uint8_t seg_num, const uint8_t *data, uint8_t dlen, uint8_t dcs)
{
	bw_put(bw, 0, 1); /* ext = 0 */
	bw_put(bw, 1, 1); /* has_dcs = 1 */
	if (is_sib12) bw_put(bw, 0, 1); /* has_lateNonCriticalExtension = 0 */
	bw_put(bw, msg_id, 16);
	bw_put(bw, serial, 16);
	bw_put(bw, is_last ? 1U : 0U, 1);
	bw_put(bw, seg_num, 6);
	bw_put(bw, dlen, 8);
	for (uint8_t i = 0; i < dlen; i++) bw_put(bw, data[i], 8);
	bw_put(bw, dcs, 8);
}

static void test_cbs_multipage_gsm7ext_and_engine_edges(void)
{
	/* 1. Multi-page CBS (raw[0] == 2, 167 bytes): UCS-2 (DCS 0x48) across 2 pages */
	uint8_t cbs2[167];
	memset(cbs2, 0, sizeof(cbs2));
	cbs2[0] = 2U;
	/* Page 0: "緊急" (U+7DCA U+6025 -> 4 bytes) */
	cbs2[1 + 0] = 0x7D; cbs2[1 + 1] = 0xCA;
	cbs2[1 + 2] = 0x60; cbs2[1 + 3] = 0x25;
	cbs2[1 + 82] = 4U;
	/* Page 1: "地震" (U+5730 U+9707 -> 4 bytes) */
	cbs2[84 + 0] = 0x57; cbs2[84 + 1] = 0x30;
	cbs2[84 + 2] = 0x97; cbs2[84 + 3] = 0x07;
	cbs2[84 + 82] = 4U;

	char out[ETWS_TEXT_MAX];
	int n = etws_decode_cbs_text(cbs2, sizeof(cbs2), 0x48U, out, sizeof(out));
	TEST_CHECK(n > 0);
	TEST_EQ_STR(out, "緊急地震");

	/* 2. GSM-7 extension table (\x1B + {, }, €, [, ], ~, |, \) */
	const uint8_t septets[] = {
		0x1B, 0x28, /* { */
		0x1B, 0x29, /* } */
		0x1B, 0x65, /* € */
		0x1B, 0x3C, /* [ */
		0x1B, 0x3E, /* ] */
		0x1B, 0x3D, /* ~ */
		0x1B, 0x40, /* | */
		0x1B, 0x2F, /* \ */
	};
	uint8_t packed[16];
	memset(packed, 0, sizeof(packed));
	size_t nsep = sizeof(septets);
	for (size_t k = 0; k < nsep; k++) {
		size_t bit = k * 7U;
		size_t bidx = bit >> 3;
		unsigned off = (unsigned)(bit & 7U);
		packed[bidx] |= (uint8_t)((septets[k] & 0x7FU) << off);
		if (off > 1U) packed[bidx + 1U] |= (uint8_t)((septets[k] & 0x7FU) >> (8U - off));
	}
	size_t packed_len = (nsep * 7U + 7U) / 8U; /* 16 * 7 = 112 bits = 14 bytes */
	n = etws_decode_cbs_text(packed, packed_len, 0x00U, out, sizeof(out));
	TEST_CHECK(n > 0);
	TEST_EQ_STR(out, "{}€[]~|\\");

	/* 3. segment_number >= 16 rejection */
	etws_engine_t eng;
	eng_probe_t probe = {0};
	etws_engine_init(&eng, on_primary, on_secondary, &probe);

	etws_sib11_segment_t bad_seg = {
		.message_id = 0x1100U,
		.serial_number = 0x7001U,
		.is_last_segment = true,
		.segment_number = 16U,
		.has_dcs = true,
		.dcs = 0x44U,
		.segment_len = 2U,
		.segment_data = {'O', 'K'},
	};
	TEST_EQ_INT(etws_engine_feed_segment(&eng, &bad_seg, false, 100, 0, false), -EINVAL);
	bad_seg.segment_number = 63U;
	TEST_EQ_INT(etws_engine_feed_segment(&eng, &bad_seg, false, 100, 0, false), -EINVAL);

	/* 4. Duplicate sibType10, sibType11, sibType12 in etws_decode_system_information() -> -EBADMSG */
	etws_si_result_t si;
	uint8_t pdu[128];
	test_bitw_t bw;

	/* Duplicate SIB10 */
	memset(pdu, 0, sizeof(pdu));
	bw = (test_bitw_t){pdu, sizeof(pdu), 0};
	bw_put(&bw, 0, 4); /* c1(0) sysInfo(0) r8(0) noExt(0) */
	bw_put(&bw, 1, 5); /* count - 1 = 1 -> 2 items */
	bw_put(&bw, 0, 1); bw_put(&bw, 8, 4); bw_write_sib10(&bw, 0x1100U, 0x0001U, 0x01U, 0x80U);
	bw_put(&bw, 0, 1); bw_put(&bw, 8, 4); bw_write_sib10(&bw, 0x1101U, 0x0002U, 0x02U, 0x80U);
	TEST_EQ_INT(etws_decode_system_information(pdu, bw_finish_bytes(&bw), &si), -EBADMSG);

	/* Duplicate SIB11 */
	memset(pdu, 0, sizeof(pdu));
	bw = (test_bitw_t){pdu, sizeof(pdu), 0};
	bw_put(&bw, 0, 4);
	bw_put(&bw, 1, 5);
	const uint8_t d11[2] = {'H', 'I'};
	bw_put(&bw, 0, 1); bw_put(&bw, 9, 4); bw_write_sib11_or_12(&bw, false, 0x1100U, 0x0001U, true, 0, d11, 2, 0x44U);
	bw_put(&bw, 0, 1); bw_put(&bw, 9, 4); bw_write_sib11_or_12(&bw, false, 0x1100U, 0x0001U, true, 0, d11, 2, 0x44U);
	TEST_EQ_INT(etws_decode_system_information(pdu, bw_finish_bytes(&bw), &si), -EBADMSG);

	/* Duplicate SIB12 (extension index 0 open type) */
	uint8_t sib12_open[32];
	memset(sib12_open, 0, sizeof(sib12_open));
	test_bitw_t bw12 = {sib12_open, sizeof(sib12_open), 0};
	bw_write_sib11_or_12(&bw12, true, 0x1112U, 0x0003U, true, 0, d11, 2, 0x44U);
	size_t open_len = bw_finish_bytes(&bw12);

	memset(pdu, 0, sizeof(pdu));
	bw = (test_bitw_t){pdu, sizeof(pdu), 0};
	bw_put(&bw, 0, 4);
	bw_put(&bw, 1, 5);
	for (int rep = 0; rep < 2; rep++) {
		bw_put(&bw, 1, 1); /* ext item */
		bw_put(&bw, 0, 1); /* small ext idx */
		bw_put(&bw, 0, 6); /* idx 0 = sib12 */
		bw_put(&bw, open_len, 8);
		for (size_t k = 0; k < open_len; k++) bw_put(&bw, sib12_open[k], 8);
	}
	TEST_EQ_INT(etws_decode_system_information(pdu, bw_finish_bytes(&bw), &si), -EBADMSG);

	/* 5. Single SI PDU containing BOTH SIB10 and SIB11 */
	memset(pdu, 0, sizeof(pdu));
	bw = (test_bitw_t){pdu, sizeof(pdu), 0};
	bw_put(&bw, 0, 4);
	bw_put(&bw, 1, 5); /* 2 items */
	bw_put(&bw, 0, 1); bw_put(&bw, 8, 4); bw_write_sib10(&bw, 0x1100U, 0x8001U, 0x01U, 0x80U);
	const uint8_t d_both[4] = {'T', 'E', 'S', 'T'};
	bw_put(&bw, 0, 1); bw_put(&bw, 9, 4); bw_write_sib11_or_12(&bw, false, 0x1100U, 0x8001U, true, 0, d_both, 4, 0x44U);
	size_t pdu_both_len = bw_finish_bytes(&bw);

	TEST_EQ_INT(etws_decode_system_information(pdu, pdu_both_len, &si), 0);
	TEST_CHECK(si.has_sib10 && si.has_sib11 && !si.has_sib12);
	TEST_EQ_U32(si.sib10.serial_number, 0x8001U);
	TEST_EQ_U32(si.sib11.serial_number, 0x8001U);

	etws_engine_reset(&eng);
	memset(&probe, 0, sizeof(probe));
	TEST_EQ_INT(etws_engine_feed_si(&eng, pdu, pdu_both_len, 500, 1790000000000LL, false), 2);
	TEST_EQ_INT(probe.primary_calls, 1);
	TEST_EQ_INT(probe.secondary_calls, 1);
	TEST_CHECK(probe.last_secondary.has_primary && probe.last_secondary.has_secondary);
	TEST_EQ_STR(probe.last_secondary.text_utf8, "TEST");

	/* 6. Secondary-before-primary in etws_engine preserves secondary text when SIB10 arrives */
	etws_engine_reset(&eng);
	memset(&probe, 0, sizeof(probe));
	etws_sib11_segment_t sec_first = {
		.message_id = 0x1101U,
		.serial_number = 0x8002U,
		.is_last_segment = true,
		.segment_number = 0U,
		.has_dcs = true,
		.dcs = 0x44U,
		.segment_len = 7U,
		.segment_data = {'T', 'S', 'U', 'N', 'A', 'M', 'I'},
	};
	TEST_EQ_INT(etws_engine_feed_segment(&eng, &sec_first, false, 1000, 1790000000000LL, false), 1);
	TEST_EQ_INT(probe.primary_calls, 0);
	TEST_EQ_INT(probe.secondary_calls, 1);
	TEST_CHECK(!probe.last_secondary.has_primary && probe.last_secondary.has_secondary);
	TEST_EQ_STR(probe.last_secondary.text_utf8, "TSUNAMI");

	etws_sib10_t pri_late = {
		.message_id = 0x1101U,
		.serial_number = 0x8002U,
		.warning_type_code = 1U,
		.emergency_user_alert = true,
		.popup = true,
	};
	TEST_EQ_INT(etws_engine_feed_sib10(&eng, &pri_late, 1100, 1790000000100LL, false), 1);
	TEST_EQ_INT(probe.primary_calls, 1);
	TEST_CHECK(probe.last_primary.has_primary && probe.last_primary.has_secondary);
	TEST_EQ_STR(probe.last_primary.text_utf8, "TSUNAMI");
}

static void test_resolve_frame_sfn(void)
{
	etws_rx_ctx_t ctx;
	etws_rx_init(&ctx, NULL);
	ctx.mib_ok = true;
	ctx.mib_frame_start = 100000000ULL;
	ctx.sfn = 500;

	uint64_t out_fs = 0;
	uint16_t out_sfn = 0;
	const uint64_t fresh_10f = ctx.mib_frame_start + 10ULL * 2400000ULL;
	const uint64_t stale_31s = ctx.mib_frame_start + 3100ULL * 2400000ULL;

	/* 1. Fresh MIB acquired cleanly -> uses ctx->mib_frame_start and ctx->sfn */
	TEST_CHECK(etws_rx_resolve_frame_sfn(&ctx, fresh_10f, 0, true, 0, &out_fs, &out_sfn));
	TEST_EQ_U32((uint32_t)out_sfn, 500U);
	TEST_CHECK(out_fs == ctx.mib_frame_start);

	/* 2. acquire_rc = -ENOMSG with mib_ok = true projects SFN onto fresh_frame_start within 30s */
	TEST_CHECK(etws_rx_resolve_frame_sfn(&ctx, fresh_10f, 0, true, -ENOMSG, &out_fs, &out_sfn));
	TEST_CHECK(out_fs == fresh_10f);
	TEST_EQ_U32((uint32_t)out_sfn, 510U);

	/* 3. acquire_rc = -ENOMSG beyond 30s (> 3000 frames) -> false */
	TEST_CHECK(!etws_rx_resolve_frame_sfn(&ctx, stale_31s, 0, true, -ENOMSG, &out_fs, &out_sfn));

	/* 4. acquire_rc != -ENOMSG (e.g. -EAGAIN / -EINVAL) -> false even within 30s */
	TEST_CHECK(!etws_rx_resolve_frame_sfn(&ctx, fresh_10f, 0, true, -EAGAIN, &out_fs, &out_sfn));
	TEST_CHECK(!etws_rx_resolve_frame_sfn(&ctx, fresh_10f, 0, true, -EINVAL, &out_fs, &out_sfn));

	/* 5. mib_ok == false with -ENOMSG -> false */
	ctx.mib_ok = false;
	TEST_CHECK(!etws_rx_resolve_frame_sfn(&ctx, fresh_10f, 0, true, -ENOMSG, &out_fs, &out_sfn));

	/* 6. lte20_mem_failed == true -> false, and recovery via etws_rx_reset + fresh MIB */
	ctx.mib_ok = true;
	ctx.lte20_mem_failed = true;
	TEST_CHECK(!etws_rx_resolve_frame_sfn(&ctx, fresh_10f, 0, false, 0, &out_fs, &out_sfn));
	TEST_CHECK(!etws_rx_resolve_frame_sfn(&ctx, fresh_10f, 0, true, 0, &out_fs, &out_sfn));

	/* 7. Cached projection without MIB re-acquisition */
	ctx.lte20_mem_failed = false;
	TEST_CHECK(etws_rx_resolve_frame_sfn(&ctx, fresh_10f, 0, false, 0, &out_fs, &out_sfn));
	TEST_CHECK(out_fs == fresh_10f);
	TEST_EQ_U32((uint32_t)out_sfn, 510U);
	TEST_CHECK(!etws_rx_resolve_frame_sfn(&ctx, stale_31s, 0, false, 0, &out_fs, &out_sfn));

	/* 8. etws_rx_in_grace_window(), etws_rx_get_stats(), etws_rx_reset(), and -ENOMEM recovery */
	TEST_CHECK(!etws_rx_in_grace_window(NULL, 1000));
	TEST_CHECK(!etws_rx_in_grace_window(&ctx, 1000));
	ctx.sib10_grace_deadline_ms = 2500;
	TEST_CHECK(etws_rx_in_grace_window(&ctx, 2499));
	TEST_CHECK(!etws_rx_in_grace_window(&ctx, 2500));

	ctx.lte20_mem_failed = true;
	ctx.sib1_ok = true;
	ctx.stats.polls = 7U;
	etws_rx_stats_t st = {0};
	etws_rx_get_stats(&ctx, &st);
	TEST_EQ_U32(st.polls, 7U);
	etws_rx_get_stats(NULL, &st);
	etws_rx_get_stats(&ctx, NULL);

	etws_rx_callbacks_t saved_cb = {.user = (void *)&ctx};
	ctx.cb = saved_cb;
	etws_rx_reset(&ctx);
	TEST_CHECK(!ctx.lte20_mem_failed);
	TEST_CHECK(!ctx.mib_ok);
	TEST_CHECK(!ctx.sib1_ok);
	TEST_CHECK(ctx.cb.user == (void *)&ctx);
	etws_rx_get_stats(&ctx, &st);
	TEST_EQ_U32(st.polls, 0U);

	/* After reset and fresh MIB acquisition, resolve_frame_sfn recovers cleanly */
	ctx.mib_ok = true;
	ctx.mib_frame_start = 200000000ULL;
	ctx.sfn = 123;
	TEST_CHECK(etws_rx_resolve_frame_sfn(&ctx, ctx.mib_frame_start, 0, true, 0, &out_fs, &out_sfn));
	TEST_CHECK(out_fs == ctx.mib_frame_start);
	TEST_EQ_U32((uint32_t)out_sfn, 123U);
}

static bool buf_is_all_zero(const volatile uint8_t *buf, size_t len)
{
	for (size_t i = 0; i < len; i++) {
		if (buf[i] != 0U) return false;
	}
	return true;
}

static void test_paging_privacy_scrub(void)
{
	uint8_t scratch[32];
	memset(scratch, 0x5A, sizeof(scratch));
	etws_secure_zero(NULL, 0U);
	etws_secure_zero(NULL, 16U);
	etws_secure_zero(scratch, 0U);
	TEST_CHECK(scratch[0] == 0x5AU);
	etws_secure_zero(scratch, sizeof(scratch));
	TEST_CHECK(buf_is_all_zero(scratch, sizeof(scratch)));

	etws_rx_ctx_t ctx;
	etws_rx_init(&ctx, NULL);
	uint8_t pdu_buf[512];

	/* Subscriber-only Paging (Vector P5): decoded, zero indications, full buffer scrubbed */
	memset(pdu_buf, 0xA5, sizeof(pdu_buf));
	size_t len = unhex("408a5123456781944010123456789080", pdu_buf, sizeof(pdu_buf));
	TEST_CHECK(!etws_rx_ingest_paging_pdu(&ctx, pdu_buf, sizeof(pdu_buf), (int)len, 1000));
	TEST_EQ_U32(ctx.stats.paging_decoded, 1U);
	TEST_EQ_U32(ctx.stats.etws_indications, 0U);
	TEST_CHECK(!ctx.need_sib1_refresh);
	TEST_CHECK(!etws_rx_is_watch_active(&ctx, 1000));
	TEST_CHECK(buf_is_all_zero(pdu_buf, sizeof(pdu_buf)));

	/* Mixed ETWS Paging (Vector P2): indications extracted, subscriber records discarded & scrubbed */
	memset(pdu_buf, 0xA5, sizeof(pdu_buf));
	len = unhex("708a5123456781944010123456789080", pdu_buf, sizeof(pdu_buf));
	TEST_CHECK(etws_rx_ingest_paging_pdu(&ctx, pdu_buf, sizeof(pdu_buf), (int)len, 2000));
	TEST_EQ_U32(ctx.stats.paging_decoded, 2U);
	TEST_EQ_U32(ctx.stats.etws_indications, 1U);
	TEST_CHECK(ctx.need_sib1_refresh);
	TEST_CHECK(ctx.sib10_watch_until_ms == 7000);
	TEST_CHECK(ctx.sib11_watch_until_ms == 12000);
	TEST_CHECK(buf_is_all_zero(pdu_buf, sizeof(pdu_buf)));

	/* Mixed CMAS Paging (Vector P4): CMAS indication extracted after skipping records, scrubbed */
	memset(pdu_buf, 0xA5, sizeof(pdu_buf));
	len = unhex("488a51234567819440101234567890b0", pdu_buf, sizeof(pdu_buf));
	TEST_CHECK(etws_rx_ingest_paging_pdu(&ctx, pdu_buf, sizeof(pdu_buf), (int)len, 3000));
	TEST_EQ_U32(ctx.stats.paging_decoded, 3U);
	TEST_CHECK(ctx.sib12_watch_until_ms == 13000);
	TEST_CHECK(buf_is_all_zero(pdu_buf, sizeof(pdu_buf)));

	/* CRC-fail / error / malformed / oversized cases still unconditionally scrub pdu_buf */
	const int bad_lens[4] = {0, -EIO, 8, 513};
	for (size_t i = 0; i < sizeof(bad_lens) / sizeof(bad_lens[0]); i++) {
		memset(pdu_buf, 0xA5, sizeof(pdu_buf));
		(void)unhex("708a5123456781944010123456789080", pdu_buf, sizeof(pdu_buf));
		TEST_CHECK(!etws_rx_ingest_paging_pdu(&ctx, pdu_buf, sizeof(pdu_buf), bad_lens[i], 4000));
		TEST_EQ_U32(ctx.stats.paging_decoded, 3U);
		TEST_CHECK(buf_is_all_zero(pdu_buf, sizeof(pdu_buf)));
	}
}

int main(void)
{
	test_paging_vectors();
	test_paging_privacy_scrub();
	test_sib1_schedules();
	test_system_information_vectors();
	test_engine_dedup_reassembly_timeout();
	test_clock();
	test_dedup_wraparound_and_max_segments();
	test_utf8_helper_sfn_projection_sib1_dup_and_strerror();
	test_cbs_multipage_gsm7ext_and_engine_edges();
	test_resolve_frame_sfn();
	puts("ETWS decode, SIB1 schedule, CBS text, dedup/reassembly, SFN projection, and clock checks passed");
	return 0;
}
