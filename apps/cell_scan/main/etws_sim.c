/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Synthetic 3GPP TS 36.331 UPER PDU builder (Paging, SIB10, multi-segment SIB11) and injector. */
#include "etws_sim.h"

#include <ctype.h>
#include <errno.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_random.h"
#endif

struct per_writer {
	uint8_t *buf;
	size_t cap;
	size_t bit_pos;
	bool overflow;
};

static void write_bit(struct per_writer *w, uint32_t bit)
{
	size_t byte_idx = w->bit_pos >> 3;
	if (byte_idx >= w->cap) {
		w->overflow = true;
		return;
	}
	if ((w->bit_pos & 7U) == 0U) {
		w->buf[byte_idx] = 0U;
	}
	if (bit & 1U) {
		w->buf[byte_idx] |= (uint8_t)(1U << (7U - (w->bit_pos & 7U)));
	}
	w->bit_pos++;
}

static void write_bits(struct per_writer *w, uint32_t val, unsigned count)
{
	for (unsigned i = count; i > 0U; i--) {
		write_bit(w, (val >> (i - 1U)) & 1U);
	}
}

static void write_length(struct per_writer *w, size_t len)
{
	if (len < 128U) {
		write_bits(w, (uint32_t)len, 8U);
	} else if (len < 16384U) {
		write_bits(w, (uint32_t)(0x8000U | len), 16U);
	} else {
		w->overflow = true;
	}
}

static size_t finish_writer(struct per_writer *w)
{
	if (w->overflow) return 0U;
	return (w->bit_pos + 7U) >> 3;
}

static uint32_t decode_utf8_cp_at(const char *s, size_t *adv)
{
	uint32_t cp = 0U;
	size_t n = etws_utf8_next_cp(s, &cp);
	if (adv) *adv = n;
	return cp;
}

static void encode_cbs_page_ucs2(const char *utf8, uint8_t page_buf[84])
{
	page_buf[0] = 1U; /* 1 CBS page */
	uint8_t *p = &page_buf[1];
	size_t off = 0U;
	const char *s = utf8 ? utf8 : "";
	while (*s && off + 2U <= 82U) {
		size_t adv = 0U;
		uint32_t cp = decode_utf8_cp_at(s, &adv);
		if (adv == 0U) break;
		s += adv;
		if (cp > 0xFFFFU) cp = '?';
		p[off++] = (uint8_t)(cp >> 8);
		p[off++] = (uint8_t)(cp & 0xFFU);
	}
	size_t content_len = off;
	while (off + 2U <= 82U) {
		p[off++] = 0x00U;
		p[off++] = 0x0DU;
	}
	while (off < 82U) {
		p[off++] = 0x00U;
	}
	p[82] = (uint8_t)content_len;
}

static void encode_cbs_page_gsm7(const char *ascii, uint8_t page_buf[84])
{
	page_buf[0] = 1U; /* 1 CBS page */
	uint8_t *p = &page_buf[1];
	memset(p, 0, 82U);
	size_t septets = 0U;
	const char *s = ascii ? ascii : "";
	while (s[septets] != '\0' && ((septets + 1U) * 7U + 7U) / 8U <= 82U) {
		uint8_t c = (uint8_t)s[septets];
		if (c == '@') c = 0x00U;
		else if (c == '$') c = 0x02U;
		else if (c == '_') c = 0x11U;
		else if (c < 0x20U || c > 0x7AU) c = '?';

		size_t bit = septets * 7U;
		size_t byte_idx = bit >> 3;
		unsigned shift = (unsigned)(bit & 7U);
		p[byte_idx] |= (uint8_t)((c & 0x7FU) << shift);
		if (shift > 1U && byte_idx + 1U < 82U) {
			p[byte_idx + 1U] |= (uint8_t)((c & 0x7FU) >> (8U - shift));
		}
		septets++;
	}
	size_t packed_bytes = (septets * 7U + 7U) / 8U;
	if ((septets % 8U) == 7U && packed_bytes > 0U && packed_bytes <= 82U) {
		/* 3GPP TS 23.038 Sec 6.1.2.1.1: pad 7 trailing spare bits with CR (0x0D). */
		p[packed_bytes - 1U] |= (uint8_t)(0x0DU << 1);
	}
	p[82] = (uint8_t)packed_bytes;
}

static bool ascii_ieq(const char *a, const char *b)
{
	if (!a || !b) return false;
	while (*a && *b) {
		if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
		a++;
		b++;
	}
	return *a == '\0' && *b == '\0';
}

bool etws_sim_from_name(const char *name, etws_sim_preset_t *out)
{
	if (!name || !out) return false;
	if (ascii_ieq(name, "eq") || ascii_ieq(name, "earthquake")) {
		*out = ETWS_SIM_EARTHQUAKE;
		return true;
	}
	if (ascii_ieq(name, "tsunami")) {
		*out = ETWS_SIM_TSUNAMI;
		return true;
	}
	if (ascii_ieq(name, "eqtsunami") || ascii_ieq(name, "eq_tsunami") || ascii_ieq(name, "eq+tsunami")) {
		*out = ETWS_SIM_EQ_TSUNAMI;
		return true;
	}
	if (ascii_ieq(name, "test")) {
		*out = ETWS_SIM_TEST;
		return true;
	}
	if (ascii_ieq(name, "jalert") || ascii_ieq(name, "j-alert") || ascii_ieq(name, "other")) {
		*out = ETWS_SIM_JALERT;
		return true;
	}
	return false;
}

const char *etws_sim_preset_name(etws_sim_preset_t preset)
{
	switch (preset) {
	case ETWS_SIM_EARTHQUAKE: return "eq";
	case ETWS_SIM_TSUNAMI:    return "tsunami";
	case ETWS_SIM_EQ_TSUNAMI: return "eqtsunami";
	case ETWS_SIM_TEST:       return "test";
	case ETWS_SIM_JALERT:     return "jalert";
	default:                  return "unknown";
	}
}

static int build_paging_etws(uint8_t *buf, size_t cap, size_t *out_len)
{
	struct per_writer w = { buf, cap, 0U, false };
	write_bit(&w, 0U); /* PCCH-MessageType: c1 (0), paging (0 bits) */
	write_bit(&w, 0U); /* has_pagingRecordList = 0 */
	write_bit(&w, 0U); /* systemInfoModification = 0 */
	write_bit(&w, 1U); /* etws-Indication = 1 */
	write_bit(&w, 0U); /* nonCriticalExtension = 0 */
	size_t n = finish_writer(&w);
	if (n == 0U) return -ENOBUFS;
	*out_len = n;
	return 0;
}

static int build_sib10_pdu(uint16_t msg_id, uint16_t serial, uint8_t wt_code,
			   bool emergency_user_alert, bool popup,
			   uint8_t *buf, size_t cap, size_t *out_len)
{
	struct per_writer w = { buf, cap, 0U, false };
	write_bits(&w, 0U, 3U); /* BCCH-DL-SCH c1(0), systemInformation(0), systemInformation-r8(0) */
	write_bit(&w, 0U);      /* nonCriticalExtension = 0 */
	write_bits(&w, 0U, 5U); /* sib-TypeAndInfo count - 1 = 0 (1 item) */
	write_bit(&w, 0U);      /* extension = 0 */
	write_bits(&w, 8U, 4U); /* choice = 8 (sib10) */

	/* SystemInformationBlockType10 */
	write_bit(&w, 0U); /* has_ext = 0 */
	write_bit(&w, 0U); /* has_dummy = 0 */
	write_bits(&w, msg_id, 16U);
	write_bits(&w, serial, 16U);
	uint8_t wt0 = (uint8_t)(((wt_code & 0x7FU) << 1) | (emergency_user_alert ? 1U : 0U));
	uint8_t wt1 = popup ? 0x80U : 0x00U;
	write_bits(&w, wt0, 8U);
	write_bits(&w, wt1, 8U);

	size_t n = finish_writer(&w);
	if (n == 0U) return -ENOBUFS;
	*out_len = n;
	return 0;
}

static int build_sib11_pdu(uint16_t msg_id, uint16_t serial, bool is_last, uint8_t seg_num,
			   bool has_dcs, uint8_t dcs, const uint8_t *seg_data, size_t seg_len,
			   uint8_t *buf, size_t cap, size_t *out_len)
{
	struct per_writer w = { buf, cap, 0U, false };
	write_bits(&w, 0U, 3U); /* BCCH-DL-SCH c1(0), systemInformation(0), systemInformation-r8(0) */
	write_bit(&w, 0U);      /* nonCriticalExtension = 0 */
	write_bits(&w, 0U, 5U); /* sib-TypeAndInfo count - 1 = 0 (1 item) */
	write_bit(&w, 0U);      /* extension = 0 */
	write_bits(&w, 9U, 4U); /* choice = 9 (sib11) */

	/* SystemInformationBlockType11 */
	write_bit(&w, 0U); /* has_ext = 0 */
	write_bit(&w, has_dcs ? 1U : 0U);
	write_bits(&w, msg_id, 16U);
	write_bits(&w, serial, 16U);
	write_bit(&w, is_last ? 1U : 0U);
	write_bits(&w, seg_num & 0x3FU, 6U);
	write_length(&w, seg_len);
	for (size_t i = 0U; i < seg_len; i++) {
		write_bits(&w, seg_data[i], 8U);
	}
	if (has_dcs) {
		write_bits(&w, dcs, 8U);
	}

	size_t n = finish_writer(&w);
	if (n == 0U) return -ENOBUFS;
	*out_len = n;
	return 0;
}

int etws_sim_build_pdus(etws_sim_preset_t preset, uint16_t serial_number, etws_sim_pdus_t *out)
{
	if (!out) return -EINVAL;
	memset(out, 0, sizeof(*out));

	uint16_t msg_id = 0x1100U;
	uint8_t wt_code = 0U;
	bool use_gsm7 = false;
	const char *body = NULL;

	switch (preset) {
	case ETWS_SIM_EARTHQUAKE:
		msg_id = 0x1100U;
		wt_code = 0U;
		body = "緊急地震速報(模擬): 東京で強い揺れに警戒";
		break;
	case ETWS_SIM_TSUNAMI:
		msg_id = 0x1101U;
		wt_code = 1U;
		body = "津波警報(模擬): 沿岸部から直ちに高台へ避難";
		break;
	case ETWS_SIM_EQ_TSUNAMI:
		msg_id = 0x1102U;
		wt_code = 2U;
		body = "地震・津波警報(模擬): 強い揺れと津波に警戒";
		break;
	case ETWS_SIM_TEST:
		msg_id = 0x1103U;
		wt_code = 3U;
		use_gsm7 = true;
		body = "ETWS TEST (SIM): SYSTEM CHECK";
		break;
	case ETWS_SIM_JALERT:
		msg_id = 0x1104U;
		wt_code = 4U;
		body = "国民保護情報(模擬): J-ALERT テスト配信";
		break;
	default:
		return -EINVAL;
	}

	int rc = build_paging_etws(out->paging_pdu, sizeof(out->paging_pdu), &out->paging_len);
	if (rc != 0) return rc;

	rc = build_sib10_pdu(msg_id, serial_number, wt_code, true, true,
			     out->sib10_pdu, sizeof(out->sib10_pdu), &out->sib10_len);
	if (rc != 0) return rc;

	uint8_t cbs[84];
	uint8_t dcs;
	if (use_gsm7) {
		encode_cbs_page_gsm7(body, cbs);
		dcs = 0x00U;
	} else {
		encode_cbs_page_ucs2(body, cbs);
		dcs = 0x48U;
	}

	/* Split the 84-byte CBS page into 2 SIB11 segments (42 + 42 bytes) so reassembly is exercised. */
	const size_t split = 42U;
	out->sib11_count = 2U;
	rc = build_sib11_pdu(msg_id, serial_number, false, 0U, true, dcs,
			     cbs, split,
			     out->sib11_pdus[0], sizeof(out->sib11_pdus[0]), &out->sib11_lens[0]);
	if (rc != 0) return rc;

	rc = build_sib11_pdu(msg_id, serial_number, true, 1U, false, 0U,
			     cbs + split, sizeof(cbs) - split,
			     out->sib11_pdus[1], sizeof(out->sib11_pdus[1]), &out->sib11_lens[1]);
	if (rc != 0) return rc;

	return 0;
}

int etws_sim_inject(etws_sim_preset_t preset, etws_engine_t *eng,
		    int64_t mono_ms, int64_t rx_unix_ms)
{
	if (!eng) return -EINVAL;

	static uint32_t g_sim_seq = 0U;
#ifdef ESP_PLATFORM
	static bool g_sim_seeded = false;
	if (!__atomic_exchange_n(&g_sim_seeded, true, __ATOMIC_SEQ_CST)) {
		(void)__atomic_add_fetch(&g_sim_seq, esp_random() & 0x0FFFU, __ATOMIC_SEQ_CST);
	}
#endif
	uint32_t seq = __atomic_add_fetch(&g_sim_seq, 1U, __ATOMIC_SEQ_CST);
	uint16_t serial = (uint16_t)(0x4000U | (seq & 0x0FFFU));

	etws_sim_pdus_t pdus;
	int rc = etws_sim_build_pdus(preset, serial, &pdus);
	if (rc != 0) return rc;

	etws_paging_t paging;
	rc = etws_decode_paging(pdus.paging_pdu, pdus.paging_len, &paging);
	if (rc != 0) return rc;
	if (!paging.valid || !paging.etws_indication) return -EBADMSG;

	int total_events = 0;
	int r10 = etws_engine_feed_si(eng, pdus.sib10_pdu, pdus.sib10_len,
				      mono_ms, rx_unix_ms, true);
	if (r10 < 0) return r10;
	total_events += r10;

	for (size_t i = 0U; i < pdus.sib11_count; i++) {
		int r11 = etws_engine_feed_si(eng, pdus.sib11_pdus[i], pdus.sib11_lens[i],
					      mono_ms, rx_unix_ms, true);
		if (r11 < 0) return r11;
		total_events += r11;
	}
	return total_events;
}
