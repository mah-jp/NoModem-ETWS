/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 3GPP TS 36.331 UPER decoder for LTE Paging, SIB10/11/12, CBS/TS 23.038 text decoding,
 * deduplication, multi-segment out-of-order reassembly, shared UTF-8 parsing, and error strings. */
#include "etws_decode.h"

#include <errno.h>
#include <limits.h>
#include <string.h>

struct per_reader {
	const uint8_t *data;
	size_t bits;
	size_t pos;
	bool invalid;
};

static uint64_t read_bits(struct per_reader *r, unsigned count)
{
	if (count > 64U || r->pos > r->bits || (size_t)count > r->bits - r->pos) {
		r->invalid = true;
		return 0;
	}
	uint64_t v = 0;
	for (unsigned i = 0; i < count; i++) {
		size_t b = r->pos++;
		v = (v << 1) | ((r->data[b >> 3] >> (7U - (b & 7U))) & 1U);
	}
	return v;
}

static void skip_bits(struct per_reader *r, size_t count)
{
	if (r->pos > r->bits || count > r->bits - r->pos) {
		r->invalid = true;
		return;
	}
	r->pos += count;
}

static unsigned read_length(struct per_reader *r)
{
	unsigned first = (unsigned)read_bits(r, 8);
	if (r->invalid) return 0;
	if (first < 128U) return first;
	if (first < 192U) {
		unsigned second = (unsigned)read_bits(r, 8);
		return ((first & 63U) << 8) | second;
	}
	r->invalid = true;
	return 0;
}

static uint64_t read_extension_index(struct per_reader *r)
{
	if (!read_bits(r, 1)) return read_bits(r, 6);
	unsigned bytes = read_length(r);
	if (r->invalid || bytes == 0 || bytes > 4U) {
		r->invalid = true;
		return 0;
	}
	return read_bits(r, bytes * 8U);
}

static bool read_open_type(struct per_reader *r, struct per_reader *val)
{
	unsigned bytes = read_length(r);
	size_t length_bits = (size_t)bytes * 8U;
	if (r->invalid || r->pos > r->bits || length_bits > r->bits - r->pos) {
		r->invalid = true;
		return false;
	}
	*val = *r;
	r->pos += length_bits;
	val->bits = r->pos;
	return true;
}

static void skip_open_type(struct per_reader *r)
{
	struct per_reader unused;
	(void)read_open_type(r, &unused);
}

static void skip_sequence_extensions(struct per_reader *r)
{
	unsigned n_ext;
	if (!read_bits(r, 1)) {
		n_ext = (unsigned)read_bits(r, 6) + 1U;
	} else {
		n_ext = read_length(r);
		if (n_ext == 0U) {
			r->invalid = true;
			return;
		}
	}
	if (r->invalid || n_ext > 64U) {
		r->invalid = true;
		return;
	}
	uint64_t present_mask = 0;
	for (unsigned i = 0; i < n_ext; i++) {
		if (read_bits(r, 1)) present_mask |= (UINT64_C(1) << i);
	}
	if (r->invalid) return;
	for (unsigned i = 0; i < n_ext; i++) {
		if (present_mask & (UINT64_C(1) << i)) skip_open_type(r);
	}
}

void etws_secure_zero(void *buf, size_t len)
{
	if (!buf || len == 0U) return;
	volatile uint8_t *p = (volatile uint8_t *)buf;
	while (len-- > 0U) {
		*p++ = 0U;
	}
}

int etws_decode_paging(const uint8_t *pdu, size_t len, etws_paging_t *out)
{
	if (!pdu || !out || len == 0 || len > SIZE_MAX / 8U) return -EINVAL;
	*out = (etws_paging_t){0};

	struct per_reader r = {pdu, len * 8U, 0, false};
	if (read_bits(&r, 1) != 0U) {
		return r.invalid ? -EBADMSG : -ENOTSUP; /* messageClassExtension */
	}
	/* c1 has 1 alternative (paging) -> 0 bits. */
	bool has_rec_list = read_bits(&r, 1) != 0;
	bool has_sys_mod = read_bits(&r, 1) != 0;
	bool has_etws = read_bits(&r, 1) != 0;
	bool has_ext = read_bits(&r, 1) != 0;
	if (r.invalid) return -EBADMSG;

	if (has_rec_list) {
		/* Communications secrecy (Japan Radio Act Article 59):
		 * In 3GPP TS 36.331 UPER, Paging-v890-IEs / Paging-v920-IEs (cmas-Indication-r9)
		 * follow the variable-length pagingRecordList, so the bit cursor must step past
		 * each entry. Individual PagingUE-Identity values (s-TMSI 40 bits and IMSI BCD
		 * nibbles) and cn-Domain are discarded in place without being stored in any
		 * variable or struct. Raw Paging PDUs and subscriber identifiers must never be
		 * logged or transmitted over serial, UART, NVS, or network interfaces. */
		unsigned count = (unsigned)read_bits(&r, 4) + 1U; /* 1..16 */
		for (unsigned i = 0; i < count && !r.invalid; i++) {
			bool has_rec_ext = read_bits(&r, 1) != 0;
			bool has_ue_ext = read_bits(&r, 1) != 0;
			if (!has_ue_ext) {
				unsigned ue_choice = (unsigned)read_bits(&r, 1);
				if (ue_choice == 0U) {
					/* s-TMSI: mmec (8) + m-TMSI (32) = 40 bits */
					skip_bits(&r, 40U);
				} else {
					/* imsi: SIZE(6..21) OF INTEGER(0..9) */
					unsigned digits = (unsigned)read_bits(&r, 4) + 6U;
					for (unsigned d = 0; d < digits && !r.invalid; d++) {
						if (read_bits(&r, 4) > 9U) r.invalid = true;
					}
				}
			} else {
				(void)read_extension_index(&r);
				skip_open_type(&r);
			}
			(void)read_bits(&r, 1); /* cn-Domain: ps / cs */
			if (has_rec_ext) skip_sequence_extensions(&r);
		}
		if (r.invalid) return -EBADMSG;
	}

	if (has_ext) {
		/* Paging-v890-IEs */
		bool has_late = read_bits(&r, 1) != 0;
		bool has_v920 = read_bits(&r, 1) != 0;
		if (has_late) skip_open_type(&r);
		if (has_v920 && !r.invalid) {
			/* Paging-v920-IEs */
			bool has_cmas = read_bits(&r, 1) != 0;
			(void)read_bits(&r, 1); /* nonCriticalExtension (Paging-v1130-IEs) */
			out->cmas_indication = has_cmas;
		}
		if (r.invalid) return -EBADMSG;
	}

	out->valid = true;
	out->system_info_modification = has_sys_mod;
	out->etws_indication = has_etws;
	return 0;
}

static int decode_sib10(struct per_reader *r, etws_sib10_t *out)
{
	*out = (etws_sib10_t){0};
	bool has_ext = read_bits(r, 1) != 0;
	bool has_dummy = read_bits(r, 1) != 0;
	out->message_id = (uint16_t)read_bits(r, 16);
	out->serial_number = (uint16_t)read_bits(r, 16);
	uint8_t wt0 = (uint8_t)read_bits(r, 8);
	uint8_t wt1 = (uint8_t)read_bits(r, 8);
	out->warning_type_code = (uint8_t)(wt0 >> 1);
	out->emergency_user_alert = (wt0 & 0x01U) != 0U;
	out->popup = (wt1 & 0x80U) != 0U;
	out->has_dummy = has_dummy;
	if (has_dummy) skip_bits(r, 50U * 8U);
	if (has_ext) skip_sequence_extensions(r);
	return r->invalid ? -EBADMSG : 0;
}

static int decode_sib11_or_12(struct per_reader *r, bool is_sib12, etws_sib11_segment_t *out)
{
	*out = (etws_sib11_segment_t){0};
	bool has_ext = read_bits(r, 1) != 0;
	bool has_dcs = read_bits(r, 1) != 0;
	bool has_late_ext = is_sib12 ? (read_bits(r, 1) != 0) : false;

	out->message_id = (uint16_t)read_bits(r, 16);
	out->serial_number = (uint16_t)read_bits(r, 16);
	out->is_last_segment = read_bits(r, 1) != 0;
	out->segment_number = (uint8_t)read_bits(r, 6);

	unsigned seg_len = read_length(r);
	if (r->invalid) return -EBADMSG;
	if (seg_len > ETWS_MAX_SEGMENT_BYTES) return -EFBIG;
	out->segment_len = (uint16_t)seg_len;
	for (unsigned i = 0; i < seg_len && !r->invalid; i++) {
		out->segment_data[i] = (uint8_t)read_bits(r, 8);
	}
	if (has_dcs) {
		out->has_dcs = true;
		out->dcs = (uint8_t)read_bits(r, 8);
	}
	if (has_late_ext) skip_open_type(r);
	if (has_ext) skip_sequence_extensions(r);
	return r->invalid ? -EBADMSG : 0;
}

int etws_decode_system_information(const uint8_t *pdu, size_t len, etws_si_result_t *out)
{
	if (!pdu || !out || len == 0 || len > SIZE_MAX / 8U) return -EINVAL;
	*out = (etws_si_result_t){0};

	struct per_reader r = {pdu, len * 8U, 0, false};
	uint64_t hdr = read_bits(&r, 3); /* BCCH: c1(0), systemInformation(0), systemInformation-r8(0) */
	if (r.invalid) return -EBADMSG;
	if (hdr != 0U) return -ENOTSUP;

	(void)read_bits(&r, 1); /* SystemInformation-r8-IEs: nonCriticalExtension */
	unsigned count = (unsigned)read_bits(&r, 5) + 1U;
	if (r.invalid) return -EBADMSG;

	for (unsigned i = 0; i < count && !r.invalid; i++) {
		if (!read_bits(&r, 1)) {
			unsigned choice = (unsigned)read_bits(&r, 4);
			if (r.invalid) return -EBADMSG;
			if (choice == 8U) {
				if (out->has_sib10) return -EBADMSG;
				int rc = decode_sib10(&r, &out->sib10);
				if (rc != 0) return rc;
				out->has_sib10 = true;
			} else if (choice == 9U) {
				if (out->has_sib11) return -EBADMSG;
				int rc = decode_sib11_or_12(&r, false, &out->sib11);
				if (rc != 0) return rc;
				out->has_sib11 = true;
			} else if (choice <= 7U) {
				if (out->has_sib10 || out->has_sib11 || out->has_sib12) return 0;
				return -ENOTSUP;
			} else {
				return -EBADMSG;
			}
		} else {
			uint64_t ext_idx = read_extension_index(&r);
			struct per_reader open;
			if (!read_open_type(&r, &open)) return -EBADMSG;
			if (ext_idx == 0U) {
				if (out->has_sib12) return -EBADMSG;
				int rc = decode_sib11_or_12(&open, true, &out->sib12);
				if (rc != 0) return rc;
				out->has_sib12 = true;
			}
			/* ext_idx == 4 (sib16-v1130) and other open-type extensions are cleanly skipped. */
		}
	}
	return r.invalid ? -EBADMSG : 0;
}

/* ---- UTF-8 emission helpers ---- */
static size_t append_utf8_cp(uint32_t cp, char *out, size_t pos, size_t cap)
{
	if (cap == 0U || pos + 1U >= cap) return pos;
	if (cp <= 0x7FU) {
		out[pos++] = (char)cp;
	} else if (cp <= 0x7FFU) {
		if (pos + 2U >= cap) return pos;
		out[pos++] = (char)(0xC0U | (cp >> 6));
		out[pos++] = (char)(0x80U | (cp & 0x3FU));
	} else if (cp <= 0xFFFFU) {
		if (pos + 3U >= cap) return pos;
		out[pos++] = (char)(0xE0U | (cp >> 12));
		out[pos++] = (char)(0x80U | ((cp >> 6) & 0x3FU));
		out[pos++] = (char)(0x80U | (cp & 0x3FU));
	} else if (cp <= 0x10FFFFU) {
		if (pos + 4U >= cap) return pos;
		out[pos++] = (char)(0xF0U | (cp >> 18));
		out[pos++] = (char)(0x80U | ((cp >> 12) & 0x3FU));
		out[pos++] = (char)(0x80U | ((cp >> 6) & 0x3FU));
		out[pos++] = (char)(0x80U | (cp & 0x3FU));
	}
	return pos;
}

/* 3GPP TS 23.038 Section 6.2.1 GSM 7-bit default alphabet -> Unicode code point. */
static uint16_t gsm7_to_unicode(uint8_t c)
{
	static const uint16_t tbl[128] = {
		0x0040, 0x00A3, 0x0024, 0x00A5, 0x00E8, 0x00E9, 0x00F9, 0x00EC,
		0x00F2, 0x00C7, 0x000A, 0x00D8, 0x00F8, 0x000D, 0x00C5, 0x00E5,
		0x0394, 0x005F, 0x03A6, 0x0393, 0x039B, 0x03A9, 0x03A0, 0x03A8,
		0x03A3, 0x0398, 0x039E, 0x0020, 0x00C6, 0x00E6, 0x00DF, 0x00C9,
		0x0020, 0x0021, 0x0022, 0x0023, 0x00A4, 0x0025, 0x0026, 0x0027,
		0x0028, 0x0029, 0x002A, 0x002B, 0x002C, 0x002D, 0x002E, 0x002F,
		0x0030, 0x0031, 0x0032, 0x0033, 0x0034, 0x0035, 0x0036, 0x0037,
		0x0038, 0x0039, 0x003A, 0x003B, 0x003C, 0x003D, 0x003E, 0x003F,
		0x00A1, 0x0041, 0x0042, 0x0043, 0x0044, 0x0045, 0x0046, 0x0047,
		0x0048, 0x0049, 0x004A, 0x004B, 0x004C, 0x004D, 0x004E, 0x004F,
		0x0050, 0x0051, 0x0052, 0x0053, 0x0054, 0x0055, 0x0056, 0x0057,
		0x0058, 0x0059, 0x005A, 0x00C4, 0x00D6, 0x00D1, 0x00DC, 0x00A7,
		0x00BF, 0x0061, 0x0062, 0x0063, 0x0064, 0x0065, 0x0066, 0x0067,
		0x0068, 0x0069, 0x006A, 0x006B, 0x006C, 0x006D, 0x006E, 0x006F,
		0x0070, 0x0071, 0x0072, 0x0073, 0x0074, 0x0075, 0x0076, 0x0077,
		0x0078, 0x0079, 0x007A, 0x00E4, 0x00F6, 0x00F1, 0x00FC, 0x00E0,
	};
	return tbl[c & 0x7FU];
}

static uint16_t gsm7_ext_to_unicode(uint8_t c)
{
	switch (c & 0x7FU) {
	case 0x0A: return 0x000C; /* form feed */
	case 0x14: return 0x005E; /* ^ */
	case 0x28: return 0x007B; /* { */
	case 0x29: return 0x007D; /* } */
	case 0x2F: return 0x005C; /* \ */
	case 0x3C: return 0x005B; /* [ */
	case 0x3D: return 0x007E; /* ~ */
	case 0x3E: return 0x005D; /* ] */
	case 0x40: return 0x007C; /* | */
	case 0x65: return 0x20AC; /* € */
	default:   return 0x0020;
	}
}

static size_t decode_ucs2_chunk(const uint8_t *buf, size_t len, char *out, size_t pos, size_t cap)
{
	size_t usable = len & ~(size_t)1U;
	for (size_t i = 0; i < usable; i += 2U) {
		uint16_t u = (uint16_t)(((uint16_t)buf[i] << 8) | buf[i + 1U]);
		if (u == 0x0000U) break;
		uint32_t cp = u;
		if (u >= 0xD800U && u <= 0xDBFFU && i + 3U < usable) {
			uint16_t u2 = (uint16_t)(((uint16_t)buf[i + 2U] << 8) | buf[i + 3U]);
			if (u2 >= 0xDC00U && u2 <= 0xDFFFU) {
				cp = 0x10000U + ((((uint32_t)u - 0xD800U) << 10) | ((uint32_t)u2 - 0xDC00U));
				i += 2U;
			} else {
				cp = 0xFFFD;
			}
		} else if (u >= 0xD800U && u <= 0xDFFFU) {
			cp = 0xFFFD;
		}
		pos = append_utf8_cp(cp, out, pos, cap);
	}
	return pos;
}

static size_t decode_gsm7_chunk(const uint8_t *buf, size_t len, char *out, size_t pos, size_t cap)
{
	size_t septets = (len * 8U) / 7U;
	bool esc = false;
	for (size_t k = 0; k < septets; k++) {
		size_t bit = k * 7U;
		size_t byte_idx = bit >> 3;
		unsigned off = (unsigned)(bit & 7U);
		uint8_t s = (uint8_t)((buf[byte_idx] >> off) & 0x7FU);
		if (off > 1U && byte_idx + 1U < len) {
			s = (uint8_t)(s | ((buf[byte_idx + 1U] << (8U - off)) & 0x7FU));
		}
		if (esc) {
			pos = append_utf8_cp(gsm7_ext_to_unicode(s), out, pos, cap);
			esc = false;
		} else if (s == 0x1BU) {
			esc = true;
		} else {
			pos = append_utf8_cp(gsm7_to_unicode(s), out, pos, cap);
		}
	}
	return pos;
}

static size_t decode_utf8_chunk(const uint8_t *buf, size_t len, char *out, size_t pos, size_t cap)
{
	size_t i = 0;
	while (i < len && pos + 1U < cap) {
		uint8_t c = buf[i];
		if (c == 0x00U) break;
		if (c < 0x80U) {
			if (c >= 0x20U || c == '\n' || c == '\r' || c == '\t') {
				out[pos++] = (char)c;
			} else {
				out[pos++] = ' ';
			}
			i++;
		} else if ((c & 0xE0U) == 0xC0U && c >= 0xC2U && i + 1U < len &&
			   (buf[i + 1U] & 0xC0U) == 0x80U) {
			if (pos + 2U >= cap) break;
			out[pos++] = (char)buf[i++];
			out[pos++] = (char)buf[i++];
		} else if ((c & 0xF0U) == 0xE0U && i + 2U < len &&
			   (buf[i + 1U] & 0xC0U) == 0x80U && (buf[i + 2U] & 0xC0U) == 0x80U &&
			   !(c == 0xE0U && buf[i + 1U] < 0xA0U) &&
			   !(c == 0xEDU && buf[i + 1U] >= 0xA0U)) {
			if (pos + 3U >= cap) break;
			out[pos++] = (char)buf[i++];
			out[pos++] = (char)buf[i++];
			out[pos++] = (char)buf[i++];
		} else if ((c & 0xF8U) == 0xF0U && c <= 0xF4U && i + 3U < len &&
			   (buf[i + 1U] & 0xC0U) == 0x80U && (buf[i + 2U] & 0xC0U) == 0x80U &&
			   (buf[i + 3U] & 0xC0U) == 0x80U &&
			   !(c == 0xF0U && buf[i + 1U] < 0x90U) &&
			   !(c == 0xF4U && buf[i + 1U] >= 0x90U)) {
			if (pos + 4U >= cap) break;
			out[pos++] = (char)buf[i++];
			out[pos++] = (char)buf[i++];
			out[pos++] = (char)buf[i++];
			out[pos++] = (char)buf[i++];
		} else {
			out[pos++] = '?';
			i++;
		}
	}
	return pos;
}

static size_t trim_cbs_trailing(char *out, size_t pos)
{
	while (pos > 0U && (out[pos - 1U] == '\r' || out[pos - 1U] == '\0')) {
		pos--;
	}
	out[pos] = '\0';
	return pos;
}

int etws_decode_cbs_text(const uint8_t *raw, size_t raw_len, uint8_t dcs,
			 char *out_utf8, size_t out_cap)
{
	if (!out_utf8 || out_cap == 0U) return -EINVAL;
	out_utf8[0] = '\0';
	if (!raw || raw_len == 0U) return 0;

	/* TS 23.038 Section 5 dataCodingScheme classification. */
	const bool is_ucs2 = ((dcs >= 0x40U && dcs <= 0x7FU && (dcs & 0x0CU) == 0x08U) || dcs == 0x11U);
	const bool is_8bit = ((dcs & 0xECU) == 0x44U || (dcs & 0xFCU) == 0xF4U);

	size_t pos = 0;
	if (raw_len >= 84U && raw[0] >= 1U && raw[0] <= 15U && raw_len == 1U + (size_t)raw[0] * 83U) {
		unsigned npages = raw[0];
		for (unsigned p = 0; p < npages; p++) {
			const uint8_t *page = raw + 1U + (size_t)p * 83U;
			size_t page_len = page[82] <= 82U ? (size_t)page[82] : 82U;
			if (is_ucs2) {
				pos = decode_ucs2_chunk(page, page_len, out_utf8, pos, out_cap);
			} else if (is_8bit) {
				pos = decode_utf8_chunk(page, page_len, out_utf8, pos, out_cap);
			} else {
				pos = decode_gsm7_chunk(page, page_len, out_utf8, pos, out_cap);
			}
			pos = trim_cbs_trailing(out_utf8, pos);
		}
	} else {
		if (is_ucs2) {
			pos = decode_ucs2_chunk(raw, raw_len, out_utf8, pos, out_cap);
		} else if (is_8bit) {
			pos = decode_utf8_chunk(raw, raw_len, out_utf8, pos, out_cap);
		} else {
			pos = decode_gsm7_chunk(raw, raw_len, out_utf8, pos, out_cap);
		}
		pos = trim_cbs_trailing(out_utf8, pos);
	}
	return pos <= (size_t)INT_MAX ? (int)pos : INT_MAX;
}

const char *etws_strerror(int err)
{
	switch (err) {
	case 0:             return "ok";
	case -ENOMEM:       return "out of memory";
	case -EINVAL:       return "invalid argument";
	case -EIO:          return "I/O or CRC failure";
	case -ENODEV:       return "device or driver not ready";
	case -ENOENT:       return "entry not found";
	case -EBADMSG:      return "malformed message or corrupt NVS blob";
	case -ENOSPC:       return "buffer or queue full";
	case -EFBIG:        return "payload exceeds maximum size";
	case -ENOTSUP:      return "operation not supported in this mode";
	case -ETIMEDOUT:    return "timed out";
	case -ETIME:        return "timed out";
	case -EAGAIN:       return "resource temporarily unavailable";
	case -ECONNREFUSED: return "connection refused";
	case -ECANCELED:    return "operation canceled";
	case -ERANGE:       return "value out of range";
	default:            return "unknown error";
	}
}

size_t etws_utf8_next_cp(const char *s, uint32_t *out_cp)
{
	if (!s || s[0] == '\0') {
		if (out_cp) *out_cp = 0U;
		return 0U;
	}
	const uint8_t b0 = (uint8_t)s[0];
	if (b0 < 0x80U) {
		if (out_cp) *out_cp = b0;
		return 1U;
	}
	const uint8_t b1 = (uint8_t)s[1];
	if (b0 >= 0xC2U && b0 <= 0xDFU && (b1 & 0xC0U) == 0x80U) {
		if (out_cp) *out_cp = ((uint32_t)(b0 & 0x1FU) << 6) | (b1 & 0x3FU);
		return 2U;
	}
	if (b0 >= 0xE0U && b0 <= 0xEFU && b1 != 0U) {
		const uint8_t b2 = (uint8_t)s[2];
		if ((b1 & 0xC0U) == 0x80U && (b2 & 0xC0U) == 0x80U &&
		    !(b0 == 0xE0U && b1 < 0xA0U) &&
		    !(b0 == 0xEDU && b1 >= 0xA0U)) {
			if (out_cp) {
				*out_cp = ((uint32_t)(b0 & 0x0FU) << 12) |
					  ((uint32_t)(b1 & 0x3FU) << 6) |
					  (b2 & 0x3FU);
			}
			return 3U;
		}
	}
	if (b0 >= 0xF0U && b0 <= 0xF4U && b1 != 0U) {
		const uint8_t b2 = (uint8_t)s[2];
		const uint8_t b3 = (b2 != 0U) ? (uint8_t)s[3] : 0U;
		if ((b1 & 0xC0U) == 0x80U && (b2 & 0xC0U) == 0x80U && (b3 & 0xC0U) == 0x80U &&
		    !(b0 == 0xF0U && b1 < 0x90U) &&
		    !(b0 == 0xF4U && b1 >= 0x90U)) {
			if (out_cp) {
				*out_cp = ((uint32_t)(b0 & 0x07U) << 18) |
					  ((uint32_t)(b1 & 0x3FU) << 12) |
					  ((uint32_t)(b2 & 0x3FU) << 6) |
					  (b3 & 0x3FU);
			}
			return 4U;
		}
	}
	if (out_cp) *out_cp = 0xFFFDU;
	return 1U;
}

etws_category_t etws_classify(uint16_t message_id, bool has_primary, uint8_t warning_type_code)
{
	if (message_id == 0x1100U) return ETWS_CAT_EARTHQUAKE;
	if (message_id == 0x1101U) return ETWS_CAT_TSUNAMI;
	if (message_id == 0x1102U) return ETWS_CAT_EARTHQUAKE_TSUNAMI;
	if (message_id == 0x1103U) return ETWS_CAT_TEST;
	if (message_id == 0x1104U || (message_id >= 0xA000U && message_id <= 0xAFFFU)) {
		return ETWS_CAT_OTHER_JALERT;
	}
	if (message_id >= 0x1112U && message_id <= 0x112FU) return ETWS_CAT_CMAS;
	if (has_primary) {
		switch (warning_type_code) {
		case 0: return ETWS_CAT_EARTHQUAKE;
		case 1: return ETWS_CAT_TSUNAMI;
		case 2: return ETWS_CAT_EARTHQUAKE_TSUNAMI;
		case 3: return ETWS_CAT_TEST;
		case 4: return ETWS_CAT_OTHER_JALERT;
		default: break;
		}
	}
	return ETWS_CAT_UNKNOWN;
}

const char *etws_category_name(etws_category_t cat)
{
	switch (cat) {
	case ETWS_CAT_EARTHQUAKE:         return "EARTHQUAKE";
	case ETWS_CAT_TSUNAMI:            return "TSUNAMI";
	case ETWS_CAT_EARTHQUAKE_TSUNAMI: return "EQ+TSUNAMI";
	case ETWS_CAT_TEST:               return "TEST";
	case ETWS_CAT_OTHER_JALERT:       return "J-ALERT";
	case ETWS_CAT_CMAS:               return "CMAS";
	default:                          return "UNKNOWN";
	}
}

bool etws_is_test_message(uint16_t message_id, bool has_primary, uint8_t warning_type_code)
{
	return message_id == 0x1103U || (has_primary && warning_type_code == 3U);
}

void etws_alert_from_sib10(const etws_sib10_t *sib10, int64_t rx_unix_ms,
			   bool simulated, etws_alert_t *out)
{
	if (!sib10 || !out) return;
	*out = (etws_alert_t){
		.message_id = sib10->message_id,
		.serial_number = sib10->serial_number,
		.category = etws_classify(sib10->message_id, true, sib10->warning_type_code),
		.warning_type_code = sib10->warning_type_code,
		.emergency_user_alert = sib10->emergency_user_alert,
		.popup = sib10->popup,
		.has_primary = true,
		.has_secondary = false,
		.is_test = etws_is_test_message(sib10->message_id, true, sib10->warning_type_code),
		.simulated = simulated,
		.rx_unix_ms = rx_unix_ms,
	};
}

void etws_alert_apply_secondary(etws_alert_t *alert, const etws_sib11_segment_t *meta,
				const char *text_utf8, bool is_cmas)
{
	if (!alert || !meta) return;
	alert->message_id = meta->message_id;
	alert->serial_number = meta->serial_number;
	alert->has_secondary = true;
	alert->dcs = meta->has_dcs ? meta->dcs : 0x00U;
	alert->category = etws_classify(meta->message_id, alert->has_primary, alert->warning_type_code);
	if (is_cmas && alert->category == ETWS_CAT_UNKNOWN) {
		alert->category = ETWS_CAT_CMAS;
	}
	alert->is_test = etws_is_test_message(meta->message_id, alert->has_primary, alert->warning_type_code);
	if (text_utf8) {
		size_t n = strlen(text_utf8);
		if (n >= sizeof(alert->text_utf8)) n = sizeof(alert->text_utf8) - 1U;
		memcpy(alert->text_utf8, text_utf8, n);
		alert->text_utf8[n] = '\0';
	} else {
		alert->text_utf8[0] = '\0';
	}
}

/* ---- Dedup & Reassembly Engine ---- */

void etws_engine_init(etws_engine_t *eng, etws_alert_cb_t on_primary,
		      etws_alert_cb_t on_secondary, void *user)
{
	if (!eng) return;
	memset(eng, 0, sizeof(*eng));
	eng->on_primary_alert = on_primary;
	eng->on_secondary_update = on_secondary;
	eng->user = user;
}

void etws_engine_reset(etws_engine_t *eng)
{
	if (!eng) return;
	etws_alert_cb_t p = eng->on_primary_alert;
	etws_alert_cb_t s = eng->on_secondary_update;
	void *u = eng->user;
	etws_engine_init(eng, p, s, u);
}

static etws_dedup_entry_t *dedup_find(etws_engine_t *eng, uint16_t msg_id, uint16_t serial)
{
	for (size_t i = 0; i < ETWS_DEDUP_CAP; i++) {
		if (eng->dedup[i].used &&
		    eng->dedup[i].message_id == msg_id &&
		    eng->dedup[i].serial_number == serial) {
			return &eng->dedup[i];
		}
	}
	return NULL;
}

static etws_dedup_entry_t *dedup_alloc(etws_engine_t *eng, uint16_t msg_id, uint16_t serial, int64_t mono_ms)
{
	etws_dedup_entry_t *e = dedup_find(eng, msg_id, serial);
	if (e) {
		e->last_seen_ms = mono_ms;
		return e;
	}
	e = &eng->dedup[eng->dedup_next % ETWS_DEDUP_CAP];
	eng->dedup_next = (eng->dedup_next + 1U) % ETWS_DEDUP_CAP;
	*e = (etws_dedup_entry_t){
		.used = true,
		.message_id = msg_id,
		.serial_number = serial,
		.last_seen_ms = mono_ms,
	};
	return e;
}

int etws_engine_feed_sib10(etws_engine_t *eng, const etws_sib10_t *sib10,
			   int64_t mono_ms, int64_t rx_unix_ms, bool simulated)
{
	if (!eng || !sib10) return -EINVAL;

	etws_dedup_entry_t *d = dedup_find(eng, sib10->message_id, sib10->serial_number);
	if (d && d->seen_primary) {
		eng->dup_dropped_count++;
		d->last_seen_ms = mono_ms;
		return 0;
	}

	d = dedup_alloc(eng, sib10->message_id, sib10->serial_number, mono_ms);
	d->seen_primary = true;
	d->has_primary_meta = true;
	d->warning_type_code = sib10->warning_type_code;
	d->emergency_user_alert = sib10->emergency_user_alert;
	d->popup = sib10->popup;
	d->rx_unix_ms = rx_unix_ms;

	etws_alert_t alert;
	etws_alert_from_sib10(sib10, rx_unix_ms, simulated, &alert);
	if (eng->has_last_alert &&
	    eng->last_alert.message_id == sib10->message_id &&
	    eng->last_alert.serial_number == sib10->serial_number &&
	    eng->last_alert.has_secondary) {
		alert.has_secondary = true;
		alert.dcs = eng->last_alert.dcs;
		memcpy(alert.text_utf8, eng->last_alert.text_utf8, sizeof(alert.text_utf8));
	}
	eng->last_alert = alert;
	eng->has_last_alert = true;
	eng->primary_count++;
	if (eng->on_primary_alert) {
		eng->on_primary_alert(&alert, eng->user);
	}
	return 1;
}

int etws_engine_feed_segment(etws_engine_t *eng, const etws_sib11_segment_t *seg,
			     bool is_cmas, int64_t mono_ms, int64_t rx_unix_ms, bool simulated)
{
	if (!eng || !seg) return -EINVAL;
	if (seg->segment_number >= ETWS_MAX_SEGMENTS || seg->segment_len > ETWS_MAX_SEGMENT_BYTES) {
		return -EINVAL;
	}

	etws_dedup_entry_t *d = dedup_find(eng, seg->message_id, seg->serial_number);
	if (d && d->seen_secondary) {
		eng->dup_dropped_count++;
		d->last_seen_ms = mono_ms;
		return 0;
	}

	etws_reassembly_t *r = &eng->reasm;
	if (r->active && (mono_ms - r->first_seen_ms >= ETWS_REASSEMBLY_TIMEOUT_MS)) {
		memset(r, 0, sizeof(*r));
	}
	if (!r->active || r->message_id != seg->message_id || r->serial_number != seg->serial_number) {
		memset(r, 0, sizeof(*r));
		r->active = true;
		r->is_cmas = is_cmas;
		r->simulated = simulated;
		r->message_id = seg->message_id;
		r->serial_number = seg->serial_number;
		r->first_seen_ms = mono_ms;
		r->rx_unix_ms = rx_unix_ms;
	} else {
		if (is_cmas) r->is_cmas = true;
		if (simulated) r->simulated = true;
		if (r->rx_unix_ms == 0 && rx_unix_ms != 0) r->rx_unix_ms = rx_unix_ms;
	}

	uint64_t bit = UINT64_C(1) << seg->segment_number;
	if (!(r->seg_bitmap & bit)) {
		r->seg_bitmap |= bit;
		r->seg_len[seg->segment_number] = seg->segment_len;
		if (seg->segment_len > 0U) {
			memcpy(r->seg_data[seg->segment_number], seg->segment_data, seg->segment_len);
		}
	}
	if (seg->has_dcs) {
		r->has_dcs = true;
		r->dcs = seg->dcs;
	}
	if (seg->is_last_segment) {
		if (!r->has_last || seg->segment_number > r->last_seg_num) {
			r->has_last = true;
			r->last_seg_num = seg->segment_number;
		}
	}

	if (!r->has_last) return 0;

	/* r->last_seg_num is guaranteed < ETWS_MAX_SEGMENTS (16). */
	uint64_t expected_mask = (UINT64_C(1) << (r->last_seg_num + 1U)) - UINT64_C(1);
	if ((r->seg_bitmap & expected_mask) != expected_mask) return 0;

	uint8_t assembled[ETWS_MAX_REASSEMBLED_BYTES];
	size_t total_len = 0;
	for (unsigned i = 0; i <= r->last_seg_num; i++) {
		if (total_len + r->seg_len[i] > ETWS_MAX_REASSEMBLED_BYTES) {
			memset(r, 0, sizeof(*r));
			return -EFBIG;
		}
		if (r->seg_len[i] > 0U) {
			memcpy(assembled + total_len, r->seg_data[i], r->seg_len[i]);
			total_len += r->seg_len[i];
		}
	}

	uint8_t dcs = r->has_dcs ? r->dcs : 0x00U;
	char text_utf8[ETWS_TEXT_MAX];
	(void)etws_decode_cbs_text(assembled, total_len, dcs, text_utf8, sizeof(text_utf8));

	d = dedup_alloc(eng, r->message_id, r->serial_number, mono_ms);
	d->seen_secondary = true;
	if (d->rx_unix_ms == 0 && r->rx_unix_ms != 0) d->rx_unix_ms = r->rx_unix_ms;

	etws_alert_t alert = {0};
	if (d->has_primary_meta) {
		alert.has_primary = true;
		alert.warning_type_code = d->warning_type_code;
		alert.emergency_user_alert = d->emergency_user_alert;
		alert.popup = d->popup;
	}
	alert.simulated = r->simulated;
	alert.rx_unix_ms = d->rx_unix_ms != 0 ? d->rx_unix_ms : r->rx_unix_ms;

	etws_sib11_segment_t meta = {
		.message_id = r->message_id,
		.serial_number = r->serial_number,
		.has_dcs = r->has_dcs,
		.dcs = dcs,
	};
	etws_alert_apply_secondary(&alert, &meta, text_utf8, r->is_cmas);

	eng->last_alert = alert;
	eng->has_last_alert = true;
	eng->secondary_count++;
	memset(r, 0, sizeof(*r));

	if (eng->on_secondary_update) {
		eng->on_secondary_update(&alert, eng->user);
	}
	return 1;
}

int etws_engine_feed_si(etws_engine_t *eng, const uint8_t *pdu, size_t len,
			int64_t mono_ms, int64_t rx_unix_ms, bool simulated)
{
	if (!eng) return -EINVAL;
	etws_si_result_t si;
	int rc = etws_decode_system_information(pdu, len, &si);
	if (rc != 0) return rc;

	int events = 0;
	if (si.has_sib10) {
		int r10 = etws_engine_feed_sib10(eng, &si.sib10, mono_ms, rx_unix_ms, simulated);
		if (r10 < 0) return r10;
		events += r10;
	}
	if (si.has_sib11) {
		int r11 = etws_engine_feed_segment(eng, &si.sib11, false, mono_ms, rx_unix_ms, simulated);
		if (r11 < 0) return r11;
		events += r11;
	}
	if (si.has_sib12) {
		int r12 = etws_engine_feed_segment(eng, &si.sib12, true, mono_ms, rx_unix_ms, simulated);
		if (r12 < 0) return r12;
		events += r12;
	}
	return events;
}
