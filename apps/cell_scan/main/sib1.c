/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Modified by Masahiko Ohkubo (mah-jp) on 2026-12-25: reject duplicate sibType10/11/12 schedule mappings in sib1_read_etws_schedules(). */
/* SIB1's cell fields (36.331 SystemInformationBlockType1, UPER): every PLMN, TAC, cell identity, barred, band. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "scan.h"

static unsigned bits(const uint8_t *b, int size, int *pos, int count, bool *bad)
{
	unsigned v = 0;
	for (; count > 0; count--, (*pos)++) {
		if (*pos >= 8 * size) {
			*bad = true;
			return 0;
		}
		v = (v << 1) | ((b[*pos / 8] >> (7 - *pos % 8)) & 1U);
	}
	return v;
}

static int digits(const uint8_t *b, int size, int *pos, int n, bool *bad)
{
	int v = 0;
	for (int i = 0; i < n; i++) v = 10 * v + (int)bits(b, size, pos, 4, bad);
	return v;
}

static unsigned sib1_read_length(const uint8_t *b, int size, int *pos, bool *bad)
{
	unsigned first = bits(b, size, pos, 8, bad);
	if (first < 128U) return first;
	if (first < 192U) return ((first & 63U) << 8) | bits(b, size, pos, 8, bad);
	*bad = true;
	return 0;
}

static void sib1_skip_ext_index(const uint8_t *b, int size, int *pos, bool *bad)
{
	if (!bits(b, size, pos, 1, bad)) {
		(void)bits(b, size, pos, 6, bad);
		return;
	}
	unsigned nbytes = sib1_read_length(b, size, pos, bad);
	if (nbytes == 0 || nbytes > 4) {
		*bad = true;
		return;
	}
	(void)bits(b, size, pos, (int)(nbytes * 8U), bad);
}

static void sib1_read_etws_schedules(const uint8_t *b, int size, int pos, struct sib1_info *out)
{
	static const unsigned windows_ms[] = {1, 2, 5, 10, 15, 20, 40};
	bool bad = false;
	unsigned items = bits(b, size, &pos, 5, &bad) + 1U;
	bool has10 = false, has11 = false, has12 = false;
	unsigned idx10 = 0, idx11 = 0, idx12 = 0;
	unsigned per10 = 0, per11 = 0, per12 = 0;

	for (unsigned i = 0; i < items && !bad; i++) {
		unsigned period = bits(b, size, &pos, 3, &bad);
		if (period == 7U) {
			bad = true;
			break;
		}
		unsigned mapped = bits(b, size, &pos, 5, &bad);
		for (unsigned j = 0; j < mapped && !bad; j++) {
			if (bits(b, size, &pos, 1, &bad)) {
				sib1_skip_ext_index(b, size, &pos, &bad);
			} else {
				unsigned sib_type = bits(b, size, &pos, 4, &bad);
				if (sib_type == 7U) {
					if (has10) { bad = true; break; }
					has10 = true;
					idx10 = i;
					per10 = 80U << period;
				} else if (sib_type == 8U) {
					if (has11) { bad = true; break; }
					has11 = true;
					idx11 = i;
					per11 = 80U << period;
				} else if (sib_type == 9U) {
					if (has12) { bad = true; break; }
					has12 = true;
					idx12 = i;
					per12 = 80U << period;
				}
			}
		}
	}
	int tdd_cfg = -1;
	if (out->tdd) {
		tdd_cfg = (int)bits(b, size, &pos, 3, &bad);
		(void)bits(b, size, &pos, 4, &bad); /* specialSubframePatterns */
		if (tdd_cfg > 6) bad = true;
	}
	unsigned window = bits(b, size, &pos, 3, &bad);
	unsigned val_tag = bits(b, size, &pos, 5, &bad);
	if (bad || window >= sizeof(windows_ms) / sizeof(windows_ms[0])) return;

	unsigned width = windows_ms[window];
	out->tdd_config = tdd_cfg;
	out->si_value_tag = (uint8_t)val_tag;
	if (has10 && idx10 * width + width <= per10) {
		out->has_sib10 = true;
		out->sib10_schedule = (struct sib16_schedule){
			.period_ms = per10, .start_ms = idx10 * width, .window_ms = width, .tdd_config = tdd_cfg
		};
	}
	if (has11 && idx11 * width + width <= per11) {
		out->has_sib11 = true;
		out->sib11_schedule = (struct sib16_schedule){
			.period_ms = per11, .start_ms = idx11 * width, .window_ms = width, .tdd_config = tdd_cfg
		};
	}
	if (has12 && idx12 * width + width <= per12) {
		out->has_sib12 = true;
		out->sib12_schedule = (struct sib16_schedule){
			.period_ms = per12, .start_ms = idx12 * width, .window_ms = width, .tdd_config = tdd_cfg
		};
	}
}

int sib1_cell(const uint8_t *b, int size, struct sib1_info *out)
{
	int pos = 0;
	bool bad = false;
	*out = (struct sib1_info){0};
	out->tdd_config = -1;
	if (bits(b, size, &pos, 2, &bad) != 1) return -1; /* BCCH-DL-SCH: c1, systemInformationBlockType1 */
	const unsigned optional = bits(b, size, &pos, 3, &bad); /* p-Max, tdd-Config, nonCriticalExtension */
	const bool csg = bits(b, size, &pos, 1, &bad);
	out->nplmn = (int)bits(b, size, &pos, 3, &bad) + 1;
	if (out->nplmn > 6) return -1; /* PLMN-IdentityList: 1..6 */
	for (int i = 0, mcc = -1; i < out->nplmn; i++) {
		if (bits(b, size, &pos, 1, &bad)) mcc = digits(b, size, &pos, 3, &bad); /* absent: the previous one */
		const int n = (int)bits(b, size, &pos, 1, &bad) + 2;
		out->plmn[i].mcc = mcc;
		out->plmn[i].mnc = digits(b, size, &pos, n, &bad);
		out->plmn[i].mnc_digits = n;
		(void)bits(b, size, &pos, 1, &bad); /* cellReservedForOperatorUse */
	}
	out->tac = bits(b, size, &pos, 16, &bad);
	out->cell_id = bits(b, size, &pos, 28, &bad);
	out->barred = bits(b, size, &pos, 1, &bad) == 0;
	(void)bits(b, size, &pos, 2, &bad); /* intraFreqReselection, csg-Indication */
	if (csg) (void)bits(b, size, &pos, 27, &bad);
	const bool level_offset = bits(b, size, &pos, 1, &bad);
	(void)bits(b, size, &pos, 6, &bad); /* q-RxLevMin */
	if (level_offset) (void)bits(b, size, &pos, 3, &bad);
	if (optional & 4) (void)bits(b, size, &pos, 6, &bad); /* p-Max */
	out->band = (int)bits(b, size, &pos, 6, &bad) + 1; /* 64: a band above 64, in an extension (not read) */
	out->tdd = (optional & 2) != 0;
	if (!bad) {
		out->utc_schedule_result = sib16_schedule_read(b, (size_t)size, (unsigned)pos, out->tdd,
							    &out->utc_schedule);
		sib1_read_etws_schedules(b, size, pos, out);
	}
	return bad ? -1 : 0;
}
