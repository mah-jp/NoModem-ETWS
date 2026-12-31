/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host regression for all four LTE sync layouts + pss.c quiet-tail guard. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "cell_search.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Minimal in-place radix-2 1024-point forward complex float FFT for host tests. */
void fft1024_fwd(float *data)
{
	enum { N = 1024 };
	for (int i = 1, j = 0; i < N; i++) {
		int bit = N >> 1;
		for (; j & bit; bit >>= 1) j ^= bit;
		j ^= bit;
		if (i < j) {
			float tr = data[2 * i], ti = data[2 * i + 1];
			data[2 * i] = data[2 * j];
			data[2 * i + 1] = data[2 * j + 1];
			data[2 * j] = tr;
			data[2 * j + 1] = ti;
		}
	}
	for (int len = 2; len <= N; len <<= 1) {
		const float ang = -2.0f * (float)M_PI / (float)len;
		const float wlr = cosf(ang), wli = sinf(ang);
		for (int i = 0; i < N; i += len) {
			float wr = 1.0f, wi = 0.0f;
			const int half = len >> 1;
			for (int j = 0; j < half; j++) {
				const int a = 2 * (i + j);
				const int b = 2 * (i + j + half);
				const float ur = data[a], ui = data[a + 1];
				const float vr = data[b] * wr - data[b + 1] * wi;
				const float vi = data[b] * wi + data[b + 1] * wr;
				data[a] = ur + vr;
				data[a + 1] = ui + vi;
				data[b] = ur - vr;
				data[b + 1] = ui - vi;
				const float nwr = wr * wlr - wi * wli;
				wi = wr * wli + wi * wlr;
				wr = nwr;
			}
		}
	}
}

enum { N = 16380, AT = 8256 };
static uint32_t words[N];
static float x0[2048], x1[2048];

/* TS 36.211, 6.11: spacing in 30.72 MHz samples. TDD crosses a slot
 * boundary and includes the first symbol's longer normal prefix. Move
 * the whole synthetic SSS (including its guard) at 16 MS/s.
 * Its constant phase change with CFO cancels in the SSS metric. */
static void burst(int pci, int sf, enum cs_layout layout, float cfo, uint32_t *seed)
{
	const int ext = layout == CS_FDD_EXT || layout == CS_TDD_EXT;
	int lead = 2048 + (ext ? 512 : 144);
	if (layout >= CS_TDD_NORMAL) lead += 2 * 2048 + (ext ? 2 * 512 : 160 + 144);
	const int offset = (lead * 25 + 24) / 48 - 1142;
	cs_synth_words(words, N, AT, pci, sf, cfo, 100, 0, seed);
	const int sss = AT - 1142 - 75;
	memmove(words + sss - offset, words + sss, 1142 * sizeof(*words));
	memset(words + sss - offset + 1142, 0, (size_t)offset * sizeof(*words));
}

static int search(struct cs_ident *id)
{
	struct pss_hit h;
	int n0 = cs_decimate(words, N, 0, x0), n1 = cs_decimate(words, N, CS_DEC / 2, x1);
	pss_search(x0, n0, CS_SHIFTS_WIDE, &h);
	return h.cand[h.best][0].metric >= CS_PSS_MIN && cs_identify(x0, n0, x1, n1, h.cand[h.best], id);
}

int main(void)
{
	assert(pss_init() == 0);
	uint32_t seed = 7;
	int bad = 0, cases = 0;
	struct cs_ident id;
	for (int layout = 0; layout < 4; layout++)
		for (int sf = 0; sf <= 5; sf += 5)
			for (int root = 0; root < 3; root++) {
				const int pci = 3 * (layout * 27 + sf) + root;
				const float cfo = (float)(root - 1) * 17400.0f;
				burst(pci, sf, (enum cs_layout)layout, cfo, &seed);
				if (!search(&id) || id.pci != pci || id.sss.sf != sf || (int)id.sss.layout != layout ||
				    fabsf(id.pss.cfo_hz - cfo) >= 1500) {
					fprintf(stderr, "miss: layout %d sf %d PCI %d\n", layout, sf, pci);
					bad++;
				}
				cases++;
			}
	for (int i = 0; i < 10; i++) {
		cs_synth_words(words, N, 0, 0, 0, 0, 0, 80, &seed);
		bad += search(&id);
	}
	/* Strong burst followed by trailing silence must not trigger a phantom from rounding residue. */
	memset(x0, 0, sizeof(x0));
	for (int i = 0; i < 120; i++) {
		x0[2 * i] = 400.0f;
		x0[2 * i + 1] = -300.0f;
	}
	struct pss_hit qh;
	pss_search(x0, 1020, CS_SHIFTS_WIDE, &qh);
	if (qh.cand[qh.best][0].metric >= CS_PSS_MIN) {
		fprintf(stderr, "quiet-tail phantom: metric %.3f\n", qh.cand[qh.best][0].metric);
		bad++;
	}
	pss_free();
	printf("%d sync pairs, 10 noise bursts, quiet-tail guard, %d errors\n", cases, bad);
	return bad != 0;
}
