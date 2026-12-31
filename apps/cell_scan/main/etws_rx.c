/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* LTE ETWS/CMAS RF receiver state machine and mutex-protected UTC clock. */
#include "etws_rx.h"

#include <errno.h>
#include <math.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include "lte20.h"
#include "sdr_os.h"
#else
#include <pthread.h>
#include <time.h>
#endif

/* ---- Mutex-protected UTC Clock ---- */

static struct {
	bool valid;
	etws_clock_source_t source;
	int64_t anchor_unix_ms;
	int64_t anchor_mono_ms;
} g_clock;

#ifdef ESP_PLATFORM
static SDR_MUTEX_DEFINE(g_clock_mutex);
static inline void clock_lock(void)   { sdr_mutex_lock(&g_clock_mutex); }
static inline void clock_unlock(void) { sdr_mutex_unlock(&g_clock_mutex); }
static inline int64_t mono_ms_now(void) { return esp_timer_get_time() / 1000; }
#else
static pthread_mutex_t g_clock_mutex = PTHREAD_MUTEX_INITIALIZER;
static inline void clock_lock(void)   { (void)pthread_mutex_lock(&g_clock_mutex); }
static inline void clock_unlock(void) { (void)pthread_mutex_unlock(&g_clock_mutex); }
static inline int64_t mono_ms_now(void)
{
	struct timespec ts;
	if (timespec_get(&ts, TIME_UTC) != TIME_UTC) return 0;
	return (int64_t)ts.tv_sec * 1000 + (int64_t)(ts.tv_nsec / 1000000L);
}
#endif

static void clock_set_locked(int64_t unix_ms, etws_clock_source_t src)
{
	if (unix_ms <= 0) return;
	clock_lock();
	g_clock.valid = true;
	g_clock.source = src;
	g_clock.anchor_unix_ms = unix_ms;
	g_clock.anchor_mono_ms = mono_ms_now();
	clock_unlock();
}

void etws_clock_set_sib16(int64_t unix_ms)  { clock_set_locked(unix_ms, ETWS_CLOCK_SIB16); }
void etws_clock_set_sntp(int64_t unix_ms)   { clock_set_locked(unix_ms, ETWS_CLOCK_SNTP); }
void etws_clock_set_manual(int64_t unix_ms) { clock_set_locked(unix_ms, ETWS_CLOCK_MANUAL); }

void etws_clock_clear(void)
{
	clock_lock();
	g_clock.valid = false;
	g_clock.source = ETWS_CLOCK_NONE;
	g_clock.anchor_unix_ms = 0;
	g_clock.anchor_mono_ms = 0;
	clock_unlock();
}

int64_t etws_clock_now_unix_ms(void)
{
	int64_t res = 0;
	clock_lock();
	if (g_clock.valid) {
		res = g_clock.anchor_unix_ms + (mono_ms_now() - g_clock.anchor_mono_ms);
	}
	clock_unlock();
	return res;
}

bool etws_clock_is_valid(void)
{
	bool v;
	clock_lock();
	v = g_clock.valid;
	clock_unlock();
	return v;
}

etws_clock_source_t etws_clock_source(void)
{
	etws_clock_source_t s;
	clock_lock();
	s = g_clock.source;
	clock_unlock();
	return s;
}

const char *etws_clock_source_name(void)
{
	switch (etws_clock_source()) {
	case ETWS_CLOCK_SIB16:  return "SIB16";
	case ETWS_CLOCK_SNTP:   return "SNTP";
	case ETWS_CLOCK_MANUAL: return "MANUAL";
	default:                return "NONE";
	}
}

/* ---- ETWS Engine & RX Context ---- */

static void on_engine_primary(const etws_alert_t *alert, void *user)
{
	etws_rx_ctx_t *ctx = user;
	if (!ctx) return;
	ctx->sib10_grace_deadline_ms = mono_ms_now() + ETWS_SIB10_GRACE_MS;
	ctx->sib11_watch_until_ms = mono_ms_now() + 10000;
	if (ctx->cb.on_primary_alert) {
		ctx->cb.on_primary_alert(alert, ctx->cb.user);
	}
}

static void on_engine_secondary(const etws_alert_t *alert, void *user)
{
	etws_rx_ctx_t *ctx = user;
	if (!ctx) return;
	ctx->sib10_grace_deadline_ms = 0;
	if (ctx->cb.on_secondary_update) {
		ctx->cb.on_secondary_update(alert, ctx->cb.user);
	}
}

void etws_rx_init(etws_rx_ctx_t *ctx, const etws_rx_callbacks_t *cb)
{
	if (!ctx) return;
	memset(ctx, 0, sizeof(*ctx));
	if (cb) ctx->cb = *cb;
	ctx->si.tdd_config = -1;
	etws_engine_init(&ctx->engine, on_engine_primary, on_engine_secondary, ctx);
}

void etws_rx_reset(etws_rx_ctx_t *ctx)
{
	if (!ctx) return;
	etws_rx_callbacks_t cb = ctx->cb;
	etws_rx_init(ctx, &cb);
}

bool etws_rx_in_grace_window(const etws_rx_ctx_t *ctx, int64_t now_ms)
{
	return ctx != NULL && ctx->sib10_grace_deadline_ms > 0 && now_ms < ctx->sib10_grace_deadline_ms;
}

bool etws_rx_project_sfn(uint64_t mib_frame_start, uint16_t mib_sfn,
			 uint64_t fresh_frame_start, int32_t xtal_ppb, uint16_t *out_sfn)
{
	if (!out_sfn || mib_frame_start == 0U || fresh_frame_start == 0U) return false;
	/* Reject fresh frame starts more than half a frame (5 ms) before the MIB anchor. */
	if (fresh_frame_start + 1200000ULL < mib_frame_start) return false;

	const double frame_cycles = 2400000.0 * (1.0 + (double)xtal_ppb * 1e-9);
	if (frame_cycles <= 0.0) return false;

	const int64_t diff_cycles = (int64_t)fresh_frame_start - (int64_t)mib_frame_start;
	const double frames_f = (double)diff_cycles / frame_cycles;
	int64_t frames = (int64_t)(frames_f >= 0.0 ? (frames_f + 0.5) : (frames_f - 0.5));
	if (frames < 0) frames = 0;
	if (frames > 3000) return false; /* > 30 s elapsed -> force fresh MIB */

	*out_sfn = (uint16_t)(((int64_t)mib_sfn + frames) & 1023);
	return true;
}

bool etws_rx_resolve_frame_sfn(const etws_rx_ctx_t *ctx,
			       uint64_t fresh_frame_start,
			       int32_t xtal_ppb,
			       bool mib_acquired_now,
			       int acquire_rc,
			       uint64_t *out_frame_start,
			       uint16_t *out_sfn)
{
	if (!ctx || !out_frame_start || !out_sfn || fresh_frame_start == 0ULL) return false;
	if (ctx->lte20_mem_failed) return false;

	if (mib_acquired_now) {
		if (acquire_rc == 0) {
			if (!ctx->mib_ok || ctx->mib_frame_start == 0ULL) return false;
			*out_frame_start = ctx->mib_frame_start;
			*out_sfn = (uint16_t)ctx->sfn;
			return true;
		}
		/* Never fall back to stale mib_frame_start or unprojected ctx->sfn:
		 * only project onto fresh_frame_start if MIB miss (-ENOMSG) and <= 30 s old. */
		if (acquire_rc == -ENOMSG && ctx->mib_ok &&
		    etws_rx_project_sfn(ctx->mib_frame_start, (uint16_t)ctx->sfn,
					fresh_frame_start, xtal_ppb, out_sfn)) {
			*out_frame_start = fresh_frame_start;
			return true;
		}
		return false;
	}

	if (ctx->mib_ok &&
	    etws_rx_project_sfn(ctx->mib_frame_start, (uint16_t)ctx->sfn,
				fresh_frame_start, xtal_ppb, out_sfn)) {
		*out_frame_start = fresh_frame_start;
		return true;
	}
	return false;
}

bool etws_rx_is_watch_active(const etws_rx_ctx_t *ctx, int64_t now_ms)
{
	return ctx != NULL &&
	       (now_ms < ctx->sib10_watch_until_ms ||
		now_ms < ctx->sib11_watch_until_ms ||
		now_ms < ctx->sib12_watch_until_ms);
}

bool etws_rx_ingest_paging_pdu(etws_rx_ctx_t *ctx, uint8_t *pdu_buf, size_t buf_cap,
			       int rx_len, int64_t now_ms)
{
	/* Privacy by design (Radio Act Article 59): extract only cell-wide broadcast
	 * indicators (sysInfoMod / ETWS / CMAS), emit zero logs or external frames,
	 * and immediately zero-scrub the entire raw PCCH buffer regardless of outcome
	 * (including CRC-failed PDSCH writes where rx_len <= 0). */
	bool indicated = false;
	if (ctx && pdu_buf && rx_len > 0 && (size_t)rx_len <= buf_cap) {
		etws_paging_t pg;
		if (etws_decode_paging(pdu_buf, (size_t)rx_len, &pg) == 0 && pg.valid) {
			ctx->stats.paging_decoded++;
			if (pg.system_info_modification) {
				ctx->need_sib1_refresh = true;
			}
			if (pg.etws_indication) {
				ctx->stats.etws_indications++;
				indicated = true;
				ctx->sib10_watch_until_ms = now_ms + 5000;
				ctx->sib11_watch_until_ms = now_ms + 10000;
				if (!ctx->si.has_sib10 || !ctx->si.has_sib11) {
					ctx->need_sib1_refresh = true;
				}
			}
			if (pg.cmas_indication) {
				indicated = true;
				ctx->sib12_watch_until_ms = now_ms + 10000;
				if (!ctx->si.has_sib12) {
					ctx->need_sib1_refresh = true;
				}
			}
		}
		etws_secure_zero(&pg, sizeof(pg));
	}
	if (pdu_buf && buf_cap > 0U) {
		etws_secure_zero(pdu_buf, buf_cap);
	}
	return indicated;
}

void etws_rx_get_stats(const etws_rx_ctx_t *ctx, etws_rx_stats_t *out)
{
	if (!ctx || !out) return;
	*out = ctx->stats;
}

#ifdef ESP_PLATFORM

static inline bool lte_allowed(const etws_rx_ctx_t *ctx)
{
	return !ctx->cb.is_lte_allowed || ctx->cb.is_lte_allowed(ctx->cb.user);
}

static int32_t ppb_for(int32_t ppb, float cfo_hz, int32_t khz)
{
	if (!isfinite(cfo_hz) || khz <= 0) return ppb;
	return ppb - (int32_t)lroundf(cfo_hz * 1e9f / ((float)khz * 1000.0f));
}

static bool has_psram_for_lte20(void)
{
	return heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0;
}

static uint64_t next_sf(uint64_t frame_start, unsigned period, unsigned phase)
{
	const uint64_t cyc_ms = SCAN_CYCLES_MS;
	const uint64_t earliest = sdr_cycles64() + 2U * cyc_ms;
	uint64_t k = earliest > frame_start ? (earliest - frame_start + cyc_ms - 1U) / cyc_ms : 0U;
	k += (period + phase - k % period) % period;
	const int64_t cycles = (int64_t)(k * cyc_ms);
	return frame_start + (uint64_t)(cycles + cycles * esp_sdr_get_freq_corr_ppb() / 1000000000);
}

static int capture_sf10(uint64_t expected, struct esp_sdr_rx_burst *b, int *start, uint64_t *observed_out)
{
	enum { rx_bias_cycles = 2100 };
	const double cyc_per_dl = 240.0 / 15.36;
	const uint64_t at = expected - 20U * 240U;
	const int64_t wait_us = ((int64_t)at - (int64_t)sdr_cycles64()) / 240;
	if (wait_us > 1800) sdr_sleep_us((uint32_t)(wait_us - 1200));
	if (sdr_cycles64() >= at) return -ETIME;
	uint64_t observed = 0;
	const int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, b, at, 5000, &observed);
	if (rc == 0) {
		const int nominal = (int)lround(((double)((int64_t)expected - (int64_t)observed) -
						 (double)rx_bias_cycles) / cyc_per_dl);
		*start = esp_sdr_dl_refine_cp_status(b->words, (int)b->count, nominal, 400, false, NULL);
		if (observed_out) *observed_out = observed;
	}
	return rc;
}

static uint64_t cycle_of_start(uint64_t observed, int start)
{
	enum { rx_bias_cycles = 2100 };
	const double cyc_per_dl = 240.0 / 15.36;
	return observed + (uint64_t)rx_bias_cycles + (uint64_t)llround((double)start * cyc_per_dl);
}

static int etws_acquire_mib(etws_rx_ctx_t *ctx, const struct cell *c, uint64_t *frame_start,
			    struct esp_sdr_rx_burst *b, int64_t deadline_ms)
{
	for (int attempt = 0; attempt < 4 && mono_ms_now() < deadline_ms; attempt++) {
		if (!lte_allowed(ctx)) return -EAGAIN;
		int start = 0, fst = -1, sf = -1;
		float coh = 0.0f;
		uint64_t observed = 0;
		const uint64_t at = next_sf(*frame_start, 10, 0);
		if (capture_sf10(at, b, &start, &observed) != 0) continue;
		const int start_cp = start;
		esp_sdr_dl_set_cfo(0.0f);
		const bool crs_sf0 = c->layout == CS_FDD_NORMAL &&
				     esp_sdr_dl_sync(b->words, (int)b->count, &fst, &sf, &coh, NULL) == 0 &&
				     sf == 0 && coh >= 0.4f && fst >= 0 && fst + 160 < (int)b->count;
		if (crs_sf0) start = esp_sdr_dl_refine_cp_status(b->words, (int)b->count, fst, 400, false, NULL);
		else esp_sdr_dl_set_cfo(0.0f);

		struct esp_sdr_mib mib;
		int mrc = esp_sdr_mib_decode(b->words, (int)b->count, start, &mib);
		if (mrc != 1 && crs_sf0 && start_cp != start) {
			esp_sdr_dl_set_cfo(0.0f);
			mrc = esp_sdr_mib_decode(b->words, (int)b->count, start_cp, &mib);
			if (mrc == 1) start = start_cp;
		}
		if (mrc != 1 || mib.nprb <= 0) continue;

		uint64_t new_frame_start = cycle_of_start(observed, start);
		float new_cfo_hz = esp_sdr_dl_get_cfo();
		bool new_use_lte20 = false;

		if (c->layout == CS_FDD_NORMAL && mib.nprb == 50 && mib.ports != 1) {
			esp_sdr_dl_set_ports(mib.ports);
			if (esp_sdr_cell_regs_build(c->pci, mib.phich_res, mib.phich_ext, mib.ports) != 0) {
				return -EINVAL;
			}
			new_use_lte20 = false;
		} else {
			new_use_lte20 = true;
			if (!has_psram_for_lte20()) {
				ctx->lte20_mem_failed = true;
				return -ENOMEM;
			}
			if (c->layout == CS_FDD_NORMAL) {
				int rc = lte20_cell_set(c->pci, mib.ports, mib.phich_res, mib.phich_ext, mib.nprb);
				if (rc != 0) {
					ctx->lte20_mem_failed = (rc == -ENOMEM);
					return rc;
				}
			}
		}

		*frame_start = new_frame_start;
		ctx->mib_frame_start = new_frame_start;
		ctx->nprb = mib.nprb;
		ctx->ports = mib.ports;
		ctx->sfn = mib.sfn;
		ctx->phich_res = mib.phich_res;
		ctx->phich_ext = mib.phich_ext != 0;
		ctx->cfo_hz = new_cfo_hz;
		ctx->use_lte20 = new_use_lte20;
		ctx->lte20_mem_failed = false;
		ctx->mib_ok = true;
		ctx->last_mib_ms = mono_ms_now();
		ctx->stats.mib_ok_count++;
		return 0;
	}
	return -ENOMSG;
}

static void init_wide_cell(const etws_rx_ctx_t *ctx, uint64_t frame_start, uint16_t sfn_now,
			   struct lte20_cell *wide)
{
	*wide = (struct lte20_cell){
		.ref_cycle = frame_start,
		.ref_sf = 0,
		.sfn0 = sfn_now,
		.cfo_hz = ctx->cfo_hz,
		.synced = true,
		.rate_q16 = (int32_t)(((int64_t)esp_sdr_get_freq_corr_ppb() *
				       (int64_t)LTE20_SF_CYCLES * 65536) / 1000000000),
	};
}

static int rx_common_sf(etws_rx_ctx_t *ctx, uint64_t frame_start, struct lte20_cell *wide,
			unsigned period, unsigned phase, unsigned sf, uint16_t rnti,
			int window_offset, struct esp_sdr_rx_burst *b, uint8_t *out, size_t cap,
			uint64_t deadline_cycles)
{
	if (!lte_allowed(ctx)) return -EAGAIN;
	if (!ctx->use_lte20) {
		int start = 0;
		const uint64_t at = next_sf(frame_start, period, phase);
		if (at > deadline_cycles) return -ETIMEDOUT;
		if (capture_sf10(at, b, &start, NULL) != 0) return -EIO;
		const int start_cp = start;
		int fst = -1, det_sf = -1;
		float coh = 0.0f;
		const float cfo_was = esp_sdr_dl_get_cfo();
		esp_sdr_dl_set_cfo(0.0f);
		const bool crs_ok = esp_sdr_dl_sync(b->words, (int)b->count, &fst, &det_sf, &coh, NULL) == 0 &&
				    det_sf == (int)sf && coh >= 0.4f && fst >= 0 && fst + 160 < (int)b->count;
		if (crs_ok) start = esp_sdr_dl_refine_cp_status(b->words, (int)b->count, fst, 400, false, NULL);
		else esp_sdr_dl_set_cfo(cfo_was);

		int len = esp_sdr_common_dl_from_capture(b->words, (int)b->count, start, (int)sf, rnti, out, cap);
		if (len <= 0 && crs_ok && start != start_cp) {
			esp_sdr_dl_set_cfo(cfo_was);
			len = esp_sdr_common_dl_from_capture(b->words, (int)b->count, start_cp, (int)sf, rnti, out, cap);
		}
		return len;
	}

	if (ctx->layout == CS_TDD_NORMAL) {
		if (!has_psram_for_lte20()) {
			ctx->lte20_mem_failed = true;
			return -ENOMEM;
		}
		int mi = -1;
		if (ctx->sib1_ok && ctx->si.tdd_config >= 0) {
			mi = sib16_tdd_phich_mi(ctx->si.tdd_config, sf);
			if (mi < 0) return -ENOTSUP;
		} else {
			mi = (int)(ctx->stats.polls % 3U);
		}
		int rc = lte20_cell_set_tdd_si(ctx->pci, ctx->ports, ctx->phich_res, ctx->phich_ext,
					       ctx->nprb, mi);
		if (rc != 0) return rc;
	}
	const uint32_t sf_abs = lte20_rx_next(wide, period, phase, 2000);
	if (lte20_rx_cycle(wide, sf_abs) > deadline_cycles) return -ETIMEDOUT;
	struct lte20_control control = {0};
	return lte20_rx_common_block(wide, sf_abs, rnti, window_offset, out, cap, &control);
}

static void etws_acquire_sib1(etws_rx_ctx_t *ctx, uint64_t frame_start, uint16_t sfn_now,
			      struct lte20_cell *wide, struct esp_sdr_rx_burst *b,
			      int64_t deadline_ms, uint64_t deadline_cycles)
{
	const unsigned phase = (unsigned)(sfn_now % 2U) * 10U + 5U;
	const bool tdd = ctx->layout == CS_TDD_NORMAL;
	const int attempts = tdd ? 6 : 3;
	uint8_t payload[256];

	for (int i = 0; i < attempts && mono_ms_now() < deadline_ms; i++) {
		if (!lte_allowed(ctx)) return;
		if (i > 0) init_wide_cell(ctx, frame_start, sfn_now, wide);
		if (ctx->use_lte20 && tdd) {
			if (!has_psram_for_lte20()) {
				ctx->lte20_mem_failed = true;
				return;
			}
			int mi = i % 3;
			if (lte20_cell_set_tdd_si(ctx->pci, ctx->ports, ctx->phich_res, ctx->phich_ext,
						  ctx->nprb, mi) != 0) {
				return;
			}
			const uint32_t sf_abs = lte20_rx_next(wide, 20, phase, 2000);
			if (lte20_rx_cycle(wide, sf_abs) > deadline_cycles) return;
			struct lte20_control control = {0};
			int len = lte20_rx_common_block(wide, sf_abs, 0xFFFFU, -1, payload, sizeof(payload), &control);
			if (len <= 0) continue;
			struct sib1_info si;
			if (sib1_cell(payload, len, &si) == 0 && si.tdd == tdd) {
				if (ctx->sib1_ok && si.si_value_tag != ctx->si.si_value_tag) {
					if (si.has_sib10) ctx->sib10_watch_until_ms = mono_ms_now() + 5000;
					if (si.has_sib11) ctx->sib11_watch_until_ms = mono_ms_now() + 10000;
					if (si.has_sib12) ctx->sib12_watch_until_ms = mono_ms_now() + 10000;
				}
				ctx->si = si;
				ctx->sib1_ok = true;
				ctx->need_sib1_refresh = false;
				ctx->last_sib1_check_ms = mono_ms_now();
				ctx->stats.sib1_ok_count++;
				return;
			}
			continue;
		}
		int len = rx_common_sf(ctx, frame_start, wide, 20, phase, 5, 0xFFFFU, -1,
				       b, payload, sizeof(payload), deadline_cycles);
		if (len <= 0 && !ctx->use_lte20 && has_psram_for_lte20() &&
		    lte20_cell_set(ctx->pci, ctx->ports, ctx->phich_res, ctx->phich_ext, ctx->nprb) == 0) {
			/* Fallback to lte20 if 10 MHz FDD uses distributed VRB or DCI 1C for SIB1. */
			init_wide_cell(ctx, frame_start, sfn_now, wide);
			const uint32_t sf_abs = lte20_rx_next(wide, 20, phase, 2000);
			if (lte20_rx_cycle(wide, sf_abs) <= deadline_cycles) {
				struct lte20_control control = {0};
				len = lte20_rx_common_block(wide, sf_abs, 0xFFFFU, -1, payload, sizeof(payload), &control);
				if (len > 0) ctx->use_lte20 = true;
			}
		}
		if (len <= 0) continue;
		struct sib1_info si;
		if (sib1_cell(payload, len, &si) == 0 && si.tdd == tdd) {
			if (ctx->sib1_ok && si.si_value_tag != ctx->si.si_value_tag) {
				if (si.has_sib10) ctx->sib10_watch_until_ms = mono_ms_now() + 5000;
				if (si.has_sib11) ctx->sib11_watch_until_ms = mono_ms_now() + 10000;
				if (si.has_sib12) ctx->sib12_watch_until_ms = mono_ms_now() + 10000;
			}
			ctx->si = si;
			ctx->sib1_ok = true;
			ctx->need_sib1_refresh = false;
			ctx->last_sib1_check_ms = mono_ms_now();
			ctx->stats.sib1_ok_count++;
			return;
		}
	}
	init_wide_cell(ctx, frame_start, sfn_now, wide);
}

static void poll_si_schedule(etws_rx_ctx_t *ctx, uint64_t frame_start, uint16_t sfn_now,
			     struct lte20_cell *wide, const struct sib16_schedule *sched,
			     struct esp_sdr_rx_burst *b, int64_t deadline_ms,
			     uint64_t deadline_cycles, bool is_sib16_clock)
{
	if (!sched || sched->period_ms == 0 || sched->window_ms == 0) return;
	const unsigned origin_ms = ((unsigned)sfn_now * 10U) % sched->period_ms;
	uint8_t payload[512];

	for (unsigned off = 0; off < sched->window_ms && mono_ms_now() + 30 < deadline_ms; off++) {
		if (!lte_allowed(ctx)) return;
		const unsigned scheduled_ms = sched->start_ms + off;
		const unsigned sf = scheduled_ms % 10U;
		if (sf == 5U && (scheduled_ms / 10U) % 2U == 0U) continue; /* SIB1 collision */
		if (sched->tdd_config >= 0 && sib16_tdd_phich_mi(sched->tdd_config, sf) < 0) continue;

		const unsigned phase = (scheduled_ms + sched->period_ms - origin_ms) % sched->period_ms;
		ctx->stats.si_attempts++;
		int len = rx_common_sf(ctx, frame_start, wide, sched->period_ms, phase, sf,
				       0xFFFFU, (int)off, b, payload, sizeof(payload), deadline_cycles);
		if (len <= 0) continue;
		ctx->stats.si_decoded++;

		if (is_sib16_clock) {
			struct sib16_time t;
			int64_t unix_ms = 0;
			if (sib16_time_read(payload, (size_t)len, &t) == SIB16_FOUND &&
			    sib16_unix_ms(&t, &unix_ms) && unix_ms >= INT64_C(1577836800000)) {
				etws_clock_set_sib16(unix_ms);
				return;
			}
		} else {
			int64_t now_ms = mono_ms_now();
			(void)etws_engine_feed_si(&ctx->engine, payload, (size_t)len, now_ms,
						  etws_clock_now_unix_ms(), false);
		}
	}
}

static void poll_etws_si_schedules(etws_rx_ctx_t *ctx, uint64_t frame_start, uint16_t sfn_now,
				   struct lte20_cell *wide, struct esp_sdr_rx_burst *b,
				   int64_t deadline_ms, uint64_t deadline_cycles)
{
	if (!ctx->sib1_ok) return;
	if (ctx->si.has_sib10 && mono_ms_now() + 40 < deadline_ms) {
		poll_si_schedule(ctx, frame_start, sfn_now, wide, &ctx->si.sib10_schedule, b,
				 deadline_ms, deadline_cycles, false);
	}
	if (ctx->si.has_sib11 && mono_ms_now() + 40 < deadline_ms) {
		poll_si_schedule(ctx, frame_start, sfn_now, wide, &ctx->si.sib11_schedule, b,
				 deadline_ms, deadline_cycles, false);
	}
	if (ctx->si.has_sib12 && mono_ms_now() + 40 < deadline_ms) {
		poll_si_schedule(ctx, frame_start, sfn_now, wide, &ctx->si.sib12_schedule, b,
				 deadline_ms, deadline_cycles, false);
	}
}

int etws_rx_poll(etws_rx_ctx_t *ctx, int32_t khz, const struct cell *c, int64_t budget_ms)
{
	if (!ctx || !c || khz <= 0) return -EINVAL;
	if (!lte_allowed(ctx)) return 0;

	ctx->stats.polls++;
	const int64_t effective_budget = budget_ms > 0 ? budget_ms : 700;
	const int64_t start_ms = mono_ms_now();
	const int64_t deadline_ms = start_ms + effective_budget;
	const uint64_t deadline_cycles = sdr_cycles64() + (uint64_t)effective_budget * SCAN_CYCLES_MS;

	if (!ctx->cell_acquired || ctx->khz != khz || ctx->pci != c->pci || ctx->layout != c->layout) {
		ctx->cell_acquired = true;
		ctx->khz = khz;
		ctx->pci = c->pci;
		ctx->layout = c->layout;
		ctx->mib_ok = false;
		ctx->sib1_ok = false;
		ctx->use_lte20 = false;
		ctx->lte20_mem_failed = false;
		ctx->need_sib1_refresh = false;
		ctx->po_rot_idx = 0;
		ctx->mib_frame_start = 0;
		ctx->last_mib_ms = 0;
		ctx->last_sib1_check_ms = 0;
		ctx->si = (struct sib1_info){0};
		ctx->si.tdd_config = -1;
	}

	uint64_t frame_start = 0;
	if (!scan_frame_start(c, &frame_start)) return -EINVAL;
	frame_start += 2100U; /* rx_bias_cycles: align t_pss stamp with cycle_of_start() */
	const uint64_t fresh_frame_start = frame_start;

	const int32_t ppb_was = esp_sdr_get_freq_corr_ppb();
	const int32_t ppb_adj = ppb_for(ppb_was, c->cfo_hz, khz);
	if (isfinite(c->cfo_hz) &&
	    ppb_adj >= -ESP_SDR_FREQ_CORR_MAX_PPB &&
	    ppb_adj <= ESP_SDR_FREQ_CORR_MAX_PPB &&
	    ppb_adj != ppb_was) {
		(void)esp_sdr_set_freq_corr_ppb(ppb_adj);
		sdr_sleep_ms(2);
	}
	esp_sdr_dl_set_pci(c->pci);

	struct esp_sdr_rx_burst b = {0};
	struct lte20_cell wide = {0};

	uint16_t sfn_now = 0;
	bool need_mib = !ctx->mib_ok || (mono_ms_now() - ctx->last_mib_ms >= 10000);
	if (!need_mib && !etws_rx_project_sfn(ctx->mib_frame_start, (uint16_t)ctx->sfn,
					      fresh_frame_start, ppb_adj, &sfn_now)) {
		need_mib = true;
	}

	int acquire_rc = 0;
	if (need_mib) {
		uint64_t mib_anchor = fresh_frame_start;
		acquire_rc = etws_acquire_mib(ctx, c, &mib_anchor, &b, deadline_ms);
	}
	if (!etws_rx_resolve_frame_sfn(ctx, fresh_frame_start, ppb_adj, need_mib, acquire_rc,
				       &frame_start, &sfn_now)) {
		goto out;
	}

	esp_sdr_dl_set_cfo(ctx->cfo_hz);
	init_wide_cell(ctx, frame_start, sfn_now, &wide);

	int64_t now_ms = mono_ms_now();
	if (!ctx->sib1_ok || ctx->need_sib1_refresh || (now_ms - ctx->last_sib1_check_ms >= 30000)) {
		etws_acquire_sib1(ctx, frame_start, sfn_now, &wide, &b, deadline_ms, deadline_cycles);
	}

	/* Opportunistic SIB16 UTC acquisition once if clock is still unset. */
	if (ctx->sib1_ok && !etws_clock_is_valid() && ctx->si.utc_schedule_result == SIB16_FOUND &&
	    mono_ms_now() + 80 < deadline_ms) {
		poll_si_schedule(ctx, frame_start, sfn_now, &wide, &ctx->si.utc_schedule, &b,
				 deadline_ms, deadline_cycles, true);
	}

	/* When an ETWS/CMAS watch window is active, prioritize SI acquisition before Paging rotation. */
	bool polled_si_first = false;
	if (etws_rx_is_watch_active(ctx, mono_ms_now())) {
		poll_etws_si_schedules(ctx, frame_start, sfn_now, &wide, &b, deadline_ms, deadline_cycles);
		polled_si_first = true;
	}

	/* Rotate through candidate Paging Occasion subframes (P-RNTI = 0xFFFE). */
	static const uint8_t fdd_pos[4] = {9, 4, 5, 0};
	static const uint8_t tdd_pos[4] = {0, 5, 1, 6};
	const uint8_t *po_list = (ctx->layout == CS_TDD_NORMAL) ? tdd_pos : fdd_pos;
	uint8_t payload[512] = {0};
	bool indicated = false;

	for (int k = 0; k < 4 && mono_ms_now() + 25 < deadline_ms; k++) {
		if (!lte_allowed(ctx)) goto out;
		const unsigned sf = po_list[(ctx->po_rot_idx + (unsigned)k) % 4U];
		if (ctx->layout == CS_TDD_NORMAL && ctx->sib1_ok && ctx->si.tdd_config >= 0 &&
		    sib16_tdd_phich_mi(ctx->si.tdd_config, sf) < 0) {
			continue;
		}
		ctx->stats.paging_attempts++;
		int len = rx_common_sf(ctx, frame_start, &wide, 10, sf, sf, 0xFFFEU, 0,
				       &b, payload, sizeof(payload), deadline_cycles);
		if (etws_rx_ingest_paging_pdu(ctx, payload, sizeof(payload), len, mono_ms_now())) {
			indicated = true;
		}
	}
	ctx->po_rot_idx = (ctx->po_rot_idx + 1U) % 4U;

	if (ctx->need_sib1_refresh && mono_ms_now() + 40 < deadline_ms) {
		etws_acquire_sib1(ctx, frame_start, sfn_now, &wide, &b, deadline_ms, deadline_cycles);
	}

	if (!polled_si_first || indicated) {
		poll_etws_si_schedules(ctx, frame_start, sfn_now, &wide, &b, deadline_ms, deadline_cycles);
	}

out:
	if (esp_sdr_get_freq_corr_ppb() != ppb_was) {
		(void)esp_sdr_set_freq_corr_ppb(ppb_was);
	}
	return 0;
}

#else /* Host build */

int etws_rx_poll(etws_rx_ctx_t *ctx, int32_t khz, const struct cell *c, int64_t budget_ms)
{
	(void)budget_ms;
	if (!ctx || !c || khz <= 0) return -EINVAL;
	if (ctx->cb.is_lte_allowed && !ctx->cb.is_lte_allowed(ctx->cb.user)) return 0;
	ctx->stats.polls++;
	return -ENOTSUP;
}

#endif /* ESP_PLATFORM */
