/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* LTE ETWS/CMAS RF receiver state machine (P-RNTI paging + SI window acquisition)
 * and thread-safe UTC clock shared across Core 0 and Core 1. */
#ifndef ETWS_RX_H_
#define ETWS_RX_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "etws_decode.h"
#include "scan.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	ETWS_CLOCK_NONE = 0,
	ETWS_CLOCK_SIB16,
	ETWS_CLOCK_SNTP,
	ETWS_CLOCK_MANUAL,
} etws_clock_source_t;

/* Thread-safe UTC clock (mutex-protected across Core 0 & Core 1). */
void etws_clock_set_sib16(int64_t unix_ms);
void etws_clock_set_sntp(int64_t unix_ms);
void etws_clock_set_manual(int64_t unix_ms);
void etws_clock_clear(void);
int64_t etws_clock_now_unix_ms(void);
bool etws_clock_is_valid(void);
etws_clock_source_t etws_clock_source(void);
const char *etws_clock_source_name(void);

typedef struct {
	etws_alert_cb_t on_primary_alert;
	etws_alert_cb_t on_secondary_update;
	bool (*is_lte_allowed)(void *user); /* NULL -> always true */
	void *user;
} etws_rx_callbacks_t;

typedef struct {
	uint32_t polls;
	uint32_t mib_ok_count;
	uint32_t sib1_ok_count;
	uint32_t paging_attempts;
	uint32_t paging_decoded;
	uint32_t etws_indications;
	uint32_t si_attempts;
	uint32_t si_decoded;
} etws_rx_stats_t;

typedef struct {
	etws_rx_callbacks_t cb;
	etws_engine_t engine;
	etws_rx_stats_t stats;

	bool cell_acquired;
	int32_t khz;
	int pci;
	enum cs_layout layout;

	bool mib_ok;
	int nprb;
	int ports;
	int sfn;
	int phich_res;
	bool phich_ext;
	bool use_lte20;
	bool lte20_mem_failed;
	float cfo_hz;
	uint64_t mib_frame_start;
	int64_t last_mib_ms;

	bool sib1_ok;
	bool need_sib1_refresh;
	struct sib1_info si;
	int64_t last_sib1_check_ms;

	unsigned po_rot_idx;
	int64_t sib10_watch_until_ms;
	int64_t sib11_watch_until_ms;
	int64_t sib12_watch_until_ms;
	int64_t sib10_grace_deadline_ms;
} etws_rx_ctx_t;

void etws_rx_init(etws_rx_ctx_t *ctx, const etws_rx_callbacks_t *cb);
void etws_rx_reset(etws_rx_ctx_t *ctx);

/* Poll P-RNTI paging and scheduled/indicated ETWS SI windows during scan_lock's idle window.
 * Supports 10 MHz FDD (esp_sdr_common_dl_from_capture) and lte20 (all BW + TDD). */
int etws_rx_poll(etws_rx_ctx_t *ctx, int32_t khz, const struct cell *c, int64_t budget_ms);

/* True while holding Wi-Fi handoff briefly after SIB10 primary reception so SIB11 can arrive. */
bool etws_rx_in_grace_window(const etws_rx_ctx_t *ctx, int64_t now_ms);

/* Project SFN forward from a cached MIB anchor using the current cell frame_start and crystal correction.
 * Returns false if fresh_frame_start precedes the anchor by >5 ms or is older than 30 s. */
bool etws_rx_project_sfn(uint64_t mib_frame_start, uint16_t mib_sfn,
			 uint64_t fresh_frame_start, int32_t xtal_ppb, uint16_t *out_sfn);

/* Resolve frame_start and SFN after optional MIB re-acquisition without ever falling back to
 * stale mib_frame_start or unprojected ctx->sfn when MIB re-acquisition fails. */
bool etws_rx_resolve_frame_sfn(const etws_rx_ctx_t *ctx,
			       uint64_t fresh_frame_start,
			       int32_t xtal_ppb,
			       bool mib_acquired_now,
			       int acquire_rc,
			       uint64_t *out_frame_start,
			       uint16_t *out_sfn);

/* True when a Paging indication or SI valueTag update has opened an active ETWS/CMAS SI watch window. */
bool etws_rx_is_watch_active(const etws_rx_ctx_t *ctx, int64_t now_ms);

/* Decode cell-wide ETWS/CMAS/sysInfoMod indicators from a received PCCH Paging transport block,
 * update receiver stats and SI watch windows, and unconditionally zero-scrub pdu_buf (buf_cap bytes)
 * via etws_secure_zero() before returning so subscriber PagingRecords never linger in RAM.
 * Returns true if an ETWS or CMAS indication was present in a valid Paging PDU. */
bool etws_rx_ingest_paging_pdu(etws_rx_ctx_t *ctx, uint8_t *pdu_buf, size_t buf_cap,
			       int rx_len, int64_t now_ms);

void etws_rx_get_stats(const etws_rx_ctx_t *ctx, etws_rx_stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ETWS_RX_H_ */
