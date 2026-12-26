/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Non-blocking asynchronous ETWS Web API dispatcher with SIB10 grace window,
 * rule evaluation, radio-arbiter Wi-Fi handoff, and bounded retries. */
#ifndef ETWS_DISPATCHER_H_
#define ETWS_DISPATCHER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "etws_api.h"
#include "etws_config.h"
#include "etws_decode.h"
#include "etws_rule.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ETWS_DISPATCH_QUEUE_CAP 8U

/* Status callback decoupled from OLED/UI (e.g. "API:SEND", "API:OK", "API:SKIP", "API:ERR"). */
typedef void (*etws_api_status_cb_t)(const char *status, void *user);

typedef struct {
	uint32_t enqueued_count;
	uint32_t dropped_count;
	uint32_t secondary_updated_count;
	uint32_t skipped_count;
	uint32_t sent_ok_count;
	uint32_t sent_err_count;
	int      last_http_status;
	int      last_err;
	etws_rule_decision_t last_rule_decision;
	char     last_status[16];
} etws_dispatcher_stats_t;

typedef struct etws_dispatcher etws_dispatcher_t;

etws_dispatcher_t *etws_dispatcher_create(const etws_config_t *cfg,
					  const etws_http_transport_t *transport,
					  etws_api_status_cb_t status_cb,
					  void *status_user);

void etws_dispatcher_destroy(etws_dispatcher_t *disp);

int etws_dispatcher_start(etws_dispatcher_t *disp);
void etws_dispatcher_stop(etws_dispatcher_t *disp);

void etws_dispatcher_update_config(etws_dispatcher_t *disp, const etws_config_t *cfg);
void etws_dispatcher_get_config(etws_dispatcher_t *disp, etws_config_t *out);

/* Non-blocking enqueue. delay_ms holds dispatch (e.g. 1500 ms for RF SIB10) until
 * etws_dispatcher_notify_secondary() cancels the grace delay or the deadline expires. */
int etws_dispatcher_enqueue(etws_dispatcher_t *disp, const etws_alert_t *alert, uint32_t delay_ms);

/* Non-blocking immediate enqueue bypassing rule checks (e.g. manual `etws api test`). */
int etws_dispatcher_enqueue_bypass_rules(etws_dispatcher_t *disp, const etws_alert_t *alert);

/* If a pending queued item matches (message_id, serial_number), updates its alert payload
 * and cancels any remaining grace delay immediately. Returns 1 if updated, 0 if not pending, <0 on error. */
int etws_dispatcher_notify_secondary(etws_dispatcher_t *disp, const etws_alert_t *alert);

/* Block until queue is empty and worker is idle (for host/integration tests). Returns 0 or -ETIMEDOUT. */
int etws_dispatcher_flush_wait(etws_dispatcher_t *disp, uint32_t timeout_ms);

void etws_dispatcher_get_stats(etws_dispatcher_t *disp, etws_dispatcher_stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ETWS_DISPATCHER_H_ */
